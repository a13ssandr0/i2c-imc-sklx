// SPDX-License-Identifier: GPL-2.0-only
/*
 * i2c-imc-sklx.c - SMBus adapter driver for the Intel Skylake-X /
 *                  Cascade Lake-X PCU mailbox (PCI 8086:2085).
 *
 * On these platforms the SPD and sideband traffic for the memory
 * channels is routed through the integrated memory controller. DIMM-side
 * devices (SPD EEPROMs, thermal sensors, RGB lighting controllers on
 * enthusiast memory) do not appear on the PCH SMBus (i2c-i801) and are
 * not enumerated by ACPI. This driver exposes a byte-level SMBus mailbox
 * in the PCU's PCI configuration space (registers below offset 0x100) as
 * two standard i2c_adapter instances ("engine A" / "engine B" below),
 * so existing userspace tooling (i2cdetect, i2cdump, ee1004, and RGB
 * control software such as OpenRGB) works unmodified.
 *
 * Protocol reverse-engineered from ASUS Armoury Crate's AacKingstonDramHal
 * and verified end-to-end against real hardware: SPD reads validated
 * against known JEDEC DDR4 values, RGB control confirmed driving two
 * DIMMs to independent colours. Full protocol writeup: PROTOCOL.md in
 * this repository.
 *
 * IMPORTANT: this device also has periodic background traffic (thermal
 * sensor polling) that interleaves with software-issued transactions and
 * occasionally corrupts individual byte reads. This driver mitigates
 * that with a settle delay after each command and a majority vote across
 * repeated read attempts (see imc_smb_read()). This is a workaround for
 * observed behaviour, not a documented hardware guarantee.
 *
 * The RGB controller found at SMBus address 0x27 on affected modules
 * acknowledges writes reliably but reads from it are unreliable: measured
 * against the reference hardware, individual byte reads succeed or fail
 * close to a coin flip, register-dependent, even under the majority-vote
 * read below. A presence check built only on reads is therefore not
 * trustworthy. This driver falls back to a write-based presence probe
 * whenever a read-based probe fails (see probe_write parameter and
 * imc_write_probe()), restricted to addresses that are not SPD
 * page-select commands (0x36/0x37) or SPD EEPROM addresses (0x50-0x57),
 * since blindly writing there would corrupt SPD paging state or risk a
 * write into a memory module's serial EEPROM.
 */

#include <linux/module.h>
#include <linux/pci.h>
#include <linux/i2c.h>
#include <linux/delay.h>
#include <linux/mutex.h>
#include <linux/errno.h>
#include <linux/kernel.h>

#define DRV_NAME "i2c-imc-sklx"

/*-----------------------------------------------------------------------*\
| Module parameters                                                      |
\*-----------------------------------------------------------------------*/
static unsigned int settle_us = 8000;
module_param(settle_us, uint, 0644);
MODULE_PARM_DESC(settle_us,
	"Delay (us) after issuing a mailbox command, before polling BUSY. "
	"PROTOCOL.md section 8: values from 4000 upward were effective on "
	"the reference system; 8000 is the validated default.");

static unsigned int retries = 5;
module_param(retries, uint, 0644);
MODULE_PARM_DESC(retries,
	"Number of read attempts used for the majority-vote read. Must be "
	"at least 1; clamped to 32.");

static bool probe_write = true;
module_param(probe_write, bool, 0644);
MODULE_PARM_DESC(probe_write,
	"When a plain SMBus presence read (Receive Byte / Quick Read) fails, "
	"fall back to a write-based presence probe. Required to reliably "
	"detect devices with unreliable or NAKed reads, such as the DIMM "
	"RGB controller at 0x27. Never applied to the SPD page-select "
	"addresses (0x36/0x37) or SPD EEPROM range (0x50-0x57).");

/*-----------------------------------------------------------------------*\
| Mailbox register layout (PROTOCOL.md sections 3-6)                     |
|                                                                         |
|   CMD  : [31:18] preserved, bit19 TRIGGER (self-clearing), bit15 R/W,  |
|          [14:8] 7-bit SMBus slave address, [7:0] register/byte offset  |
|   STS  : bit0 BUSY, bit1 ERROR, bit2 RD_DONE, bit3 WR_DONE (read-only) |
|   DAT  : [7:0] read result, [23:16] write payload                     |
\*-----------------------------------------------------------------------*/
#define CMD_KEEP     0xFFFC0000u
#define CMD_TRIGGER  0x00080000u
#define CMD_WRITE    0x00008000u

#define STS_BUSY     0x1u
#define STS_ERROR    0x2u
#define STS_RD_DONE  0x4u
#define STS_WR_DONE  0x8u

/* SPD page-select commands and SPD EEPROM address range (PROTOCOL.md
 * sections 9-10). Never targeted by the write-probe fallback.
 */
#define SPD_SPA0     0x36
#define SPD_SPA1     0x37
#define SPD_ADDR_LO  0x50
#define SPD_ADDR_HI  0x57

struct imc_channel {
	struct pci_dev		*pdev;
	struct i2c_adapter	adap;
	struct mutex		lock;
	unsigned int		cmd_off;
	unsigned int		sts_off;
	unsigned int		dat_off;
};

struct imc_priv {
	struct imc_channel	chan[2];
};

/*-----------------------------------------------------------------------*\
| Low-level mailbox transaction primitives                               |
\*-----------------------------------------------------------------------*/

/* Poll STS until BUSY clears. This, not the self-clearing TRIGGER bit, is
 * what must be polled both before issuing a command and after it
 * (PROTOCOL.md section 5: TRIGGER clears before the transfer finishes and
 * gives a false completion indication). Bounded iteration count so a
 * wedged mailbox produces -ETIMEDOUT instead of an unbounded loop.
 */
static int imc_wait_idle(struct imc_channel *chan)
{
	unsigned int i;
	u32 sts;

	for (i = 0; i < 20000; i++) {
		pci_read_config_dword(chan->pdev, chan->sts_off, &sts);
		if (!(sts & STS_BUSY))
			return 0;
		udelay(50);
	}
	return -ETIMEDOUT;
}

/* Single-attempt byte read. Returns 0..255 on success, negative errno on
 * failure. Callers needing reliability should use imc_smb_read() instead
 * -- the memory controller's own periodic thermal-sensor polling
 * occasionally collides with a single transaction and corrupts the
 * result (PROTOCOL.md section 8).
 */
static int imc_smb_read_raw(struct imc_channel *chan, u8 addr7, u8 reg)
{
	u32 cur, cmd, dat, sts;
	int ret;

	ret = imc_wait_idle(chan);
	if (ret)
		return ret;

	pci_read_config_dword(chan->pdev, chan->cmd_off, &cur);
	cmd = (cur & CMD_KEEP) | CMD_TRIGGER | ((u32)addr7 << 8) | reg;
	pci_write_config_dword(chan->pdev, chan->cmd_off, cmd);

	usleep_range(settle_us, settle_us + settle_us / 4 + 1);

	ret = imc_wait_idle(chan);

	/* Access order matters: DAT must be read before STS. Reading STS
	 * first invalidates the pending result (PROTOCOL.md section 6).
	 */
	pci_read_config_dword(chan->pdev, chan->dat_off, &dat);
	pci_read_config_dword(chan->pdev, chan->sts_off, &sts);

	if (ret)
		return ret;
	if ((sts & STS_ERROR) || !(sts & STS_RD_DONE))
		return -EIO;

	return (int)(dat & 0xff);
}

/* Majority-vote read: repeats the transaction up to `retries` times and
 * accepts the value at least half+1 of the attempts agree on (early exit
 * as soon as that threshold is reached). A failed attempt (-errno) counts
 * as a single distinct outcome in the tally regardless of which errno it
 * was, same as the verified userspace reference implementation
 * (tools/pcusmb.c). Sized for a small, fixed number of distinct outcomes
 * (at most one per attempt) rather than a 256-entry byte histogram, to
 * keep the stack frame well under the kernel's warning threshold.
 */
#define IMC_MAX_RETRIES 32

static int imc_smb_read(struct imc_channel *chan, u8 addr7, u8 reg)
{
	int seen[IMC_MAX_RETRIES];	/* -1 represents "any error" */
	unsigned int cnt[IMC_MAX_RETRIES];
	unsigned int attempts = (retries < IMC_MAX_RETRIES) ? retries : IMC_MAX_RETRIES;
	unsigned int need, n = 0, i, j;
	int best = -1, bestn = 0;

	if (attempts == 0)
		return -EINVAL;

	need = attempts / 2 + 1;

	for (i = 0; i < attempts; i++) {
		int v = imc_smb_read_raw(chan, addr7, reg);
		int key = (v < 0) ? -1 : v;

		for (j = 0; j < n; j++) {
			if (seen[j] == key)
				break;
		}
		if (j == n) {
			seen[n] = key;
			cnt[n] = 0;
			n++;
		}
		if (++cnt[j] >= need)
			return (key < 0) ? -EIO : key;
	}

	for (j = 0; j < n; j++) {
		if (cnt[j] > bestn) {
			bestn = cnt[j];
			best = seen[j];
		}
	}
	return (best < 0) ? -EIO : best;
}

static int imc_smb_write(struct imc_channel *chan, u8 addr7, u8 reg, u8 val)
{
	u32 cur, dat, cmd, sts;
	int ret;

	ret = imc_wait_idle(chan);
	if (ret)
		return ret;

	pci_read_config_dword(chan->pdev, chan->dat_off, &cur);
	dat = (cur & 0xFF00FFFFu) | ((u32)val << 16);
	pci_write_config_dword(chan->pdev, chan->dat_off, dat);

	pci_read_config_dword(chan->pdev, chan->cmd_off, &cur);
	cmd = (cur & CMD_KEEP) | CMD_TRIGGER | CMD_WRITE | ((u32)addr7 << 8) | reg;
	pci_write_config_dword(chan->pdev, chan->cmd_off, cmd);

	usleep_range(settle_us, settle_us + settle_us / 4 + 1);

	ret = imc_wait_idle(chan);
	pci_read_config_dword(chan->pdev, chan->sts_off, &sts);

	if (ret)
		return ret;
	if ((sts & STS_ERROR) || !(sts & STS_WR_DONE))
		return -EIO;

	return 0;
}

/* Returns true if addr7 must never be touched by the write-probe
 * fallback: the SPD page-select commands (any write flips the active
 * SPD page for every device on this engine) and the SPD EEPROM address
 * range (a stray write risks corrupting the module's serial EEPROM).
 */
static bool imc_addr_probe_guarded(u8 addr7)
{
	if (addr7 == SPD_SPA0 || addr7 == SPD_SPA1)
		return true;
	if (addr7 >= SPD_ADDR_LO && addr7 <= SPD_ADDR_HI)
		return true;
	return false;
}

/* Write-based presence probe: issues a harmless write (offset 0x00,
 * value 0x00) and reports presence if it completes without STS_ERROR.
 * This is how PROTOCOL.md section 9.1 recommends detecting the DIMM RGB
 * controller, whose reads are unreliable (see file header). Guarded
 * against SPD page-select and SPD EEPROM addresses; see
 * imc_addr_probe_guarded(). Deliberately not standard SMBus behaviour --
 * documented here and in README.md, disabled via probe_write=0.
 */
static int imc_write_probe(struct imc_channel *chan, u8 addr7)
{
	if (imc_addr_probe_guarded(addr7))
		return -EOPNOTSUPP;

	return imc_smb_write(chan, addr7, 0x00, 0x00);
}

/*-----------------------------------------------------------------------*\
| i2c_algorithm: SMBus transfer entry point                              |
\*-----------------------------------------------------------------------*/
static s32 imc_smbus_xfer(struct i2c_adapter *adap, u16 addr,
			   unsigned short flags, char read_write,
			   u8 command, int size, union i2c_smbus_data *data)
{
	struct imc_channel *chan = i2c_get_adapdata(adap);
	int ret;

	if (addr > 0x7f)
		return -EINVAL;

	mutex_lock(&chan->lock);

	switch (size) {
	case I2C_SMBUS_QUICK:
		/* No register offset in the wire protocol; the mailbox
		 * always needs one, so 0x00 is used as a nominal offset
		 * for a bare presence check.
		 */
		if (read_write == I2C_SMBUS_WRITE) {
			ret = imc_smb_write(chan, (u8)addr, 0x00, 0x00);
		} else {
			ret = imc_smb_read(chan, (u8)addr, 0x00);
			if (ret < 0 && probe_write)
				ret = imc_write_probe(chan, (u8)addr);
			if (ret >= 0)
				ret = 0;
		}
		break;

	case I2C_SMBUS_BYTE:
		if (read_write == I2C_SMBUS_WRITE) {
			/* Send Byte: the single transmitted byte is the SPD
			 * page-select command byte in every known caller
			 * (DDR4DirectAccessor::isAvailable() writes 0x36/
			 * 0x37 this way); map it onto the mailbox's OFFSET
			 * field with a don't-care payload, matching the
			 * verified reference sequence in tools/pcusmb.c
			 * (spd_page0()).
			 */
			ret = imc_smb_write(chan, (u8)addr, command, 0x00);
		} else {
			/* Receive Byte: no offset is carried by the wire
			 * protocol at all; probe register 0x00. This is the
			 * exact call OpenRGB's HyperX detector uses to test
			 * for the RGB controller at 0x27, whose reads are
			 * unreliable (PROTOCOL.md section 9.1, file header)
			 * -- hence the write-probe fallback.
			 */
			ret = imc_smb_read(chan, (u8)addr, 0x00);
			if (ret < 0 && probe_write)
				ret = imc_write_probe(chan, (u8)addr);
			if (ret >= 0) {
				data->byte = (u8)ret;
				ret = 0;
			}
		}
		break;

	case I2C_SMBUS_BYTE_DATA:
		if (read_write == I2C_SMBUS_WRITE) {
			ret = imc_smb_write(chan, (u8)addr, command, data->byte);
		} else {
			ret = imc_smb_read(chan, (u8)addr, command);
			if (ret >= 0) {
				data->byte = (u8)ret;
				ret = 0;
			}
		}
		break;

	default:
		/* Word/block/proc-call transactions have no equivalent in
		 * this byte-oriented mailbox.
		 */
		ret = -EOPNOTSUPP;
		break;
	}

	mutex_unlock(&chan->lock);
	return ret;
}

static u32 imc_smbus_functionality(struct i2c_adapter *adap)
{
	return I2C_FUNC_SMBUS_QUICK | I2C_FUNC_SMBUS_BYTE |
	       I2C_FUNC_SMBUS_BYTE_DATA;
}

static const struct i2c_algorithm imc_smbus_algorithm = {
	.smbus_xfer	= imc_smbus_xfer,
	.functionality	= imc_smbus_functionality,
};

/*-----------------------------------------------------------------------*\
| PCI probe/remove                                                       |
\*-----------------------------------------------------------------------*/

/* Two independent mailbox engines live in this device's configuration
 * space, each covering a different group of memory channels
 * (PROTOCOL.md section 3). A module reachable through engine A is
 * unreachable through engine B and vice versa -- both must be exposed
 * to cover all installed memory.
 */
struct engine_regs {
	unsigned int cmd, sts, dat;
};

static const struct engine_regs engines[2] = {
	{ .cmd = 0x9c, .sts = 0xa8, .dat = 0xb4 },	/* engine A */
	{ .cmd = 0xa0, .sts = 0xac, .dat = 0xb8 },	/* engine B */
};

static int imc_sklx_probe(struct pci_dev *pdev, const struct pci_device_id *id)
{
	struct imc_priv *priv;
	int i, ret;

	/* Configuration-space-only access; the mailbox registers live
	 * below offset 0x100 in legacy config space and no BAR/IO decode
	 * is needed, so the device is deliberately left un-enabled.
	 */
	priv = devm_kzalloc(&pdev->dev, sizeof(*priv), GFP_KERNEL);
	if (!priv)
		return -ENOMEM;

	pci_set_drvdata(pdev, priv);

	for (i = 0; i < 2; i++) {
		struct imc_channel *chan = &priv->chan[i];

		chan->pdev    = pdev;
		chan->cmd_off = engines[i].cmd;
		chan->sts_off = engines[i].sts;
		chan->dat_off = engines[i].dat;
		mutex_init(&chan->lock);

		chan->adap.owner = THIS_MODULE;
		chan->adap.class = 0;
		chan->adap.algo  = &imc_smbus_algorithm;
		chan->adap.dev.parent = &pdev->dev;
		snprintf(chan->adap.name, sizeof(chan->adap.name),
			 DRV_NAME " engine %c (%s)", 'A' + i, pci_name(pdev));
		i2c_set_adapdata(&chan->adap, chan);

		ret = i2c_add_adapter(&chan->adap);
		if (ret) {
			dev_err(&pdev->dev,
				"failed to register i2c adapter for engine %c: %d\n",
				'A' + i, ret);
			while (--i >= 0)
				i2c_del_adapter(&priv->chan[i].adap);
			return ret;
		}

		dev_info(&pdev->dev, "engine %c registered as %s\n",
			 'A' + i, dev_name(&chan->adap.dev));
	}

	return 0;
}

static void imc_sklx_remove(struct pci_dev *pdev)
{
	struct imc_priv *priv = pci_get_drvdata(pdev);
	int i;

	for (i = 0; i < 2; i++)
		i2c_del_adapter(&priv->chan[i].adap);
}

static const struct pci_device_id imc_sklx_pci_ids[] = {
	/* Sky Lake-E / Cascade Lake-X PCU Registers (function .5) */
	{ PCI_VDEVICE(INTEL, 0x2085) },
	{ 0, }
};
MODULE_DEVICE_TABLE(pci, imc_sklx_pci_ids);

static struct pci_driver imc_sklx_driver = {
	.name		= DRV_NAME,
	.id_table	= imc_sklx_pci_ids,
	.probe		= imc_sklx_probe,
	.remove		= imc_sklx_remove,
};
module_pci_driver(imc_sklx_driver);

MODULE_AUTHOR("openrgb-x299-dram-rgb project");
MODULE_DESCRIPTION("SMBus adapter for the Intel Skylake-X/Cascade Lake-X PCU DIMM mailbox");
MODULE_LICENSE("GPL");
MODULE_VERSION("0.1");
