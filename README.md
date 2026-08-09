# i2c-imc-sklx

Out-of-tree Linux kernel driver that exposes the Intel Skylake-X / Cascade
Lake-X PCU DIMM SMBus mailbox (PCI `8086:2085`) as two standard
`i2c_adapter` instances, so that userspace tools (`i2cdetect`, `i2cdump`,
the `ee1004`/`spd5118` kernel drivers, RGB control software such as
[OpenRGB](https://openrgb.org/)) can talk to it exactly like any other
SMBus adapter — no elevated privileges required.

See [`PROTOCOL.md`](https://github.com/a13ssandr0/x299-dram-rgb/blob/master/PROTOCOL.md)
in the companion [x299-dram-rgb](https://github.com/a13ssandr0/x299-dram-rgb) repository
for the full reverse-engineered protocol writeup this driver implements, how it was
discovered, and the diagnostic tools (`pcusmb`, `imcprobe`) referenced below.

## Why this exists

On Skylake-SP derived platforms (Skylake-X, Cascade Lake-X — e.g. the
X299 chipset), the SPD and sideband traffic for the memory channels is
routed through the CPU's integrated memory controller instead of the
platform SMBus. Consequences:

- DIMM-side devices (SPD EEPROMs, thermal sensors, RGB lighting
  controllers on enthusiast memory) do not appear on the PCH SMBus
  (`i2c-i801`).
- They are not enumerated by ACPI.
- No `/dev/i2c-*` adapter reaches them — until now.

A byte-level SMBus mailbox exists in the PCU's PCI configuration space
(function `.5` of the PCU device, registers below offset `0x100`) that
can read and write these devices. Reaching it from userspace directly
(e.g. via `/sys/bus/pci/devices/.../config`) requires `CAP_SYS_ADMIN`:
the kernel truncates unprivileged config-space reads to 64 bytes and
denies unprivileged writes outright (`drivers/pci/pci-sysfs.c`,
`pci_read_config()`/`pci_write_config()`), and the mailbox registers sit
at offsets `0x9C`–`0xB8`. `CAP_SYS_ADMIN` is effectively root — granting
it to a userspace RGB-control daemon is not an acceptable trade-off.

This driver keeps that privilege where it belongs: inside the kernel.
Userspace only ever touches `/dev/i2c-N`, covered by the same udev
`uaccess` tag every other i2c-dev node already gets.

This is the same shape of solution as the (never-merged) `i2c-imc`
driver by Andy Lutomirski for Sandy Bridge-EP/LGA2011 iMC SMBus, and its
2020 rewrite by Stefan Schaeckeler — neither of which covers Skylake-SP.

## What it exposes

Two independent SMBus engines ("engine A" / "engine B"), each covering a
different group of memory channels — a module reachable through one is
not reachable through the other, so both are registered. Each becomes an
ordinary `i2c_adapter` with `dev.parent` set to the PCU PCI device, which
is what lets `IF_DRAM_SMBUS`-style vendor/device matching (e.g. in
OpenRGB) recognize it automatically.

Supported SMBus transaction types: Quick Command, Receive/Send Byte,
Byte Data read/write. Word/block/proc-call transactions are not
supported by the underlying mailbox and return `-EOPNOTSUPP`.

## Reliability workarounds (not standard SMBus behaviour)

- **Settle delay + majority vote.** The memory controller's own periodic
  thermal-sensor polling interleaves with software transactions and
  occasionally corrupts a single read. Every read is retried (module
  parameter `retries`, default 5, capped at 32) and the value at least
  half+1 of the attempts agree on is returned. A settle delay
  (`settle_us`, default 8000) is inserted after issuing a command, before
  polling for completion — this was determined empirically against the
  reference hardware (`PROTOCOL.md` section 8), not documented by Intel.

- **Write-based presence probe.** The DIMM RGB controller (SMBus address
  `0x27` on affected modules) acknowledges writes but its reads are
  unreliable — measured against the reference hardware, individual byte
  reads succeed or fail close to a coin flip, register-dependent, even
  under the majority-vote read above. A presence check built only on
  reads is therefore not trustworthy, and detectors that use one (e.g.
  OpenRGB's `HyperXDRAMControllerDetect.cpp`) may report the device as
  absent. When a Receive Byte / Quick Read probe fails, this driver
  optionally (module parameter `probe_write`, default enabled) retries
  as a write of `0x00` to offset `0x00`, and treats an ACK (no `ERROR`
  status bit) as presence. This is a deliberate, narrow deviation from
  SMBus semantics — **never** applied to the SPD page-select command
  addresses (`0x36`/`0x37`, since any write there flips the active SPD
  page for every device on the engine) or the SPD EEPROM address range
  (`0x50`–`0x57`, to avoid ever risking a stray write into a module's
  serial EEPROM). Disable with `probe_write=0` if this trade-off is
  unwanted.

## Building and installing (DKMS)

```
sudo dkms add .
sudo dkms build i2c-imc-sklx/0.1
sudo dkms install i2c-imc-sklx/0.1
sudo cp i2c-imc-sklx-modules-load.conf /etc/modules-load.d/i2c-imc-sklx.conf
sudo modprobe i2c-dev
sudo modprobe i2c-imc-sklx
```

The module autoloads on subsequent boots via its PCI modalias
(`8086:2085`) and DKMS rebuilds it automatically on kernel upgrades.
`i2c-dev` is needed for `/dev/i2c-N` nodes to appear at all — the
`modules-load.d` file above makes sure it's loaded at boot alongside this
driver.

## Verifying it works

```
i2cdetect -l                       # new adapters should be listed
i2cdump -y <bus-number> 0x50 b     # SPD EEPROM; expect 23 11 0c 02 85 21 00 08 ...
```

Cross-check against the already-verified userspace reference tool,
[`tools/pcusmb.c`](https://github.com/a13ssandr0/x299-dram-rgb/blob/master/tools/pcusmb.c)
in the companion repository (`sudo ./pcusmb spd`) — it should report the same bytes.

## Limitations

- Only Skylake-SP-derived PCUs (`8086:2085`) are supported. Haswell-EP /
  Broadwell-EP (`8086:2FA8` / `8086:6FA8`, unverified register offsets) are
  not — see [`PORTING.md`](PORTING.md) for what extending to those (or to
  genuine Xeon Scalable server SKUs) would take.
- An Intel-documented alternative path exists on real Xeon Scalable
  server SKUs (iMC SMBus registers at PCI offsets `0xE80`-`0xE98` on
  device `8086:2040`, see the 2nd Gen Xeon Scalable datasheet, vol. 2).
  It was evaluated against the reference hardware (a client X299 board)
  and found inactive there — all four channel-set register blocks across
  both physically distinct IMC PCI functions read back identical,
  static, TSOD-absent values, which is not consistent with a live
  register block. This driver does not implement that path.
