# Porting i2c-imc-sklx to other platforms

This driver currently supports exactly one PCI device: `8086:2085` (Sky Lake-E / Cascade
Lake-X PCU Registers, function `.5`). This document is for anyone who wants to extend it to
other Intel platforms. It assumes you have the target hardware in hand — everything here
needs to be verified against real silicon, nothing in it should be trusted blindly.

There are **two distinct directions** to extend in, and they are not equally well-founded.

---

## Direction 1: other PCU mailbox platforms (Haswell-EP, Broadwell-EP)

`PROTOCOL.md` section 2.1 lists two other PCI device IDs believed to expose the same kind
of reverse-engineered mailbox as `8086:2085`, matched by CPUID signature:

| CPUID signature | PCI device ID | Generation |
|---|---|---|
| `0x306F` | `8086:2FA8` | Haswell-EP |
| `0x406F` | `8086:6FA8` | Broadwell-EP |

**Important caveat, easy to miss:** `PROTOCOL.md` documents the register *map* (CMD/STS/DAT
offsets, bit layout) only for the Skylake-SP device ID that was actually verified against
hardware. Nothing confirms the Haswell-EP/Broadwell-EP mailboxes use the same offsets,
engine count, or bit layout — only that a mailbox of *some* form is believed to exist there.
Treat the register map as unknown for these device IDs until proven otherwise.

### Verification methodology (do this before writing any driver code)

This is the same read-only-first process used to validate the Skylake-X mailbox in this
project — reuse it rather than skipping straight to a kernel module. There are two ways to
arrive at candidate register offsets; do the first one before falling back to the second.

**Fastest path: decompile the same vendor binary's other CPU-generation branch.**
`AacKingstonDramHal_x64.exe` — the exact binary already decompiled to produce this driver's
Skylake-X register map — is multi-platform: it selects its behavior per CPU generation via
a CPUID-keyed dispatch, and the Haswell-EP (`0x306F`) and Broadwell-EP (`0x406F`) branches
are almost certainly already sitting in the same binary you'd need anyway, no separate
vendor package required. The
[x299-dram-rgb](https://github.com/a13ssandr0/x299-dram-rgb) repository's
[`REPRODUCING.md`](https://github.com/a13ssandr0/x299-dram-rgb/blob/master/REPRODUCING.md)
walks through obtaining and decompiling that binary end to end, including a dedicated
section on locating and decompiling the non-Skylake CPUID branches specifically — start
there rather than re-deriving the extraction pipeline from scratch.

**Fallback: blind register scanning on real hardware**, if you don't have (or can't get)
a decompiled lead:

1. **Confirm the device exists and find its BDF.** `lspci -nn -d 8086:2fa8` (or `6fa8`).
   Config-space offsets below `0x100` are legacy space, readable via
   `/sys/bus/pci/devices/0000:BB:DD.F/config` — but only 64 bytes are visible without
   `CAP_SYS_ADMIN`, same restriction described in `RAM_RGB_SOLUTION.md`. Reverse-engineering
   register offsets therefore requires root (`sudo`), same as the original Skylake-X work;
   only the final driver avoids needing it.
2. **Adapt `tools/pcusmb.c`** from the
   [x299-dram-rgb](https://github.com/a13ssandr0/x299-dram-rgb) repository rather than
   starting from scratch — copy it, change `CFG_PATH` to the new device's BDF, and treat the
   register offsets (`REG_CMD`/`REG_STS`/`REG_DAT`, currently `0x9c`/`0xa8`/`0xb4` for
   engine A) as unknowns to search for, not constants to reuse. A register search means
   scanning plausible offsets below `0x100` for a dword that changes state in a way
   consistent with a command/trigger/busy-poll pattern when you attempt a transaction —
   this is genuine reverse-engineering work, not a lookup, and considerably slower than the
   decompilation path above.

**Either way, before writing any driver code:**

3. **Validate reads before anything else**: SPD address `0x50`, offset `0x00`, expecting
   `0x23` for DDR4 (`PROTOCOL.md` section 9.2) or the DDR5 equivalent. Do not attempt writes
   until reads are confirmed byte-exact and repeatable.
4. **Characterize read reliability** before trusting a single read: run the same read
   dozens of times and check the failure/corruption rate. The Skylake-X mailbox needed an
   ~8ms settle delay and 5-attempt majority vote because of interference from the memory
   controller's own background TSOD polling (`PROTOCOL.md` section 8) — a different
   platform may need different tuning, or may not need this workaround at all. Don't copy
   `settle_us`/`retries` defaults without measuring.
5. **Only then** attempt a write, and only a reversible one (page-select command, or a
   single RGB LED register if you've identified the RGB controller's address) with the
   hardware's actual owner watching.

### Adapting the driver once the register map is known

In `i2c-imc-sklx.c`:

- Add the new PCI device ID to `imc_sklx_pci_ids[]` (`PCI_VDEVICE(INTEL, 0x2fa8)` etc.).
- The `engines[]` array (currently two entries, offsets `0x9c`/`0xa8`/`0xb4` and
  `0xa0`/`0xac`/`0xb8`) assumes exactly two independent mailbox engines with a fixed `0x4`
  spacing between CMD/STS/DAT and a fixed `0x4` spacing between engine A and B. If the new
  platform has a different engine count or spacing, `imc_sklx_probe()`'s hardcoded loop
  (`for (i = 0; i < 2; i++)`) and the `struct engine_regs engines[2]` array both need to
  become platform-parameterized (e.g. keyed off `pci_device_id.driver_data`) rather than
  hardcoded constants — don't just add a third engine to the existing array if the layout
  genuinely differs per platform.
- The bit layout constants (`CMD_KEEP`, `CMD_TRIGGER`, `CMD_WRITE`, `STS_BUSY`,
  `STS_ERROR`, `STS_RD_DONE`, `STS_WR_DONE`) are Skylake-X-specific; re-derive them for the
  new platform rather than assuming they're portable.
- The write-probe address guard (`imc_addr_probe_guarded()`, currently hardcoding SPD
  page-select `0x36`/`0x37` and SPD EEPROM range `0x50`-`0x57`) is standard DDR4 JEDEC SPD
  addressing and is very likely portable as-is — those addresses are a property of the SPD
  standard, not this specific mailbox.

### OpenRGB-side work this direction would also need

Unlike Skylake-X, **`pci_ids/pci_ids.h` in OpenRGB has no device ID constants at all for
Haswell-EP or Broadwell-EP**, and `IF_DRAM_SMBUS` doesn't reference them — confirmed by
reading the current upstream file directly. Getting this far on the kernel side would still
leave OpenRGB blind to the new adapter. This means, unlike the Skylake-X case documented in
`RAM_RGB_SOLUTION.md` (which needed zero OpenRGB changes), Haswell-EP/Broadwell-EP support
would require an actual upstream (or locally-patched) OpenRGB change: add
`INTEL_HASWELL_EP_PCU_SMBUS_DEV 0x2FA8` / `INTEL_BROADWELL_EP_PCU_SMBUS_DEV 0x6FA8`
constants and add them to `IF_DRAM_SMBUS` (and, if mainboard-side SMBus over the same chip
is also desired, `IF_MOBO_SMBUS`).

---

## Direction 2: genuine Xeon Scalable server SKUs, via the Intel-documented iMC path

This is the more promising direction if you have access to real 2-socket Xeon Scalable
server hardware (not a consumer X299/Skylake-X board like the one this repo targets).

Section 8b of this project's investigation evaluated an **Intel-documented** (not
reverse-engineered) register set: the iMC SMBus registers described in the 2nd Gen Xeon
Scalable datasheet (Intel doc 338846, volume 2), on PCI device `8086:2040`, at config-space
offsets `0xE80`-`0xE98`:

| Register | Channels 0-2 | Channels 3-5 |
|---|---|---|
| `SMBSTAT` | `0xE80` | `0xE90` |
| `SMBCMD`  | `0xE84` | `0xE94` |
| `SMBCNTL` | `0xE88` | `0xE98` |

Bit layout: `SMBCNTL[31:28]` DTI (device type identifier, `0b1010` for EEPROM),
`SMBCNTL[27]` CKOVRD, `SMBCNTL[26]` DIS_WRT, `SMBCNTL[8]` TSOD_POLL_EN,
`SMBCNTL[7:0]` TSOD_PRESENT, `SMBCMD[31]` TRIGGER, `SMBSTAT[31]` RDO, `SMBSTAT[29]` SBE,
`SMBSTAT[28]` BUSY.

This path is attractive because it has a documented bit (`SMBCNTL[8]`) to disable the
background TSOD polling that makes the reverse-engineered PCU mailbox unreliable — it
should not need the settle-delay/majority-vote workaround at all if it works as documented.
It's also the same register set the never-merged upstream `i2c-imc`/`dimm-bus` driver
(Andy Lutomirski, later rewritten by Stefan Schaeckeler) targeted for Sandy Bridge-EP/
LGA2011, so there's real precedent for this shape of driver being accepted upstream in
principle.

**On this repository's actual hardware (a consumer X299 board), this path was tried and
found inactive**: reading all four channel-set register blocks across both of the board's
two physically distinct IMC PCI functions (`64:0a.0` and `64:0c.0`) returned byte-for-byte
identical, static values (`STAT=0x80000000 CMD=0x07020000 CNTL=0xac000000`,
`TSOD_PRESENT=0x00`), which is not consistent with a live, per-channel register block. Two
physically separate memory controllers reporting identical live state is not plausible;
`TSOD_PRESENT=0x00` further suggests no thermal sensors are wired up on this consumer SKU,
plausibly meaning this silicon block is simply never activated by firmware here.

**This does not mean the path is dead in general** — it means it's dead on *this specific
consumer motherboard*. A real dual-socket Xeon Scalable server, which is what this register
set was actually designed for and where TSOD sensors are commonly populated, is a
meaningfully different test. If you have access to one:

1. Reuse `tools/imcprobe.c` from the
   [x299-dram-rgb](https://github.com/a13ssandr0/x299-dram-rgb) repository (read-only,
   already written) to dump these registers first — if you see varying values across
   channel sets/functions and a non-zero `TSOD_PRESENT`, the block is live and worth
   pursuing.
2. Only then attempt an actual read transaction (this project's `imcprobe.c` deliberately
   never writes `SMBCMD`/triggers a transaction — that's the next real step, not yet done
   by anyone in this repository).
3. If reads validate against known SPD values, this becomes a second PCI device ID
   (`8086:2040`) and a second `smbus_xfer` implementation in `i2c-imc-sklx.c` (or a
   separate driver — the register semantics are different enough from the PCU mailbox that
   sharing code may not be worth it beyond the two both being "SMBus over PCI config
   space" drivers).
4. `8086:2040` is **not** in OpenRGB's `IF_DRAM_SMBUS` list either — same upstream-patch
   caveat as direction 1 applies.
