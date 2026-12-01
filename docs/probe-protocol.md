# On-board probe protocol

The EVK's debug USB port enumerates as `15a2:005e` "OSBDM - Debug Port". It is
a JM60 microcontroller running P&E's OSJTAG firmware for DSC targets. That
firmware speaks the same command protocol as Freescale/P&E's open-source
**OSBDM-JM60** project (LGPL; a copy is at github.com/ehntoo/osbdm). The DSC
target code is `osbdm-sw/osbdm-JM60/src/jtag_dsc.c` and the commands are in
`osbdm-sw/osbdm-common/src/commands.h`.

Firmware on our probe: hw 0x10, sw 0x01,
build 31 rev 27, target type 5, board id 0x29. The open repository ships DSC
build 31 rev 26, one revision older.

## USB

| Interface | Use |
|---|---|
| 0, vendor class | debug commands: bulk OUT EP 0x01, bulk IN EP 0x82, 64-byte packets |
| 1 + 2, CDC ACM | target UART, appears as `/dev/ttyACM*` |

No kernel driver binds interface 0. Users in group `plugdev` can open it.

## Packets

- Request: `cmd, params...` sent to EP 0x01.
- Reply from EP 0x82: `status, length, data...`. `status` is the command byte
  echoed on success, 0x01 on failure, or 0x02 if the firmware doesn't know the
  command. `length` counts the two header bytes.
- **Multi-byte header fields are little-endian.** Target words in memory
  replies come back big-endian.

Memory read: `30 type addr32 width len32` (11 bytes). If more data is needed,
follow with `32 count`. Memory types: 2 = core/OnCE register (by number),
10 = P memory, 12 = X memory.

## Commands verified on the board

| Command | Code | Notes |
|---|---|---|
| GET_VER | 0x50 | 12-byte reply |
| GET_STATUS | 0x10 | all zeros so far |
| BDM_INIT | 0x11 | JTAG/OnCE start-up; needed before anything else |
| HALT / GO / STEP | 0x20 / 0x21 / 0x22 | |
| READ_MEM / READ_NEXT | 0x30 / 0x32 | P, X and register reads work |
| JTAG_GOTORESET / GOTOSHIFT / READ | 0x80-0x83 | **not in this firmware** (returns unknown) |

Memory reads and writes only work while the core is halted (in debug mode).
OSR (register 41) reads `0x4030` when halted and `0` when running; bits 5:4 =
11 means debug mode.

Register numbers follow `dscregID_*` in `osbdm_dsc.h`: 0 = x0 ... 25 = m01,
37 = pc, 41 = OSR. Register 0x1000 (the firmware's cached chip ID) only holds the low 16 bits; the full JTAG ID `0x0B34561D` is in SIM_MSHID/SIM_LSHID at X:0xE406/0xE407. Registers the firmware can't read return
`0xbadbad`.

## Flash programming

`dsc-probe flash` loads a small flash agent (`tools/flash-agent/agent.asm`,
built with `dsc-as`) into program RAM at P:$60000 and streams data to it
through the Enhanced OnCE receive register (ORX). It programmed the
9352-word program in 7.4 s, against 111 s for the old
register-poking path (still available as `--slow`). Verification uses
Fletcher-style sums computed by the agent instead of reading every word back.

How ORX is reached:
- The firmware ignores register writes to ORX/OTX, and its own fast
  ("HSST") path only triggers for single writes of 400+ bytes, which one USB
  packet can't carry.
- Special feature 0x05 (`27 05 len16 n16 {count tdi16 tms16}...`, big-endian)
  bit-bangs raw JTAG, up to 11 exchanges of 16 clocks per packet. Between
  firmware commands the TAP sits in Run-Test/Idle with the core TAP selected
  and ENABLE_EONCE in its IR.
- **The firmware leaves TCLK high but the exchange routine assumes low, so
  the first bit of each packet gets no clock edge.** Pad every packet with
  one dummy bit (TMS=0).
- ORX write = DR scan of the 8-bit OnCE command 0x0B, then a 32-bit DR scan
  (first data word in bits 15:0). A raw read of OSR (command 0x83, 16 bits)
  matched the firmware's value, confirming the framing.
- On the target, EOnCE is mapped at the top of X space: ORX at X:$FFFFFE
  (read with `move.l X:(R1),Y`), status at X:$FFFFFD (bit 0 = ORX full).
  Learned by disassembling the firmware's own transfer routine.

Other things learned the hard way:
- **The software reset is a debug write to SIM_CTRL and only works with the
  core halted.** Halt the agent before resetting.
- After any reset the boot ROM (P:$78000-$7BFFF) runs for a few seconds
  before jumping to the application.
- MCM_CPCR is at X:$C006 (PERI_MCM.h uses byte offsets). Even after FCCCLR,
  flash reads right after programming can be stale, so the agent turns the
  flash caches and speculation off (bits 15:11).
- Sector 0 is erased last and programmed first, and images that would
  secure the chip (FSEC SEC bits not 10b) are refused.

## Still open

- `reset halt` (reset into debug mode) doesn't leave the core halted yet.
- Hardware breakpoints (OnCE breakpoint unit registers ob0-ob3).
- Boot ROM delay after reset: could be shortened with a bootloader
  configuration area (P:$01E0) or the FOPT boot options.

## MC56F83789 registers used

From NXP's device headers and live reads:

| Block | Word address (X) | Notes |
|---|---|---|
| COP watchdog | 0xE320 | `flash.cfg` writes 0x0002 here to disable it while flashing |
| FTFE flash controller | 0xE3C0 | byte address 0x1C780; two 8-bit registers per word, even byte in the low half |
| SIM | 0xE400 | SIM_CTRL; bit 4 = software reset, used by CMD_RESET_TARGET |

P flash: words 0x00000-0x1FFFF, 128 sectors of 1024 words (2 KB). The flash
configuration field (security, protection) is at P:0x200. **An erased
sector 0 secures the chip at the next reset.**
