# Probe (OSJTAG) firmware update from Linux

The MC56F83000-EVK's on-board debugger is an MC9S08JM60 running the open
OSBDM/OSJTAG firmware family (<https://github.com/ehntoo/osbdm>, LGPL). A
factory-fresh board may need a one-time firmware update before the probe
talks to the DSC ("unknown connection error" otherwise). The boards seen so
far report `sw 0x01 build 31 rev 27`, target type 5 (DSC), board id 0x29 in
`dsc-probe info`.

## `tools/osjtag-update`

The JM60's flash holds a resident USB bootloader (0xFC00-0xFFFF), entered
when the IRQ pin (jumper J6) is low at power-up. Its protocol is in the open
OSBDM host sources (`osbdm-pc/osbdmusb/src/osbdm_base.c`) and is
implemented by `tools/osjtag-update`.

Firmware: `osbdm-sw/osbdm-JM60/bin/dsc/osbdm-jm60_dsc_build31_rev26.s19` from
that repository (same build line and protocol that `tools/dsc-probe` was
written against). Not stored in this repo.

Steps:

1. Install `udev/60-mc56f83000-evk.rules` (it covers the bootloader, USB
   15a2:0035).
2. Unplug the board, bridge **J6**, plug it in (`lsusb` shows `15a2:0035`).
3. `tools/osjtag-update FIRMWARE.s19 --verify` compares without writing;
   `tools/osjtag-update FIRMWARE.s19` erases the 80 application pages
   (0x1960-0xFBFF), programs and verifies. The bootloader area is never
   written, so a failed update can be retried.
4. Unplug, remove J6, plug in; `tools/dsc-probe info` shows the firmware.

Status: dry-run tested (S19 parsing, address plan, bootloader detection);
not yet run against the bootloader.
