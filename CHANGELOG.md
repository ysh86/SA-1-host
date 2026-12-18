# Changelog

## 0.7.4
- Firmware: version number only. Checked on the cart with test programs: the SA-1 boots from a memory pack, and
  the access speed of each memory as the SA-1 sees it.
- Source layout: the CIC files are in `cic/` (GPL-2.0-only), the rest is MIT; no code change. Built from the new
  layout, all test programs pass on the cart again.

## 0.7.3
- Firmware: version number only. Checked on the cart: a memory pack read as a LoROM image through the SA-1.

## 0.7.2
- `write` (system call 4) is binary: the USB stdio CRLF translation is off.
- Checked on the cart: a program in I-RAM can read the cart's ROM and send it out.

## 0.7.1
- `t` also prints the SA-1's own run time.
- Monitor text fits in 80 columns.

## 0.7.0
- Mailbox moved to the top of the zero page (`$00FF` op, `$00FE` arg0, more downwards).
- SCNT message 0 is a system call; messages 1-F are reserved and stop the Pico.

## 0.6.1
- Speeds measured on the cart. Firmware: version number only.

## 0.6.0
- System calls the GSU-host way: the SA-1 raises the SFR flag and sleeps in WAI; the Pico polls SFR, answers,
  clears the flag and wakes it. The S-CPU no longer touches I-RAM while the SA-1 runs.
- Debugging commands are upper case.

## 0.5.1
- REFRESH (cart pin 33) is wired to GND; GP29 is no longer used.
- The address lines are driven by the PIO too: one access is one S-CPU bus cycle.

## 0.5.0
- Bus strobes from a PIO state machine, inside PHI2 high.
- Settings measured on the cart are fixed in the code; the commands that switched them are gone.

## 0.4.13
- VC (`$230E`) removed (open bus on real chips); register meanings checked against Book II.

## 0.4.12
- First version that runs on a real SHVC-1L5B-10: strobes while PHI2 is high, with interrupts off.

## 0.4.1 - 0.4.11
- Hardware bring-up: strobe timing, read-back on load, watchdog, diagnostics.

## 0.4.0
- **Pin map changed** for the CIC pins, PHI2 and the system clock.

## 0.3.0
- The "basic" pin profile (GSU-host board unchanged) is gone; PHI2, REFRESH, clock and CIC pins are always used.

## 0.2.0
- CIC lock (`cic_lock.c`, `cic_lock.h`; now in `cic/`): the console-side CIC, ported from `supercic-lock.asm`.

## 0.1.0 - 0.1.2
- First versions, based on GSU-host 1.4.1; the Pico can make the cart's system clock.
