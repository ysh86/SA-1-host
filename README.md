# SA-1-host v0.7.4

RP2040 (Pico 1) firmware that acts as the S-CPU for a real **SA-1** cartridge, using the SA-1
(a 65C816 at 10.74 MHz) as a stand-alone processor, the way [GSU-host](https://github.com/ysh86/GSU-host)
uses a Super FX.
The Pico writes a program straight into the cart's 2 KB I-RAM, sets the SA-1 reset vector,
releases the SA-1 from reset, and serves system calls (exit, read, write, fstat) over USB
serial.

**Status:** runs on a real SHVC-1L5B-10 (an SA-1 cart without a CIC chip: the CIC is inside the SA-1, and
the Pico plays the console's side of it). `CHANGELOG.md` lists the changes per version.

**Licence.** MIT (`LICENSE`), except the `cic/` directory, which is GPL-2.0-only (see `cic/README.md`).

## Build

Needs the Pico SDK (`PICO_SDK_PATH`).

```
mkdir build && cd build
cmake ..
make
```

Other options (`-D` to the compiler): `SA1_CIC=0` (no CIC lock: GP21, GP22, GP23, GP26 stay inputs),
`SA1_PICO_CLOCK=0` (SYSTEM CLK, pin 01, comes from an external 21.477 MHz oscillator module; GP25 is not driven. PHI2 is still made by the Pico),
`SA1_RESET_OPEN_DRAIN=1` (release /RESET by switching
the pin to input; needs a pull-up to 5 V on the cart side), `SA1_WATCHDOG_MS=n` (default 1000; 0 = off: prints `TIMEOUT` with SFR and the mailbox bytes every n ms while the SA-1 makes no system call; a program that computes for long stretches without a call will trigger it, and the text lands in its output).

## Wiring (5 V cart <-> 3.3 V Pico: level shifters required)

The cartridge's 62-pin edge connector. Pins 01-31 are on the front of the cartridge and 32-62 on the
back; the two pins in one row face each other. **GPn** is a Pico pin, **Low (GND)** is wired to ground,
**High (+5 V)** is wired to +5 V, **open** is not connected. Everything that is not a GPn is fixed:
nothing else has to be switched. (Since 0.4.0 the pins GP21-GP28 differ from GSU-host; GP29 is unused since 0.5.1.)

| Front | Signal | Connection | | Back | Signal | Connection |
|---|---|---|---|---|---|---|
| 01 | SYSTEM CLK | **GP25** (21.5 MHz) | | 32 | /WRAMSEL | open |
| 02 | EXPAND | open | | 33 | REFRESH | Low (GND) |
| 03 | PA6 | open | | 34 | PA7 | open |
| 04 | /PRD | open | | 35 | /PWR | open |
| 05 | GND | GND | | 36 | GND | GND |
| 06 | A11 | Low (GND) | | 37 | A12 | **GP28** |
| 07 | A10 | **GP27** | | 38 | A13 | High (+5 V) |
| 08 | A9 | **GP9** | | 39 | A14 | Low (GND) |
| 09 | A8 | **GP8** | | 40 | A15 | Low (GND) |
| 10 | A7 | **GP7** | | 41 | A16 | Low (GND) |
| 11 | A6 | **GP6** | | 42 | A17 | Low (GND) |
| 12 | A5 | **GP5** | | 43 | A18 | Low (GND) |
| 13 | A4 | **GP4** | | 44 | A19 | Low (GND) |
| 14 | A3 | **GP3** | | 45 | A20 | Low (GND) |
| 15 | A2 | **GP2** | | 46 | A21 | Low (GND) |
| 16 | A1 | **GP1** | | 47 | A22 | Low (GND) |
| 17 | A0 | **GP0** | | 48 | A23 | Low (GND) |
| 18 | /IRQ | open | | 49 | /ROMSEL | open |
| 19 | D0 | **GP10** | | 50 | D4 | **GP14** |
| 20 | D1 | **GP11** | | 51 | D5 | **GP15** |
| 21 | D2 | **GP12** | | 52 | D6 | **GP16** |
| 22 | D3 | **GP13** | | 53 | D7 | **GP17** |
| 23 | /RD | **GP18** | | 54 | /WR | **GP19** |
| 24 | CIC data 1 | **GP21** | | 55 | CIC data 2 | **GP22** |
| 25 | CIC reset (key side) | **GP26** | | 56 | CIC CLK | **GP23** (3.0714 MHz) |
| 26 | /RESET | **GP20** | | 57 | PHI2 | **GP24** |
| 27 | +5 V | +5 V | | 58 | +5 V | +5 V |
| 28 | PA0 | open | | 59 | PA1 | open |
| 29 | PA2 | open | | 60 | PA3 | open |
| 30 | PA4 | open | | 61 | PA5 | open |
| 31 | Audio L in | open | | 62 | Audio R in | open |

Notes:

- GND (05, 36) and +5 V (27, 58) share ground and supply with the Pico. +5 V is the cart's supply; the Pico
  itself runs at 3.3 V.
- A23 (48) is connected on the SHVC-1L5B-10 board, so it goes to GND like A16-A22; it is not left open.
- /ROMSEL (49) is open: it is not connected on the 1L5B-10 either.
- The Pico does not use /IRQ (18), the expansion pins and the audio pins.
- With A11 = Low, A13 = High, A14 = A15 = Low and A16-A23 = Low, the reachable S-CPU addresses are
  `$2000-$27FF` (the SA-1 registers `$2200-$23FF` among them) and `$3000-$37FF` (I-RAM; A12 = Low selects
  the registers, High the I-RAM). That is all this project needs.
- Pin 01 (SYSTEM CLK) comes from the Pico (GP25). If a 21.477 MHz oscillator module is also connected to
  pin 01, remove it (see "The clock").
- Changes from the GSU-host board: A10 and A12 moved from GP21 and GP23 to GP27 and GP28; GP21, GP22,
  GP23 (CIC data 1, data 2, clock), GP24 (PHI2), GP25 (pin 01, where GSU-host has A14) and GP26 (CIC reset)
  are new; A11, A13, A14, A15, A20-A22, REFRESH and /ROMSEL are fixed levels or open as shown. REFRESH (pin 33)
  was GP29 up to 0.5.0; it must be Low, so it is wired to GND and GP29 is free.

The CIC data lines change direction during the handshake: put them behind a
**bidirectional** level shifter or direct 3.3 V connection with series resistors, not behind a
fixed-direction buffer (the cart pins are 5 V CMOS). Pin 25 and the CIC clock only go from the Pico to
the cart; pins 24 and 55 go both ways.

**The clock.** The firmware sets the system clock to 129 MHz (PLL 1548 MHz / 6 / 2) and GP25
outputs it divided by 6: 21.5 MHz, +0.1 % from the 21.477 MHz master clock (21.477 x 6 =
128.86 MHz is not reachable from the 12 MHz crystal; 129 MHz is the closest). The SA-1 runs
at half of it, 10.75 MHz. PHI2 is the same system clock / 48 = 2.6875 MHz,
so PHI2 and SYSTEM CLK are exactly 1:8, only their phase is arbitrary. The GP25 output is set to 12 mA and fast
slew; **use a fast level shifter** for GP25 (a 74AHCT/74LVC-class buffer; an auto-direction
shifter such as TXB0108 may distort 21 MHz). `-DSA1_PICO_CLOCK=0` keeps the clock external
(GP25 then stays unused).

**The bus cycle.** The address lines and /RD (GP18), /WR (GP19) are driven by a PIO state machine:
at a PHI2 fall it puts out the address, at the next rise it pulls the strobe low, at the next fall
it samples D0-D7, raises the strobe and moves the address back to `$2000`. One access is one PHI2
period plus the wait for the first fall, ~0.75 µs; the strobe is exactly one PHI2-high half (~186 ns),
as on a console. Between accesses the address rests outside I-RAM: while it points into I-RAM the
SA-1 is held (Book II 5.4), with or without a strobe. For writes the CPU drives D0-D7 around the
cycle.

## The CIC

The CIC key of an SA-1 cart is inside the SA-1, and the cart does not work until the console's CIC (the
"lock") answers it. The firmware runs the lock on **core 1** (`cic/`, ported from `supercic-lock.asm`):
GP23 makes the CIC clock (3.0714 MHz), and GP21, GP22, GP26 are the CIC lines. As on a console, /RESET is
low until the first round of the handshake, and the lock keeps running for ever: the key checks it all the
time and stops the chip when it drifts.

Monitor `K` prints the state, for example
`CIC lock: running, clock GP23 on (3.0714 MHz), rounds=812, key=NTSC (D/F411), mismatches=0, edge lateness max 205 sys clk`.
`mismatches` must stay 0. `z` restarts the lock (and the cart). `-DSA1_CIC=0` builds without it.

## S-CPU side map used

| Address | Name | Use |
|---------|------|-----|
| `$2200` | CCNT (write only) | bit5 = 1 holds the SA-1 in reset, 0 releases it. Reset value `$20`. bit7 = IRQ to the SA-1: wakes it from WAI after a system call (written as `$80`: message 0, bits3-0 = SMEG). bit6 = wait (monitor use only) |
| `$2202` | SIC | bit7 clears the SA-1 -> S-CPU IRQ flag (the system call flag) |
| `$2203-$2204` | CRV | SA-1 reset vector (the SA-1 starts here) |
| `$2229` | SIWP | I-RAM write enable, S-CPU side, one bit per 256 bytes; the firmware writes `$FF`. 1 = write enable, reset value 00 (Book II 4.1.25; the superfamicom wiki has it backwards) |
| `$2300` | SFR (read) | bit7 IRQ from SA-1 = system call pending, bits3-0 message (SCNT): 0 = system call, 1-F reserved. Polled by the Pico |
| `$230E` | VC (read) | "version code" in Book II, but not implemented on real chips: open bus (00 on this board). Not used |
| `$3000-$37FF` | I-RAM | 2 KB; the SA-1 sees it at `$0000-$07FF` and `$3000-$37FF` |

## Loading and running

Monitor `l` prints `READY`, then send (all little endian):

```
addr(2)    I-RAM offset to load at (0000-07FF; $3000-$37FF is accepted too)
entry(2)   SA-1 address to start at (bank $00). Convention: $0200
len(2)     payload bytes, >= 1, addr + len <= $0800, not over $00FE-$00FF (the mailbox)
payload
```

The Pico holds the SA-1 in reset, opens I-RAM (SIWP), writes the payload, **reads it back**
(`VERIFY FAILED` and no start if it differs: I-RAM did not take the writes), writes CRV and
releases the SA-1. There is no second-stage loader. Programs must be at most 1536 bytes at `$0200`
(`$0200-$07FF`).

I-RAM map (convention, as GSU-host's `$0200`): `$0000-$00FD` direct page / scratch,
`$00FE-$00FF` mailbox (reserved; more arguments would take `$00FD`, `$00FC`... downwards),
`$0100-$01FF` stack (emulation-mode reset value `S=$01FF`), `$0200-$07FF` code and data. The default load and entry address is `$0200` because the 65816 starts
like a 6502: after reset D = `$0000` (direct page = page 0) and the stack is page 1 (`S=$01FF`),
so `$0200` is the first free byte. Any other address works (the loader takes addr and entry).

A program must begin with `SEI`, then `LDA #$FF ; STA.L $00222A` (CIWP, the SA-1 side write
enable of I-RAM: its reset value protects everything, so without it the stack does not
work). The SA-1's DB register is undefined at reset: use long addressing for registers and
I-RAM, as the test programs do. `BRK` and `COP` vectors come from ROM, which this setup does not
read: do not use them.

## System calls

The same scheme as GSU-host (where the GSU raises its IRQ bit and stops): the SA-1 raises a flag
and sleeps, the Pico polls the flag, answers, and wakes it.

### What the firmware requires (the protocol)

This is all the Pico sees: memory and registers, never the SA-1's CPU registers.

Mailbox: the top of the zero page (bank `$00`), filled from the end: `$00FF` op, `$00FE` arg0
(data in, result out); further arguments, if ever needed, go to `$00FD`, `$00FC`...

Once, at start: CIE (`$220A`) = `$80` (IRQ from the S-CPU enabled; it ends WAI), interrupts
disabled (SEI), so an IRQ only ends the WAI and no vector is used.

For each call:

1. The SA-1 writes arg0 and op, then SCNT (`$2209`) = `$80`: the IRQ flag to the S-CPU, visible
   in SFR (`$2300`) bit 7, with message 0 (bits 3-0) = "system call". Then it executes WAI.
2. The Pico reads SFR, over and over. SFR is a register: reading it does not hold the SA-1
   or disturb it, unlike any I-RAM address. The polling costs the SA-1 nothing.
3. With the flag up the SA-1 is asleep and writes nothing, so the Pico can use I-RAM: it reads
   op and arg0, answers in arg0, clears the flag (SIC `$2202` = `$80`) and writes CCNT = `$80`
   (IRQ to the SA-1, message 0).
4. The SA-1 wakes, clears that IRQ (CIC `$220B` = `$80`; otherwise its next WAI would not sleep)
   and reads the result in arg0.

Messages: SCNT = `$80` (message 0) is a system call. Messages 1-F (SCNT `$81-$8F`) are reserved
for other uses: the Pico prints `SA-1 message x` and enters the monitor. The same holds the other
way: CCNT = `$80` is "system call answered", CCNT messages 1-F are reserved.

Ops (the same numbers as GSU-host):

| op | name | effect |
|----|------|--------|
| 1 | exit | prints `EXIT data=xx` (arg0), enters the monitor; `g` resumes |
| 3 | read | blocks until a USB byte arrives; arg0 = byte |
| 4 | write | arg0 -> USB serial, as is (binary: no CRLF translation since 0.7.2; send `\r\n` for a new line) |
| 28 | fstat | arg0 = bit0 RDRF (byte available), bit1 TDRE (can send) |

Any other op prints `BAD OP xx` and enters the monitor (only `l` leaves it). Op 0 does not exist.

The mailbox addresses are bank `$00`, `$00FE`/`$00FF`. Long addressing (`$0000FE`) reaches them
whatever D and DB are; direct-page instructions (`STA $FE`) reach them only with D = `$0000`, the
reset value (D only changes if the program uses `TCD` or `PLD`; 6502-style code never does).

After reset the output is text; after `l`'s `READY` it is whatever the program writes.

### The calling convention of the test programs (an example, not required)

How registers carry the values into the mailbox is up to the program. The test programs used
during development (not published) use this ABI: A = arg0, Y = op, `JSR sys`; the result comes back in A,
X is untouched; 8-bit A. Their start and their `sys`:

```
start:  sei
        lda #$FF
        sta.l $00222A           ; CIWP: SA-1 side I-RAM write enable (needed for the stack)
        lda #$80
        sta.l $00220A           ; CIE: IRQ from the S-CPU enabled (it ends WAI)

sys:    sta.l $0000FE           ; arg0
        tya
        sta.l $0000FF           ; op
        lda #$80
        sta.l $002209           ; SCNT: flag to the S-CPU, message 0 = system call
        wai                     ; asleep until the Pico has answered
        sta.l $00220B           ; CIC (A is still $80): clear the IRQ from the S-CPU
        lda.l $0000FE           ; result
        rts
```

## Monitor

Text over USB serial; numbers are hex. Lower case = everyday use, upper case = debugging and
development. `?` lists the everyday commands, `??` all of them.

| Command | Effect |
|---------|--------|
| `l` | load a program and run it (serves its system calls) |
| `g`, `t` | resume after an exit; `t` also prints, at the next exit, `time 186.167 ms (SA-1 run 77.535 ms, 10000 syscalls)`: the wall time from the resume to the exit (it includes the Pico's work and waiting for USB in read/write), the time the SA-1 itself ran (from each wake-up to the flag seen, summed, as GSU-host's "GSU run"; it includes the polling latency, so it is exact for long computations, not for syscall-heavy loops), and the syscall count. To time only the program, let it exit once at its start. `l` does not start a timer |
| `d [saddr[,eaddr]]` | dump I-RAM (offsets 0000-07FF) |
| `w offset val [val..]` | write I-RAM (offsets 0000-07FF, as `d` shows them): patch a program at an exit, then `g` |
| `z` | reset: /RESET low, CIC lock restarted, released after round 1 |
| ESC | while serving: at the next `TIMEOUT` message (no system call for 1 s), back to the monitor; `g` serves again |
| `i`, `?`, `??` | banner, help, help with the debug commands |

Debugging and development:

| Command | Effect |
|---------|--------|
| `L` | load and verify, but keep the SA-1 held in reset (inspect with `d`/`X`, start with `g`) |
| `L r` | load, start the SA-1, stay in the monitor (system calls not served; `g` serves them) |
| `X addr[,eaddr]` | read bytes at S-CPU addresses (`2000-27FF`, `3000-37FF`) |
| `W addr val [val..]` | write bytes at S-CPU addresses (registers; I-RAM at `3000`) |
| `R` | SFR, mailbox op (`$FF`) and arg0 (`$FE`) (at an exit: `SFR=80  mailbox op=01`) |
| `K` | CIC lock status |
| `B mode [ms [addr [gap]]]` | bus stress for ms (default 2710 = 10 s): 0 idle, 1 reads, 2 writes (the same value back), `gap` µs between accesses (the SA-1 runs in between); prints the CIC rounds and mismatches meanwhile (default addr `$37E0`) |
| `D` | counters since the last `D`: 00 reads behind a value, repeated mailbox writes (both 0 since the PIO strobes) |

Registers are mostly write-only, so `X` on `$2200` shows nothing useful; `$2300` (SFR) is the
readable one for the S-CPU. Undriven addresses read 00 on this board (a real SNES returns the last
value on the bus instead). `d`, `w`, `X`, `W` on I-RAM are safe while the SA-1 sleeps in an exit or
is held (`L`, `W 2200 20`) or stopped (`W 2200 40`). While it runs (`L r`), each I-RAM access can lose
one of the SA-1's writes: stop it with `W 2200 40` first, release with `W 2200 00`.
Registers can be read while it runs. If the cart stops answering (everything reads 00), look at `K`:
a CIC mismatch means the key in the SA-1 has stopped the chip; `z` restarts the lock (I-RAM keeps
the program).

## Not supported

By design: access to BW-RAM and ROM from the Pico (the S-CPU side reaches only
`$2000-$27FF` and `$3000-$37FF`, the other address lines are fixed by wiring), programs larger than I-RAM.
The SA-1 itself sees the whole cart: a program in I-RAM can read ROM and BW-RAM (and a memory pack) and
send what it reads out with write system calls; no firmware support is needed for that.

## Sources

Nintendo's SNES Development Manual Book II (SA-1 section) is the primary source; where web pages disagree with
it, it was right on the cart. 65816 opcodes: https://oxyron.de/html/opcodes816.html
