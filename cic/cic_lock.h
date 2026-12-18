// SPDX-License-Identifier: GPL-2.0-only
// cic_lock.h — the SNES console-side ("lock") CIC, as a portable C core.
//
// Ported from supercic-lock.asm (sd2snes project, (C) 2010 Maximilian Rehkopf, last modified
// 2015 Peter Bartmann; based on reverse engineering by segher).
//
// What is ported: the lock algorithm (seeds, the "mangle" step), its exact bit timing in PIC
// instruction cycles, the stream-ID phase, the direction swap, the key-region detection
// (D/F411 = NTSC, D/F413 = PAL). What is NOT ported: reset button, LEDs, EEPROM, region
// override and the SuperCIC "pair mode" (pulses on the data lines during the mangle step); a
// real console never does those.
//
// Time is counted in PIC instruction cycles = 4 CIC clocks (NTSC: 3.072 MHz / 4 = 1.302 us).
// The core only calls the io functions; it touches no hardware, so the same file runs on the
// Pico and against the PIC key program in a PC test.
#ifndef CIC_LOCK_H
#define CIC_LOCK_H
#include <stdint.h>

// Bits in the pin masks. The numbers are the cart edge pins.
#define CIC_D0  0x01      // cart pin 55  data 2 (PIC PORTC0)
#define CIC_D1  0x02      // cart pin 24  data 1 (PIC PORTC1)
#define CIC_RS  0x04      // cart pin 25  "slave reset" to the key (PIC PORTC2)

typedef struct {
    volatile uint32_t rounds;        // completed rounds (the first one releases the console reset)
    volatile uint8_t  region;        // 0 not yet known, 1 = key answered "1" (D/F411, NTSC), 2 = "0" (D/F413, PAL)
    volatile uint8_t  invalid;       // 1 once any bit from the key differed (cleared on restart)
    volatile uint32_t mismatches;    // number of differing bits since restart
    volatile uint32_t bad_round;     // first mismatch: round (1-based) and bit index (1-15)
    volatile uint8_t  bad_bit, bad_rx, bad_exp;
    volatile uint16_t r1_rx, r1_exp; // round 1: bit i (1-15) of what the key sent / what was expected, at bit i
} cic_status;

typedef struct {
    void *ctx;
    // Block until `cyc` PIC cycles have passed since the start of this run. Returns non-zero
    // when the run must be abandoned.
    int (*wait_to)(void *ctx, uint64_t cyc);
    // Set the pin directions (bit = 1: we drive it) and the levels we drive.
    void (*pins)(void *ctx, uint8_t out_mask, uint8_t level);
    // Read the pins (bit set = high).
    uint8_t (*sample)(void *ctx);
} cic_io;

#define CIC_OK       0
#define CIC_ABORTED  1

// Runs the lock from "console reset" until wait_to asks to stop. Time 0 is "just reset": the key
// is started ~50k cycles later (about 65 ms), and round 1 ends ~56.6k cycles after 0.
int cic_lock_run(const cic_io *io, cic_status *st);

// Exposed for the tests.
#define CIC_T_START       49677u   // cycle of the rising edge of the slave-reset pulse
#define CIC_T_ROUND1_END  56598u   // with a key answering as expected: time of the first "console run"
uint32_t cic_mangle(uint8_t *r);   // r[1..15]; returns the cycles it takes (see cic_lock.c)

#endif
