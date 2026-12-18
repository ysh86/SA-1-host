// sa1_host.c — RP2040 (Pico 1) host for a real SA-1 cartridge.
//
// The Pico plays the role of the S-CPU. It drives the SA-1 register window
// ($2200-$23FF) and the 2 KB I-RAM ($3000-$37FF) of the cart. The SA-1 is used as a
// stand-alone 65C816 (10.74 MHz): the Pico writes the program straight into I-RAM,
// sets the SA-1 reset vector (CRV) and releases the SA-1 from reset (CCNT). There is
// no second-stage loader: I-RAM is directly writable from the S-CPU side.
//
// System calls (0.7.0, the way GSU-host does it): the mailbox is the top of the zero page, filled from the end:
// $00FF op, $00FE arg0 (data in, result out), $00FD arg1 ... (reserved for more arguments). The SA-1 program
// writes arg0 and op, then raises the IRQ flag to the S-CPU with message 0 (SCNT = $80, seen in SFR = $80) and
// sleeps (WAI, interrupts disabled). The Pico polls SFR, a register: reading it does not hold the SA-1, unlike any
// I-RAM access. With the flag up the SA-1 is asleep and does not write, so the Pico can use the mailbox; it answers
// in arg0, clears the flag (SIC) and wakes the SA-1 with an IRQ, message 0 (CCNT = $80; the program has enabled it
// in CIE and clears it in CIC after WAI). Messages 1-15 (SCNT and CCNT bits 3-0) are reserved for other uses; the
// Pico stops at a flag with a message other than 0.
//   op 1   exit    prints EXIT data=arg0 and enters the monitor (d dump, w patch, g resume, l load)
//   op 3   read    blocks until a byte arrives from USB; arg0 <- byte
//   op 4   write   arg0 -> USB serial
//   op 28  fstat   arg0 <- status, bit0 = RDRF (byte available), bit1 = TDRE (can send)
//   (op 0 does not exist)
// The numbers are the same as in GSU-host.
//
// STATUS: runs on a real SHVC-1L5B-10; all test programs pass (last run 0.7.4). Confirmed on the cart: the CIC lock
// is needed (and must never drift), PHI2 must run, strobes must stay inside PHI2 high, SIWP 1 = S-CPU may
// write I-RAM, CCNT bit 5 = reset, CRV = start, CCNT bit 6 = wait, the SCNT/SFR/SIC flag and the CCNT bit 7 /
// CIE / CIC wake-up with WAI. An S-CPU access to I-RAM while the SA-1 runs loses SA-1 writes (0.5.1), hence the
// sleeping SA-1 during a system call.
//
// Pins: see the README ("Wiring"). By wiring, A11 (6) is Low, A13 (38) High, A14 (39) Low, A15 (40) Low,
// A16-A23 (41-48) Low, REFRESH (33) Low and /ROMSEL (49) open; the Pico drives 23 bus GPIOs
// plus PHI2 (GP24), SYSTEM CLK (GP25, 21.5 MHz), the three CIC lines (GP21, GP22,
// GP26) and the CIC clock (GP23). No oscillator module may drive pin 1
// (-DSA1_PICO_CLOCK=0 keeps the clock external).

#include <stdio.h>
#include <stdint.h>
#include <stdbool.h>
#include "pico/stdlib.h"
#include "hardware/sync.h"
#include "pico/stdio_usb.h"
#include "hardware/gpio.h"
#include "hardware/clocks.h"
#include "hardware/pio.h"
#include "hardware/pio_instructions.h"
#include "tusb.h"

// SA1_PICO_CLOCK: the Pico makes the cart's SYSTEM CLK (pin 1) on GP25 and PHI2 on GP24 from the same
// system clock. On by default; -DSA1_PICO_CLOCK=0 leaves pin 1 to an external oscillator.
#ifndef SA1_PICO_CLOCK
#define SA1_PICO_CLOCK 1
#endif
#include "hardware/pwm.h"

// SA1_CIC: the Pico plays the console's CIC (the "lock") so the SA-1's built-in key CIC is
// satisfied. The lock runs on core 1; GP23 carries the CIC clock (cart pin 56, 3.07 MHz from the
// same system clock), GP21, GP22 and GP26 the three CIC lines. On by default; -DSA1_CIC=0 leaves
// the CIC pins as inputs.
#ifndef SA1_CIC
#define SA1_CIC 1
#endif
#if SA1_CIC
#include "pico/multicore.h"
#include "hardware/structs/systick.h"
#include "cic_lock.h"
#endif

#define SA1_HOST_VERSION "0.7.4"

// ---------------------------------------------------------------- pins ----
// All cart pins are 5 V logic: use level shifters / 5 V-tolerant buffers.
// GP0-GP20 are the same as in GSU-host.
#define PIN_A0     0               // A0..A9   -> GP0..GP9
#define A_MASK     (0x3FFu << PIN_A0)
#define PIN_D0     10              // D0..D7   -> GP10..GP17
#define D_MASK     (0xFFu << PIN_D0)
#define PIN_RD     18              // /RD  (cart pin 23)
#define PIN_WR     19              // /WR  (cart pin 54)
#define PIN_RESET  20              // /RESET (cart pin 26)
#define PIN_A10    27              // A10
#define PIN_A12    28              // A12
#define ADDR_MASK  (A_MASK | (1u << PIN_A10) | (1u << PIN_A12))

// Lines fixed by wiring: A11 = L, A13 = H, A14 = L, A15 = L, A16-A23 = L, REFRESH = L, /ROMSEL open.
// REFRESH must be Low (with High the cart does not answer, measured 0.5.0); since 0.5.1 it is wired to GND and
// GP29 is free.
// The remaining signals the Pico drives:
#define PIN_PHI2     24            // cart pin 57
#define PIN_CLK      25            // cart pin 1, SYSTEM CLK (SA1_PICO_CLOCK; GPOUT3 is GP25)
#define PIN_CIC_RST  26            // cart pin 25
#define PIN_CIC_D1   21            // cart pin 24
#define PIN_CIC_D2   22            // cart pin 55
#define PIN_CIC_CLK  23            // cart pin 56, CIC clock (SA1_CIC)
#define CIC_MASK     ((1u << PIN_CIC_RST) | (1u << PIN_CIC_D1) | (1u << PIN_CIC_D2))

// Pico clock: the system clock is set to 129 MHz (PLL 1548 MHz / 6 / 2) and GP25 outputs it
// divided by 6 = 21.5 MHz, +0.1 % from the 21.477 MHz master clock (the closest the PLL gets;
// 21.477 x 6 = 128.86 MHz is not reachable from 12 MHz). PHI2 is the same system clock / 48 =
// 2.6875 MHz or / 36 = 3.583 MHz, so the ratio to SYSTEM CLK is exactly 8 or 6.
#define SYS_KHZ        129000
#define CLK_OUT_DIV    6.0f


#ifndef USE_TUD_TX_STATUS
#define USE_TUD_TX_STATUS  1
#endif

// Open-drain /RESET: release by switching the pin to input (needs a pull-up to 5 V on
// the cart side). Default: drive it High like GSU-host.
#ifndef SA1_RESET_OPEN_DRAIN
#define SA1_RESET_OPEN_DRAIN 0
#endif

// Prints "TIMEOUT" every n ms while the SA-1 makes no system call (ESC there returns to the monitor). 0 turns
// it off, e.g. for a program that computes for long or writes binary output (the text would land in the stream).
#ifndef SA1_WATCHDOG_MS
#define SA1_WATCHDOG_MS 1000
#endif

// ---------------------------------------------------------- SA-1 map ------
// S-CPU side, bank $00. A11 = 0, A13 = 1, A14 = A15 = 0 are fixed by wiring, so
// the reachable addresses are $2000-$27FF and $3000-$37FF (A12 selects).
#define SA1_CCNT    0x2200               // control (write only). bit5 = reset, 1 = held
#define SA1_SIE     0x2201
#define SA1_SIC     0x2202
#define SA1_CRV     0x2203               // reset vector, low then high
#define SA1_SIWP    0x2229               // I-RAM write protect, S-CPU side: 1 = writable (confirmed)
#define SA1_SFR     0x2300               // status (read): bit7 IRQ from SA-1, bits3-0 message
// $230E (VC, "version code" in Book II 4.1.46) is not implemented on real chips: open bus (sneslab), 00 on this
// board like any undriven address. Not read (removed in 0.4.13).
#define IRAM        0x3000
#define IRAM_SIZE   0x800
#define CCNT_RESET  0x20
#define CCNT_WAIT   0x40                 // SA-1 CPU wait state, 1 = waiting (confirmed with `counter`)
#define CCNT_IRQ    0x80                 // IRQ to the SA-1: wakes a program sleeping in WAI (confirmed 0.6.0)
#define SFR_IRQ     0x80                 // IRQ flag from the SA-1 = system call pending; SIC bit 7 clears it

// Mailbox, at the top of I-RAM. Programs load at $0200 (convention, as in GSU-host).
#define MBX_OFF     0x0FE                // mailbox at the top of the zero page, filled from the end
#define MBX_OP      (IRAM + 0x0FF)
#define MBX_ARG0    (IRAM + 0x0FE)       // data in, result out

#define SYS_EXIT    1
#define SYS_READ    3
#define SYS_WRITE   4
#define SYS_FSTAT   28

// ----------------------------------------------------------- bus layer ----

static inline uint32_t addr_bits(uint16_t a) {
    return ((uint32_t)(a & 0x3FF) << PIN_A0) |
           ((uint32_t)((a >> 10) & 1u) << PIN_A10) |
           ((uint32_t)((a >> 12) & 1u) << PIN_A12);
}

// Only $2000-$27FF and $3000-$37FF can be addressed with the fixed lines.
static bool addr_ok(uint32_t a) { return a <= 0xFFFF && (a & 0xE800u) == 0x2000u; }

static void reset_assert(void) {
    gpio_put(PIN_RESET, 0);
    gpio_set_dir(PIN_RESET, GPIO_OUT);
}

static void reset_release(void) {
#if SA1_RESET_OPEN_DRAIN
    gpio_set_dir(PIN_RESET, GPIO_IN);
#else
    gpio_put(PIN_RESET, 1);
    gpio_set_dir(PIN_RESET, GPIO_OUT);
#endif
}

#if SA1_PICO_CLOCK
static void clk_out_init(void) {
    gpio_set_drive_strength(PIN_CLK, GPIO_DRIVE_STRENGTH_12MA);
    gpio_set_slew_rate(PIN_CLK, GPIO_SLEW_RATE_FAST);
    clock_gpio_init(PIN_CLK, CLOCKS_CLK_GPOUT3_CTRL_AUXSRC_VALUE_CLK_SYS, CLK_OUT_DIV);
}
#endif

static void phi2_init(void);
static void strobe_init(void);

#if SA1_CIC
// ------------------------------------------------------------------ CIC ----
// The console-side CIC. Core 1 runs cic_lock_run() and drives GP21, GP22 and GP26 with the timing of the
// original PIC program; core 0 (this file's monitor and the bus code) only starts and stops it.
// One PIC instruction cycle = 4 CIC clocks = 4 x 42 system clocks, so the schedule is exact
// against the clock the key sees on GP23 (both come from the system clock).
#define CIC_CLK_DIV      42                    // 129 MHz / 42 = 3.0714 MHz (NTSC consoles: 3.072 MHz)
#define CIC_SYS_PER_CYC  (CIC_CLK_DIV * 4)
#if SYS_KHZ != 129000
#error "CIC_CLK_DIV is chosen for a 129 MHz system clock"
#endif

enum { CIC_CMD_NONE = 0, CIC_CMD_RUN, CIC_CMD_STOP };
static volatile uint8_t cic_cmd;               // core 0 -> core 1
static volatile uint8_t cic_running;           // core 1: a lock run is in progress
static volatile uint32_t cic_late_max;         // worst edge lateness, system clocks
static cic_status cic_st;
static bool cic_clk_on;

// cic_lock.h bit -> GPIO
static const uint32_t cic_pin_mask[3] = {1u << PIN_CIC_D2, 1u << PIN_CIC_D1, 1u << PIN_CIC_RST};

static void cic_clk_set(bool on) {
    const uint slice = pwm_gpio_to_slice_num(PIN_CIC_CLK);
    cic_clk_on = on;
    if (!on) {
        pwm_set_enabled(slice, false);
        gpio_set_function(PIN_CIC_CLK, GPIO_FUNC_SIO);
        gpio_put(PIN_CIC_CLK, 0);
        gpio_set_dir(PIN_CIC_CLK, GPIO_OUT);
        return;
    }
    pwm_config c = pwm_get_default_config();
    pwm_config_set_wrap(&c, (uint16_t)(CIC_CLK_DIV - 1));
    pwm_init(slice, &c, false);
    pwm_set_gpio_level(PIN_CIC_CLK, (uint16_t)(CIC_CLK_DIV / 2));
    gpio_set_function(PIN_CIC_CLK, GPIO_FUNC_PWM);
    pwm_set_enabled(slice, true);
}

// ---- core 1 side. Everything here runs from RAM and uses SysTick (core 1's own, system clock).
static uint64_t cic_base, cic_t;
static uint32_t cic_last;

static inline __attribute__((always_inline)) uint64_t cic_now(void) {
    const uint32_t c = systick_hw->cvr & 0xFFFFFFu;
    cic_t += (cic_last - c) & 0xFFFFFFu;       // 24-bit down counter; must be polled < 130 ms apart
    cic_last = c;
    return cic_t;
}

static int __not_in_flash_func(cic_io_wait)(void *ctx, uint64_t cyc) {
    (void)ctx;
    const uint64_t target = cic_base + cyc * CIC_SYS_PER_CYC;
    for (;;) {
        if (cic_cmd != CIC_CMD_NONE) return 1;
        const uint64_t now = cic_now();
        if (now >= target) {
            const uint64_t late = now - target;
            if (late > cic_late_max) cic_late_max = (uint32_t)late;
            return 0;
        }
    }
}

static void __not_in_flash_func(cic_io_pins)(void *ctx, uint8_t out, uint8_t lvl) {
    (void)ctx;
    uint32_t om = 0, lv = 0;
    for (int i = 0; i < 3; i++) {
        if (out & (1u << i)) om |= cic_pin_mask[i];
        if (lvl & (1u << i)) lv |= cic_pin_mask[i];
    }
    gpio_put_masked(CIC_MASK, lv & om);        // level first, then the direction
    gpio_set_dir_out_masked(om);
    gpio_set_dir_in_masked(CIC_MASK & ~om);
}

static uint8_t __not_in_flash_func(cic_io_sample)(void *ctx) {
    (void)ctx;
    const uint32_t in = gpio_get_all();
    return (uint8_t)(((in >> PIN_CIC_D2) & 1u) | (((in >> PIN_CIC_D1) & 1u) << 1) | (((in >> PIN_CIC_RST) & 1u) << 2));
}

static void __not_in_flash_func(cic_core1)(void) {
    static const cic_io io = {NULL, cic_io_wait, cic_io_pins, cic_io_sample};
    systick_hw->rvr = 0xFFFFFFu;
    systick_hw->cvr = 0;
    systick_hw->csr = 5;                       // enable, processor clock
    for (;;) {
        while (cic_cmd == CIC_CMD_NONE) tight_loop_contents();
        const uint8_t cmd = cic_cmd;
        if (cmd == CIC_CMD_STOP) {
            cic_io_pins(NULL, 0, 0);           // all CIC lines high impedance
            cic_running = 0;
            cic_cmd = CIC_CMD_NONE;
            continue;
        }
        cic_st.rounds = 0;                     // before the acknowledge: core 0 waits for rounds >= 1
        cic_last = systick_hw->cvr & 0xFFFFFFu;
        cic_t = 0;
        cic_base = 0;
        cic_late_max = 0;
        cic_running = 1;
        cic_cmd = CIC_CMD_NONE;
        (void)cic_lock_run(&io, &cic_st);      // returns when a new command arrives
        cic_running = 0;
    }
}

// ---- core 0 side
static bool cic_command(uint8_t cmd) {
    cic_cmd = cmd;
    for (int i = 0; i < 100 && cic_cmd != CIC_CMD_NONE; i++) sleep_ms(1);
    return cic_cmd == CIC_CMD_NONE;
}

// Console reset as a real SNES does it: /RESET low, the lock restarts, /RESET goes high when the
// first round is done (about 75 ms). Returns false if core 1 did not get as far.
static bool cic_restart(void) {
    reset_assert();
    bool ok = cic_command(CIC_CMD_RUN);
    for (int i = 0; ok && cic_st.rounds < 1; i++) {
        if (i > 400) { ok = false; break; }
        sleep_ms(1);
    }
    reset_release();
    return ok;
}

static void cic_print(void) {
    const uint32_t rounds = cic_st.rounds;
    printf("CIC lock: %s, clock GP23 %s (%.4f MHz), rounds=%lu, key=%s, mismatches=%lu, edge lateness max %lu sys clk\r\n",
           cic_running ? "running" : "stopped", cic_clk_on ? "on" : "off",
           (double)SYS_KHZ / 1000.0 / CIC_CLK_DIV, (unsigned long)rounds,
           cic_st.mismatches ? "no valid key" : cic_st.region == 1 ? "NTSC (D/F411)" : cic_st.region == 2 ? "PAL (D/F413)" : "no answer yet",
           (unsigned long)cic_st.mismatches, (unsigned long)cic_late_max);
    if (cic_st.mismatches)
        printf("  first mismatch: round %lu, bit %u: key sent %u, expected %u\r\n",
               (unsigned long)cic_st.bad_round, (unsigned)cic_st.bad_bit, (unsigned)cic_st.bad_rx, (unsigned)cic_st.bad_exp);
    if (rounds) {
        printf("  round 1, bits 1-15  key sent: ");
        for (int i = 1; i <= 15; i++) putchar('0' + ((cic_st.r1_rx >> i) & 1));
        printf("   expected: ");
        for (int i = 1; i <= 15; i++) putchar('0' + ((cic_st.r1_exp >> i) & 1));
        printf("\r\n");
    }
}
#endif  // SA1_CIC

static void bus_init(void) {
    const uint32_t ctl = (1u << PIN_RD) | (1u << PIN_WR);
    uint32_t all = ADDR_MASK | D_MASK | ctl | (1u << PIN_RESET);
    all |= (1u << PIN_PHI2) | CIC_MASK;
#if SA1_CIC
    all |= 1u << PIN_CIC_CLK;
#endif
#if SA1_PICO_CLOCK
    all |= 1u << PIN_CLK;
#endif
    gpio_init_mask(all);
    gpio_put_masked(ADDR_MASK | ctl, addr_bits(SA1_SFR) | ctl);
    gpio_set_dir_out_masked(ADDR_MASK | ctl);
    gpio_set_dir_in_masked(D_MASK);
    phi2_init();
    strobe_init();
#if SA1_PICO_CLOCK
    clk_out_init();
#endif
#if SA1_CIC
    cic_clk_set(true);
#endif
    // the CIC pins stay inputs (high impedance) until the CIC task drives them
    reset_release();
}

// Bus strobes (0.5.0): made by a PIO state machine, in step with PHI2. /RD or /WR falls 2-3 system clocks after
// PHI2 rises and rises again 2-3 clocks after PHI2 falls, i.e. the strobe covers exactly one PHI2-high half, the
// way the S-CPU's strobes follow PHI2; a read samples the data lines as PHI2 falls. History, all measured:
// - free-running strobes (0.4.0-0.4.2): ~8 % of the reads returned the idle-bus value.
// - strobes that reach into PHI2 low, while the SA-1 runs: the CIC key in the cart drifts within a second and the
//   cart stops answering (0.4.12, `B`).
// - strobes timed by polling the PHI2 pin from the CPU (0.4.4-0.4.13): the window (24 system clocks) fits only 1-2
//   polls, so the strobe started late by a varying amount; 10-15 % of the reads returned 00, and writes were lost
//   at some setup lengths (the phase locked in). Not fixable by retries in a robust way.
// PHI2 must run (static Low: writes lost; static High: the address is never taken) and is 2.68 MHz: at 3.58 MHz the
// CPU-timed strobes failed; the PIO would cope, but there is no reason to change.
// 0.5.1: the address lines are driven by the same state machine, so a whole access is one S-CPU bus cycle: the
// address changes as PHI2 falls, the strobe covers the next PHI2-high half, the data are sampled and the address
// goes back to BUS_PARK as PHI2 falls again (~0.75 us). Measured with the SA-1 running (`B`, program writing and
// reading back I-RAM): with the address set by the CPU at an arbitrary moment and held 4.6 us around the strobe,
// the SA-1 got wrong values ~10 times per 10 s from reads of OTHER I-RAM addresses and ~200 from reads of the
// cell it was writing; with 0.5 us it was worse. While the address points into I-RAM the SA-1 is held (Book II
// 5.4: the S-CPU has priority), and the hand-over evidently has to happen at the PHI2 edges, as on a console.
// Between accesses the address rests at BUS_PARK, outside I-RAM, so the SA-1 runs; $2000 is not an SA-1
// register and is never strobed here.
#define BUS_PARK 0x2000u
#define BUS_CMD_WRITE (1u << 31)           // command word: GPIO image of the address, bit 31 = write
static PIO strobe_pio = pio0;
static uint strobe_sm;

static void strobe_init(void) {
    static uint16_t prog[15];
    prog[0]  = pio_encode_pull(false, true);           // command
    prog[1]  = pio_encode_wait_gpio(true, PIN_PHI2);
    prog[2]  = pio_encode_wait_gpio(false, PIN_PHI2);  // PHI2 falls:
    prog[3]  = pio_encode_out(pio_pins, 29);           //   address (/RD, /WR stay high)
    prog[4]  = pio_encode_out(pio_x, 3);               //   x = 4: write, 0: read
    prog[5]  = pio_encode_wait_gpio(true, PIN_PHI2);   // PHI2 rises:
    prog[6]  = pio_encode_jmp_not_x(9);
    prog[7]  = pio_encode_set(pio_pins, 1);            //   /WR low
    prog[8]  = pio_encode_jmp(10);
    prog[9]  = pio_encode_set(pio_pins, 2);            //   /RD low
    prog[10] = pio_encode_wait_gpio(false, PIN_PHI2);  // PHI2 falls:
    prog[11] = pio_encode_in(pio_pins, 8);             //   D0-D7
    prog[12] = pio_encode_set(pio_pins, 3);            //   strobe high
    prog[13] = pio_encode_mov(pio_pins, pio_y);        //   address back to BUS_PARK
    prog[14] = pio_encode_push(false, true);           // done (the sample, for reads)
    static const struct pio_program program = {prog, 15, -1};
    const uint off = pio_add_program(strobe_pio, &program);
    strobe_sm = (uint)pio_claim_unused_sm(strobe_pio, true);
    pio_sm_config c = pio_get_default_sm_config();
    sm_config_set_wrap(&c, off, off + 14);
    sm_config_set_out_pins(&c, 0, 29);                 // only the pins given to the PIO below change
    sm_config_set_set_pins(&c, PIN_RD, 2);
    sm_config_set_in_pins(&c, PIN_D0);
    sm_config_set_out_shift(&c, true, false, 32);
    sm_config_set_in_shift(&c, false, false, 32);
    const uint32_t ctl = (1u << PIN_RD) | (1u << PIN_WR);
    const uint32_t park = addr_bits(BUS_PARK) | ctl;
    pio_sm_set_pins_with_mask(strobe_pio, strobe_sm, park, ADDR_MASK | ctl);
    pio_sm_set_pindirs_with_mask(strobe_pio, strobe_sm, ADDR_MASK | ctl, ADDR_MASK | ctl);
    for (uint pin = 0; pin < 29; pin++)
        if ((ADDR_MASK | ctl) & (1u << pin)) pio_gpio_init(strobe_pio, pin);
    pio_sm_init(strobe_pio, strobe_sm, off, &c);
    pio_sm_put(strobe_pio, strobe_sm, park);           // y = the park image
    pio_sm_exec(strobe_pio, strobe_sm, pio_encode_pull(false, true));
    pio_sm_exec(strobe_pio, strobe_sm, pio_encode_mov(pio_y, pio_osr));
    pio_sm_set_enabled(strobe_pio, strobe_sm, true);
}

// One bus cycle; returns the data lines sampled at its end.
static inline uint8_t bus_cycle(uint16_t a, uint32_t write) {
    pio_sm_put_blocking(strobe_pio, strobe_sm, addr_bits(a) | (1u << PIN_RD) | (1u << PIN_WR) | write);
    return (uint8_t)pio_sm_get_blocking(strobe_pio, strobe_sm);
}

static void bus_write(uint16_t a, uint8_t v) {
    gpio_put_masked(D_MASK, (uint32_t)v << PIN_D0);
    gpio_set_dir_out_masked(D_MASK);
    (void)bus_cycle(a, BUS_CMD_WRITE);
    gpio_set_dir_in_masked(D_MASK);
}

static uint8_t bus_read_once(uint16_t a) {
    return bus_cycle(a, 0);
}

// Hardware report (0.4.8): the same dump (d200) of the same I-RAM, with the SA-1 stopped, shows 00 at different
// places each time. Measured in 0.4.12 (`q`, 40 reads each of 15 addresses): 5-20 % of the reads return 00 and
// never any other wrong value. So a non-zero value is believed once it has been seen twice, and 00 only after 6
// reads of 00 (0.4.9-0.4.11 voted "3 of the same", which a run of 00 glitches could win: hello printed 00 bytes).
static uint32_t dbg_zero_reads;          // reads of 00 behind a non-zero answer (glitches seen), for `D`
static uint8_t bus_read(uint16_t a) {
    uint8_t nz[16];
    unsigned nnz = 0, zeros = 0;
    for (unsigned i = 0; i < 24; i++) {
        const uint8_t v = bus_read_once(a);
        if (v == 0) {
            if (++zeros >= 6) return 0;
            continue;
        }
        for (unsigned j = 0; j < nnz; j++)
            if (nz[j] == v) { dbg_zero_reads += zeros; return v; }
        if (nnz < 16) nz[nnz++] = v;
    }
    return nnz ? nz[0] : 0;              // not reached with 00-only glitches
}

// Write, read back, repeat up to 6 times: for mailbox bytes.
static uint32_t dbg_rewrites;            // mailbox writes that had to be repeated, for `D`
static void bus_write_v(uint16_t a, uint8_t v) {
    for (unsigned t = 0; t < 6; t++) {
        bus_write(a, v);
        if (bus_read(a) == v) return;
        dbg_rewrites++;
    }
}

static void cart_reset(void) {
#if SA1_CIC
    if (!cic_restart()) printf("CIC: the lock did not complete a round (core 1 not running?)\r\n");
    sleep_ms(10);
    return;
#endif
    reset_assert();
    sleep_ms(10);
    reset_release();
    sleep_ms(10);
}

// PHI2 = the S-CPU clock the cart sees on pin 57: 2.68 MHz (master clock / 8), a free-running PWM from the system
// clock (with SA1_PICO_CLOCK the same clock that makes SYSTEM CLK, ratio exactly 8). The strobes follow it (PIO).
static void phi2_init(void) {
    const uint slice = pwm_gpio_to_slice_num(PIN_PHI2);
    const uint32_t hz = 2684659u;
    const uint32_t sys = clock_get_hz(clk_sys);
    const uint32_t cycles = (sys + hz / 2) / hz;
    pwm_config c = pwm_get_default_config();
    pwm_config_set_wrap(&c, (uint16_t)(cycles - 1));
    pwm_init(slice, &c, false);
    pwm_set_gpio_level(PIN_PHI2, (uint16_t)(cycles / 2));
    gpio_set_function(PIN_PHI2, GPIO_FUNC_PWM);
    pwm_set_enabled(slice, true);
}

// ---------------------------------------------- USB serial (syscall side) --
static int rx_hold = -1;                 // one-byte peek buffer

static bool rx_ready(void) {
    if (rx_hold < 0) {
        int c = getchar_timeout_us(0);
        if (c >= 0) rx_hold = c;
    }
    return rx_hold >= 0;
}

static uint8_t rx_get(void) {
    if (rx_hold >= 0) {
        uint8_t c = (uint8_t)rx_hold;
        rx_hold = -1;
        return c;
    }
    return (uint8_t)getchar();           // blocks
}

static bool tx_ready(void) {
    if (!stdio_usb_connected()) return false;
#if USE_TUD_TX_STATUS
    return tud_cdc_write_available() > 0;
#else
    return true;
#endif
}

// 6850-ACIA-style low status bits: bit0 = RDRF, bit1 = TDRE.
static uint8_t sys_status(void) {
    return (rx_ready() ? 0x01 : 0x00) | (tx_ready() ? 0x02 : 0x00);
}

// -------------------------------------------------------------- monitor ----
// Text over the same USB serial line. Numbers are hex. Commands: see the help text (?) and the README.
static int hexval(char c) {
    if (c >= '0' && c <= '9') return c - '0';
    if (c >= 'a' && c <= 'f') return c - 'a' + 10;
    if (c >= 'A' && c <= 'F') return c - 'A' + 10;
    return -1;
}

// Parses a hex number after optional spaces; returns the next position, or NULL.
static const char *mon_hex(const char *p, uint32_t *v) {
    while (*p == ' ') p++;
    if (hexval(*p) < 0) return NULL;
    uint32_t x = 0;
    while (hexval(*p) >= 0) x = (x << 4) | (uint32_t)hexval(*p++);
    *v = x;
    return p;
}

static void mon_getline(char *buf, int max) {
    int n = 0;
    for (;;) {
        int c = rx_get();
        if (c == '\r' || c == '\n') { printf("\r\n"); break; }
        if ((c == 0x08 || c == 0x7F) && n > 0) { n--; printf("\b \b"); fflush(stdout); continue; }
        if (c >= ' ' && c < 0x7F && n < max - 1) { buf[n++] = (char)c; putchar(c); fflush(stdout); }
    }
    buf[n] = 0;
}

static void print_banner(void) {
    printf("SA-1 host v%s: SFR=%02X", SA1_HOST_VERSION, bus_read(SA1_SFR));
#if SA1_CIC
    printf(" CIC=%s rounds=%lu%s", cic_running ? "on" : "off", (unsigned long)cic_st.rounds,
           cic_st.mismatches ? " MISMATCH" : "");
#endif
    printf("\r\n");
}

static uint16_t mon_next;                // where a bare "d" continues

static void mon_dump(uint16_t start, uint16_t end) {    // I-RAM offsets, inclusive
    for (uint32_t row = start & ~15u; row <= end; row += 16) {
        uint8_t v[16];
        printf("%04X:", (unsigned)row);
        for (uint32_t a = row; a < row + 16; a++) {
            const bool in = a >= start && a <= end;
            v[a - row] = in ? bus_read((uint16_t)(IRAM + a)) : 0;
            if (in) printf(" %02X", v[a - row]); else printf("   ");
        }
        printf("  ");
        for (uint32_t a = row; a < row + 16; a++) {
            const bool in = a >= start && a <= end;
            putchar(!in ? ' ' : (v[a - row] >= ' ' && v[a - row] < 0x7F) ? v[a - row] : '.');
        }
        printf("\r\n");
    }
    mon_next = (uint16_t)(end + 1u >= IRAM_SIZE ? 0 : end + 1u);
}

static void mon_cmd_d(const char *p) {
    uint32_t s = mon_next, e;
    const char *q = mon_hex(p, &s);
    if (q) {
        while (*q == ' ') q++;
        if (*q == ',') {
            q = mon_hex(q + 1, &e);
            if (!q) { printf("usage: d [saddr[,eaddr]]\r\n"); return; }
        } else e = s + 255;
    } else e = s + 255;
    if (s >= IRAM_SIZE) { printf("address must be 0000-%04X\r\n", IRAM_SIZE - 1); return; }
    if (e >= IRAM_SIZE) e = IRAM_SIZE - 1u;
    if (e < s) { printf("eaddr is below saddr\r\n"); return; }
    mon_dump((uint16_t)s, (uint16_t)e);
}

static void mon_cmd_x(const char *p) {
    uint32_t s, e;
    const char *q = mon_hex(p, &s);
    if (!q) { printf("usage: X addr[,eaddr]\r\n"); return; }
    while (*q == ' ') q++;
    e = s;
    if (*q == ',' && !mon_hex(q + 1, &e)) { printf("usage: X addr[,eaddr]\r\n"); return; }
    if (e < s || e - s > 255) { printf("range must be 1-256 bytes\r\n"); return; }
    if (!addr_ok(s) || !addr_ok(e)) { printf("address must be 2000-27FF or 3000-37FF\r\n"); return; }
    for (uint32_t a = s; a <= e; a++) {
        if (a == s || (a & 15) == 0) printf("%s%04X:", a == s ? "" : "\r\n", (unsigned)a);
        printf(" %02X", bus_read((uint16_t)a));
    }
    printf("\r\n");
}

// w: I-RAM offset (0000-07FF, as d shows it), for patching a program while the SA-1 sleeps or is held.
static void mon_cmd_w_iram(const char *p) {
    uint32_t a, v;
    const char *q = mon_hex(p, &a);
    if (!q || !(q = mon_hex(q, &v))) { printf("usage: w offset val [val..]  (I-RAM 0000-07FF)\r\n"); return; }
    do {
        if (v > 0xFF || a >= IRAM_SIZE) { printf("stopped at %04X\r\n", (unsigned)a); return; }
        bus_write((uint16_t)(IRAM + a), (uint8_t)v);
        a++;
    } while ((q = mon_hex(q, &v)) != NULL);
}

// W: S-CPU address (registers and I-RAM at $3000).
static void mon_cmd_w(const char *p) {
    uint32_t a, v;
    const char *q = mon_hex(p, &a);
    if (!q || !(q = mon_hex(q, &v))) { printf("usage: W addr val [val..]\r\n"); return; }
    if (!addr_ok(a)) { printf("address must be 2000-27FF or 3000-37FF\r\n"); return; }
    do {
        if (v > 0xFF || !addr_ok(a)) { printf("stopped at %04X\r\n", (unsigned)a); return; }
        bus_write((uint16_t)a, (uint8_t)v);
        a++;
    } while ((q = mon_hex(q, &v)) != NULL);
}

static void mon_regs(void) {
    printf("SFR=%02X  mailbox op=%02X arg0=%02X\r\n", bus_read(SA1_SFR),
           bus_read(MBX_OP), bus_read(MBX_ARG0));
}

static void mon_cmd_k(void) {
#if SA1_CIC
    cic_print();
#else
    printf("built without the CIC lock (SA1_CIC=0): the cart does not answer reads without it\r\n");
#endif
}

enum mon_result { MON_LOAD, MON_GO, MON_TIMED };
static bool load_hold;     // `L`: load and verify, but keep the SA-1 held until `g`
static bool load_stay;     // `L r`: load, start the SA-1, but stay in the monitor (no system calls served) until `g`

// Returns what to do next: load, resume (g) or resume and time the run (t).
// `resumable` is false until a program has been started.
static enum mon_result monitor(bool resumable) {
    char line[48];
    printf("cmd: l load, g go, t timed go, d dump, w write I-RAM, z reset, i info, ? help\r\n");
    for (;;) {
        printf("mon> "); fflush(stdout);
        mon_getline(line, sizeof line);
        const char *p = line;
        while (*p == ' ') p++;
        char cmd = *p ? *p++ : 0;
        switch (cmd) {
        case 0: break;
        case 'd': mon_cmd_d(p); break;
        case 'w': mon_cmd_w_iram(p); break;
        case 'X': mon_cmd_x(p); break;
        case 'W': mon_cmd_w(p); break;
        case 'R': mon_regs(); break;
        case 'z': cart_reset(); printf("reset pulse done\r\n"); break;
        case 'B': {                                    // bus stress: B mode ms [addr]; 0 idle, 1 reads, 2 writes (same value back)
            uint32_t m = 0, ms = 0x2710, a = IRAM + 0x7E0, gap = 0;
            const char *q = mon_hex(p, &m);
            if (q) { q = mon_hex(q, &ms); if (q) { q = mon_hex(q, &a); if (q) (void)mon_hex(q, &gap); } }
            if (!addr_ok(a)) { printf("bad addr\r\n"); break; }
#if SA1_CIC
            const uint32_t r0 = cic_st.rounds, m0 = cic_st.mismatches;
#endif
            const uint8_t keep = bus_read((uint16_t)a);
            uint32_t n = 0;
            const uint64_t t_end = time_us_64() + (uint64_t)ms * 1000;
            while (time_us_64() < t_end) {
                if (m == 1) (void)bus_read_once((uint16_t)a);
                else if (m == 2) bus_write((uint16_t)a, keep);
                n++;
                if (gap) busy_wait_us(gap);             // the SA-1 runs in between (address parked)
            }
#if SA1_CIC
            printf("B mode %u: %lu accesses in %lu ms, CIC rounds +%lu, mismatches +%lu (first: round %lu bit %lu)\r\n",
                   (unsigned)m, (unsigned long)n, (unsigned long)ms, (unsigned long)(cic_st.rounds - r0),
                   (unsigned long)(cic_st.mismatches - m0), (unsigned long)cic_st.bad_round, (unsigned long)cic_st.bad_bit);
#endif
            break;
        }
        case 'l': case 'L': {
            const char *q = p;
            while (*q == ' ') q++;
            if (cmd == 'l' ? *q != 0 : (*q != 0 && !(q[0] == 'r' && q[1] == 0))) {
                printf("usage: l (load and run) / L (load, SA-1 held until g) / L r (load, run, stay here)\r\n");
                break;
            }
            load_hold = (cmd == 'L' && *q == 0);
            load_stay = (cmd == 'L' && *q == 'r');
            return MON_LOAD;
        }
        case 'g': case 't':
            if (resumable) return cmd == 'g' ? MON_GO : MON_TIMED;
            printf("nothing to resume: use l to load a program\r\n");
            break;
        case 'D': printf("bus counters (since the last D): 00 reads behind a value %lu, mailbox rewrites %lu\r\n",
                         (unsigned long)dbg_zero_reads, (unsigned long)dbg_rewrites);
                  dbg_zero_reads = dbg_rewrites = 0; break;
        case 'i': print_banner(); break;
        case 'K': mon_cmd_k(); break;
        default:
            printf("l                  load a program and run it\r\n"
                   "g / t              resume after exit / timed\r\n"
                   "d [saddr[,eaddr]]  dump I-RAM (0000-07FF)\r\n"
                   "w offset val [..]  write I-RAM (0000-07FF), e.g. a patch at an exit, then g\r\n"
                   "z                  reset (CIC lock restarted)\r\n"
                   "ESC                at a TIMEOUT message: back to the monitor\r\n"
                   "i                  banner (numbers are hex everywhere)\r\n"
                   "??                 all commands, with the debug ones\r\n");
            if (cmd == '?' && *p == '?')
                printf("debug / development:\r\n"
                       "L                  load, keep the SA-1 held until g\r\n"
                       "L r                load and run, stay in the monitor until g\r\n"
                       "X addr[,eaddr]     read S-CPU addresses (2000-27FF, 3000-37FF)\r\n"
                       "W addr val [val..] write S-CPU addresses (registers; I-RAM at 3000)\r\n"
                       "R                  SFR, mailbox op ($FF) and arg0 ($FE)\r\n"
                       "K                  CIC lock status\r\n"
                       "B mode [ms [addr [gap]]] bus stress: 0 idle, 1 read, 2 write\r\n"
                       "D                  bus counters (00 reads, mailbox rewrites), then clears them\r\n");
        }
    }
}

// ---------------------------------------------------- load and start ----
// Protocol (all little endian), as in GSU-host:
//   addr(2)   I-RAM offset to load at (0000-07FF; $3000-$37FF is accepted too)
//   entry(2)  SA-1 address to start at (bank $00; I-RAM is at $0000-$07FF there). Convention: $0200
//   len(2)    payload bytes, >= 1, addr + len <= $0800, not over $00FE-$00FF (the mailbox)
//   payload
// The Pico holds the SA-1 in reset (CCNT bit 5), opens I-RAM (SIWP), writes the
// payload, reads it back, sets CRV = entry and releases the SA-1. The program must
// start with "LDA #$FF / STA $222A" (CIWP, the SA-1 side write enable of I-RAM) before
// it uses the stack; the SA-1 DB register is undefined, so use long addressing.
static uint8_t img[IRAM_SIZE];

static bool load_and_start(void) {
    printf("READY\r\n");
    uint8_t h[6];
    for (int i = 0; i < 6; i++) h[i] = rx_get();
    uint16_t addr = (uint16_t)(h[0] | (h[1] << 8));
    const uint16_t entry = (uint16_t)(h[2] | (h[3] << 8));
    const uint16_t len = (uint16_t)(h[4] | (h[5] << 8));
    if (addr >= IRAM && addr < IRAM + IRAM_SIZE) addr = (uint16_t)(addr - IRAM);
    const bool ok = len >= 1 && addr < IRAM_SIZE && len <= IRAM_SIZE - addr
                    && (addr + len <= MBX_OFF || addr > 0x0FF);
    for (uint32_t i = 0; i < len; i++) {             // always take all of it from the stream
        uint8_t b = rx_get();
        if (ok) img[i] = b;
    }
    if (!ok) {
        printf("\r\nLOAD ERROR: addr=%04X len=%04X (need len >= 1, addr + len <= 0800, 00FE-00FF free: mailbox)\r\n", addr, len);
        return false;
    }

    // Hardware (0.4.6, after a hang): a SA-1 left running its old program, or one that keeps I-RAM busy,
    // makes the S-CPU's writes and reads fail wholesale (69 of 89 bytes). So the cart is reset first (the SA-1
    // starts held in reset), and the writes are checked and repeated: each byte is read back and rewritten up to
    // 8 times, and the whole load up to 5 times (CCNT and SIWP again each time).
    cart_reset();
    unsigned bad = 0;
    for (unsigned attempt = 0; attempt < 5; attempt++) {
        bus_write(SA1_CCNT, CCNT_RESET);             // SA-1 CPU held in reset
        bus_write(SA1_SIWP, 0xFF);                   // S-CPU may write I-RAM
        for (uint16_t i = 0; i < len; i++) {
            const uint16_t at = (uint16_t)(IRAM + addr + i);
            for (unsigned t = 0; t < 8; t++) {
                bus_write(at, img[i]);
                if (bus_read(at) == img[i]) break;
            }
        }
        bus_write(MBX_ARG0, 0);
        bus_write(MBX_OP, 0);

        bad = 0;
        for (uint16_t i = 0; i < len; i++) {
            uint8_t r = bus_read((uint16_t)(IRAM + addr + i));
            if (r != img[i]) {
                if (!bad) printf("\r\n");
                if (bad < 16 && attempt == 4) printf("  %04X: wrote %02X, read %02X\r\n", addr + i, img[i], r);
                bad++;
            }
        }
        if (!bad) { if (attempt) printf("\r\n(load needed %u tries)\r\n", attempt + 1); break; }
    }
    if (bad) {
        printf("VERIFY FAILED: %u of %u bytes differ (first 16 listed, after 5 tries)\r\n"
               "I-RAM is not taking all the writes: check the wiring, then try s and w 2229 00/FF.\r\n",
               bad, (unsigned)len);
        return false;
    }
    bus_write(SA1_CRV, entry & 0xFF);
    bus_write(SA1_CRV + 1, entry >> 8);
    if (load_hold) {
        printf("\r\nloaded and verified; the SA-1 is held in reset. d / X to inspect, g to start it\r\n");
        return true;
    }
    bus_write(SA1_CCNT, 0x00);                       // release: the SA-1 starts at CRV
    return true;
}

// -------------------------------------------------------------- run loop ----
// A system call is pending when the SA-1 has raised its IRQ flag (SFR bit 7); it is then asleep in WAI.
// One plain read per poll, confirmed by a checked read: the flag rises at any moment, and the checked read's
// "00 behind a value" counter (`D`) would count the 00s read before it as glitches.
// Returns SFR when the flag is up, else -1.
static int sys_pending(void) {
    if (!(bus_read_once(SA1_SFR) & SFR_IRQ)) return -1;
    const uint8_t sfr = bus_read(SA1_SFR);
    return (sfr & SFR_IRQ) ? sfr : -1;
}

// Answer given: clear the flag, wake the SA-1 with message 0 (it clears the IRQ itself, CIC).
static void sys_wake(void) {
    bus_write(SA1_SIC, SFR_IRQ);
    bus_write(SA1_CCNT, CCNT_IRQ);
}

// Serves system calls until the program exits or makes a bad call. Returns what the
// monitor chose next.
static enum mon_result serve(void) {
    // "t" timing, as in GSU-host: wall time from the resume to the next exit, the time the SA-1 itself ran
    // (from each wake-up to the flag seen, summed; it includes the polling latency), and the syscall count.
    bool timing = false;
    uint64_t t_begin = 0, t_resume = time_us_64(), sa1_us = 0;
    uint32_t sys_count = 0;
    for (;;) {
        uint8_t op;
#if SA1_WATCHDOG_MS
        uint64_t t0 = time_us_64();
#endif
        int sfr;
        while ((sfr = sys_pending()) < 0) {
#if SA1_WATCHDOG_MS
            if (time_us_64() - t0 > (uint64_t)SA1_WATCHDOG_MS * 1000) {
                if (rx_ready() && rx_hold == 0x1B) {             // ESC while hung: back to the monitor
                    rx_hold = -1;
                    printf("\r\nESC: serve stopped (the SA-1 keeps running). g serves again\r\n");
                    return monitor(true);
                }
                printf("\r\nTIMEOUT: no system call for %u ms. SFR=%02X, I-RAM 00F0:", (unsigned)SA1_WATCHDOG_MS, bus_read(SA1_SFR));
                for (unsigned i = 0; i < 16; i++) printf(" %02X", bus_read(IRAM + 0x0F0 + i));
                printf("\r\n  (op = last byte, arg0 = the one before; K shows the CIC; z + l starts over)\r\n");
                t0 = time_us_64();
            }
#endif
        }
        const uint64_t t_stop = time_us_64();
        if (timing) sa1_us += t_stop - t_resume;
        if (sfr & 0x0F) {                            // a message other than 0: not a system call (reserved)
            printf("\r\nSA-1 message %X (SFR=%02X): not a system call, messages 1-F are reserved\r\n",
                   (unsigned)(sfr & 0x0F), (unsigned)sfr);
            return monitor(false);                   // only "l" returns
        }
        // The SA-1 is asleep (WAI) and wrote arg0 and op before raising the flag.
        op = bus_read(MBX_OP);
        switch (op) {
        case SYS_READ:
            bus_write_v(MBX_ARG0, rx_get());
            break;
        case SYS_WRITE:
            putchar(bus_read(MBX_ARG0));
            fflush(stdout);
            break;
        case SYS_FSTAT:
            bus_write_v(MBX_ARG0, sys_status());
            break;
        case SYS_EXIT: {
            uint8_t code = bus_read(MBX_ARG0);
            printf("\r\nEXIT data=%02X\r\n", code);
            if (timing) {
                const uint64_t total = t_stop - t_begin;
                printf("time %lu.%03lu ms (SA-1 run %lu.%03lu ms, %lu syscalls)\r\n",
                       (unsigned long)(total / 1000), (unsigned long)(total % 1000),
                       (unsigned long)(sa1_us / 1000), (unsigned long)(sa1_us % 1000), (unsigned long)sys_count);
                timing = false;
            }
            enum mon_result r = monitor(true);
            if (r == MON_LOAD) return r;
            if (r == MON_TIMED) { timing = true; sys_count = 0; sa1_us = 0; t_begin = time_us_64(); }
            break;                                   // acknowledge below
        }
        default:
            printf("\r\nBAD OP %02X (op=%02X arg0=%02X SFR=%02X)\r\n", op, bus_read(MBX_OP),
                   bus_read(MBX_ARG0), bus_read(SA1_SFR));
            return monitor(false);                   // only "l" returns
        }
        if (timing && op != SYS_EXIT) sys_count++;
        sys_wake();
        t_resume = time_us_64();
    }
}

// ---------------------------------------------------------------- main ----
int main(void) {
#if SA1_PICO_CLOCK || SA1_CIC
    set_sys_clock_khz(SYS_KHZ, true);    // before stdio: 129 MHz, so GP25 = sys / 6 = 21.5 MHz, CIC clock = sys / 42
#endif
    stdio_init_all();
    stdio_set_translate_crlf(&stdio_usb, false);   // write (op 4) is binary: no 0A -> 0D 0A; the monitor sends \r\n itself

    sleep_ms(2000);                      // let USB serial enumerate
    bus_init();
#if SA1_CIC
    multicore_launch_core1(cic_core1);
#endif
    cart_reset();

    printf("\r\n");
    print_banner();
#if SA1_CIC
    cic_print();
#endif

    enum mon_result r = monitor(false);  // only "l" returns
    for (;;) {
        if (r == MON_LOAD) {
            if (!load_and_start()) { r = monitor(false); continue; }
            if (load_stay) {                           // `L r`: the SA-1 runs, the monitor stays (manual experiments)
                r = monitor(true);
                if (r == MON_LOAD) continue;
            }
            if (load_hold) {                           // `L`: wait here, `g` releases the SA-1
                r = monitor(true);
                if (r == MON_LOAD) continue;
                bus_write(SA1_CCNT, 0x00);
            }
        }
        r = serve();
    }
}
