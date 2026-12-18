// SPDX-License-Identifier: GPL-2.0-only
// cic_lock.c — see cic_lock.h (derived from supercic-lock.asm, sd2snes project).
#include <stdbool.h>
#include "cic_lock.h"

#if defined(PICO_BUILD)
#include "pico.h"
#define CIC_FN(n) __not_in_flash_func(n)     // run from RAM: no flash-cache stalls in the timing
#else
#define CIC_FN(n) n
#endif

// What the lock sends (bit 0 of each nibble goes on the wire) and what it expects from the key.
// r[0] is unused; r[i] is register 0x20+i (lock) or 0x30+i (key) of the PIC program.
static const uint8_t LOCK_SEED[16] = {0, 0xb, 0x1, 0x4, 0xf, 0x4, 0xb, 0x5, 0x7, 0xf, 0xd, 0x6, 0x1, 0xe, 0x9, 0x8};
static const uint8_t KEY_SEED[16]  = {0, 0xf, 0x0, 0xa, 0x1, 0x8, 0x5, 0xf, 0x1, 0x1, 0xe, 0x1, 0x0, 0xd, 0xe, 0xc};

// One "mangle" of a 15-nibble seed, instruction for instruction as in the PIC program (8-bit
// registers, carries by bit 4 of the nibble). Returns the PIC cycles from the entry label
// (mangle_lock / mangle_key) to its `mangle_return` label: 2 + 78/84 per looping pass, 76/82 for
// the last one (measured on the PIC program).
uint32_t CIC_FN(cic_mangle)(uint8_t *r) {
    uint8_t t = r[15];                 // register 0x20/0x30
    uint8_t w = t, t40, t41;
    uint32_t cyc = 2;
    for (;;) {
        w = (uint8_t)(w + 1);
        r[1] = (uint8_t)(r[1] + w);
        t40 = r[2];
        r[2] = (uint8_t)(r[2] + r[1]);
        r[2] = (uint8_t)(r[2] + 1);
        r[2] = (uint8_t)~r[2];
        t41 = r[3];
        r[3] &= 0x0f;
        w = t40 & 0x0f;
        r[3] = (uint8_t)(r[3] + w);
        r[3] = (uint8_t)(r[3] + 1);
        const bool skip = (r[3] & 0x10) != 0;
        if (!skip) {
            r[4] = (uint8_t)(r[4] + t41);
            t40 = r[5];
            r[5] = (uint8_t)(r[5] + r[4]);
            t41 = r[6];
            w = (uint8_t)((t40 & 0x0f) + 8);
            t40 = w;
            if (!(t40 & 0x10)) w = (uint8_t)(w + r[6]);
            r[6] = w;
            w = (uint8_t)(t41 + 1);
            r[7] = (uint8_t)(r[7] + w);
            for (int k = 8; k <= 15; k++) { w = (uint8_t)(r[k - 1] + 1); r[k] = (uint8_t)(r[k] + w); }
        } else {
            r[3] = (uint8_t)(r[3] + t41);
            t40 = r[4];
            r[4] = (uint8_t)(r[4] + r[3]);
            t41 = r[5];
            w = (uint8_t)((t40 & 0x0f) + 8);
            t40 = w;
            if (!(t40 & 0x10)) w = (uint8_t)(w + r[5]);
            r[5] = w;
            w = (uint8_t)(t41 + 1);
            r[6] = (uint8_t)(r[6] + w);
            for (int k = 7; k <= 15; k++) { w = (uint8_t)(r[k - 1] + 1); r[k] = (uint8_t)(r[k] + w); }
        }
        t = (uint8_t)((t & 0x0f) + 0x0f);
        w = t;
        if (!(t & 0x10)) return cyc + (skip ? 82u : 76u);
        cyc += skip ? 84u : 78u;
    }
}

#define AT(c)  do { if (io->wait_to(io->ctx, (c))) return CIC_ABORTED; } while (0)
#define PINS(o, l)  io->pins(io->ctx, (uint8_t)(o), (uint8_t)(l))

int CIC_FN(cic_lock_run)(const cic_io *io, cic_status *st) {
    uint8_t lk[16], ky[16];
    for (int i = 0; i < 16; i++) { lk[i] = LOCK_SEED[i]; ky[i] = KEY_SEED[i]; }
    st->rounds = 0; st->region = 0; st->invalid = 0; st->mismatches = 0;
    st->bad_round = 0; st->bad_bit = st->bad_rx = st->bad_exp = 0; st->r1_rx = st->r1_exp = 0;

    // Power-up: the PIC holds the key's reset low, data 1 low, data 0 floating (TRISC = 0x09).
    AT(0);
    PINS(CIC_D1 | CIC_RS, 0);
    // "trigger the slave": 3 cycles high on the slave reset; the key starts on the falling edge.
    const uint64_t t0 = CIC_T_START;
    AT(t0);      PINS(CIC_D1 | CIC_RS, CIC_RS);
    AT(t0 + 3);  PINS(CIC_D1 | CIC_RS, 0);
    AT(t0 + 6);  PINS(CIC_D0 | CIC_D1 | CIC_RS, 0);          // TRISC = 8
    AT(t0 + 7);  PINS(CIC_D0 | CIC_RS, 0);                   // TRISC = 0x0A: we drive data 0 only
    // Stream ID: 4 bits, a 3-cycle pulse on data 0 for a 1, 15 cycles apart. The lock always asks
    // for stream 0xF (bits 3,0,1,2 of the ID nibble).
    static const uint8_t id_bit[4] = {3, 0, 1, 2};
    for (int k = 0; k < 4; k++) {
        if ((ky[1] >> id_bit[k]) & 1) {
            AT(t0 + 633 + 15u * (uint32_t)k);      PINS(CIC_D0 | CIC_RS, CIC_D0);
            AT(t0 + 633 + 15u * (uint32_t)k + 3);  PINS(CIC_D0 | CIC_RS, 0);
        }
    }
    AT(t0 + 692); PINS(CIC_RS, 0);                           // TRISC = 0x0B
    AT(t0 + 693); PINS(CIC_D1 | CIC_RS, 0);                  // TRISC = 0x09: now we send on data 1, listen on data 0

    uint8_t dir = 0;                  // PIC 0x44 bit 0: 1 = we send on data 0 and listen on data 1
    uint8_t tris = 0x09;              // PIC TRISC (bit = input)
    bool first = true;                // PIC 0x43 bit 0: the first round sets the key region
    uint32_t round = 1;
    uint32_t idx = 1;                 // first bit index of this round (1..15)
    uint64_t b = t0 + 810;            // PIC loop1 label of the first bit

    for (;;) {
        for (uint32_t i = idx; i <= 15; i++, b += 93) {
            const uint8_t out = (uint8_t)(~tris & 7u);
            const uint8_t bit = lk[i] & 1;
            AT(b + 9);   PINS(out, bit ? (CIC_D0 | CIC_D1) : 0);
            AT(b + 12);
            const uint8_t s = io->sample(io->ctx);
            AT(b + 15);  PINS(out, 0);
            const uint8_t rx = dir ? (uint8_t)((s >> 1) & 1u) : (uint8_t)(s & 1u);
            if (first && i == 2) {    // checkkey: the key's second bit tells D/F411 (1) from D/F413 (0)
                ky[2] = rx ? 9 : 6;
                st->region = rx ? 1 : 2;
            }
            const uint8_t exp = ky[i] & 1;
            if (round == 1) {
                st->r1_rx = (uint16_t)((st->r1_rx & ~(1u << i)) | ((uint16_t)rx << i));
                st->r1_exp = (uint16_t)((st->r1_exp & ~(1u << i)) | ((uint16_t)exp << i));
            }
            if (rx != exp) {
                if (!st->mismatches) { st->bad_round = round; st->bad_bit = (uint8_t)i; st->bad_rx = rx; st->bad_exp = exp; }
                st->mismatches++;
                st->invalid = 1;
            }
        }
        // The last bit's loop1 label was b - 93. The mangle starts 94 cycles after it.
        uint64_t m = b - 93 + 94;
        for (int k = 0; k < 3; k++) {
            const uint32_t ca = cic_mangle(ky);              // mangle_lock works on the key stream
            const uint64_t r1 = m + 2 + ca;
            const uint32_t cb = cic_mangle(lk);              // mangle_key works on the lock stream
            const uint64_t r2 = r1 + 4 + cb;
            m = r2 + 4;
            if (k == 2) b = r2;                              // reuse b as "R6"
        }
        const uint64_t u = b + 8;                            // the btfsc on the direction bit
        dir = ky[7] & 1;
        if (!dir) {
            tris = (uint8_t)(tris | 1u);  AT(u + 4); PINS(~tris & 7u, 0);
            tris = (uint8_t)(tris & ~2u); AT(u + 5); PINS(~tris & 7u, 0);
        } else {
            tris = (uint8_t)(tris & ~1u); AT(u + 5); PINS(~tris & 7u, 0);
            tris = (uint8_t)(tris | 2u);  AT(u + 6); PINS(~tris & 7u, 0);
        }
        AT(u + 13);                                          // PORTA write: "run the console"
        st->rounds = round;
        first = false;
        round++;
        const uint8_t nz = ky[7] & 0x0f;
        idx = nz ? nz : 1u;
        b = u + (nz ? 22u : 24u);                            // loop1 of the next round's first bit
    }
}
