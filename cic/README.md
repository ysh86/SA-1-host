# cic/ — the console-side CIC (GPL-2.0-only)

**Everything in this directory is licensed under the GNU General Public License, version 2 only**
(`LICENSE-GPL2.txt`). The rest of SA-1-host is MIT; this directory is not.

| File | Contents |
|------|----------|
| `cic_lock.c`, `cic_lock.h` | the SNES console-side ("lock") CIC as portable C: no hardware access, timing in PIC instruction cycles |
| `LICENSE-GPL2.txt` | the GPL v2 |

The code is a port of `supercic-lock.asm` from the sd2snes project
((C) 2010 Maximilian Rehkopf, last modified 2015 Peter Bartmann; based on reverse engineering by segher),
which is GPL v2 only. See the comment at the top of `cic_lock.h` for what was ported and what was left out.

SA-1-host's firmware (`../sa1_host.c`) runs it on core 1 to answer the CIC inside the SA-1;
`-DSA1_CIC=0` builds the firmware without it.
