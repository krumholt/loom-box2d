# Whole-step benchmark

A pyramid of boxes (`base` boxes wide) stepped at 60 Hz with 4 sub-steps, one
worker, best of 5 trials. Both programs print the final height of the last
body; the values must be identical.

    R=../loom-math/reference/box2d
    gcc -O2 -ffp-contract=off -DNDEBUG -DBOX2D_DOUBLE_PRECISION -I$R/include -I$R/src \
        bench/pyramid.c $R/src/*.c -lm -lpthread -o /tmp/pyramid && /tmp/pyramid 40 300
    sbcl --noinform --non-interactive --load bench/pyramid.lisp 40 300

Measured 2026-12-10 (Ryzen 5 5600X, SBCL 2.6.10, gcc 16.2), microseconds per
step. "before" is the state before the `wide-speed` branch (loom-box2d
4f98588^, loom-math c2e7b38^), measured in the same session:

| pyramid | bodies | C | Lisp 8-wide | Lisp 4-wide | before: 8-wide | before: 4-wide |
|---|---:|---:|---:|---:|---:|---:|
| base 10 | 55 | 2.4-2.5 | 4.4-4.5 | 5.0-5.2 | 5.4-5.5 | 6.3-6.4 |
| base 40 | 820 | 85-87 | 127-131 | 155-159 | 163-168 | 189-197 |

Noise: load average 0.6-4 from other processes during these runs; repeated
runs agree within about ±3%. Final heights identical (9.49261863, 39.3822186).

The pile falls asleep during the run, so this averages awake and sleeping steps.

Build note: `tests/run-debug.lisp` leaves debug fasls (assertions and
validators on) in the ASDF cache. The Lisp benchmark therefore forces a
recompile; numbers taken from a debug build are about twice as slow.

Awake steps (base 40, sleep disabled): C 234 us, Lisp 8-wide 364 us. Profile
(sb-sprof) after the wide-speed work: finalize-bodies 21%, prepare-contacts
19%, solve 16%, collide 13%, push 9%, warm start 7%, store-impulses 6%.

# Wide contact solver stages

`stages.c` / `stages.lisp`: 10 colors x 1000 contacts over 2048 random bodies,
each stage timed alone (calibrated to >= 37.5 ms, best of 7, YMM state clean),
ns per contact per call, at both widths.

    R=../loom-math/reference/box2d
    gcc -O2 -ffp-contract=off -DNDEBUG -DBOX2D_DOUBLE_PRECISION -I$R/include -I$R/src \
        bench/stages.c $R/src/*.c -lm -lpthread -o /tmp/stages && /tmp/stages
    sbcl --noinform --non-interactive --load bench/stages.lisp

`PMC=1 /tmp/stages` prints hardware counters per contact instead (needs
`kernel.perf_event_paranoid` <= 2; Lisp side: loom-math `docs/perf/pmc.lisp`).

| stage | C /4 (SSE2) | Lisp /4 before | Lisp /4 | C /8 (AVX2) | Lisp /8 before | Lisp /8 |
|---|---:|---:|---:|---:|---:|---:|
| prepare | 8.8 | 30 | 24.0 | 8.3 | 27 | 22.0 |
| warm start | 3.5 | 6.25 | 4.0 | 3.3 | 5.08 | 3.15 |
| push | 6.5 | 11.5 | 8.1 | 4.0 | 7.42 | 5.2 |
| solve (relax) | 9.4 | 16.8 | 13.2 | 5.9 | 10.55 | 8.0 |
| restitution | 9.1 | 21.9 | 9.9 | 5.7 | 14.3 | 5.8 |

What remains (from disassembly and counters, 8-wide): solve has 104 vector
spill instructions per block (C: ~57) and 87 instructions / 31 cycles per
contact vs C's 72 / 22; the body gather is split (deltas, then velocities) to
cut spills, which doubles the per-lane index load/test/shift. 4-wide: SBCL's
two-operand SSE code carries 2.5x C's register-to-register MOVAPS copies.
Prepare: 229 instructions per contact vs 121, the same with cache-resident
data, so it is instruction count (the scalar lane fill), not memory.
