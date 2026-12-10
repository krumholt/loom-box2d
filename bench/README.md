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

# Worker threads

`threads.c` / `threads.lisp`: a pyramid stepped with N workers, best of 5
trials, at both SIMD widths. Both print an FNV checksum of every body's final
transform; it is identical for C and Lisp at every worker count and width
(base 40: `0575FEB13188E67A`, base 100: `41ED7385331A874C`).

    R=../loom-math/reference/box2d
    gcc -O2 -ffp-contract=off -DNDEBUG -DBOX2D_DOUBLE_PRECISION -I$R/include -I$R/src \
        bench/threads.c $R/src/*.c -lm -lpthread -o /tmp/threads
    /tmp/threads 40 300 0 builtin 1 2 4 6 12      # BASE STEPS SLEEP MODE WORKERS...
    LOOM_SSE2=1 /tmp/threads 40 300 0 builtin 1 2 4 6 12
    sbcl --noinform --non-interactive --load bench/threads.lisp 40 300 0 1 2 4 6 12

C mode `builtin` uses box2d's own scheduler (the one the Lisp port follows);
`pool` is a small pthread pool written for this benchmark (enqueue/finish
callbacks), for comparison. SLEEP 0 disables sleeping. Base 100 is 5050
bodies; it stays awake for the 300 steps either way.

Measured 2026-12-10, microseconds per step, min-max of two back-to-back
repetitions of the whole matrix. The machine was shared: load average 2.6-9.6
during the runs, so treat the spread as the error bar (it is largest at 12
workers, which competes with the other load for every hardware thread).

| scene | workers | C /8 | Lisp /8 | C /4 | Lisp /4 | C pool /8 |
|---|---:|---:|---:|---:|---:|---:|
| base 40, no sleep | 1 | 242-269 | 337-376 | 292-306 | 421-447 | 242-250 |
| | 2 | 161-176 | 221-240 | 181-192 | 253-266 | 160-169 |
| | 4 | 127-159 | 169-195 | 143-155 | 194-210 | 126-133 |
| | 6 | 124-156 | 161-194 | 143-157 | 202-217 | 125-138 |
| | 12 | 210-387 | 253-400 | 244-330 | 378-441 | 210-311 |
| base 100, no sleep | 1 | 1777-1936 | 2372-2450 | 2090-2194 | 2854-2918 | 1762-1798 |
| | 2 | 957-1056 | 1374-1376 | 1119-1255 | 1599-1723 | 972-1024 |
| | 4 | 606-699 | 834-897 | 696-813 | 919-1153 | 624-668 |
| | 6 | 501-604 | 710-763 | 579-675 | 840-1011 | 507-570 |
| | 12 | 750-1013 | 950-1305 | 860-1180 | 1173-1560 | 754-874 |
| base 100, sleep on | 1 | 1753-2227 | 2397-2854 | 2142-2626 | 2957-3386 | 1787-1940 |
| | 2 | 989-1223 | 1378-1644 | 1194-1589 | 1640-1862 | 991-1168 |
| | 4 | 662-823 | 833-1105 | 725-969 | 986-1218 | 621-669 |
| | 6 | 673-1045 | 722-894 | 615-751 | 816-992 | 514-534 |
| | 12 | 1216-1785 | 1049-1548 | 905-1707 | 1106-2174 | 803-1485 |

Lisp allocates 0 bytes per warmed step at every worker count.

Scaling: the Lisp port scales like C, with a nearly constant ratio (Lisp/C
about 1.3-1.45 at every worker count). Base 100 at 6 workers is 3.3x faster
than 1 worker in Lisp, 3.5x in C. Base 40 (820 bodies) stops scaling at 4
workers in both: the solver runs 4 sub-steps x 7 stages each with a full
barrier between them, and at 820 bodies the per-stage work is a few
microseconds, so stage synchronisation and the serial parts of the step
(island/sleep bookkeeping, contact begin/end, the broad-phase pair merge)
dominate. 12 workers is slower than 6 in both: the 5600X has 6 cores, so
workers 7-12 share a core with another worker (SMT) and, on this shared
machine, with other processes; a worker that is descheduled while holding
a solver block makes every other worker spin at the next stage barrier.
Use at most the physical core count.
