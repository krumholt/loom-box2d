# Whole-step benchmark

A pyramid of boxes (`base` boxes wide) stepped at 60 Hz with 4 sub-steps, one
worker, best of 5 trials. Both programs print the final height of the last
body; the values must be identical.

    R=../loom-math/reference/box2d
    gcc -O2 -ffp-contract=off -DNDEBUG -DBOX2D_DOUBLE_PRECISION -I$R/include -I$R/src \
        bench/pyramid.c $R/src/*.c -lm -lpthread -o /tmp/pyramid && /tmp/pyramid 40 300
    sbcl --noinform --non-interactive --load bench/pyramid.lisp 40 300

Measured 2026-12-10 (Ryzen 5 5600X, SBCL 2.6.10, gcc 16.2), microseconds per step:

| pyramid | bodies | C | Lisp 8-wide | Lisp 4-wide |
|---|---:|---:|---:|---:|
| base 10 | 55 | 2.4 | 5.4 | 6.3 |
| base 40 | 820 | 84 | 155 | 189 |

The pile falls asleep during the run, so this averages awake and sleeping steps.

Build note: `tests/run-debug.lisp` leaves debug fasls (assertions and
validators on) in the ASDF cache. The Lisp benchmark therefore forces a
recompile; numbers taken from a debug build are about twice as slow.

Profile of awake steps (base 40, sleep disabled): the wide contact solver is
about two thirds of the step, the collide task 17%, finalize 10%.
