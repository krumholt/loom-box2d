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
| base 10 | 55 | 2.4 | 7.0 | 7.9 |
| base 40 | 820 | 84 | 295 | 329 |

The pile falls asleep during the run, so this averages awake and sleeping steps.
