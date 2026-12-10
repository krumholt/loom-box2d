# loom-box2d

A Common Lisp (SBCL) port of [box2d](https://github.com/erincatto/box2d) v3,
built on [loom-math](https://github.com/krumholt/loom-math).

> **This is AI-generated code.** The port was written by AI coding agents
> (Claude), not by hand, and has not been reviewed line by line by a human.
>
> **Do not use it in production.** It is published only in case someone needs
> a box2d port for Lisp. There is no guarantee that it is complete or correct,
> no support, and no promise that it will keep up with upstream box2d (it
> follows box2d commit `1b7aa840`).

Status: the whole library is ported and matches box2d bit for bit on the test
scenes, with any number of worker threads; it is about 1.5x slower than C per
step on one thread and scales like box2d with more ([bench/README.md](bench/README.md)). [PORTING.md](PORTING.md) has the conventions, the stage
plan and what is done.

    sbcl --non-interactive --load tests/run.lisp

expects `loom-math` checked out next to this directory.

## Usage

From the REPL, with both repositories linked into Quicklisp's `local-projects`
(or on ASDF's registry): `(ql:quickload :loom-box2d)`, then call `b2:` functions.
Reloading in a running image works (`(asdf:load-system :loom-box2d :force t)`).

    sbcl --non-interactive --load examples/hello.lisp

[examples/hello.lisp](examples/hello.lisp) is the whole pattern: make a world,
make bodies, attach shapes, step, read positions.

```lisp
(let* ((world (b2:create-world (b2:default-world-def)))
       (def (b2:default-body-def)))
  (setf (b2:body-def-type def) b2:+dynamic-body+
        (b2:body-def-position def) (values 0d0 4d0))
  (let ((body (b2:create-body world def)))
    (b2:create-polygon-shape body (b2:default-shape-def)
                             (b2:make-box 0.5f0 0.5f0 (b2:make-polygon)))
    (dotimes (i 60) (b2:world-step world (/ 1f0 60f0) 4))
    (multiple-value-bind (x y) (b2:body-get-position body)   ; two double-floats
      (format t "~,2f ~,2f~%" x y)))
  (b2:destroy-world world))
```

- `(ql:quickload :loom-box2d)` (or `asdf:load-system`) gives the package
  `loom-box2d`, nickname `b2`: the public API, box2d's public headers.
  [src/api.lisp](src/api.lisp) lists it by header group. Everything else lives
  in `loom-box2d/internal` (used by the tests and benchmarks) and may change.
  Vector and rotation helpers (`math_functions.h`) come from `loom-math`.
- Names follow box2d mechanically: `b2CreateBody` is `b2:create-body`,
  `b2BodyDef.position` is `b2:body-def-position`, `b2_dynamicBody` is
  `b2:+dynamic-body+`. box2d's documentation applies.
- Vectors are multiple values, not objects: getters return `x, y` and setters
  take `(values x y)`.
- World positions are `double-float`; everything else (sizes, velocities,
  forces, time step) is `single-float`. Types are not coerced, so write `0.5f0`.
- Worlds, bodies, shapes and joints are integer ids. Destroy a world when done.
- Stepping does not allocate once the world's arrays have grown: in the
  820-body pyramid benchmark only two of 300 steps allocate (the first step,
  and the step where the pile falls asleep).
- Threads: `(setf (b2:world-def-worker-count def) 4)` (or
  `(b2:world-set-worker-count world-id 4)`) steps on 4 threads with box2d's
  built-in scheduler, made on the first step and stopped by `destroy-world`;
  results are bit-identical for every worker count. Your own task system plugs
  in through `world-def-enqueue-task` / `world-def-finish-task`, as in box2d.
- Debug drawing: `(b2:world-draw world (b2:default-debug-draw))` calls the
  draw's callbacks (`b2:debug-draw-draw-line-fcn` etc.); world positions
  arrive as doubles in a reused array, so drawing does not allocate.
  [examples/draw-svg.lisp](examples/draw-svg.lisp) writes an SVG of a scene:
  `sbcl --non-interactive --load examples/draw-svg.lisp out.svg`.
- Not ported: recording and replay, snapshots, profiling timers, the C
  allocator and log/assert callbacks (the list is in [tests/api.lisp](tests/api.lisp)).

box2d is (c) Erin Catto, MIT license; so is this port. See [LICENSE](LICENSE).
