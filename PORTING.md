# Porting box2d to Common Lisp

Reference: box2d at commit `1b7aa840` (v3.3 development), checked out at
`../loom-math/reference/box2d` (`../loom-math/scripts/fetch-references.sh`).
The reference is never copied into this repository.

Read `../loom-math/DESIGN.md` first: the math conventions there apply here.

## Goals, in order

1. **Same results as box2d.** Each ported function gives bit-identical floats to
   the C function built with `-O2 -ffp-contract=off -DBOX2D_DOUBLE_PRECISION`.
   That means: same operation order, same operand order, no algebraic
   simplification, no fused multiply-add, `fmin`/`fmax` from loom-math (never
   `cl:min`/`cl:max` on floats), box2d's own `atan2`/`cos-sin` (loom-math).
2. **Fast.** No allocation in per-step code paths; typed slots and arrays.
3. **Convenient.** The port is not line-by-line: use Lisp idioms where they
   cost nothing (multiple values instead of out-structs, keywords for enums,
   `defvfun` instead of pointer parameters). Deviations in *structure* are
   welcome; deviations in *arithmetic* are not.

## Precision

box2d's `BOX2D_DOUBLE_PRECISION` build: `b2Pos` (world positions: body origin,
transform translation) is double, everything else single. In Lisp: a `b2Pos`
slot is `(name v2 double-float)`, a `b2WorldTransform` is an `xf` whose `px py`
are double and `c s` single; use loom-math's `pos-*` and `wxf-*` operators.

## Conventions

| C | Lisp |
|---|---|
| `b2Vec2 v` parameter / local | composite value: `defvfun` parameter `(v v2 single-float)`, `vlet*` local |
| `b2Vec2` return, small struct return (≤ ~6 scalars) | multiple values |
| larger struct return (`b2Manifold`, `b2DistanceOutput`, `b2Polygon`) | the function takes a destination object as its **last** argument, fills and returns it; a convenience wrapper may allocate |
| struct with vector members | `define-b2-struct` (see `src/collision-types.lisp`): vectors inline, `(circle-center c)` gives/SETFs both components |
| `b2Vec2 points[8]` | flat `point-array`, `(v2-aref points i)` |
| `b2FooArray` (growable) | see `src/containers.lisp` |
| `float` | `single-float`; literals written `1.0f0`. `FLT_EPSILON` is `1.1920929f-7` (twice CL's `single-float-epsilon`), `FLT_MAX` is `most-positive-single-float` |
| `int`, `int32_t` | `i32` (fixnum arithmetic is fine where C cannot overflow) |
| enum | keywords; integer constants `+name+` only where the value is an array index or is stored in a packed integer |
| `bool` | `t` / `nil` |
| `B2_ASSERT(x)` | `(b2-assert x)`; compiled out unless `:loom-box2d-debug` is in `*features*` |
| `B2_NULL_INDEX` | `+null-index+` (-1) |
| `b2_linearSlop` etc. | `(linear-slop)` etc. in `src/core.lisp` |
| callback `fcn(…, void* context)` | a function object (closure); no context argument |
| `b2Name` | `name` in package `loom-box2d/internal`, public ones re-exported from `loom-box2d` (nickname `b2`): `b2MakeProxy` → `make-proxy`, `b2ComputeHull` → `compute-hull`. Where a name collides with a struct constructor or CL symbol, say so in the docstring and pick the nearest clear name |

- Every function's docstring starts with the box2d name it ports.
- Two packages. All code is in `loom-box2d/internal`; each file starts with
  `(in-package #:loom-box2d/internal)` and exports its own symbols from it,
  internals included (tests, benchmarks and the other files use them). The
  public package `loom-box2d` (`b2`) defines no code: `src/api.lisp`, loaded
  last, imports and re-exports the public symbols. A new public function,
  struct accessor or constant is exported from its file as usual **and** added
  to its header group in `src/api.lisp`. `tests/api.lisp` checks the list
  against every `B2_API` function (`tests/b2-api.sexp`, made by
  `scripts/b2-api.sh`): each must be public or in its `*not-ported*` list,
  and a name that is not the mechanical one goes in its `*deviations*`.
- Each file starts with the header used in `src/core.lisp`, exports its own
  symbols in an `eval-when` at the top, and has `(declaim #.*optimize-default*)`
  semantics by default; put `(declare #.*optimize-hot*)` only in functions that
  are hot **and** covered by golden tests.
- Type every struct slot and every array. Functions on the per-step path must
  not allocate: check with `is-non-consing` / `measure-consing` (tests/harness.lisp)
  in a test, never with one call (see Testing).
- Float traps: tests of code that divides or can overflow run inside
  `(with-ieee-arithmetic () …)`, as the world step will.
- Do not port: recording/replay/snapshot (`recording.c`, `replay.c`,
  `snapshot.c`), the C allocator and arena (`core.c` allocation,
  `arena_allocator.c`) and `timer.c` profiling. Debug drawing is ported
  (see below).

## Cross-file contract (stage 2b onwards)

From here on box2d's files call each other in cycles, and several people port
them at the same time. Nobody can see the other files, so the *names and
signatures are derived mechanically from the C declarations*:

1. **Name.** Drop `b2`, split camel case and underscores into kebab case:
   `b2LinkContact` → `link-contact`, `b2World_Step` → `world-step`,
   `b2Body_GetPosition` → `body-get-position`, `b2GetBodySim` → `get-body-sim`.
   If that name is already taken (a struct accessor or constructor from
   `types.lisp`/`world-types.lisp`, a CL symbol, a loom-math symbol), append
   `*`: `b2MakeRot`-style clashes become `name*`. Check with
   `(find-symbol "NAME" :loom-box2d/internal)` after loading the system; list every such
   case in your report. Exception: the public setters `b2X_EnableY` whose name
   clashes with a slot accessor are `x-set-y-enabled` (`b2World_EnableContinuous`
   → `world-set-continuous-enabled`), matching `x-is-y-enabled`, so no public
   name ends in `*`.
2. **Parameters** keep the C order. A pointer to a struct is the object; an id
   is the integer id (see DATA-MODEL.md); `b2World*` is the `world`; a callback
   + `void* context` pair is one function object.
3. **Composite parameters.** A function with by-value `b2Vec2`, `b2Rot`,
   `b2Transform`, `b2WorldTransform`, `b2Pos` or `b2AABB` parameters is a
   `defvfun` with composite parameters in the C positions. A `defvfun` is a
   macro and must be defined before its callers are compiled: when you call
   one that lives in a file *later* in `loom-box2d.asd` than yours, call the
   underlying function `%name` with the components flattened in order.
4. **Results.** `b2Vec2`/`b2Rot`/`b2Transform`/`b2AABB`/`b2Pos` and structs of
   up to ~6 scalars come back as multiple values in C field order. Larger
   structs are filled into a destination passed as an extra **last** argument
   and returned. `bool` is `t`/`nil`.
5. **Where things live.** One Lisp file per C file, same base name in kebab
   case (`solver_set.c` → `src/solver-set.lisp`); static helpers stay in their
   file and are not exported; `static inline` functions from a header go in the
   file of the matching `.c`. Every non-static function and every header
   inline is exported.
6. **Calling code that does not exist yet** is expected: just call it by its
   derived name. The build prints "undefined function" style warnings until
   everything is merged; that is fine. Never write a stand-in definition of a
   function another file owns.
7. **Tests.** Test whatever can be tested with state you build by hand, and
   behaviour that needs the whole world with a golden C generator. Dump
   internal state from C through the internal headers (`src/*.h`). Since the
   integration every function exists: tests never check `fboundp` or skip for
   missing code. The only skips are hardware (no AVX2 for the 8-wide solver)
   and debug builds feeding input box2d's assertions reject (`debug-build-p`).
8. Tasks: where box2d fans work out to tasks, stage them exactly as box2d does
   (`add-task`, `stage-parallel-for`, `stage-deferred-task`) with a closure made
   once per world, never per step. A task body may run on any thread, so it
   touches only its worker's `task-context` (by the worker index it is given),
   its own items, and shared state box2d also shares (with box2d's atomics:
   `sb-ext:atomic-incf` / `compare-and-swap` on `sb-ext:word` slots or
   `(simple-array sb-ext:word)`); per-worker results are merged in worker order
   by the serial code after the batch. No global or special variable may be
   read or written by a task (worker threads do not see dynamic bindings); per
   step scratch belongs to the world, per task scratch to the stack or the
   worker's task context. With one worker the serial fallback runs the tasks
   inline, in order, on the calling thread.

## Lessons from earlier stages

- Growable arrays, "by value" semantics and struct copiers: read the header of
  `src/containers.lisp` before storing structs in arrays.
- Struct constructors are inline, so `(let ((x (make-foo))) (declare
  (dynamic-extent x)) …)` is a stack allocation. Use it for scratch objects.
- Do not name a struct slot `p` (accessor `foo-p` is the type predicate).
- A `declaim inline` function that uses `vlet*`/`defvfun` cannot be inlined
  into another package (the test package!). Keep such functions out of line or
  make them macros, or declaim them `sb-ext:maybe-inline` and ask for inlining
  with a local `(declare (inline f))` in the callers of this package only.
- A full call boxes double-float arguments and results, and u64 values above
  the fixnum range (a 64-bit mask). Per-step and query code passes masks as
  two u32 halves (see the `-split` functions of `src/dynamic-tree.lisp`) and
  inlines the small double-taking helpers its loops call (`get-body-transform-quick`,
  the fat AABB functions, `%update-contact`).
- Closures over double-floats box them; re-read the value from its struct
  instead (see the explosion callback in `src/world-query.lisp`).
- `scripts/golden.sh` inside a worktree: set
  `LOOM_BOX2D_REFERENCE=/path/to/loom-math/reference/box2d`.
- The dynamic tree in this box2d revision is the new paired-node tree; see the
  header of `src/dynamic-tree.lisp`. Its AABBs are a flat float array in
  loom-math's `wide-aabb` layout.
- `+flt-epsilon+` and `+flt-max+` are in `src/geometry.lisp`.
- The step is `world-step` → `begin-solve`, `begin-finalize`, `begin-bullets`,
  `end-bullets` (solver.c); there is no `b2SolverStep` at this revision. Task
  staging (`stage-parallel-for`, `stage-deferred-task`, the `step-driver`)
  lives in `src/world.lisp` for now.
- `get-body-state` returns the awake-set state index (or NIL) and the state
  data vector as second value (DATA-MODEL.md 4.3).
- Helper names private to a file should carry the file's name
  (`%shape-validate-solver-sets`), because all files share one package.
  Shared ports of box2d macros live in `src/core.lisp` (`b2-assert`,
  `b2-validate`, `check-input`) and `src/geometry.lisp` (`offset-aabb`).
- `tests/scenes.lisp` is the whole-scene test bed:
  `(loom-box2d/test::run-scene "pyramid" :steps 10)`.
- At this revision the `collide-*` functions take one *relative* transform
  (B in A's frame, from `wxf-inv-mul`) and fill a `local-manifold`.
- gcc on x86-64 always takes box2d's SSE2 branches (e.g. in
  `b2FindMaxSeparation`); the reference is what gcc compiles, so port that.

## Testing

- `tests/golden/NAME.c` is a C program that calls the real box2d on generated
  inputs and prints s-expressions (helpers in `tests/golden/golden.h`).
  `scripts/golden.sh NAME` builds the reference and writes
  `tests/golden/NAME.sexp`, which is committed. The Lisp test reads it with
  `(read-golden "NAME")`, rebuilds the same inputs and compares with `is=`
  (bit-exact). Inputs are either printed into the file or generated with the
  same LCG on both sides — printing them is simpler and safer.
- Cover the degenerate cases the C code branches on (zero length, parallel
  segments, touching, deep overlap, count = 1/2/8, radius 0 and > 0), not only
  random inputs. Aim for every branch of the C function to be taken.
- Also port the relevant cases from box2d's own `test/` directory as plain
  assertions.
- Run: `sbcl --non-interactive --load tests/run.lisp`. It must print no
  warnings and 0 failures. Every test runs with a fresh world registry
  (`with-fresh-worlds`), so ids in dumps do not depend on earlier tests.
- `sbcl --non-interactive --load tests/run-debug.lisp` runs the suite with
  box2d's assertions and validators compiled in (`:loom-box2d-debug`); it must
  also pass. Goldens are generated by box2d built with `NDEBUG`, so a golden
  may feed input that `B2_ASSERT` rejects (bad hulls, swapped joint limits,
  locked worlds): such checks run only when `(debug-build-p)` is false. An
  assertion that fires where box2d's would not is a port bug.
- Allocation: `sb-ext:get-bytes-consed` only advances when a 32 KB allocation
  region fills, so one call that conses 16 bytes usually reads as 0. Use
  `is-non-consing` (thousands of iterations, zero bytes required) or
  `measure-consing`.
- Mutation-check golden data where signs matter: box2d's `0 - x` and `-x`
  differ only for x = +0, and a golden only sees the difference if a signed
  zero reaches a dumped value (see the header of `tests/contact-solver-wide.lisp`).

## Stages

| stage | files | status |
|---|---|---|
| 0 | `core`, `collision-types` | done |
| 1 | `containers`, `geometry` + `hull`, `distance`, `dynamic-tree` | done |
| 2a | `manifold`; `types` and `world-types` (see `DATA-MODEL.md`) | done |
| 2b | `solver-set`, `constraint-graph`, `island`, `broad-phase`, `sensor`, `shape`, `contact`, `body`, `world` (create, step driver, collide, events, settings) | done; whole-world tests wait for stage 3 |
| 3 | `joint` and the joint types, `contact-solver` (scalar and wide), `solver`, `world-query` (overlap, casts, mover, explode), `chain-builder` | done |
| 4 | determinism tests against box2d on whole scenes; benchmarks against C | scenes match bit for bit (`tests/scenes.lisp`); first benchmark in `bench/`: about 1.9x slower than C per step, about 1.5x after the wide-solver work |
| 5 | performance (wide solver spills and bounds checks, per-step allocation), worker threads | per-step allocation gone; worker threads done (box2d's scheduler and task driver, identical results for any worker count; `bench/threads.*`) |
| – | debug drawing: `debug-draw` (`b2World_Draw`, `b2DrawJoint`, `b2Draw*Joint`, `b2HexColor`) | done; every callback call matches box2d (`tests/debug-draw.lisp`) |

Debug drawing (`b2DebugDraw`, `b2World_Draw`, `b2DrawJoint`, the
`b2Draw*Joint` functions, `b2HexColor` as `+color-...+`) is ported in one
file, `src/debug-draw.lisp`, a deliberate exception to "one Lisp file per C
file": the per-joint draw functions live there, not in the joint files. The
callbacks get world positions in a reused double array (a full call would box
doubles) and the "already drawn" bit sets live in the `debug-draw`, not the
world. `tests/debug-draw.lisp` compares every callback call with box2d.

## To do: the rest of the per-core gap

One core runs a step in about 1.4-1.5x box2d's time (820-body pyramid kept
awake: about 364 us against 234 us, so about 130 us to find). Where it is,
from the Lisp profile and the stage benchmarks (`bench/stages.*`); the gap
column is arithmetic from those two, not a direct measurement:

| part of the step | share of Lisp step | Lisp vs C | estimated gap |
|---|---:|---:|---:|
| contact prepare | 19% | 2.7x | ~43 us |
| contact solve | 16% | 1.35x | ~15 us |
| push (relax) | 9% | 1.3x | ~8 us |
| warm start, restitution | 7%+ | parity | ~0 |
| body finalize | 21% | not compared with C | in the remaining ~64 us |
| collide (narrow phase) | 13% | not compared with C | in the remaining ~64 us |
| store impulses | 6% | not compared with C | in the remaining ~64 us |

In order:

1. **Contact prepare.** The per-lane fill of the wide constraint blocks is
   scalar, about twice C's instruction count (contact-sim lookup through two
   arrays, tagged index arithmetic). Best single target.
2. **Body finalize, collide, store impulses.** Compare each with C first (add
   them to `bench/stages.*`), then work on whichever is furthest behind.
   Narrow-phase pieces measured 1.2-1.5x of C earlier.
3. **Solve and push.** Same arithmetic as C; what is left is SBCL spilling about
   twice as many vector registers as gcc and loading each body index twice.
   Compiler-limited, hardest to move (`loom-math/docs/perf-notes.md`, Q6).

Re-profile before starting: the shares above were taken before worker threads
were merged (single-thread timing did not change with that merge). If prepare
reached C's speed and finalize about 1.2x, the step would be near 1.2x of C;
that is an estimate.

## Threading

A world steps on `world-def-worker-count` workers (or `world-set-worker-count`),
following box2d's own design; nothing new was invented:

- **Task systems** (physics_world.c): a def with `enqueue-task` (and usually
  `finish-task`) uses that; worker count > 1 without callbacks uses the built-in
  scheduler (`src/scheduler.lisp`, scheduler.c: N - 1 persistent sb-thread
  workers named `box2d_worker_NN` plus the stepping thread, a CAS-claimed task
  array, workers spin 50 us then park on a semaphore); otherwise the serial
  fallback. The scheduler belongs to its world: made on the first step,
  joined by `destroy-world` and by `world-set-worker-count` (remade on the
  next step). A world that is never destroyed keeps its parked threads.
- **Step driver** (task.c, `b2RunTaskBatch`, `src/world.lisp`): all but the last
  task of a batch are enqueued, the last runs on the stepping thread; pending
  counters and semaphores as in C. The broad-phase tree rebuild is the deferred
  task and overlaps the narrow phase and the solver.
- **Solver** (`src/solver.lisp`): one solver task per worker; the first to start
  claims the orchestrator role (CAS), publishes each stage through the atomic
  sync bits and spins on the stage's completion count; the others spin on the
  sync bits (`spin-loop-hint`, `thread-yield` every 6 spins, as box2d) and claim
  blocks with a CAS on their sync index. Finalize appends bullets with
  `atomic-incf`; `b2DynamicTree_MarkProxyMoved` uses an atomic fetch-or.
- **Float environment:** every task runs inside `with-ieee-arithmetic`
  (`%run-step-task`), on whatever thread runs it, so user task systems need no
  setup. The 8-wide kernels end in `vzeroupper` on their own thread.
- **Determinism:** results are bit-identical for every worker count and match
  the goldens (`scenes-worker-counts`: 1, 2, 4, 6, 12 workers at both widths;
  `chaos-worker-counts`: a larger scene with sleeping, bullets, sensors,
  joints and all events against one worker).
- **Thread-safety of port-specific state:** nothing a step touches is global.
  The step driver, solver closures and orchestrator fields, the island split
  scratch and the sensor closure are world slots; the continuous-collision
  scratch is per worker (`task-context-continuous`); `*candidate-filter*` is
  copied into the broad-phase by `begin-pairs`. `*worlds*` is global (as
  `b2_worlds`): creating and destroying worlds is not thread-safe, as in box2d;
  stepping different worlds on different threads is.
- **GC:** no `without-gcing` anywhere; spinning workers are stopped by the GC's
  signal like any Lisp thread. A warmed-up step allocates nothing on any
  thread (`world-step-no-allocation` runs 4-worker worlds too).
