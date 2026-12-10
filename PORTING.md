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
| `b2Name` | `name` in package `loom-box2d` (nickname `b2`): `b2MakeProxy` → `make-proxy`, `b2ComputeHull` → `compute-hull`. Where a name collides with a struct constructor or CL symbol, say so in the docstring and pick the nearest clear name |

- Every function's docstring starts with the box2d name it ports.
- Each file starts with the header used in `src/core.lisp`, exports its own
  symbols in an `eval-when` at the top, and has `(declaim #.*optimize-default*)`
  semantics by default; put `(declare #.*optimize-hot*)` only in functions that
  are hot **and** covered by golden tests.
- Type every struct slot and every array. Functions on the per-step path must
  not allocate: check with `sb-ext:get-bytes-consed` in a test.
- Float traps: tests of code that divides or can overflow run inside
  `(with-ieee-arithmetic () …)`, as the world step will.
- Do not port: recording/replay/snapshot (`recording.c`, `replay.c`,
  `snapshot.c`), the C allocator and arena (`core.c` allocation,
  `arena_allocator.c`), `timer.c` profiling, and debug drawing.

## Lessons from earlier stages

- Growable arrays, "by value" semantics and struct copiers: read the header of
  `src/containers.lisp` before storing structs in arrays.
- Struct constructors are inline, so `(let ((x (make-foo))) (declare
  (dynamic-extent x)) …)` is a stack allocation. Use it for scratch objects.
- Do not name a struct slot `p` (accessor `foo-p` is the type predicate).
- A `declaim inline` function that uses `vlet*`/`defvfun` cannot be inlined
  into another package (the test package!). Keep such functions out of line or
  make them macros.
- `scripts/golden.sh` inside a worktree: set
  `LOOM_BOX2D_REFERENCE=/home/twk/Projects/loom-math/reference/box2d`.
- The dynamic tree in this box2d revision is the new paired-node tree; see the
  header of `src/dynamic-tree.lisp`. Its AABBs are a flat float array in
  loom-math's `wide-aabb` layout.
- `+flt-epsilon+` and `+flt-max+` are in `src/geometry.lisp`.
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
  warnings and 0 failures.

## Stages

| stage | files | status |
|---|---|---|
| 0 | `core`, `collision-types` | done |
| 1 | `containers`, `geometry` + `hull`, `distance`, `dynamic-tree` | done |
| 2a | `manifold`; `types` (public defs, ids, events) and `world-types` (every internal struct: body, shape, contact, joint, solver set, island, graph, broad phase, world) | in progress |
| 2b | `broad-phase`, `constraint-graph`, `solver-set`, `island`, `contact`, `shape`, `body` | |
| 3 | `contact-solver` (scalar and wide), joints, `solver`, `world`, `sensor`, `mover` | |
| 4 | determinism tests against box2d on whole scenes; benchmarks against C | |

Threading: the first complete version steps single-threaded. box2d's task
interface is kept in the design so workers can be added afterwards.
