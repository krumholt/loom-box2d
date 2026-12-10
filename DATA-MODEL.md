# Data model of the loom-box2d port

This is the contract for every file written after `src/types.lisp` and
`src/world-types.lisp`. It assumes you know box2d v3.3 (commit 1b7aa840)
and have read `PORTING.md`. Everything here is binding. If you need a change,
ask for it; do not work around it locally.

Contents:
1. General rules: ids, indices, enums, flags, composites, policy
2. Storage kinds and how to move elements ("by value")
3. Public types (`types.lisp`)
4. Internal structs, one by one (`world-types.lisp`)
5. Parallel arrays and identity rules
6. What was left out
7. Cheat sheet: C idiom to Lisp idiom

---------------------------------------------------------------------------

## 1. General rules

### Ids (public handles)

Ids are **integers**, not objects. Making, comparing, storing and passing them
never allocates (they are fixnums for every realistic index).

| C type        | Lisp type    | Layout (bits)                                                     |
|---------------|--------------|-------------------------------------------------------------------|
| `b2WorldId`   | `world-id`   | u32: `index1 << 16 \| generation`, the value of `b2StoreWorldId`  |
| `b2BodyId`    | `body-id`    | u64: `index1 (int32 pattern) << 32 \| world0 << 16 \| generation`, the value of `b2StoreBodyId` |
| `b2ShapeId`   | `shape-id`   | the same as body ids                                              |
| `b2ChainId`   | `chain-id`   | the same as body ids                                              |
| `b2JointId`   | `joint-id`   | the same as body ids                                              |
| `b2ContactId` | `contact-id` | u64: `index1 << 39 \| world0 << 32 \| generation (u32)`           |

- Functions for each kind:
  - `make-X-id`
  - `X-id-index1`, `X-id-world0`, `X-id-generation`
  - `X-id-null-p` (`B2_IS_NULL`)
  - `store-X-id` / `load-X-id`. For body, shape, chain, joint and world ids these are the identity.
- The contact id stores its three `uint32`s as `(store-contact-id id)` → 3 values, and loads them with `(load-contact-id v0 v1 v2)`.
- Its layout limits index1 to below 2^25 and world0 to below 128 (`B2_MAX_WORLDS`). A contact id is a fixnum while index1 < 2^23.
- `B2_ID_EQUALS` is `(id= a b)`, an integer `=`. Never compare different id kinds.
- The null ids are the constants `+null-body-id+` etc., all 0.

**index1 is 1-based, exactly as in box2d.**
- Public id: `(make-body-id (1+ body-index) world-index generation)`.
- Internal index: `(1- (body-id-index1 id))`.
- An index1 of 0 means null.

### Internal indices

- Internal ids and indices are `i32`. This covers: body id, shape id, contact id, island id, set index, local index, color index and keys.
- `+null-index+` = -1 (`B2_NULL_INDEX`), as in box2d.
- Generations are `u16` (`u32` for contacts).
- In this document, "body id" for internal structs means the 0-based index into `world-bodies` (C's `int bodyId`). It is never the public `body-id` integer.

### Enums

| C enum                         | Lisp                                                    | Why |
|--------------------------------|---------------------------------------------------------|-----|
| `b2BodyType`                   | `+static-body+` 0, `+kinematic-body+` 1, `+dynamic-body+` 2, `+body-type-count+`; type `body-type` | index of the broad-phase trees; packed into proxy keys |
| `b2ShapeType`                  | `+circle-shape+` 0, `+capsule-shape+` 1, `+segment-shape+` 2, `+polygon-shape+` 3, `+chain-segment-shape+` 4; type `shape-type` | index of the contact registry `[type-a][type-b]` |
| `b2SolverSetType`              | `+static-set+` 0, `+disabled-set+` 1, `+awake-set+` 2, `+first-sleeping-set+` 3 | index of `world-solver-sets` |
| `b2SolverStageType`            | `+stage-prepare-joints+` … `+stage-store-impulses+` (0–8) | packed into the atomic sync bits |
| `b2SolverBlockType`            | `+body-block+` … `+graph-contact-block+` (0–4)           | stored in a byte |
| `b2JointType`                  | keywords `:distance :filter :motor :mover :pogo :prismatic :revolute :weld :wheel :motion-lock`; type `joint-type` | dispatch only (`ecase`) |
| `b2TaskType`, `b2StepPhase`    | keywords; types `task-type`, `step-phase`               | not indexed |

### Flags

Flags are integer constants with the C name, holding the same bit values. They are stored in `u32` slots.

- **Body flags** (`b2BodyFlags`):
  - `+fixed-rotation+`, `+is-fast+`, `+is-bullet+`, `+is-speed-capped+`
  - `+had-time-of-impact+`, `+allow-fast-rotation+`, `+enlarge-bullet-bounds+`
  - `+dynamic-flag+` (bit 9; the wide scatter tests it), `+dirty-mass+`, `+enable-sleep+`
  - `+body-enable-contact-recycling+`, `+body-transient-flags+`
- **Contact flags**: `+contact-touching-flag+`, `+contact-hit-event-flag+`, `+contact-enable-contact-events+`, `+contact-recycle-flag+`
- **Contact sim flags**:
  - `+sim-touching-flag+`, `+sim-disjoint+`, `+sim-started-touching+`, `+sim-stopped-touching+`
  - `+sim-enable-hit-event+`, `+sim-enable-pre-solve-events+`, `+sim-relative-transform-valid+`
  - `+sim-had-time-of-impact+`, `+sim-chain-segment+`

C's boolean struct members (shape `enableSensorEvents` etc.) stay `boolean` slots.

### Composite slots and precision

- Structs are loom-math `defvstruct`s, through `define-b2-struct`, or `define-b2-substruct` for `:include`.
- A composite slot such as `(normal v2)`, `(q rot)`, `(frame-a xf)` or `(softness softness)` is stored as raw unboxed slots.
  - `(foo-normal x)` returns the values; `(setf (foo-normal x) (values …))` or `(setf (foo-normal x) (v2- …))` writes them.
  - One field is `foo-normal.x`.
- `b2Pos` members (world positions) are `(name v2 double-float)`.
- `b2WorldTransform` members are two slots, `name-p` (v2 of doubles) and `name-q` (rot of singles).
  - `define-wxf-accessor` adds `name`, which reads and writes all four values `px py c s`. Example: `(body-sim-transform s)`.
  - `b2Transform` members (all single) are plain `xf` slots (`local-frame-a`, `cached-relative-pose`).
- `b2Softness` is a loom-math value type `softness (bias-rate mass-scale impulse-scale)`, stored inline.
  - `(make-soft hertz zeta h)` returns the 3 values.
  - `(vlet* (((s softness) (joint-sim-constraint-softness js))) s.bias-rate …)`.

### Typing and policy

- Every slot is typed. Slots of type `t` exist only for user data (`user-data`, `user-task-context`, a task's `context`).
- Callbacks are `(or null function)`.
- Polymorphic references are named in the docstrings: the shape geometry and the joint-sim union members are typed `(or null X …)`.
- Hot code compiled at `(speed 3) (safety 0)` with these accessors produces no compiler notes. This was checked for: body-state accessors, `wcref`, the flat records, the copiers, the joint members, edges and ids.

---------------------------------------------------------------------------

## 2. Storage kinds

There are four kinds. Everything is built on `define-array-type` (see the header of `containers.lisp`).

**(a) Objects in object arrays.** `(define-array-type X-array :element-type X :constructor make-X :copier copy-X-into)`
- The array owns one object per slot of its capacity.
- `emplace` returns the reused (stale) object of the next slot. `remove-swap` swaps objects and returns the moved index.
- An emplaced slot holds stale contents, as `b2Array_Emplace` returns uninitialised memory in C: whatever an earlier element left there. Write every field box2d writes (or reset the object) before reading it; flat arrays (b) and (c) are the same.
- Used for all cold or pointer-rich data, and for the sims. The reasons are in section 4.

**(b) Flat float records.** One per body: the body state, 8 floats, in `body-state-array`. See 4.3.

**(c) Flat int32 records.** Defined by `(define-flat-record name (fields…))` plus a flat `define-array-type`. Used for:
- `contact-link` and `joint-link`: 3 int32 each
- `visitor` and `sensor-hit`: 2 int32 each

The macros:

| Macro | Meaning |
|-------|---------|
| `(name-aref data i)` | all fields of record i (SETF-able) |
| `(name-field data i)` | one field |
| `(name-ref data k)` | the fields starting at element index k |

`data` is `(name-array-data a)`. These records have no pointers; making them objects would cost one pointer chase per link for nothing.

**(d) AoSoA wide blocks.** Only for the wide contact constraints. See 4.10.

### Moving by value — always these patterns

```lisp
;; C: b2BodySim* dst = b2Array_Emplace(set->bodySims); memcpy(dst, src, sizeof *src);
(copy-body-sim-into (body-sim-array-emplace (solver-set-body-sims target)) src)
;; C: int moved = b2Array_RemoveSwap(set->bodySims, i); if (moved != B2_NULL_INDEX) fix moved's body->localIndex
(let ((moved (body-sim-array-remove-swap (solver-set-body-sims set) i)))
  (when (/= moved +null-index+)
    (let ((moved-sim (body-sim-array-ref (solver-set-body-sims set) i)))  ; re-fetch!
      (setf (body-local-index (body-array-ref bodies (body-sim-body-id moved-sim))) i))))
;; C: *b2Array_Emplace(a) = (b2Foo){0}  →  reset in place
(reset-body-sim (body-sim-array-emplace sims))
;; flat records: push the value, then remove-swap
(body-state-array-push (solver-set-body-states awake)
                       (body-state-values (body-state-array-data src-states) i))
(contact-link-array-push (island-contacts island) (values contact-id body-a body-b))
```

Rules:
- Never keep an element object across an emplace, push, pop or remove-swap on the same array; re-fetch it with `-ref`.
- Never store one object in two slots.
- After warm-up, all of these are allocation free. A test checks this for body sims, contact sims, joint sims, overflow constraints, body states, contact links, sensor hits and int arrays.

### Copiers and resetters

- **`(define-copier copy-X-into X &key deep skip)`** gives C's `*dst = *src`.
  - Numbers and composites are copied.
  - Fixed numeric arrays (edges, polygon vertices, simplex-cache indices, `lock-linear`) are copied element-wise.
  - Slots named in `:deep` (embedded C structs: a manifold, its points, a material, a filter) are copied into dst's own sub-object with their copier.
  - Every other reference is **shared**, exactly as C's memcpy shares a pointer. This covers the `b2Array` members of islands, solver sets and sensors, and chain `shape-indices`.
- **`(define-resetter reset-X X overrides…)`** gives `*x = (X){0}` in place.
  - Owned arrays are cleared, not freed (their storage is kept). This covers `reset-solver-set` and `reset-island`.
  - Composite floats become 0, so a reset rot is (0, 0), as in C.

Exported copiers:
- Collision structs: `copy-manifold-into`, `copy-manifold-point-into`, `copy-simplex-cache-into`, `copy-{circle,capsule,polygon,segment,chain-segment}-into`
- Public types: `copy-filter-into`, `copy-query-filter-into`, `copy-surface-material-into`, `copy-capacity-into`, `copy-<event>-into`
- Bodies, shapes, contacts, joints: `copy-body-into`, `copy-body-sim-into`, `copy-shape-into`, `copy-chain-shape-into`, `copy-contact-into`, `copy-contact-sim-into`, `copy-joint-into`, `copy-joint-sim-into`, `copy-<member>-joint-into`
- Islands, sets, sensors: `copy-island-into`, `copy-solver-set-into`, `copy-sensor-into`, `copy-task-context-into`, `copy-sensor-task-context-into`
- Solver: `copy-contact-constraint-into`, `copy-contact-constraint-point-into`, `copy-solver-block-into`, `copy-solver-stage-into`

Exported resetters:
- `reset-manifold`, `reset-body-sim`, `reset-solver-set`, `reset-island`
- `reset-joint-sim` (takes the type)
- `reset-<member>-joint`

---------------------------------------------------------------------------

## 3. Public types (`src/types.lisp`)

| C | Lisp | Notes |
|---|------|-------|
| `b2RayResult` | `ray-result` | `point` is a double v2 |
| `b2Capacity` | `capacity` | |
| `b2WorldDef` | `world-def` | `capacity` is an owned sub-object |
| `b2BodyDef` | `body-def` | `type` is an integer; `position` double; `name` a string or NIL |
| `b2Filter`, `b2QueryFilter` | `filter`, `query-filter` | u64 bits |
| `b2SurfaceMaterial` | `surface-material` | |
| `b2ShapeDef` | `shape-def` | `material` and `filter` are owned sub-objects |
| `b2ChainDef` | `chain-def` | `points`: flat single-float array x0 y0 x1 y1 … (or NIL); `materials`: a simple-vector of `surface-material` |
| `b2JointDef` | `joint-def` | the base of every joint def via `:include`, so `(joint-def-body-id-a d)` works on any joint def (C: `d.base.bodyIdA`) |
| `b2{Distance,Filter,Motor,Mover,Pogo,Prismatic,Revolute,Weld,MotionLock,Wheel}JointDef` | `distance-joint-def` … `wheel-joint-def` | `(:include joint-def)` |
| `b2ExplosionDef` | `explosion-def` | `position` double |
| `b2Task`, `b2TaskBatch` | `task`, `task-batch` | the pull-model tasks (`world-begin-step`); a task's `fcn` is a closure of no arguments |
| `b2Counters` | `counters` | no `b2Profile`: timing is not ported |
| events (`b2SensorBeginTouchEvent`, …, `b2BodyMoveEvent`, `b2JointEvent`) | `sensor-begin-touch-event` …, `body-move-event`, `joint-event` | each with an object array `X-array` and `copy-X-into`; `body-move-event-transform` is a world transform |
| `b2ContactData` | `contact-data` | `manifold` is owned |

- **Defaults.** `default-world-def`, `default-body-def`, `default-filter`, `default-query-filter`, `default-shape-def`, `default-surface-material`, `default-chain-def`, `default-<kind>-joint-def` and `default-explosion-def` return fresh objects.
  - Their values are tested bit for bit against C, with length units 1 and 2.5 (`tests/golden/types.c`).
  - `internal-value` is `+secret-cookie+`.
- **Callbacks** are functions. C's `void* context` arguments are dropped; close over what you need. The signatures are in the docstrings of the deftypes:
  - `friction-callback`, `restitution-callback`, `custom-filter-callback`, `pre-solve-callback`
  - `pre-continuous-callback`, `overlap-result-callback`, `cast-result-callback`, `plane-result-callback`
  - `task-callback`, `enqueue-task-callback`, `finish-task-callback`
- **Event views.** `b2ContactEvents` etc. (pointer plus count) are not structs. API functions return the world's event arrays.

---------------------------------------------------------------------------

## 4. Internal structs

### 4.1 `b2Body` → `body` (object, `body-array` = `world-bodies`)

- **Storage and fields.**
  - Cold organisational data, indexed by internal body id. The array is sparse and parallel to `world-body-id-pool`; a free slot has `id` = -1.
  - `flags` is a u32; `type` is an integer.
  - `name` is a simple-string of at most `+name-length+` characters. C's `char[B2_NAME_LENGTH+1]` becomes a string; use `""` for none.
- **Body creation.**
  - Emplace or reuse `(body-array-ref bodies id)`.
  - Set every slot (box2d writes them all). Keep `generation`, which is incremented as in C.

### 4.2 `b2BodySim` → `body-sim` (object, `body-sim-array` in `solver-set-body-sims`)

- **Fields.**
  - `transform` is a world transform: `transform-p` double v2, `transform-q` rot, and the accessor `body-sim-transform` for all four.
  - `center` and `center0` are double v2s.
  - `rotation0`, `local-center`, `force` and all scalars are single.
- **Why an object.**
  - The awake loops (integrate positions, finalize bodies) touch each sim once per step or substep. They do enough work per element that a pointer chase does not dominate.
  - The inline unboxed slots keep each sim in one or two cache lines.
  - The per-substep hot data (velocities, deltas) is in the flat body states.
  - A double/single struct-of-arrays would need a two-type flat layout and many more macros for no measured gain. **Revisit only with a profile.**
- **Moves.** Between sets, use `copy-body-sim-into` plus `remove-swap` (section 2).
- **Helpers.**
  - `encode-body-sim-index`, `static-sim-index-p`, `decode-awake-index` and `sleep-body-sim-index` are the contact-solver encodings.
  - `(make-relative-sweep sim base-x base-y sweep)` fills the existing `sweep`, the last argument.

### 4.3 `b2BodyState` → flat floats (`body-state-array` in `solver-set-body-states`)

**Layout.** 8 single-floats per body, `+body-state-stride+` = 8, in loom-math's `body-state` order:

```
index*8 + 0 vx   1 vy   2 w   3 flags (u32 bits in a float)   4 dpx   5 dpy   6 qc   7 qs
```

This is box2d's 32-byte struct. `(body-state-array-data states)` is an `f32-array` that loom-math's `wgather-bodies`, `wgather-velocities` and `wscatter-bodies` take directly, with base-1 indices from the wide index array.

**Accessors.** `s` is the data vector; all are SETF-able macros.
- `(body-state-values s i)` — all 8 values; `vlet*` them as `body-state`
- `(body-state-linear-velocity s i)` — 2 values
- `(body-state-angular-velocity s i)`
- `(body-state-delta-position s i)`
- `(body-state-delta-rotation s i)`
- `(body-state-flags s i)` — a u32 decoded from the float bits with `f32-bits`; written with `f32-from-bits`
- `(identity-body-state)` — `b2_identityBodyState` as 8 values

```lisp
;; C: b2BodyState* state = b2Array_Emplace(awake->bodyStates); *state = b2_identityBodyState;
(let ((i (body-state-array-emplace (solver-set-body-states awake))))
  (setf (body-state-values (body-state-array-data (solver-set-body-states awake)) i)
        (identity-body-state)))
```

**Getting a body's state.** `(get-body-state world body)` is `b2GetBodyState`. C returns a pointer or NULL; the port returns two values: the index of the body's state in the awake set's flat state array, or NIL when the body is not awake, and that array's data vector. Pass both to the accessors above:

```lisp
;; C: b2BodyState* state = b2GetBodyState( world, body ); if ( state != NULL ) state->linearVelocity = v;
(multiple-value-bind (i states) (get-body-state world body)
  (when i (setf (body-state-linear-velocity states i) (values vx vy))))
```

The index is only valid until the awake set's states are next pushed or removed.

**Rules.**
- Flags travel as raw bits. Never do float arithmetic on slot 3.
- Moves (push / remove-swap) copy the 8 floats bit for bit; a test covers NaN patterns.
- Only the awake set has states. They are parallel to its body sims.

### 4.4 `b2Shape` → `shape` (object, `shape-array` = `world-shapes`)

- **Geometry.** The C union is one slot `geometry` of type `(or null circle capsule polygon segment chain-segment)`. These are the structs of `collision-types.lisp`, so the manifold, distance and ray functions take it directly.
  - Read it with `(shape-circle s)`, `(shape-polygon s)` and so on. These are inline `(the circle (shape-geometry s))`.
  - Dispatch with `(case (shape-type s) (#.+circle-shape+ …))`. This is a fixnum compare, cheap.
  - Set it with `(set-shape-geometry shape type geometry)`. It copies into the shape's own object and allocates a new one only when the type changes.
  - Never store a caller's geometry object directly.
- **Sub-objects.** `material` and `filter` are owned sub-objects. `copy-shape-into` copies them and the geometry deep.
- **AABBs.**
  - `aabb` is an inline aabb.
  - The fat AABB is **not** in the shape. It lives in `world-fat-aabbs`, an `aabb-array` parallel to `world-shapes` (box2d's hot/cold split).
- **Free slots** have `id` = -1.

### 4.5 `b2ChainShape` → `chain-shape` (object, `world-chain-shapes`)

- `shape-indices` is an `(simple-array i32 (*))` of the segment shape ids, length `segment-count`. It is shared by the copier, like C's pointer.
- C's `materials` pointer is not stored: the materials are copied into each segment shape, as box2d does.

### 4.6 `b2Contact` → `contact` (object, `contact-array` = `world-contacts`)

- `edges[2]` is an `(simple-array i32 (6))`, ordered body-id, prev-key, next-key for edge 0, then for edge 1. Access it with `(contact-edge-body-id c k)`, `(contact-edge-prev-key c k)` and `(contact-edge-next-key c k)` (SETF-able).
- Contact keys are `(contact-id << 1) | edge-index`, as in C.
- `flags` holds the low contact flags.
- Free slots have `contact-id` = -1.

### 4.7 `b2ContactSim` → `contact-sim` (object, `contact-sim-array`)

- **Where it lives.**
  - In `solver-set-contact-sims` for non-touching awake contacts and for sleeping and disabled sets.
  - In `graph-color-contact-sims` for touching awake contacts.
  - Its slot in those arrays is the contact's `local-index`.
- **Owned sub-objects.**
  - `manifold` is an owned `manifold` (collision-types), with its two `manifold-point` objects.
  - `cache` is an owned `simplex-cache`.
  - The narrow phase writes into them in place: `(update-manifold … (contact-sim-manifold sim))`.
  - `copy-contact-sim-into` copies both deep.
- **Why an object.**
  - The narrow phase calls the manifold functions, which take a manifold object. Making it flat would force a copy in and out, or a second manifold API.
  - The prepare stage reads each sim once per step.
- **Flags and debug fields.** `sim-flags` holds the high contact flags. `body-id-a` / `body-id-b` exist only for validation.

### 4.8 `b2Joint` → `joint` (object, `joint-array` = `world-joints`)

- `edges` is an `(simple-array i32 (6))`, accessed with `joint-edge-*`, as for contacts.
- `type` is a joint-type keyword.

### 4.9 `b2JointSim` → `joint-sim` (object, `joint-sim-array`)

**Decision: a base struct with one lazily created member object per joint type** (`%distance-joint` … `%wheel-joint`).

- **Accessing members.**
  - Access the union through `(joint-sim-revolute-joint js)` etc. This returns the member, creating it the first time that array slot holds that joint type.
  - Members are `distance-joint`, `motor-joint`, `mover-joint`, `motion-lock-joint`, `pogo-joint`, `revolute-joint`, `prismatic-joint`, `weld-joint`, `wheel-joint`. All their slots are inline numbers.
  - `:filter` has no member.
- **Copy and reset.**
  - `copy-joint-sim-into` copies the base and only the member of src's type.
  - `(reset-joint-sim js type)` replaces C's `memset(js, 0, sizeof *js); js->type = type`. It zeroes the base and that member.

Why not one struct per type with `:include`?
- The array slots must be reusable for any joint type. With `:include`, an emplaced object of the wrong type would have to be replaced, which allocates on every move between sets and colors, and breaks rule 1 of the object arrays.
- With members, a slot allocates each member type at most once and never again.
- Accessing a member costs one extra pointer chase. Joints are few compared to contacts, so this is acceptable.

```lisp
(let ((js (joint-sim-array-emplace (solver-set-joint-sims set))))
  (reset-joint-sim js :revolute)
  (setf (joint-sim-joint-id js) joint-id
        (revolute-joint-lower-angle (joint-sim-revolute-joint js)) (revolute-joint-def-lower-angle def)))
```

Member slot details:
- `softness` slots are value types.
- `linear-mass` (motor) is an `m22`.
- `lock-linear` (motion lock) is `(simple-array bit (2))`.

### 4.10 Contact constraints

**Overflow (scalar).**
- `b2ContactConstraint` → `contact-constraint`. `point1` / `point2` are `contact-constraint-point` objects; use `(contact-constraint-point-ref c i)` for `c->points + i`.
- `index-a` / `index-b` are **base-1** awake body indices, 0 = static, as in box2d.
- They live in `(step-context-overflow-contacts ctx)`, a `contact-constraint-array` kept across steps.
- The overflow graph color's `overflow-constraints` slot points to that array.

**Wide (`b2ContactConstraintWide`).** One f32 AoSoA array, `(step-context-wide-contact-constraints ctx)`, plus one s32 array for body indices, `(step-context-wide-contact-indices ctx)`.

Float fields: 35 (`+wide-contact-field-count+`), in C order, with constants `+wc-NAME+`:

```
 0 inv-mass-a          1 inv-mass-b          2 inv-i-a              3 inv-i-b
 4 normal-x            5 normal-y
 6 anchor-a1-x         7 anchor-a1-y         8 anchor-b1-x          9 anchor-b1-y
10 anchor-a2-x        11 anchor-a2-y        12 anchor-b2-x         13 anchor-b2-y
14 normal-mass1       15 normal-mass2       16 base-separation1    17 base-separation2
18 normal-impulse1    19 normal-impulse2    20 total-normal-impulse1  21 total-normal-impulse2
22 tangent-impulse1   23 tangent-impulse2   24 rolling-impulse
25 friction           26 tangent-speed      27 rolling-resistance
28 tangent-mass1      29 tangent-mass2      30 restitution
31 relative-velocity1 32 relative-velocity2 33 restitution-impulse1  34 restitution-impulse2
```

Block and field addressing:
- Block `b` begins at float index `(wide-contact-block-base b)` = `+wide-contact-base+` (4) + b·35·lanes.
- Field `f` of a block at `base` holds lanes `base + f·lanes … + lanes-1`, which is exactly loom-math's `wref` layout.
- Use `(wcref floats base :friction)` or `(wcref floats base +wc-friction+)`, and `(wcv2-ref floats base :normal-x)` for a b2Vec2W.
- Both are SETF-able. The field becomes a literal, so loom-math's `f32.8-ref` compiler macro folds the offset into the address.

Body indices:
- The C struct's `indexA[W], indexB[W]` are in the s32 array: block b's index-a lanes at `(wide-contact-index-a b)` = b·2·lanes, index-b at `(wide-contact-index-b b)` = b·2·lanes + lanes.
- These are exactly the `indices offset` arguments of `wgather-bodies`, `wscatter-bodies` and `wsoft-mask`.

```lisp
(define-wide-function solve-contact-block (states floats indices block)
  (let ((base (wide-contact-block-base block)) (ia (wide-contact-index-a block)) (ib (wide-contact-index-b block)))
    (vlet* (((a body-state) (wgather-bodies states indices ia))
            ((b body-state) (wgather-bodies states indices ib)))
      ... (wcref floats base :normal-impulse1) ...
      (wscatter-bodies states indices ia a)
      (wscatter-bodies states indices ib b))))
```

Capacity, alignment and clearing:
- **Capacity.** `(ensure-wide-contact-capacity ctx block-count lanes)` grows both arrays and never shrinks them. It replaces `b2StackAlloc`.
  - The float array is at least 32768 + 4 floats (≥ 128 KiB), so the GC never moves it.
  - With base offset 4, 8-wide blocks start 32-byte aligned (loom-math perf-notes Q2).
  - Every 4-wide field (base 4 + 140 floats per block) is 16-byte aligned in any SBCL vector; `wcref` / `wcv2-ref` rely on it (`wref-aligned`: MOVAPS, and loads folded into SSE arithmetic as memory operands, which must be aligned). Safe code checks the alignment.
- **Clearing.** `(clear-wide-contact-block floats indices block lanes)` is the memset of a color's tail block.
- **Writing lanes (prepare).**
  - The prepare stage must write lanes with scalar stores in one pass: `(setf (aref floats (+ base+lane (* f lanes))) x)`, with `base+lane` bound once per lane so the field offset folds into the address (`%csw-lane`).
  - Only then may wide passes run. Never build f32.8 values from run-time scalars (AVX/SSE transition, see PORTING.md).
- **Colors.** `graph-color-wide-constraint-start` (first block) and `-wide-constraint-count` replace the C union's pointer.

### 4.11 Islands → `island` (object, `world-islands`)

- `bodies` is an `int-array` of body ids.
- `contacts` is a `contact-link-array` (flat: contact-id body-id-a body-id-b).
- `joints` is a `joint-link-array`.
- All three are owned. `b2DestroyIsland`'s array destroys become `reset-island`, which clears them and keeps the storage.
- **`b2IslandSim` is just an int.** `solver-set-island-sims` is an `int-array` of island ids. Moving one is `int-array-push` plus `int-array-remove-swap`.

### 4.12 Solver sets → `solver-set` (object, `world-solver-sets`)

- **Slots.** Owned arrays:
  - `body-sims`
  - `body-states` (awake set only)
  - `joint-sims`
  - `contact-sims`
  - `island-sims`
- **Destroying.** `b2DestroySolverSet` becomes `reset-solver-set`: clear, keep the storage, `set-index` 0. The caller then sets `set-index` to `+null-index+` as box2d does.
- **Creating.** `(b2SolverSet){0}` pushes become `reset-solver-set` on the emplaced object. Its arrays are reused, so waking and sleeping do not allocate once warm.
- **The copier shares the arrays.** C never memcpys whole sets except into fresh slots. Do not use `copy-solver-set-into` to move sets; move their elements.

### 4.13 Constraint graph → `constraint-graph`, `graph-color`

- `(graph-color graph i)` is `graph->colors + i`, for 24 colors.
- **The overflow color.** `+overflow-index+` = 23; `+dynamic-color-count+` = 20.
- **Graph color slots:**
  - `body-set`: a bit-set indexed by body id
  - `contact-sims`, `joint-sims`
  - `wide-constraint-start` / `-count`
  - `overflow-constraints`, set on the overflow color only
- **Moving a contact sim into a color:** `(copy-contact-sim-into (contact-sim-array-emplace (graph-color-contact-sims color)) sim)`.

### 4.14 Broad phase → `broad-phase`, `cross-context`

- `(broad-phase-tree bp body-type)` is `bp->trees + type`. The trees are `dynamic-tree`s (SoA).
- `pair-set` is a `hash-set`.
- `moved-siblings` is a scratch `s32-array`, grown as needed.
- Proxy keys: `make-proxy-key`, `proxy-type`, `proxy-id`.
- **Cross-context seeds.** `cross-context-seeds` holds `2·B2_CROSS_SEED_COUNT` pairs as **node indices**: dynamic-tree node, then the other tree's node. C copies whole `b2TreeNode`s. Indices are enough because the trees are not modified during pair finding. See the open question in the report.
- Port-side slots: `candidate-filter` (the `*candidate-filter*` test hook, copied in by `begin-pairs` on the stepping thread, because worker threads do not see dynamic bindings) and the task closures `cross-pairs-callback`, `self-pairs-callback`, `update-trees-fcn`, made once.
- `b2DynamicTree_MarkProxyMoved` flags ancestors with an atomic fetch-or on the 32-bit `flags` element (a compare-and-swap loop on `sap-ref-32`): finalize workers call it concurrently.

### 4.15 Sensors

- `b2Sensor` → `sensor` (object, dense `world-sensors` at `shape-sensor-index`).
  - `hits`, `overlaps1` and `overlaps2` are owned `visitor-array`s of flat (shape-id generation) records.
  - Swap them with `(rotatef (sensor-overlaps1 s) (sensor-overlaps2 s))`, as C swaps the structs.
  - remove-swap of the sensor array rotates the objects, so a removed sensor's arrays are reused. Clear them when you emplace.
- `b2SensorHit` → flat `sensor-hit` (sensor-id visitor-id) in `sensor-hit-array`.
- `b2SensorTaskContext` → `sensor-task-context`, which holds an `event-bits` bit set.

### 4.16 Per-worker context → `task-context` (`world-task-contexts`)

- The fields are those of `b2TaskContext`. The bit sets are created with box2d's initial sizes.
- One context per worker (`world-worker-count` of them). During a parallel stage worker *i* touches context *i* only; the serial code between stages merges them (bit-set unions, sensor hits and split candidates in worker order), as box2d does.
- `continuous`: the worker's `b2ContinuousContext` with its TOI scratch (a C local of `b2SolveContinuous`), made on the worker's first continuous collision.

### 4.17 Solver work units

- **`solver-block`** is `b2SolverBlock` plus the `syncIndex` of `b2SyncBlock`. The sync index is an `sb-ext:word` slot, claimed with `compare-and-swap`.
- **`solver-stage`**: C's `blocks` pointer becomes `(blocks block-start)`, meaning the stage's blocks are `blocks[block-start, block-start + block-count)`. `completion-count` is a word.
- **Spans.**
  - `contact-span` covers `b2ContactPrepareSpan` and `b2ContactCollideSpan`: `start`, `count`, and the `contacts` contact-sim-array.
  - `joint-span` holds its joints array.
  - Spans are preallocated in the step context (`collide-spans` has 26, the prepare spans 25).

### 4.18 Step context → `step-context` (one per world, `world-step-context`)

- **Fields.** All scalar fields of `b2StepContext`. `world` and `graph` are back references. `states` is the awake set's state data and `sims` its body-sim array; refresh both at each step.
- **Arena allocations become persistent arrays.** They only grow and are reused every step:
  - `enlarged-shapes`
  - `bullet-bodies`
  - the wide arrays
  - `overflow-contacts`
  - `stages`, `body-blocks`, `contact-blocks`, `joint-blocks`, `graph-blocks`
  - the spans
- **Dropped:** the task arrays (`contactTasks` etc.) and padding. task.c's part of `b2StepContext` (task slots, `pendingCount`, `treePending`, the batch and tree semaphores, `parallelFor`) is the world's `step-driver` (`src/world.lisp`); `orchestratorClaimed` / `orchestratorIndex` are in the world's `solver-scratch` (`src/solver.lisp`).
- **Atomics:** `bullet-body-count` (`atomic-incf` in finalize), `any-restitution` and `atomic-sync-bits` are words; so are the driver's `next-block`, `pending-count`, `tree-pending`.

### 4.19 The world → `world`, and `*worlds*`

- **Fields.** Every array, pool and setting of `b2World` except the omissions in section 6. The C names are preserved: `world-bodies`, `world-solver-sets`, `world-fat-aabbs`, and so on.
- **End events.** `sensor-end-events` / `contact-end-events` are `(simple-vector 2)` of event arrays, selected by `end-event-array-index`.
- **Callbacks.** The callback contexts are closed over (`pre-solve-fcn`, `custom-filter-fcn`, …).
- **Threads.** `worker-count` is box2d's `workerCount`. `use-scheduler` / `scheduler`: the built-in scheduler (`src/scheduler.lisp`), made on the first step. Port-side per-world state that box2d keeps in statics, locals or the arena: `step-driver`, `solver-scratch`, `split-scratch` (`b2SplitIsland`'s arrays), `sensor-callback`. Nothing a step touches is global any more.
- **The world table.** `*worlds*` is `b2_worlds`: a simple-vector of 128 worlds or NIL. A destroyed world stays with `in-use` false, so its generation survives.
- **Creation.** `(make-world)` builds an empty world with default subobjects. `b2CreateWorld` then fills it from the def and creates the three fixed solver sets (static, disabled, awake) in that order, as in C. Sleeping sets are created from index 3 (`+first-sleeping-set+`) when islands fall asleep.

---------------------------------------------------------------------------

## 5. Parallel arrays and identity rules

| Arrays | Index | Rule |
|--------|-------|------|
| `world-bodies` ↔ `world-body-id-pool` | body id | sparse; free slot: `body-id` = -1 |
| `world-shapes` ↔ `world-fat-aabbs` ↔ `world-shape-id-pool` | shape id | fat AABB of shape i is `(aabb-array-ref fat-aabbs i)` |
| `world-contacts` ↔ `world-contact-id-pool` | contact id | |
| `world-joints` ↔ `world-joint-id-pool` | joint id | |
| `world-islands` ↔ `world-island-id-pool` | island id | |
| `world-solver-sets` ↔ `world-solver-set-id-pool` | set id | sets 0–3 always exist |
| `world-chain-shapes` ↔ `world-chain-id-pool` | chain id | |
| set `body-sims` ↔ set `body-states` (awake set) | body `local-index` | always move both together |
| set `island-sims` | island `local-index` | island ids |
| set or color `contact-sims` | contact `local-index` | color given by contact `color-index` (-1 = in the set) |
| set or color `joint-sims` | joint `local-index` | |
| wide floats ↔ wide indices | block | `wide-contact-block-base` / `wide-contact-index-a` |
| `world-sensors` | shape `sensor-index` | dense |

Identity:
- A struct's own id slot (`body-id`, `shape-id`, `contact-contact-id`, `joint-joint-id`, `island-island-id`, `solver-set-set-index`) equals its index in the world array, as in C.
- Public ids add 1 to the index and carry the world index and the generation.
- Body sim → body: `body-sim-body-id`. Body → sim: `(body-sim-array-ref (solver-set-body-sims (solver-set-array-ref sets (body-set-index b))) (body-local-index b))`.

---------------------------------------------------------------------------

## 6. Left out, on purpose

These are covered by PORTING.md's do-not-port list, plus a few others:
- **Allocator:** `b2Stack` / the arena allocator. It is replaced by the persistent step-context arrays.
- **Timing:** `b2Profile`, ticks and timer fields.
- **Recording, debug and threading:**
  - recording and replay
  - debug draw and the world's debug bit sets
  - cache-line padding
- **Unused types:** `b2SensorOverlaps`, which is unused. `b2ShapeExtent` is returned as values by its function, not stored.
- **Event views:** the struct views `b2SensorEvents` / `b2ContactEvents` / `b2BodyEvents` / `b2JointEvents`.
- **Not defined here:**
  - `b2PlaneResult`: it belongs with the mover and is defined in `src/mover.lisp` (`plane-result`).
  - Profile types: they do not exist in `counters`.

---------------------------------------------------------------------------

## 7. Cheat sheet

| C | Lisp |
|---|------|
| `b2Body* b = b2BodyArray_Get(&world->bodies, id)` | `(body-array-ref (world-bodies w) id)` |
| `b2SolverSet* set = b2SolverSetArray_Get(&world->solverSets, b->setIndex)` | `(solver-set-array-ref (world-solver-sets w) (body-set-index b))` |
| `bodySim->transform.p = p` | `(setf (body-sim-transform-p s) (values px py))` |
| `b2WorldTransform xf = bodySim->transform` | `(body-sim-transform s)` → px py c s |
| `state->flags \|= b2_isFast` | `(setf (body-state-flags d i) (logior (body-state-flags d i) +is-fast+))` |
| `contact->edges[1].nextKey` | `(contact-edge-next-key c 1)` |
| `shape->polygon` | `(shape-polygon s)` |
| `shape->type == b2_circleShape` | `(= (shape-type s) +circle-shape+)` |
| `jointSim->weldJoint.linearHertz` | `(weld-joint-linear-hertz (joint-sim-weld-joint js))` |
| `memset(js, 0, sizeof *js); js->type = t` | `(reset-joint-sim js t)` |
| `*dst = *src` | `(copy-X-into dst src)` |
| `b2Array_Push(island->contacts, link)` | `(contact-link-array-push (island-contacts i) (values cid a b))` |
| `link = island->contacts.data[k]` | `(contact-link-aref (contact-link-array-data (island-contacts i)) k)` → 3 values |
| `cw->friction` (wide) | `(wcref floats base :friction)` |
| `B2_ID_EQUALS(a, b)` / `B2_IS_NULL(id)` | `(id= a b)` / `(body-id-null-p id)` |
| `(b2BodyId){ id + 1, world->worldId, b->generation }` | `(make-body-id (1+ id) (world-world-id w) (body-generation b))` |
