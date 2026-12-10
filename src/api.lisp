;;;; api.lisp -- the public API: package LOOM-BOX2D, nickname B2
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; Everything is implemented in LOOM-BOX2D/INTERNAL, whose files export their
;;;; internals too. The package LOOM-BOX2D defines no code: it imports the symbols
;;;; listed here from LOOM-BOX2D/INTERNAL and exports them, so B2:CREATE-BODY is
;;;; the internal function itself. This list is the API index; it follows
;;;; box2d's public headers (include/box2d/*.h at 1b7aa840) group by group:
;;;;
;;;;   - every ported B2_API function of base.h, box2d.h, collision.h, types.h
;;;;     (math_functions.h is loom-math's business and is not re-exported);
;;;;   - for every public struct: the type, its predicate and the accessor of
;;;;     every public field (SETF-able; a vector field is two values). Structs
;;;;     with a b2Default* function export that and no MAKE-; the others (inputs
;;;;     and outputs of the collision functions) export MAKE-name, and
;;;;     COPY-name-INTO where the port has one (C's struct assignment);
;;;;   - every public enum value and #define the port has, as +constant+ (or a
;;;;     deftype of keywords, or an inline function where box2d's value scales
;;;;     with the length units);
;;;;   - the port's own additions, at the end.
;;;;
;;;; Names follow PORTING.md. The ones that are not the mechanical name of their
;;;; C counterpart are listed in tests/api.lisp (*DEVIATIONS*), which also checks
;;;; this list against every B2_API function (tests/b2-api.sexp).
;;;;
;;;; To add to the public API: export the symbol from its file as usual, then
;;;; add it to the group here.

(in-package #:loom-box2d/internal)

(defmacro define-public-api (&body names)
  "Define package LOOM-BOX2D (nickname B2) importing and exporting NAMES, which
must be external symbols of LOOM-BOX2D/INTERNAL."
  (let ((strings
          (loop for name in names
                for string = (symbol-name name)
                unless (eq (nth-value 1 (find-symbol string '#:loom-box2d/internal)) :external)
                  do (error "DEFINE-PUBLIC-API: ~s is not exported from LOOM-BOX2D/INTERNAL" name)
                collect string)))
    (let ((duplicates (loop for (s . rest) on strings when (member s rest :test #'string=) collect s)))
      (when duplicates
        (error "DEFINE-PUBLIC-API: listed twice: ~{~a~^ ~}" duplicates)))
    ;; On reload in a running image: drop exports that are no longer listed,
    ;; then redefine without SBCL's package-variance warning.
    `(eval-when (:compile-toplevel :load-toplevel :execute)
       (let ((package (find-package '#:loom-box2d)))
         (when package
           (do-external-symbols (symbol package)
             (unless (member (symbol-name symbol) ',strings :test #'string=)
               (unexport symbol package)))))
       (handler-bind ((warning #'muffle-warning))
        (defpackage #:loom-box2d
       (:use)
       (:nicknames #:b2)
       (:documentation "loom-box2d, a port of box2d v3: the public API. Names follow box2d
(b2CreateBody is CREATE-BODY); see README.md. Vector and rotation helpers come
from LOOM-MATH. The implementation is LOOM-BOX2D/INTERNAL, which may change.")
       (:import-from #:loom-box2d/internal ,@strings)
       (:export ,@strings))))))

(define-public-api
  ;; ---------------------------------------------------------------- base.h
  ;; B2_NULL_INDEX, B2_VERSION_*, B2_HASH_INIT
  +null-index+ +version-major+ +version-minor+ +version-revision+ +hash-init+
  ;; functions (b2GetVersion returns major, minor, revision as three values)
  get-version is-double-precision is-avx2-available yield hash

  ;; ---------------------------------------------------------------- constants.h
  ;; fixed values
  +max-workers+ +max-tasks+ +graph-color-count+ +max-worlds+ +name-length+
  +max-restitution-iterations+
  ;; values that scale with loom-math's length units per meter: inline functions
  huge linear-slop max-rotation speculative-distance contact-recycle-distance
  contact-recycle-cos-angle max-aabb-margin aabb-margin-fraction time-to-sleep

  ;; ---------------------------------------------------------------- ids (id.h)
  ;; Ids are integers (DATA-MODEL.md): a type, the fields, B2_IS_NULL as -NULL-P, the
  ;; null id, b2Store*Id / b2Load*Id; B2_ID_EQUALS is ID=.
  id=
  ;; b2WorldId
  world-id make-world-id world-id-index1 world-id-generation world-id-null-p +null-world-id+
  store-world-id load-world-id
  ;; b2BodyId
  body-id make-body-id body-id-index1 body-id-world0 body-id-generation body-id-null-p
  +null-body-id+ store-body-id load-body-id
  ;; b2ShapeId
  shape-id make-shape-id shape-id-index1 shape-id-world0 shape-id-generation shape-id-null-p
  +null-shape-id+ store-shape-id load-shape-id
  ;; b2ChainId
  chain-id make-chain-id chain-id-index1 chain-id-world0 chain-id-generation chain-id-null-p
  +null-chain-id+ store-chain-id load-chain-id
  ;; b2JointId
  joint-id make-joint-id joint-id-index1 joint-id-world0 joint-id-generation joint-id-null-p
  +null-joint-id+ store-joint-id load-joint-id
  ;; b2ContactId
  contact-id make-contact-id contact-id-index1 contact-id-world0 contact-id-generation
  contact-id-null-p +null-contact-id+ store-contact-id load-contact-id

  ;; ---------------------------------------------------------------- world
  ;; b2TaskCallbackFcn
  task-callback
  ;; b2EnqueueTaskCallbackFcn
  enqueue-task-callback
  ;; b2FinishTaskCallbackFcn
  finish-task-callback
  ;; b2TaskType (keywords)
  task-type
  ;; b2Task (TASK-TYPE is both the enum type and the accessor of b2Task.type)
  task make-task task-p task-fcn task-context task-deferred
  ;; b2TaskBatch
  task-batch make-task-batch task-batch-p task-batch-tasks task-batch-count task-batch-join-tasks
  task-batch-join-count
  ;; b2FrictionCallbackFcn
  friction-callback
  ;; b2RestitutionCallbackFcn
  restitution-callback
  ;; b2RayResult
  ray-result make-ray-result ray-result-p ray-result-shape-id ray-result-point ray-result-normal
  ray-result-fraction ray-result-node-visits ray-result-leaf-visits ray-result-hit
  ;; b2Capacity
  capacity make-capacity capacity-p capacity-static-shape-count capacity-dynamic-shape-count
  capacity-static-body-count capacity-dynamic-body-count capacity-contact-count
  capacity-arena-byte-count copy-capacity-into
  ;; b2WorldDef
  world-def world-def-p default-world-def world-def-gravity world-def-restitution-threshold
  world-def-restitution-iterations world-def-enable-restitution-propagation
  world-def-hit-event-threshold world-def-contact-hertz world-def-contact-damping-ratio
  world-def-contact-speed world-def-maximum-linear-speed world-def-friction-callback
  world-def-restitution-callback world-def-enable-sleep world-def-enable-continuous
  world-def-worker-count world-def-enqueue-task world-def-finish-task world-def-user-task-context
  world-def-user-data world-def-capacity
  ;; b2Profile: not ported (profiling timers)
  ;; b2Counters
  counters make-counters counters-p counters-byte-count counters-body-count counters-shape-count
  counters-contact-count counters-joint-count counters-island-count counters-stack-used
  counters-static-tree-height counters-tree-height counters-task-count counters-enqueue-count
  counters-color-counts counters-awake-contact-count counters-recycled-contact-count
  ;; b2ExplosionDef
  explosion-def explosion-def-p default-explosion-def explosion-def-mask-bits
  explosion-def-position explosion-def-radius explosion-def-falloff
  explosion-def-impulse-per-length
  ;; b2CustomFilterCallbackFcn
  custom-filter-callback
  ;; b2PreSolveCallbackFcn
  pre-solve-callback
  ;; b2PreContinuousCallbackFcn
  pre-continuous-callback
  ;; b2OverlapResultCallbackFcn
  overlap-result-callback
  ;; b2CastResultCallbackFcn
  cast-result-callback
  ;; functions
  create-world destroy-world world-is-valid world-step world-begin-step world-continue-step
  world-draw world-get-bounds world-get-body-events world-get-sensor-events
  world-get-contact-events world-get-joint-events world-overlap-aabb world-overlap-shape
  world-cast-ray world-cast-ray-closest world-cast-shape world-cast-mover world-collide-mover
  world-enable-sleeping world-is-sleeping-enabled world-set-continuous-enabled
  world-is-continuous-enabled world-set-restitution-threshold world-get-restitution-threshold
  world-set-restitution-iterations world-get-restitution-iterations
  world-set-restitution-propagation-enabled world-is-restitution-propagation-enabled
  world-set-hit-event-threshold world-get-hit-event-threshold world-set-custom-filter-callback
  world-set-pre-solve-callback world-set-gravity world-get-gravity world-explode
  world-set-contact-tuning world-get-contact-tuning world-set-contact-recycle-distance
  world-get-contact-recycle-distance world-set-max-linear-speed world-get-max-linear-speed
  world-set-warm-starting-enabled world-is-warm-starting-enabled world-enable-sse2-fallback
  world-get-awake-body-count world-get-counters world-get-max-capacity world-set-user-data
  world-get-user-data world-set-friction-callback world-set-restitution-callback
  world-set-worker-count world-get-worker-count world-rebuild-static-tree

  ;; ---------------------------------------------------------------- body
  ;; b2BodyType
  body-type +static-body+ +kinematic-body+ +dynamic-body+ +body-type-count+
  ;; b2BodyDef
  body-def body-def-p default-body-def body-def-type body-def-position body-def-rotation
  body-def-linear-velocity body-def-angular-velocity body-def-linear-damping
  body-def-angular-damping body-def-gravity-scale body-def-sleep-threshold body-def-safety-factor
  body-def-name body-def-user-data body-def-fixed-rotation body-def-enable-sleep body-def-is-awake
  body-def-is-bullet body-def-is-enabled body-def-allow-fast-rotation
  body-def-enable-contact-recycling
  ;; functions
  create-body destroy-body body-is-valid body-get-type body-set-type body-set-name body-get-name
  body-set-user-data body-get-user-data body-get-position body-get-rotation body-get-transform
  body-set-transform body-get-local-point body-get-world-point body-get-local-vector
  body-get-world-vector body-get-linear-velocity body-get-angular-velocity
  body-set-linear-velocity body-set-angular-velocity body-set-target-transform
  body-get-local-point-velocity body-get-world-point-velocity body-apply-force
  body-apply-force-to-center body-apply-torque body-clear-forces body-apply-linear-impulse
  body-apply-linear-impulse-to-center body-apply-angular-impulse body-get-mass
  body-get-rotational-inertia body-get-local-center body-get-world-center body-set-mass-data
  body-get-mass-data body-update-mass-from-shapes body-set-linear-damping body-get-linear-damping
  body-set-angular-damping body-get-angular-damping body-set-gravity-scale body-get-gravity-scale
  body-is-awake body-set-awake body-wake-touching body-enable-sleeping body-is-sleeping-enabled
  body-set-sleep-threshold body-get-sleep-threshold body-set-safety-factor body-get-safety-factor
  body-is-enabled body-disable body-enable body-set-fixed-rotation body-is-fixed-rotation
  body-set-bullet body-is-bullet body-enable-contact-recycling body-is-contact-recycling-enabled
  body-enable-contact-events body-enable-hit-events body-get-world body-get-shape-count
  body-get-shapes body-get-joint-count body-get-joints body-get-contact-capacity
  body-get-contact-data body-compute-bounds body-get-min-extent body-get-max-extent
  body-get-max-extent-from-origin

  ;; ---------------------------------------------------------------- shape
  ;; B2_DEFAULT_CATEGORY_BITS
  +default-category-bits+
  ;; B2_DEFAULT_MASK_BITS
  +default-mask-bits+
  ;; b2Filter
  filter filter-p default-filter filter-category-bits filter-mask-bits
  filter-group-index copy-filter-into
  ;; b2QueryFilter
  query-filter query-filter-p default-query-filter query-filter-category-bits
  query-filter-mask-bits copy-query-filter-into
  ;; b2ShapeType
  shape-type +circle-shape+ +capsule-shape+ +segment-shape+ +polygon-shape+ +chain-segment-shape+
  +shape-type-count+
  ;; b2SurfaceMaterial
  surface-material surface-material-p default-surface-material
  surface-material-friction surface-material-restitution surface-material-rolling-resistance
  surface-material-tangent-speed surface-material-user-material-id surface-material-custom-color
  copy-surface-material-into
  ;; b2ShapeDef
  shape-def shape-def-p default-shape-def shape-def-user-data shape-def-material shape-def-density
  shape-def-filter shape-def-enable-custom-filtering shape-def-is-sensor
  shape-def-enable-sensor-events shape-def-enable-contact-events shape-def-enable-hit-events
  shape-def-enable-pre-solve-events shape-def-invoke-contact-creation shape-def-update-body-mass
  ;; functions
  create-circle-shape create-segment-shape create-chain-segment-shape create-capsule-shape
  create-polygon-shape destroy-shape shape-is-valid shape-get-type shape-get-body shape-get-world
  shape-is-sensor shape-set-user-data shape-get-user-data shape-set-density shape-get-density
  shape-set-friction shape-get-friction shape-set-restitution shape-get-restitution
  shape-set-user-material shape-get-user-material shape-set-surface-material
  shape-get-surface-material shape-get-filter shape-set-filter shape-set-sensor-events-enabled
  shape-are-sensor-events-enabled shape-set-contact-events-enabled shape-are-contact-events-enabled
  shape-set-pre-solve-events-enabled shape-are-pre-solve-events-enabled shape-set-hit-events-enabled
  shape-are-hit-events-enabled shape-test-point shape-cast-ray shape-get-circle shape-get-segment
  shape-get-chain-segment shape-get-capsule shape-get-polygon shape-set-circle shape-set-capsule
  shape-set-segment shape-set-polygon shape-set-chain-segment shape-get-parent-chain
  shape-get-contact-capacity shape-get-contact-data shape-get-sensor-capacity
  shape-get-sensor-data shape-get-bounds shape-compute-mass-data shape-get-closest-point
  shape-apply-wind shape-apply-buoyancy

  ;; ---------------------------------------------------------------- chain
  ;; b2ChainDef
  chain-def chain-def-p default-chain-def chain-def-user-data chain-def-points
  chain-def-point-count chain-def-ghost1 chain-def-ghost2 chain-def-materials
  chain-def-material-count chain-def-filter chain-def-is-loop chain-def-enable-sensor-events
  ;; functions
  create-chain destroy-chain chain-get-world chain-get-segment-count chain-get-segments
  chain-set-all-surface-materials chain-set-surface-material chain-get-surface-material
  chain-is-valid

  ;; ---------------------------------------------------------------- contact
  ;; b2ContactData
  contact-data make-contact-data contact-data-p contact-data-contact-id contact-data-shape-id-a
  contact-data-shape-id-b contact-data-manifold
  ;; functions
  contact-is-valid contact-get-data

  ;; ---------------------------------------------------------------- joint
  ;; b2JointType (keywords)
  joint-type
  ;; b2JointDef
  joint-def joint-def-p joint-def-user-data joint-def-body-id-a joint-def-body-id-b
  joint-def-local-frame-a joint-def-local-frame-b joint-def-force-threshold
  joint-def-torque-threshold joint-def-constraint-hertz joint-def-constraint-damping-ratio
  joint-def-draw-scale joint-def-collide-connected
  ;; functions
  destroy-joint joint-is-valid joint-get-type joint-get-body-a joint-get-body-b joint-get-world
  joint-set-local-frame-a joint-get-local-frame-a joint-set-local-frame-b joint-get-local-frame-b
  joint-set-collide-connected joint-get-collide-connected joint-set-user-data joint-get-user-data
  joint-wake-bodies joint-get-constraint-force joint-get-constraint-torque
  joint-get-linear-separation joint-get-angular-separation joint-set-constraint-tuning
  joint-get-constraint-tuning joint-set-force-threshold joint-get-force-threshold
  joint-set-torque-threshold joint-get-torque-threshold

  ;; ---------------------------------------------------------------- distance joint
  ;; b2DistanceJointDef
  distance-joint-def distance-joint-def-p default-distance-joint-def distance-joint-def-length
  distance-joint-def-enable-spring distance-joint-def-lower-spring-force
  distance-joint-def-upper-spring-force distance-joint-def-hertz distance-joint-def-damping-ratio
  distance-joint-def-enable-limit distance-joint-def-min-length distance-joint-def-max-length
  distance-joint-def-enable-motor distance-joint-def-max-motor-force
  distance-joint-def-motor-speed
  ;; functions
  create-distance-joint distance-joint-set-rest-length distance-joint-get-rest-length
  distance-joint-set-spring-enabled distance-joint-is-spring-enabled
  distance-joint-set-spring-force-range distance-joint-get-spring-force-range
  distance-joint-set-spring-hertz distance-joint-set-spring-damping-ratio
  distance-joint-get-spring-hertz distance-joint-get-spring-damping-ratio
  distance-joint-get-spring-force distance-joint-set-limit-enabled distance-joint-is-limit-enabled
  distance-joint-set-limits distance-joint-get-lower-limit distance-joint-get-upper-limit
  distance-joint-get-current-length distance-joint-set-motor-enabled distance-joint-is-motor-enabled
  distance-joint-set-target-motor-speed distance-joint-get-target-motor-speed
  distance-joint-set-max-motor-force distance-joint-get-max-motor-force
  distance-joint-get-current-motor-force

  ;; ---------------------------------------------------------------- filter joint
  ;; b2FilterJointDef
  filter-joint-def filter-joint-def-p default-filter-joint-def
  ;; functions
  create-filter-joint

  ;; ---------------------------------------------------------------- motor joint
  ;; b2MotorJointDef
  motor-joint-def motor-joint-def-p default-motor-joint-def motor-joint-def-linear-velocity
  motor-joint-def-max-velocity-force motor-joint-def-angular-velocity
  motor-joint-def-max-velocity-torque motor-joint-def-linear-hertz
  motor-joint-def-linear-damping-ratio motor-joint-def-max-spring-force
  motor-joint-def-angular-hertz motor-joint-def-angular-damping-ratio
  motor-joint-def-max-spring-torque
  ;; functions
  create-motor-joint motor-joint-set-linear-velocity motor-joint-get-linear-velocity
  motor-joint-set-angular-velocity motor-joint-get-angular-velocity
  motor-joint-set-max-velocity-force motor-joint-get-max-velocity-force
  motor-joint-set-max-velocity-torque motor-joint-get-max-velocity-torque
  motor-joint-set-linear-hertz motor-joint-get-linear-hertz motor-joint-set-linear-damping-ratio
  motor-joint-get-linear-damping-ratio motor-joint-set-angular-hertz motor-joint-get-angular-hertz
  motor-joint-set-angular-damping-ratio motor-joint-get-angular-damping-ratio
  motor-joint-set-max-spring-force motor-joint-get-max-spring-force
  motor-joint-set-max-spring-torque motor-joint-get-max-spring-torque

  ;; ---------------------------------------------------------------- mover joint
  ;; b2MoverJointDef
  mover-joint-def mover-joint-def-p default-mover-joint-def mover-joint-def-linear-velocity
  mover-joint-def-max-velocity-force
  ;; functions
  create-mover-joint mover-joint-set-linear-velocity mover-joint-get-linear-velocity
  mover-joint-set-max-velocity-force mover-joint-get-max-velocity-force

  ;; ---------------------------------------------------------------- pogo joint
  ;; b2PogoJointDef
  pogo-joint-def pogo-joint-def-p default-pogo-joint-def pogo-joint-def-normal
  pogo-joint-def-hertz pogo-joint-def-damping-ratio pogo-joint-def-rest-length
  pogo-joint-def-max-tension-force pogo-joint-def-max-compression-force pogo-joint-def-impulse
  pogo-joint-def-velocity
  ;; functions
  create-pogo-joint pogo-joint-set-rest-length pogo-joint-get-rest-length
  pogo-joint-set-spring-hertz pogo-joint-get-spring-hertz pogo-joint-set-spring-damping-ratio
  pogo-joint-get-spring-damping-ratio pogo-joint-get-current-length pogo-joint-get-current-speed
  pogo-joint-get-impulse

  ;; ---------------------------------------------------------------- prismatic joint
  ;; b2PrismaticJointDef
  prismatic-joint-def prismatic-joint-def-p default-prismatic-joint-def
  prismatic-joint-def-enable-spring prismatic-joint-def-hertz prismatic-joint-def-damping-ratio
  prismatic-joint-def-target-translation prismatic-joint-def-enable-limit
  prismatic-joint-def-lower-translation prismatic-joint-def-upper-translation
  prismatic-joint-def-enable-motor prismatic-joint-def-max-motor-force
  prismatic-joint-def-motor-speed
  ;; functions
  create-prismatic-joint prismatic-joint-set-spring-enabled prismatic-joint-is-spring-enabled
  prismatic-joint-set-spring-hertz prismatic-joint-get-spring-hertz
  prismatic-joint-set-spring-damping-ratio prismatic-joint-get-spring-damping-ratio
  prismatic-joint-set-target-translation prismatic-joint-get-target-translation
  prismatic-joint-set-limit-enabled prismatic-joint-is-limit-enabled prismatic-joint-get-lower-limit
  prismatic-joint-get-upper-limit prismatic-joint-set-limits prismatic-joint-set-motor-enabled
  prismatic-joint-is-motor-enabled prismatic-joint-set-target-motor-speed
  prismatic-joint-get-target-motor-speed prismatic-joint-set-max-motor-force
  prismatic-joint-get-max-motor-force prismatic-joint-get-current-translation
  prismatic-joint-get-current-speed prismatic-joint-get-current-motor-force

  ;; ---------------------------------------------------------------- revolute joint
  ;; b2RevoluteJointDef
  revolute-joint-def revolute-joint-def-p default-revolute-joint-def
  revolute-joint-def-target-angle revolute-joint-def-enable-spring revolute-joint-def-hertz
  revolute-joint-def-damping-ratio revolute-joint-def-max-spring-torque
  revolute-joint-def-enable-limit revolute-joint-def-lower-angle revolute-joint-def-upper-angle
  revolute-joint-def-enable-motor revolute-joint-def-max-motor-torque
  revolute-joint-def-motor-speed
  ;; functions
  create-revolute-joint revolute-joint-set-spring-enabled revolute-joint-is-spring-enabled
  revolute-joint-set-spring-hertz revolute-joint-get-spring-hertz
  revolute-joint-set-spring-damping-ratio revolute-joint-get-spring-damping-ratio
  revolute-joint-set-max-spring-torque revolute-joint-get-max-spring-torque
  revolute-joint-set-target-angle revolute-joint-get-target-angle revolute-joint-set-limit-enabled
  revolute-joint-is-limit-enabled revolute-joint-get-lower-limit revolute-joint-get-upper-limit
  revolute-joint-set-limits revolute-joint-set-motor-enabled revolute-joint-is-motor-enabled
  revolute-joint-set-target-motor-speed revolute-joint-get-target-motor-speed
  revolute-joint-set-max-motor-torque revolute-joint-get-max-motor-torque
  revolute-joint-get-current-angle revolute-joint-get-current-speed
  revolute-joint-get-current-motor-torque

  ;; ---------------------------------------------------------------- weld joint
  ;; b2WeldJointDef
  weld-joint-def weld-joint-def-p default-weld-joint-def weld-joint-def-linear-hertz
  weld-joint-def-angular-hertz weld-joint-def-linear-damping-ratio
  weld-joint-def-angular-damping-ratio
  ;; functions
  create-weld-joint weld-joint-set-linear-hertz weld-joint-get-linear-hertz
  weld-joint-set-linear-damping-ratio weld-joint-get-linear-damping-ratio
  weld-joint-set-angular-hertz weld-joint-get-angular-hertz weld-joint-set-angular-damping-ratio
  weld-joint-get-angular-damping-ratio

  ;; ---------------------------------------------------------------- motion lock joint
  ;; b2MotionLockJointDef
  motion-lock-joint-def motion-lock-joint-def-p default-motion-lock-joint-def
  motion-lock-joint-def-lock-linear-x motion-lock-joint-def-lock-linear-y
  ;; functions
  create-motion-lock-joint motion-lock-joint-enable-linear-lock
  motion-lock-joint-is-linear-lock-enabled

  ;; ---------------------------------------------------------------- wheel joint
  ;; b2WheelJointDef
  wheel-joint-def wheel-joint-def-p default-wheel-joint-def wheel-joint-def-enable-spring
  wheel-joint-def-hertz wheel-joint-def-damping-ratio wheel-joint-def-enable-limit
  wheel-joint-def-lower-translation wheel-joint-def-upper-translation wheel-joint-def-enable-motor
  wheel-joint-def-max-motor-torque wheel-joint-def-motor-speed
  ;; functions
  create-wheel-joint wheel-joint-set-spring-enabled wheel-joint-is-spring-enabled
  wheel-joint-set-spring-hertz wheel-joint-get-spring-hertz wheel-joint-set-spring-damping-ratio
  wheel-joint-get-spring-damping-ratio wheel-joint-set-limit-enabled wheel-joint-is-limit-enabled
  wheel-joint-get-lower-limit wheel-joint-get-upper-limit wheel-joint-set-limits
  wheel-joint-set-motor-enabled wheel-joint-is-motor-enabled wheel-joint-set-target-motor-speed
  wheel-joint-get-target-motor-speed wheel-joint-set-max-motor-torque
  wheel-joint-get-max-motor-torque wheel-joint-get-current-motor-torque

  ;; ---------------------------------------------------------------- events
  ;; b2SensorBeginTouchEvent
  sensor-begin-touch-event make-sensor-begin-touch-event sensor-begin-touch-event-p
  sensor-begin-touch-event-sensor-shape-id sensor-begin-touch-event-visitor-shape-id
  copy-sensor-begin-touch-event-into
  ;; b2SensorEndTouchEvent
  sensor-end-touch-event make-sensor-end-touch-event sensor-end-touch-event-p
  sensor-end-touch-event-sensor-shape-id sensor-end-touch-event-visitor-shape-id
  copy-sensor-end-touch-event-into
  ;; b2SensorEvents, b2ContactEvents, b2BodyEvents, b2JointEvents: the world-get-*-events
  ;; functions return the world's event arrays (one value per C array); read them with
  ;; <event>-array-count and <event>-array-ref (the event object, valid until the next step).
  sensor-begin-touch-event-array sensor-begin-touch-event-array-count
  sensor-begin-touch-event-array-ref
  sensor-end-touch-event-array sensor-end-touch-event-array-count sensor-end-touch-event-array-ref
  ;; b2ContactBeginTouchEvent
  contact-begin-touch-event make-contact-begin-touch-event contact-begin-touch-event-p
  contact-begin-touch-event-shape-id-a contact-begin-touch-event-shape-id-b
  contact-begin-touch-event-contact-id copy-contact-begin-touch-event-into
  ;; b2ContactEndTouchEvent
  contact-end-touch-event make-contact-end-touch-event contact-end-touch-event-p
  contact-end-touch-event-shape-id-a contact-end-touch-event-shape-id-b
  contact-end-touch-event-contact-id copy-contact-end-touch-event-into
  ;; b2ContactHitEvent
  contact-hit-event make-contact-hit-event contact-hit-event-p contact-hit-event-shape-id-a
  contact-hit-event-shape-id-b contact-hit-event-contact-id contact-hit-event-point
  contact-hit-event-normal contact-hit-event-approach-speed copy-contact-hit-event-into
  contact-begin-touch-event-array contact-begin-touch-event-array-count
  contact-begin-touch-event-array-ref
  contact-end-touch-event-array contact-end-touch-event-array-count
  contact-end-touch-event-array-ref
  contact-hit-event-array contact-hit-event-array-count contact-hit-event-array-ref
  ;; b2BodyMoveEvent
  body-move-event make-body-move-event body-move-event-p body-move-event-user-data
  body-move-event-transform body-move-event-body-id body-move-event-fell-asleep
  copy-body-move-event-into
  body-move-event-array body-move-event-array-count body-move-event-array-ref
  ;; b2JointEvent
  joint-event make-joint-event joint-event-p joint-event-joint-id joint-event-user-data
  copy-joint-event-into
  joint-event-array joint-event-array-count joint-event-array-ref

  ;; ---------------------------------------------------------------- geometry (collision.h)
  ;; B2_MAX_POLYGON_VERTICES
  +max-polygon-vertices+
  ;; b2RayCastInput
  ray-cast-input make-ray-cast-input ray-cast-input-p ray-cast-input-origin
  ray-cast-input-translation ray-cast-input-max-fraction
  ;; b2ShapeProxy
  shape-proxy make-shape-proxy shape-proxy-p shape-proxy-points shape-proxy-count
  shape-proxy-radius
  ;; b2ShapeCastInput
  shape-cast-input make-shape-cast-input shape-cast-input-p shape-cast-input-proxy
  shape-cast-input-translation shape-cast-input-max-fraction shape-cast-input-can-encroach
  ;; b2CastOutput
  cast-output make-cast-output cast-output-p cast-output-normal cast-output-point
  cast-output-fraction cast-output-iterations cast-output-hit
  ;; b2WorldCastOutput
  world-cast-output make-world-cast-output world-cast-output-p world-cast-output-normal
  world-cast-output-point world-cast-output-fraction world-cast-output-iterations
  world-cast-output-hit
  ;; b2MassData
  mass-data make-mass-data mass-data-p mass-data-mass mass-data-center
  mass-data-rotational-inertia
  ;; b2Circle
  circle make-circle circle-p circle-center circle-radius copy-circle-into
  ;; b2Capsule
  capsule make-capsule capsule-p capsule-center1 capsule-center2 capsule-radius copy-capsule-into
  ;; b2Polygon
  polygon make-polygon polygon-p polygon-vertices polygon-normals polygon-centroid polygon-radius
  polygon-count copy-polygon-into
  ;; b2Segment
  segment make-segment segment-p segment-point1 segment-point2 copy-segment-into
  ;; b2ChainSegment
  ;; (segment is inline: point1 point2)
  chain-segment make-chain-segment chain-segment-p chain-segment-ghost1 chain-segment-point1
  chain-segment-point2 chain-segment-ghost2 chain-segment-chain-id copy-chain-segment-into
  ;; b2Hull
  hull make-hull hull-p hull-points hull-count
  ;; b2ChainStatus (keywords)
  chain-status
  ;; b2ChainData
  chain-data make-chain-data chain-data-p chain-data-points chain-data-count
  ;; b2ChainResult
  chain-result make-chain-result chain-result-p chain-result-chains chain-result-chain-count
  chain-result-status
  ;; functions
  valid-ray-p make-polygon-from-hull make-offset-polygon make-offset-rounded-polygon make-square
  make-box make-rounded-box make-offset-box make-offset-rounded-box transform-polygon
  compute-circle-mass compute-capsule-mass compute-polygon-mass compute-circle-bounds
  compute-capsule-bounds compute-polygon-bounds compute-segment-bounds point-in-circle
  point-in-capsule point-in-polygon cast-ray-circle cast-ray-capsule cast-ray-segment
  cast-ray-polygon cast-shape-circle cast-shape-capsule cast-shape-segment cast-shape-polygon
  compute-hull validate-hull compute-chains free-chains

  ;; ---------------------------------------------------------------- distance (collision.h)
  ;; b2SegmentDistanceResult
  segment-distance-result make-segment-distance-result segment-distance-result-p
  segment-distance-result-closest1 segment-distance-result-closest2
  segment-distance-result-fraction1 segment-distance-result-fraction2
  segment-distance-result-distance-squared
  ;; b2SimplexCache
  simplex-cache make-simplex-cache simplex-cache-p simplex-cache-count simplex-cache-index-a
  simplex-cache-index-b copy-simplex-cache-into
  ;; b2DistanceInput
  distance-input make-distance-input distance-input-p distance-input-proxy-a
  distance-input-proxy-b distance-input-transform distance-input-use-radii
  ;; b2DistanceOutput
  distance-output make-distance-output distance-output-p distance-output-point-a
  distance-output-point-b distance-output-normal distance-output-distance
  distance-output-iterations distance-output-simplex-count
  ;; b2SimplexVertex
  simplex-vertex make-simplex-vertex simplex-vertex-p simplex-vertex-wa simplex-vertex-wb
  simplex-vertex-w simplex-vertex-a
  simplex-vertex-index-a simplex-vertex-index-b
  ;; b2Simplex
  simplex make-simplex simplex-p simplex-v1 simplex-v2 simplex-v3 simplex-count
  ;; b2ShapeCastPairInput
  shape-cast-pair-input make-shape-cast-pair-input shape-cast-pair-input-p
  shape-cast-pair-input-proxy-a shape-cast-pair-input-proxy-b shape-cast-pair-input-transform
  shape-cast-pair-input-translation-b shape-cast-pair-input-max-fraction
  shape-cast-pair-input-can-encroach
  ;; b2Sweep
  sweep make-sweep sweep-p sweep-local-center sweep-c1 sweep-c2 sweep-q1 sweep-q2
  ;; b2TOIInput
  toi-input make-toi-input toi-input-p toi-input-proxy-a toi-input-proxy-b toi-input-sweep-a
  toi-input-sweep-b toi-input-max-fraction
  ;; b2TOIState (keywords)
  toi-state
  ;; b2TOIOutput
  toi-output make-toi-output toi-output-p toi-output-state toi-output-point toi-output-normal
  toi-output-fraction
  ;; functions
  compute-segment-distance shape-distance shape-cast make-proxy make-offset-proxy
  get-sweep-transform time-of-impact

  ;; ---------------------------------------------------------------- collision (collision.h)
  ;; b2ManifoldPoint
  manifold-point make-manifold-point manifold-point-p manifold-point-anchor-a
  manifold-point-anchor-b manifold-point-separation manifold-point-normal-impulse
  manifold-point-tangent-impulse manifold-point-total-normal-impulse
  manifold-point-normal-velocity manifold-point-base-separation manifold-point-id
  manifold-point-persisted copy-manifold-point-into
  ;; b2Manifold (points[0], points[1] are point1, point2)
  manifold make-manifold manifold-p manifold-normal manifold-rolling-impulse manifold-point1
  manifold-point2 manifold-point-count
  copy-manifold-into
  ;; b2LocalManifoldPoint
  local-manifold-point make-local-manifold-point local-manifold-point-p local-manifold-point-point
  local-manifold-point-separation local-manifold-point-id
  ;; b2LocalManifold (points[0], points[1] are point1, point2)
  local-manifold make-local-manifold local-manifold-p local-manifold-normal local-manifold-point1
  local-manifold-point2 local-manifold-point-count
  ;; functions
  collide-circles collide-capsule-and-circle collide-segment-and-circle collide-polygon-and-circle
  collide-capsules collide-segment-and-capsule collide-polygon-and-capsule collide-polygons
  collide-segment-and-polygon collide-chain-segment-and-circle collide-chain-segment-and-capsule
  collide-chain-segment-and-polygon

  ;; ---------------------------------------------------------------- dynamic tree (collision.h)
  ;; b2TreeStats: returned as two values (node visits, leaf visits)
  ;; b2BoxCastInput
  box-cast-input make-box-cast-input box-cast-input-p box-cast-input-box
  box-cast-input-translation box-cast-input-max-fraction
  ;; functions
  create-dynamic-tree destroy-dynamic-tree create-tree-proxy destroy-tree-proxy
  dynamic-tree-move-proxy dynamic-tree-set-category-bits dynamic-tree-get-category-bits
  dynamic-tree-overlap-aabb dynamic-tree-overlap-aabb-all dynamic-tree-cast-ray
  dynamic-tree-cast-box dynamic-tree-get-height dynamic-tree-get-area-ratio
  dynamic-tree-get-root-bounds dynamic-tree-get-proxy-count dynamic-tree-get-byte-count
  dynamic-tree-get-user-data dynamic-tree-get-proxy-bounds dynamic-tree-validate

  ;; ---------------------------------------------------------------- character mover (collision.h)
  ;; b2PlaneResultCallbackFcn
  plane-result-callback
  ;; b2PlaneResult
  plane-result make-plane-result plane-result-p plane-result-plane plane-result-point
  plane-result-hit copy-plane-result-into
  ;; b2CollisionPlane
  collision-plane make-collision-plane collision-plane-p collision-plane-plane
  collision-plane-push-limit collision-plane-push collision-plane-clip-velocity
  copy-collision-plane-into
  ;; b2PlaneSolverResult: returned as three values (delta x, delta y, iteration count)
  ;; functions
  solve-planes clip-vector

  ;; ---------------------------------------------------------------- debug draw
  ;; b2HexColor
  hex-color +color-alice-blue+ +color-antique-white+ +color-aqua+ +color-aquamarine+ +color-azure+
  +color-beige+ +color-bisque+ +color-black+ +color-blanched-almond+ +color-blue+
  +color-blue-violet+ +color-brown+ +color-burlywood+ +color-cadet-blue+ +color-chartreuse+
  +color-chocolate+ +color-coral+ +color-cornflower-blue+ +color-cornsilk+ +color-crimson+
  +color-cyan+ +color-dark-blue+ +color-dark-cyan+ +color-dark-golden-rod+ +color-dark-gray+
  +color-dark-green+ +color-dark-khaki+ +color-dark-magenta+ +color-dark-olive-green+
  +color-dark-orange+ +color-dark-orchid+ +color-dark-red+ +color-dark-salmon+
  +color-dark-sea-green+ +color-dark-slate-blue+ +color-dark-slate-gray+ +color-dark-turquoise+
  +color-dark-violet+ +color-deep-pink+ +color-deep-sky-blue+ +color-dim-gray+ +color-dodger-blue+
  +color-fire-brick+ +color-floral-white+ +color-forest-green+ +color-fuchsia+ +color-gainsboro+
  +color-ghost-white+ +color-gold+ +color-golden-rod+ +color-gray+ +color-green+
  +color-green-yellow+ +color-honey-dew+ +color-hot-pink+ +color-indian-red+ +color-indigo+
  +color-ivory+ +color-khaki+ +color-lavender+ +color-lavender-blush+ +color-lawn-green+
  +color-lemon-chiffon+ +color-light-blue+ +color-light-coral+ +color-light-cyan+
  +color-light-golden-rod-yellow+ +color-light-gray+ +color-light-green+ +color-light-pink+
  +color-light-salmon+ +color-light-sea-green+ +color-light-sky-blue+ +color-light-slate-gray+
  +color-light-steel-blue+ +color-light-yellow+ +color-lime+ +color-lime-green+ +color-linen+
  +color-magenta+ +color-maroon+ +color-medium-aqua-marine+ +color-medium-blue+
  +color-medium-orchid+ +color-medium-purple+ +color-medium-sea-green+ +color-medium-slate-blue+
  +color-medium-spring-green+ +color-medium-turquoise+ +color-medium-violet-red+
  +color-midnight-blue+ +color-mint-cream+ +color-misty-rose+ +color-moccasin+
  +color-navajo-white+ +color-navy+ +color-old-lace+ +color-olive+ +color-olive-drab+
  +color-orange+ +color-orange-red+ +color-orchid+ +color-pale-golden-rod+ +color-pale-green+
  +color-pale-turquoise+ +color-pale-violet-red+ +color-papaya-whip+ +color-peach-puff+
  +color-peru+ +color-pink+ +color-plum+ +color-powder-blue+ +color-purple+ +color-rebecca-purple+
  +color-red+ +color-rosy-brown+ +color-royal-blue+ +color-saddle-brown+ +color-salmon+
  +color-sandy-brown+ +color-sea-green+ +color-sea-shell+ +color-sienna+ +color-silver+
  +color-sky-blue+ +color-slate-blue+ +color-slate-gray+ +color-snow+ +color-spring-green+
  +color-steel-blue+ +color-tan+ +color-teal+ +color-thistle+ +color-tomato+ +color-turquoise+
  +color-violet+ +color-wheat+ +color-white+ +color-white-smoke+ +color-yellow+
  +color-yellow-green+ +color-box2d-red+ +color-box2d-blue+ +color-box2d-green+
  +color-box2d-yellow+
  ;; b2DebugDraw
  ;; (callbacks: see src/debug-draw.lisp; world positions arrive in a DEBUG-DRAW-POS array)
  debug-draw debug-draw-p default-debug-draw debug-draw-pos debug-draw-draw-polygon-fcn
  debug-draw-draw-solid-polygon-fcn debug-draw-draw-circle-fcn debug-draw-draw-solid-circle-fcn
  debug-draw-draw-solid-capsule-fcn debug-draw-draw-line-fcn debug-draw-draw-transform-fcn
  debug-draw-draw-point-fcn debug-draw-draw-string-fcn debug-draw-draw-bounds-fcn
  debug-draw-drawing-bounds
  debug-draw-force-scale debug-draw-joint-scale debug-draw-draw-contacts debug-draw-draw-anchor-a
  debug-draw-draw-shapes debug-draw-draw-chain-normals debug-draw-draw-joints
  debug-draw-draw-joint-extras debug-draw-draw-bounds debug-draw-draw-mass
  debug-draw-draw-body-names debug-draw-draw-graph-colors debug-draw-draw-contact-features
  debug-draw-draw-contact-normals debug-draw-draw-contact-forces debug-draw-draw-friction-forces
  debug-draw-draw-islands
  ;; functions
  get-graph-color

  ;; ---------------------------------------------------------------- port-specific
  ;; b2Vec2 points[8] of b2Polygon, b2Hull, b2ShapeProxy: flat single-float arrays
  ;; (x0 y0 x1 y1 ...), read with loom-math's V2-AREF
  point-array make-point-array
  ;; The width of the wide contact solver, 4 (SSE2) or 8 (AVX2), for all worlds
  ;; made afterwards (box2d picks it at compile time)
  get-simd-width set-simd-width)
