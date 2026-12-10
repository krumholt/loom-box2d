;;;; world-types.lisp -- every internal struct and constant of box2d's world:
;;;;   core.h body.h shape.h contact.h joint.h solver_set.h island.h
;;;;   constraint_graph.h broad_phase.h sensor.h solver.h contact_solver.h
;;;;   contact_solver_wide.inl (the wide constraint layout) physics_world.h task.h
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; DATA-MODEL.md is the contract for this file: storage choice per struct, how
;;;; to move elements between arrays, which arrays are parallel, index rules.
;;;; Summary of the storage choices:
;;;;
;;;;   b2BodyState            flat single-float array, 8 floats per body (loom-math's
;;;;                          body-state layout), BODY-STATE-ARRAY
;;;;   b2ContactConstraintWide  AoSoA single-float blocks (35 fields x lanes) plus an
;;;;                          int32 array of body indices (2 x lanes per block)
;;;;   b2ContactLink, b2JointLink, b2Visitor, b2SensorHit
;;;;                          flat int32 records (DEFINE-FLAT-RECORD)
;;;;   everything else        DEFVSTRUCT objects (floats unboxed inline) in object
;;;;                          arrays with by-value copiers (containers.lisp rules)
;;;;
;;;; Not ported (see DATA-MODEL.md): b2Stack (arena allocator: per-step scratch is
;;;; kept in persistent arrays of the step context instead), b2Profile and the
;;;; tick fields, recording, the internal scheduler and semaphores, the debug draw
;;;; bit sets, cache-line padding.

(in-package #:loom-box2d/internal)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(define-flat-record define-resetter
            ;; solver sets
            +static-set+ +disabled-set+ +awake-set+ +first-sleeping-set+
            ;; body flags
            +fixed-rotation+ +is-fast+ +is-bullet+ +is-speed-capped+ +had-time-of-impact+
            +allow-fast-rotation+ +enlarge-bullet-bounds+ +dynamic-flag+ +dirty-mass+
            +enable-sleep+ +body-enable-contact-recycling+ +body-transient-flags+
            ;; contact flags
            +contact-touching-flag+ +contact-hit-event-flag+ +contact-enable-contact-events+
            +contact-recycle-flag+ +sim-touching-flag+ +sim-disjoint+ +sim-started-touching+
            +sim-stopped-touching+ +sim-enable-hit-event+ +sim-enable-pre-solve-events+
            +sim-relative-transform-valid+ +sim-had-time-of-impact+ +sim-chain-segment+
            ;; graph, broad-phase, solver
            +overflow-index+ +dynamic-color-count+ +cross-seed-count+ +step-task-capacity+
            proxy-type proxy-id make-proxy-key
            toi-rigid-separation toi-rigid-separation-limit
            +stage-prepare-joints+ +stage-prepare-contacts+ +stage-integrate-velocities+
            +stage-warm-start+ +stage-solve+ +stage-integrate-positions+ +stage-relax+
            +stage-restitution+ +stage-store-impulses+
            +body-block+ +joint-block+ +contact-block+ +graph-joint-block+ +graph-contact-block+
            step-phase
            ;; body state
            +body-state-stride+ body-state-layout
            body-state-values body-state-linear-velocity body-state-angular-velocity
            body-state-flags body-state-delta-position body-state-delta-rotation
            identity-body-state
            ;; helpers
            encode-body-sim-index static-sim-index-p decode-awake-index sleep-body-sim-index
            make-relative-sweep get-shape-radius should-query-collide
            mix-friction mix-restitution softness make-soft
            shape-circle shape-capsule shape-polygon shape-segment shape-chain-segment
            set-shape-geometry
            contact-edge-body-id contact-edge-prev-key contact-edge-next-key
            joint-edge-body-id joint-edge-prev-key joint-edge-next-key
            contact-constraint-point-ref graph-color broad-phase-tree
            ;; joint sims
            joint-sim-distance-joint joint-sim-motor-joint joint-sim-mover-joint
            joint-sim-motion-lock-joint joint-sim-pogo-joint joint-sim-revolute-joint
            joint-sim-prismatic-joint joint-sim-weld-joint joint-sim-wheel-joint
            reset-joint-sim
            ;; copiers and resetters
            copy-manifold-point-into copy-manifold-into copy-simplex-cache-into
            copy-circle-into copy-capsule-into copy-polygon-into copy-segment-into
            copy-chain-segment-into
            copy-body-into copy-body-sim-into copy-shape-into copy-chain-shape-into
            copy-contact-into copy-contact-sim-into copy-joint-into copy-joint-sim-into
            copy-island-into copy-solver-set-into copy-sensor-into copy-task-context-into
            copy-sensor-task-context-into copy-contact-constraint-point-into
            copy-contact-constraint-into copy-solver-block-into copy-solver-stage-into
            copy-distance-joint-into copy-motor-joint-into copy-mover-joint-into
            copy-pogo-joint-into copy-prismatic-joint-into copy-revolute-joint-into
            copy-weld-joint-into copy-wheel-joint-into copy-motion-lock-joint-into
            reset-manifold reset-body-sim reset-solver-set reset-island
            reset-distance-joint reset-motor-joint reset-mover-joint reset-pogo-joint
            reset-prismatic-joint reset-revolute-joint reset-weld-joint reset-wheel-joint
            reset-motion-lock-joint
            ;; wide contact constraints
            +wide-contact-field-count+ +wide-contact-base+ wide-contact-field-index
            wide-contact-block-base wide-contact-index-a wide-contact-index-b wcref wcv2-ref
            ensure-wide-contact-capacity clear-wide-contact-block
            ;; worlds
            *worlds*)))

(declaim #.*optimize-default*)

;;; ======================================================================
;;; Definition helpers

(eval-when (:compile-toplevel :load-toplevel :execute)
  (defun %flat-reads (array index n)
    (loop for k below n collect (if (zerop k) `(aref ,array ,index) `(aref ,array (+ ,index ,k))))))

(defmacro define-flat-record (name (&rest fields) &key (field-accessors t) documentation)
  "A record of FIELDS stored flat, N = (length FIELDS) consecutive elements of
a specialised vector (int32 for the int records, single-float for body states),
so that (define-array-type NAME-array :element-type ... :value-type NAME) makes
a growable array of them (push, remove-swap ... copy N elements). Defines:
  NAME                   a loom-math value type (VLET* ((r NAME) ...)), fields FIELDS
  (NAME-ref data k)      the N values from element index K, SETF-able
  (NAME-aref data i)     the N values of record I, SETF-able
  (NAME-FIELD data i)    one field of record I, SETF-able (unless FIELD-ACCESSORS is NIL)
DATA is the raw vector, e.g. (contact-link-array-data a). All exported."
  (let* ((n (length fields))
         (ref (intern (format nil "~a-REF" name)))
         (aref (intern (format nil "~a-AREF" name)))
         (accessors (when field-accessors
                      (loop for f in fields collect (intern (format nil "~a-~a" name f))))))
    `(progn
       (define-value-type ,name ,fields)
       (eval-when (:compile-toplevel :load-toplevel :execute)
         (export '(,name ,ref ,aref ,@accessors)))
       (defmacro ,ref (data index)
         ,(format nil "The ~d fields of a ~(~a~) stored from element index INDEX. SETF-able." n name)
         (let ((a (gensym "A")) (i (gensym "I")))
           (list '%seq (list (list a data) (list i index))
                 (cons 'values (%flat-reads a i ,n)))))
       (define-setf-expander ,ref (data index)
         (let ((a (gensym "A")) (i (gensym "I")) (vs (loop repeat ,n collect (gensym "V"))))
           (values (list a i) (list data index) vs
                   (list 'progn (cons 'setf (mapcan #'list (%flat-reads a i ,n) vs))
                         (cons 'values vs))
                   (list ',ref a i))))
       (defmacro ,aref (data index)
         ,(or documentation (format nil "Record INDEX (~d elements each) of DATA. SETF-able." n))
         (list ',ref data (list '* ,n index)))
       (define-setf-expander ,aref (data index &environment env)
         (get-setf-expansion (list ',ref data (list '* ,n index)) env))
       ,@(loop for accessor in accessors for k from 0
               collect `(defmacro ,accessor (data index)
                          ,(format nil "Field ~(~a~) of record INDEX of DATA. SETF-able."
                                   (nth k fields))
                          (list 'aref data (list '+ (list '* ,n index) ,k))))
       ',name)))

(eval-when (:compile-toplevel :load-toplevel :execute)
  (defun %zero-form (dsd)
    "A form giving the C zero value of the slot DSD, or NIL if there is none."
    (let ((type (sb-ext:typexpand (sb-kernel:dsd-type dsd))))
      (cond ((subtypep type 'single-float) 0f0)
            ((subtypep type 'double-float) 0d0)
            ((and (subtypep type 'integer) (typep 0 type)) 0)
            ((typep nil type) nil)
            (t :none)))))

(defmacro define-resetter (name type &rest overrides)
  "Define (NAME object) -> OBJECT: C's `*object = (T){0}` for a struct stored by
value, in place. Float slots become 0.0, integer slots 0, boolean and
(or null ...) slots NIL, fixed-size numeric array slots are filled with zeros.
Any other slot (an owned sub-object, a keyword type) must appear in OVERRIDES
as (SLOT FORM) -- FORM is evaluated with OBJECT bound -- or (SLOT :keep)."
  (let ((dd (sb-kernel:find-defstruct-description type)))
    `(progn
       (defun ,name (object)
         ,(format nil "*object = (~(~a~)){0}, in place (owned sub-objects: see the source)." type)
         (declare (type ,type object))
         ,@(loop for dsd in (sb-kernel:dd-slots dd)
                 for accessor = (sb-kernel:dsd-accessor-name dsd)
                 for override = (find (sb-kernel:dsd-name dsd) overrides
                                      :key #'first :test #'string=)
                 for zero = (%zero-form dsd)
                 for type = (sb-kernel:dsd-type dsd)
                 collect (cond ((and override (eq (second override) :keep)) nil)
                               (override `(setf (,accessor object) ,(second override)))
                               ((%fixed-numeric-array-type-p type)
                                (let ((et (second (sb-ext:typexpand type))))
                                  `(fill (,accessor object) ,(coerce 0 et))))
                               ((eq zero :none)
                                (error "DEFINE-RESETTER ~s: slot ~a of type ~s needs an override"
                                       name (sb-kernel:dsd-name dsd) type))
                               (t `(setf (,accessor object) ,zero))))
         object))))

(defmacro %define-edge-accessors (struct)
  "STRUCT-edge-body-id / -prev-key / -next-key (object edge-index), SETF-able:
b2ContactEdge / b2JointEdge edges[2] stored as an int32[6] slot EDGES."
  `(progn
     ,@(loop for field in '("BODY-ID" "PREV-KEY" "NEXT-KEY")
             for k from 0
             for name = (intern (format nil "~a-EDGE-~a" struct field))
             for edges = (intern (format nil "~a-EDGES" struct))
             append `((declaim (inline ,name (setf ,name)))
                      (defun ,name (object edge-index)
                        ,(format nil "~(~a~)->edges[edge-index].~(~a~)" struct field)
                        (declare (type ,struct object) (type (integer 0 1) edge-index))
                        (aref (,edges object) (+ (* 3 edge-index) ,k)))
                      (defun (setf ,name) (value object edge-index)
                        (declare (type ,struct object) (type (integer 0 1) edge-index)
                                 (type i32 value))
                        (setf (aref (,edges object) (+ (* 3 edge-index) ,k)) value))))))

(defmacro %make-edges ()
  `(make-array 6 :element-type 'i32 :initial-element 0))

;;; ======================================================================
;;; Constants and small inline helpers of the headers

;;; solver_set.h: b2SolverSetType (indices into WORLD-SOLVER-SETS)
(defconstant +static-set+ 0 "b2_staticSet")
(defconstant +disabled-set+ 1 "b2_disabledSet")
(defconstant +awake-set+ 2 "b2_awakeSet")
(defconstant +first-sleeping-set+ 3 "b2_firstSleepingSet")

;;; body.h: b2BodyFlags (u32 bit masks, stored in body / body sim / body state flags)
(defconstant +fixed-rotation+ #x00000001 "b2_fixedRotation")
(defconstant +is-fast+ #x00000008 "b2_isFast (body sim only)")
(defconstant +is-bullet+ #x00000010 "b2_isBullet")
(defconstant +is-speed-capped+ #x00000020 "b2_isSpeedCapped")
(defconstant +had-time-of-impact+ #x00000040 "b2_hadTimeOfImpact (body sim only)")
(defconstant +allow-fast-rotation+ #x00000080 "b2_allowFastRotation")
(defconstant +enlarge-bullet-bounds+ #x00000100 "b2_enlargeBulletBounds")
(defconstant +dynamic-flag+ #x00000200 "b2_dynamicFlag: the solver writes back this body (bit 9)")
(defconstant +dirty-mass+ #x00000400 "b2_dirtyMass")
(defconstant +enable-sleep+ #x00000800 "b2_enableSleep")
(defconstant +body-enable-contact-recycling+ #x00001000 "b2_bodyEnableContactRecycling")
(defconstant +body-transient-flags+ (logior +is-speed-capped+ +had-time-of-impact+)
  "b2_bodyTransientFlags")

;;; contact.h: b2ContactFlags (contact flags low bits, contact sim flags high bits)
(defconstant +contact-touching-flag+ #x00000001 "b2_contactTouchingFlag")
(defconstant +contact-hit-event-flag+ #x00000002 "b2_contactHitEventFlag")
(defconstant +contact-enable-contact-events+ #x00000004 "b2_contactEnableContactEvents")
(defconstant +contact-recycle-flag+ #x00000008 "b2_contactRecycleFlag")
(defconstant +sim-touching-flag+ #x00010000 "b2_simTouchingFlag")
(defconstant +sim-disjoint+ #x00020000 "b2_simDisjoint")
(defconstant +sim-started-touching+ #x00040000 "b2_simStartedTouching")
(defconstant +sim-stopped-touching+ #x00080000 "b2_simStoppedTouching")
(defconstant +sim-enable-hit-event+ #x00100000 "b2_simEnableHitEvent")
(defconstant +sim-enable-pre-solve-events+ #x00200000 "b2_simEnablePreSolveEvents")
(defconstant +sim-relative-transform-valid+ #x00400000 "b2_simRelativeTransformValid")
(defconstant +sim-had-time-of-impact+ #x00800000 "b2_simHadTimeOfImpact")
(defconstant +sim-chain-segment+ #x01000000 "b2_simChainSegment")

;;; constraint_graph.h
(defconstant +overflow-index+ (- +graph-color-count+ 1) "B2_OVERFLOW_INDEX")
(defconstant +dynamic-color-count+ (- +graph-color-count+ 4) "B2_DYNAMIC_COLOR_COUNT")

;;; broad_phase.h / broad_phase.c
(defconstant +cross-seed-count+ 64 "B2_CROSS_SEED_COUNT (broad_phase.c)")

(declaim (inline proxy-type proxy-id make-proxy-key))
(defun proxy-type (key)
  "B2_PROXY_TYPE: the body type in the low 2 bits of a proxy key."
  (declare (type i32 key))
  (the body-type (logand key 3)))
(defun proxy-id (key)
  "B2_PROXY_ID: the tree proxy id, key >> 2."
  (declare (type i32 key))
  (ash key -2))
(defun make-proxy-key (id type)
  "B2_PROXY_KEY: (id << 2) | type."
  (declare (type (integer 0 #.(1- (ash 1 29))) id) (type body-type type))
  (logior (ash id 2) type))

;;; contact_solver.h (depend on b2_lengthUnitsPerMeter, so functions like core.lisp's)
(declaim (inline toi-rigid-separation toi-rigid-separation-limit))
(defun toi-rigid-separation () "B2_TOI_RIGID_SEPARATION" (* 0.01f0 (linear-slop)))
(defun toi-rigid-separation-limit () "B2_TOI_RIGID_SEPARATION_LIMIT" (- (linear-slop)))

;;; solver.h
(defconstant +step-task-capacity+ (+ +max-workers+ 2) "B2_STEP_TASK_CAPACITY")

;; b2SolverStageType: packed into the solver's atomic sync bits, so integers
(defconstant +stage-prepare-joints+ 0 "b2_stagePrepareJoints")
(defconstant +stage-prepare-contacts+ 1 "b2_stagePrepareContacts")
(defconstant +stage-integrate-velocities+ 2 "b2_stageIntegrateVelocities")
(defconstant +stage-warm-start+ 3 "b2_stageWarmStart")
(defconstant +stage-solve+ 4 "b2_stageSolve")
(defconstant +stage-integrate-positions+ 5 "b2_stageIntegratePositions")
(defconstant +stage-relax+ 6 "b2_stageRelax")
(defconstant +stage-restitution+ 7 "b2_stageRestitution")
(defconstant +stage-store-impulses+ 8 "b2_stageStoreImpulses")

;; b2SolverBlockType: stored in a uint8 of the block, so integers
(defconstant +body-block+ 0 "b2_bodyBlock")
(defconstant +joint-block+ 1 "b2_jointBlock")
(defconstant +contact-block+ 2 "b2_contactBlock")
(defconstant +graph-joint-block+ 3 "b2_graphJointBlock")
(defconstant +graph-contact-block+ 4 "b2_graphContactBlock")

(deftype step-phase ()
  "b2StepPhase"
  '(member :idle :begin :cross-pairs :self-pairs :collide :solve :finalize :bullets :sensors))

;;; contact.h
(declaim (inline mix-friction mix-restitution))
(defun mix-friction (friction-a friction-b)
  "b2MixFriction: sqrtf(a * b)"
  (declare (type single-float friction-a friction-b))
  (with-arithmetic (:f32) (fsqrt (f* friction-a friction-b))))
(defun mix-restitution (restitution-a restitution-b)
  "b2MixRestitution: b2MaxFloat(a, b)"
  (declare (type single-float restitution-a restitution-b))
  (with-arithmetic (:f32) (max-float restitution-a restitution-b)))

;;; solver.h: b2Softness, a value type (three floats in registers / inline slots)
(define-value-type softness (bias-rate mass-scale impulse-scale))

(defmacro softness (bias-rate mass-scale impulse-scale)
  "Construct a b2Softness: just the three values."
  `(values ,bias-rate ,mass-scale ,impulse-scale))

(declaim (inline make-soft))
(defun make-soft (hertz zeta h)
  "b2MakeSoft: the softness (bias-rate mass-scale impulse-scale) for a spring of
HERTZ and damping ratio ZETA at sub-step H. Run inside WITH-IEEE-ARITHMETIC."
  (declare (type single-float hertz zeta h))
  (with-arithmetic (:f32)
    (if (= hertz 0f0)
        (softness 0f0 0f0 0f0)
        (let* ((omega (f* (f* 2f0 +b2-pi+) hertz))
               (a1 (f+ (f* 2f0 zeta) (f* h omega)))
               (a2 (f* (f* h omega) a1))
               (a3 (f/ 1f0 (f+ 1f0 a2))))
          (softness (f/ omega a1) (f* a2 a3) a3)))))

;;; ======================================================================
;;; Embedded collision structs: copiers and resetters (C stores them by value)

(define-copier copy-manifold-point-into manifold-point)
(define-copier copy-manifold-into manifold
  :deep ((point1 copy-manifold-point-into) (point2 copy-manifold-point-into)))
(define-copier copy-simplex-cache-into simplex-cache)
(define-copier copy-circle-into circle)
(define-copier copy-capsule-into capsule)
(define-copier copy-polygon-into polygon)
(define-copier copy-segment-into segment)
(define-copier copy-chain-segment-into chain-segment)

(define-resetter %reset-manifold-point manifold-point)
(define-resetter reset-manifold manifold
  (point1 (%reset-manifold-point (manifold-point1 object)))
  (point2 (%reset-manifold-point (manifold-point2 object))))

;;; ======================================================================
;;; Bodies (body.h)

(define-b2-struct body
  "b2Body: body organisation, not used by the solver. Lives in WORLD-BODIES at
index ID (the body id pool). (body-id body) is that 0-based index; the public
handle type BODY-ID is a different thing (make-body-id (1+ id) world0 generation).
FLAGS are b2BodyFlags. NAME holds at most B2_NAME_LENGTH characters."
  (user-data nil :type t)
  (set-index 0 :type i32)
  (local-index 0 :type i32)
  (head-contact-key 0 :type i32)
  (contact-count 0 :type i32)
  (head-shape-id 0 :type i32)
  (shape-count 0 :type i32)
  (head-chain-id 0 :type i32)
  (head-joint-key 0 :type i32)
  (joint-count 0 :type i32)
  (island-id 0 :type i32)
  (island-index 0 :type i32)
  (mass 0f0 :type single-float)
  (inertia 0f0 :type single-float)
  (sleep-threshold 0f0 :type single-float)
  (sleep-time 0f0 :type single-float)
  (safety-factor 0f0 :type single-float)
  (body-move-index 0 :type i32)
  (id 0 :type i32)
  (flags 0 :type u32)
  (type 0 :type body-type)
  (generation 0 :type u16)
  (name "" :type simple-string))

(define-copier copy-body-into body)
(define-array-type body-array :element-type body :constructor make-body :copier copy-body-into
  :documentation "b2Array(b2Body): WORLD-BODIES, indexed by body id (sparse, never shrinks)")

;;; b2BodyState: 8 floats per body in a flat single-float array, in loom-math's
;;; body-state order (wide-body.lisp), so WGATHER-BODIES / WSCATTER-BODIES work
;;; on (body-state-array-data states) directly:
;;;     0 vx  1 vy  2 w  3 flags (u32 bits)  4 dpx  5 dpy  6 qc  7 qs
(defconstant +body-state-stride+ 8 "floats per b2BodyState (32 bytes)")

(define-flat-record body-state-layout (vx vy w flags dpx dpy qc qs)
  :field-accessors nil
  :documentation "Body state INDEX of the flat array DATA: the 8 values vx vy w flags dpx dpy qc qs
(FLAGS as float bits). SETF-able. Prefer BODY-STATE-VALUES.")

(define-array-type body-state-array :element-type single-float :value-type body-state-layout
  :documentation "b2Array(b2BodyState): 8 floats per body (see +BODY-STATE-STRIDE+)")

(defmacro body-state-values (states index)
  "*state for body state INDEX of the flat array STATES: 8 values in loom-math's
BODY-STATE order (vx vy w flags dpx dpy qc qs), FLAGS as a float holding the u32
bits. SETF-able. VLET* it as (s body-state)."
  `(body-state-layout-aref ,states ,index))

(defmacro body-state-linear-velocity (states index)
  "state->linearVelocity of body state INDEX in the flat array STATES (a v2). SETF-able."
  `(v2-ref ,states (* ,+body-state-stride+ ,index)))

(defmacro body-state-angular-velocity (states index)
  "state->angularVelocity. SETF-able."
  `(aref ,states (+ (* ,+body-state-stride+ ,index) 2)))

(defmacro body-state-delta-position (states index)
  "state->deltaPosition (a v2). SETF-able."
  `(v2-ref ,states (+ (* ,+body-state-stride+ ,index) 4)))

(defmacro body-state-delta-rotation (states index)
  "state->deltaRotation (a rot). SETF-able."
  `(rot-ref ,states (+ (* ,+body-state-stride+ ,index) 6)))

(defmacro body-state-flags (states index)
  "state->flags as a u32 (b2BodyFlags), read from the float bits. SETF-able."
  `(f32-bits (aref ,states (+ (* ,+body-state-stride+ ,index) 3))))

(define-setf-expander body-state-flags (states index)
  (let ((s (gensym "STATES")) (i (gensym "I")) (v (gensym "FLAGS")))
    (values (list s i) (list states index) (list v)
            `(progn (setf (aref ,s (+ (* ,+body-state-stride+ ,i) 3)) (f32-from-bits ,v)) ,v)
            `(body-state-flags ,s ,i))))

(defmacro identity-body-state ()
  "b2_identityBodyState as 8 values: zero velocity, flags 0, dp 0, dq (1, 0)."
  `(values 0f0 0f0 0f0 0f0 0f0 0f0 1f0 0f0))

;;; b2BodySim
(define-b2-struct body-sim
  "b2BodySim: in SOLVER-SET-BODY-SIMS of the body's set at the body's
LOCAL-INDEX. TRANSFORM is a b2WorldTransform ((body-sim-transform s): px py
double, c s single; or -TRANSFORM-P / -TRANSFORM-Q). CENTER and CENTER0 are
b2Pos (double). FLAGS are b2BodyFlags."
  (transform-p v2 double-float)
  (transform-q rot)
  (center v2 double-float)
  (rotation0 rot)
  (center0 v2 double-float)
  (local-center v2)
  (force v2)
  (torque 0f0 :type single-float)
  (inv-mass 0f0 :type single-float)
  (inv-inertia 0f0 :type single-float)
  (min-extent 0f0 :type single-float)
  (max-extent 0f0 :type single-float)
  (linear-damping 0f0 :type single-float)
  (angular-damping 0f0 :type single-float)
  (gravity-scale 0f0 :type single-float)
  (body-id 0 :type i32)
  (flags 0 :type u32))
(define-wxf-accessor body-sim-transform)

(define-copier copy-body-sim-into body-sim)
(define-resetter reset-body-sim body-sim)
(define-array-type body-sim-array :element-type body-sim :constructor make-body-sim
  :copier copy-body-sim-into :documentation "b2Array(b2BodySim), by value")

(declaim (inline encode-body-sim-index static-sim-index-p decode-awake-index sleep-body-sim-index))
(defun encode-body-sim-index (body)
  "b2EncodeBodySimIndex: the awake local index, -(local index + 2) for a static
body, else -1."
  (declare (type body body))
  (let ((set-index (body-set-index body)))
    (cond ((= set-index +awake-set+) (body-local-index body))
          ((= set-index +static-set+) (- (+ (body-local-index body) 2)))
          (t +null-index+))))
(defun static-sim-index-p (encoded)
  "b2IsStaticSimIndex"
  (declare (type i32 encoded))
  (< encoded +null-index+))
(defun decode-awake-index (encoded)
  "b2DecodeAwakeIndex: the awake index, or -1 for static (the contact solver's null)."
  (declare (type i32 encoded))
  (if (>= encoded 0) encoded +null-index+))
(defun sleep-body-sim-index (encoded)
  "b2SleepBodySimIndex"
  (declare (type i32 encoded))
  (if (>= encoded 0) +null-index+ encoded))

;; Inline: a full call would box the two doubles of BASE (per fast body and
;; per continuous candidate in the step).
(declaim (inline make-relative-sweep))
(defun make-relative-sweep (body-sim base-x base-y sweep)
  "b2MakeRelativeSweep: fill SWEEP (the last argument, returned) from BODY-SIM
relative to the world position BASE (double)."
  (declare (type body-sim body-sim) (type double-float base-x base-y) (type sweep sweep))
  (with-arithmetic (:f64)
    (setf (sweep-c1 sweep) (pos-sub (body-sim-center0 body-sim) (v2 base-x base-y))
          (sweep-c2 sweep) (pos-sub (body-sim-center body-sim) (v2 base-x base-y))))
  (setf (sweep-q1 sweep) (body-sim-rotation0 body-sim)
        (sweep-q2 sweep) (body-sim-transform-q body-sim)
        (sweep-local-center sweep) (body-sim-local-center body-sim))
  sweep)

;;; ======================================================================
;;; Shapes (shape.h)

(deftype shape-geometry () '(or null circle capsule polygon segment chain-segment))

(define-b2-struct shape
  "b2Shape: in WORLD-SHAPES at index ID. The C union of geometries is the slot
GEOMETRY, an owned CIRCLE / CAPSULE / POLYGON / SEGMENT / CHAIN-SEGMENT
(collision-types.lisp) matching TYPE; read it with SHAPE-CIRCLE etc., set it with
SET-SHAPE-GEOMETRY. MATERIAL and FILTER are owned. The shape's fat AABB is not
here but in WORLD-FAT-AABBS at the same index (box2d's hot/cold split)."
  (id 0 :type i32)
  (body-id 0 :type i32)
  (prev-shape-id 0 :type i32)
  (next-shape-id 0 :type i32)
  (sensor-index 0 :type i32)
  (type 0 :type shape-type)
  (material (make-surface-material) :type surface-material)
  (density 0f0 :type single-float)
  (aabb-margin 0f0 :type single-float)
  (aabb aabb)
  (local-centroid v2)
  (proxy-key 0 :type i32)
  (filter (make-filter) :type filter)
  (user-data nil :type t)
  (geometry nil :type shape-geometry)
  (generation 0 :type u16)
  (enable-sensor-events nil :type boolean)
  (enable-contact-events nil :type boolean)
  (enable-custom-filtering nil :type boolean)
  (enable-hit-events nil :type boolean)
  (enable-pre-solve-events nil :type boolean))

(define-copier %copy-shape-base shape
  :deep ((material copy-surface-material-into) (filter copy-filter-into))
  :skip (geometry))

(macrolet ((def (name type)
             `(progn
                (declaim (inline ,name))
                (defun ,name (shape)
                  ,(format nil "shape->~(~a~): the geometry of a shape of that type." type)
                  (declare (type shape shape))
                  (the ,type (shape-geometry shape))))))
  (def shape-circle circle)
  (def shape-capsule capsule)
  (def shape-polygon polygon)
  (def shape-segment segment)
  (def shape-chain-segment chain-segment))

(defun set-shape-geometry (shape type geometry)
  "shape->type = TYPE; shape->circle (etc.) = *GEOMETRY: copy GEOMETRY into the
shape's own geometry object (a new object only if the type changes). Returns SHAPE."
  (declare (type shape shape) (type shape-type type))
  (macrolet ((copy (struct maker copier)
               `(let ((own (shape-geometry shape)))
                  (unless (typep own ',struct)
                    (setf own (,maker) (shape-geometry shape) own))
                  (,copier own (the ,struct geometry)))))
    (ecase type
      (#.+circle-shape+ (copy circle make-circle copy-circle-into))
      (#.+capsule-shape+ (copy capsule make-capsule copy-capsule-into))
      (#.+segment-shape+ (copy segment make-segment copy-segment-into))
      (#.+polygon-shape+ (copy polygon make-polygon copy-polygon-into))
      (#.+chain-segment-shape+ (copy chain-segment make-chain-segment copy-chain-segment-into))))
  (setf (shape-type shape) type)
  shape)

(defun copy-shape-into (dst src)
  "*dst = *src for shape: material, filter and the geometry are copied into
DST's own objects (DST's geometry object is replaced only if the type differs)."
  (declare (type shape dst src))
  (%copy-shape-base dst src)
  (if (shape-geometry src)
      (set-shape-geometry dst (shape-type src) (shape-geometry src))
      (setf (shape-geometry dst) nil))
  dst)

(define-array-type shape-array :element-type shape :constructor make-shape :copier copy-shape-into
  :documentation "b2Array(b2Shape): WORLD-SHAPES, indexed by shape id (sparse)")

(declaim (inline get-shape-radius should-query-collide))
(defun get-shape-radius (shape)
  "b2GetShapeRadius"
  (declare (type shape shape))
  (case (shape-type shape)
    (#.+capsule-shape+ (capsule-radius (shape-capsule shape)))
    (#.+circle-shape+ (circle-radius (shape-circle shape)))
    (#.+polygon-shape+ (polygon-radius (shape-polygon shape)))
    (t 0f0)))

(defun should-query-collide (shape-filter query-filter)
  "b2ShouldQueryCollide"
  (declare (type filter shape-filter) (type query-filter query-filter))
  (and (/= 0 (logand (filter-category-bits shape-filter) (query-filter-mask-bits query-filter)))
       (/= 0 (logand (filter-mask-bits shape-filter) (query-filter-category-bits query-filter)))))

(define-b2-struct chain-shape
  "b2ChainShape: in WORLD-CHAIN-SHAPES at index ID. SHAPE-INDICES holds the
SEGMENT-COUNT shape ids of the chain's segments."
  (id 0 :type i32)
  (body-id 0 :type i32)
  (next-chain-id 0 :type i32)
  (segment-count 0 :type i32)
  (generation 0 :type u16)
  (shape-indices (make-array 0 :element-type 'i32) :type (simple-array i32 (*))))

(define-copier copy-chain-shape-into chain-shape)
(define-array-type chain-shape-array :element-type chain-shape :constructor make-chain-shape
  :copier copy-chain-shape-into :documentation "b2Array(b2ChainShape): WORLD-CHAIN-SHAPES (sparse)")

;;; ======================================================================
;;; Contacts (contact.h)

(define-b2-struct contact
  "b2Contact: cold contact data, in WORLD-CONTACTS at index CONTACT-ID. EDGES is
b2ContactEdge edges[2] as int32[6] (body-id prev-key next-key per edge); use
(contact-edge-body-id c k) etc. FLAGS are the low b2ContactFlags."
  (edges (%make-edges) :type (simple-array i32 (6)))
  (island-id 0 :type i32)
  (island-index 0 :type i32)
  (set-index 0 :type i32)
  (color-index 0 :type i32)
  (local-index 0 :type i32)
  (shape-id-a 0 :type i32)
  (shape-id-b 0 :type i32)
  (contact-id 0 :type i32)
  (flags 0 :type u32)
  (generation 0 :type u32))
(%define-edge-accessors contact)

(define-copier copy-contact-into contact)
(define-array-type contact-array :element-type contact :constructor make-contact
  :copier copy-contact-into :documentation "b2Array(b2Contact): WORLD-CONTACTS (sparse)")

(define-b2-struct contact-sim
  "b2ContactSim: in the contact sim array of a solver set or a graph color, at
the contact's LOCAL-INDEX. MANIFOLD and CACHE are owned (copied deep). BODY-ID-A
/ -B exist only for validation (B2_ENABLE_VALIDATION). SIM-FLAGS are the high
b2ContactFlags."
  (contact-id 0 :type i32)
  (cached-rotation-a rot)
  (cached-rotation-b rot)
  (cached-relative-pose xf)
  (body-id-a 0 :type i32)
  (body-id-b 0 :type i32)
  (encoded-body-sim-a 0 :type i32)
  (encoded-body-sim-b 0 :type i32)
  (sim-flags 0 :type u32)
  (shape-id-a 0 :type i32)
  (shape-id-b 0 :type i32)
  (inv-mass-a 0f0 :type single-float)
  (inv-i-a 0f0 :type single-float)
  (inv-mass-b 0f0 :type single-float)
  (inv-i-b 0f0 :type single-float)
  (manifold (make-manifold) :type manifold)
  (friction 0f0 :type single-float)
  (restitution 0f0 :type single-float)
  (rolling-resistance 0f0 :type single-float)
  (tangent-speed 0f0 :type single-float)
  (cache (make-simplex-cache) :type simplex-cache))

(define-copier copy-contact-sim-into contact-sim
  :deep ((manifold copy-manifold-into) (cache copy-simplex-cache-into)))
(define-array-type contact-sim-array :element-type contact-sim :constructor make-contact-sim
  :copier copy-contact-sim-into :documentation "b2Array(b2ContactSim), by value (deep manifold)")

;;; ======================================================================
;;; Joints (joint.h)

(define-b2-struct joint
  "b2Joint: in WORLD-JOINTS at index JOINT-ID. EDGES as in CONTACT; use
(joint-edge-body-id j k) etc."
  (user-data nil :type t)
  (set-index 0 :type i32)
  (color-index 0 :type i32)
  (local-index 0 :type i32)
  (edges (%make-edges) :type (simple-array i32 (6)))
  (joint-id 0 :type i32)
  (island-id 0 :type i32)
  (island-index 0 :type i32)
  (draw-scale 0f0 :type single-float)
  (type :distance :type joint-type)
  (generation 0 :type u16)
  (collide-connected nil :type boolean))
(%define-edge-accessors joint)

(define-copier copy-joint-into joint)
(define-array-type joint-array :element-type joint :constructor make-joint :copier copy-joint-into
  :documentation "b2Array(b2Joint): WORLD-JOINTS (sparse)")

;;; The members of the b2JointSim union. All slots are inline numbers.

(define-b2-struct pogo-joint
  "b2PogoJoint"
  (normal v2)
  (rest-length 0f0 :type single-float)
  (hertz 0f0 :type single-float)
  (damping-ratio 0f0 :type single-float)
  (max-tension-force 0f0 :type single-float)
  (max-compression-force 0f0 :type single-float)
  (impulse 0f0 :type single-float)
  (index-a 0 :type i32)
  (index-b 0 :type i32)
  (frame-a xf)
  (frame-b xf)
  (delta-center v2)
  (linear-mass 0f0 :type single-float)
  (velocity 0f0 :type single-float))

(define-b2-struct distance-joint
  "b2DistanceJoint"
  (length 0f0 :type single-float)
  (hertz 0f0 :type single-float)
  (damping-ratio 0f0 :type single-float)
  (lower-spring-force 0f0 :type single-float)
  (upper-spring-force 0f0 :type single-float)
  (min-length 0f0 :type single-float)
  (max-length 0f0 :type single-float)
  (max-motor-force 0f0 :type single-float)
  (motor-speed 0f0 :type single-float)
  (impulse 0f0 :type single-float)
  (lower-impulse 0f0 :type single-float)
  (upper-impulse 0f0 :type single-float)
  (motor-impulse 0f0 :type single-float)
  (index-a 0 :type i32)
  (index-b 0 :type i32)
  (anchor-a v2)
  (anchor-b v2)
  (delta-center v2)
  (distance-softness softness)
  (axial-mass 0f0 :type single-float)
  (enable-spring nil :type boolean)
  (enable-limit nil :type boolean)
  (enable-motor nil :type boolean))

(define-b2-struct motor-joint
  "b2MotorJoint"
  (linear-velocity v2)
  (max-velocity-force 0f0 :type single-float)
  (angular-velocity 0f0 :type single-float)
  (max-velocity-torque 0f0 :type single-float)
  (linear-hertz 0f0 :type single-float)
  (linear-damping-ratio 0f0 :type single-float)
  (max-spring-force 0f0 :type single-float)
  (angular-hertz 0f0 :type single-float)
  (angular-damping-ratio 0f0 :type single-float)
  (max-spring-torque 0f0 :type single-float)
  (linear-velocity-impulse v2)
  (angular-velocity-impulse 0f0 :type single-float)
  (linear-spring-impulse v2)
  (angular-spring-impulse 0f0 :type single-float)
  (linear-spring softness)
  (angular-spring softness)
  (index-a 0 :type i32)
  (index-b 0 :type i32)
  (frame-a xf)
  (frame-b xf)
  (delta-center v2)
  (linear-mass m22)
  (angular-mass 0f0 :type single-float))

(define-b2-struct mover-joint
  "b2MoverJoint"
  (linear-velocity v2)
  (max-velocity-force v2)
  (linear-velocity-impulse v2)
  (index-a 0 :type i32)
  (index-b 0 :type i32)
  (frame-a xf)
  (frame-b xf)
  (linear-mass 0f0 :type single-float))

(define-b2-struct prismatic-joint
  "b2PrismaticJoint"
  (impulse v2)
  (spring-impulse 0f0 :type single-float)
  (motor-impulse 0f0 :type single-float)
  (lower-impulse 0f0 :type single-float)
  (upper-impulse 0f0 :type single-float)
  (hertz 0f0 :type single-float)
  (damping-ratio 0f0 :type single-float)
  (target-translation 0f0 :type single-float)
  (max-motor-force 0f0 :type single-float)
  (motor-speed 0f0 :type single-float)
  (lower-translation 0f0 :type single-float)
  (upper-translation 0f0 :type single-float)
  (index-a 0 :type i32)
  (index-b 0 :type i32)
  (frame-a xf)
  (frame-b xf)
  (delta-center v2)
  (spring-softness softness)
  (enable-spring nil :type boolean)
  (enable-limit nil :type boolean)
  (enable-motor nil :type boolean))

(define-b2-struct revolute-joint
  "b2RevoluteJoint"
  (linear-impulse v2)
  (spring-impulse 0f0 :type single-float)
  (motor-impulse 0f0 :type single-float)
  (lower-impulse 0f0 :type single-float)
  (upper-impulse 0f0 :type single-float)
  (hertz 0f0 :type single-float)
  (damping-ratio 0f0 :type single-float)
  (max-spring-torque 0f0 :type single-float)
  (target-angle 0f0 :type single-float)
  (max-motor-torque 0f0 :type single-float)
  (motor-speed 0f0 :type single-float)
  (lower-angle 0f0 :type single-float)
  (upper-angle 0f0 :type single-float)
  (index-a 0 :type i32)
  (index-b 0 :type i32)
  (frame-a xf)
  (frame-b xf)
  (delta-center v2)
  (axial-mass 0f0 :type single-float)
  (spring-softness softness)
  (enable-spring nil :type boolean)
  (enable-motor nil :type boolean)
  (enable-limit nil :type boolean))

(define-b2-struct weld-joint
  "b2WeldJoint"
  (linear-hertz 0f0 :type single-float)
  (linear-damping-ratio 0f0 :type single-float)
  (angular-hertz 0f0 :type single-float)
  (angular-damping-ratio 0f0 :type single-float)
  (linear-spring softness)
  (angular-spring softness)
  (linear-impulse v2)
  (angular-impulse 0f0 :type single-float)
  (index-a 0 :type i32)
  (index-b 0 :type i32)
  (frame-a xf)
  (frame-b xf)
  (delta-center v2)
  (axial-mass 0f0 :type single-float))

(define-b2-struct wheel-joint
  "b2WheelJoint"
  (perp-impulse 0f0 :type single-float)
  (motor-impulse 0f0 :type single-float)
  (spring-impulse 0f0 :type single-float)
  (lower-impulse 0f0 :type single-float)
  (upper-impulse 0f0 :type single-float)
  (max-motor-torque 0f0 :type single-float)
  (motor-speed 0f0 :type single-float)
  (lower-translation 0f0 :type single-float)
  (upper-translation 0f0 :type single-float)
  (hertz 0f0 :type single-float)
  (damping-ratio 0f0 :type single-float)
  (index-a 0 :type i32)
  (index-b 0 :type i32)
  (frame-a xf)
  (frame-b xf)
  (delta-center v2)
  (perp-mass 0f0 :type single-float)
  (motor-mass 0f0 :type single-float)
  (axial-mass 0f0 :type single-float)
  (spring-softness softness)
  (enable-spring nil :type boolean)
  (enable-motor nil :type boolean)
  (enable-limit nil :type boolean))

(define-b2-struct motion-lock-joint
  "b2MotionLockJoint. LOCK-LINEAR is bool lockLinear[2] as a bit vector (1 = true)."
  (linear-impulse v2)
  (index-a 0 :type i32)
  (index-b 0 :type i32)
  (frame-a xf)
  (frame-b xf)
  (separation v2)
  (lock-linear (make-array 2 :element-type 'bit :initial-element 0) :type (simple-array bit (2)))
  (diagonal nil :type boolean))

(macrolet ((def (&rest names)
             `(progn
                ,@(loop for name in names
                        collect `(define-copier ,(intern (format nil "COPY-~a-INTO" name)) ,name)
                        collect `(define-resetter ,(intern (format nil "RESET-~a" name)) ,name)))))
  (def pogo-joint distance-joint motor-joint mover-joint prismatic-joint revolute-joint
       weld-joint wheel-joint motion-lock-joint))

;;; b2JointSim. The C union is one optional slot per member type (%DISTANCE-JOINT
;;; ...). The accessor JOINT-SIM-DISTANCE-JOINT etc. returns the member object,
;;; creating it on first use (an allocation once per array slot and joint type,
;;; never again); only the member of TYPE is meaningful, as in C. The copier
;;; copies the base slots and the member of the source's type.
(define-b2-struct joint-sim
  "b2JointSim: in the joint sim array of a solver set or graph color at the
joint's LOCAL-INDEX. TYPE selects the union member: (joint-sim-revolute-joint js)
is jointSim->revoluteJoint. Copy with COPY-JOINT-SIM-INTO, zero with RESET-JOINT-SIM."
  (joint-id 0 :type i32)
  (body-id-a 0 :type i32)
  (body-id-b 0 :type i32)
  (type :distance :type joint-type)
  (local-frame-a xf)
  (local-frame-b xf)
  (inv-mass-a 0f0 :type single-float)
  (inv-mass-b 0f0 :type single-float)
  (inv-i-a 0f0 :type single-float)
  (inv-i-b 0f0 :type single-float)
  (constraint-hertz 0f0 :type single-float)
  (constraint-damping-ratio 0f0 :type single-float)
  (constraint-softness softness)
  (force-threshold 0f0 :type single-float)
  (torque-threshold 0f0 :type single-float)
  (%distance-joint nil :type (or null distance-joint))
  (%motor-joint nil :type (or null motor-joint))
  (%mover-joint nil :type (or null mover-joint))
  (%motion-lock-joint nil :type (or null motion-lock-joint))
  (%pogo-joint nil :type (or null pogo-joint))
  (%revolute-joint nil :type (or null revolute-joint))
  (%prismatic-joint nil :type (or null prismatic-joint))
  (%weld-joint nil :type (or null weld-joint))
  (%wheel-joint nil :type (or null wheel-joint)))

(eval-when (:compile-toplevel :load-toplevel :execute)
  (defparameter *joint-members*
    '((:distance distance-joint) (:motor motor-joint) (:mover mover-joint)
      (:motion-lock motion-lock-joint) (:pogo pogo-joint) (:revolute revolute-joint)
      (:prismatic prismatic-joint) (:weld weld-joint) (:wheel wheel-joint))
    "joint type -> union member struct; :FILTER has no member."))

(macrolet ((def ()
             `(progn
                ,@(loop for (nil struct) in *joint-members*
                        for slot = (intern (format nil "JOINT-SIM-%~a" struct))
                        for accessor = (intern (format nil "JOINT-SIM-~a" struct))
                        for maker = (intern (format nil "MAKE-~a" struct))
                        collect `(declaim (inline ,accessor))
                        collect `(defun ,accessor (joint-sim)
                                   ,(format nil "jointSim->~(~a~), created on first use." struct)
                                   (declare (type joint-sim joint-sim))
                                   (or (,slot joint-sim)
                                       (setf (,slot joint-sim)
                                             (locally (declare (notinline ,maker)) (,maker)))))))))
  (def))

(define-copier %copy-joint-sim-base joint-sim
  :skip (%distance-joint %motor-joint %mover-joint %motion-lock-joint %pogo-joint
         %revolute-joint %prismatic-joint %weld-joint %wheel-joint))

(define-resetter %reset-joint-sim-base joint-sim
  (type :keep)
  (%distance-joint :keep) (%motor-joint :keep) (%mover-joint :keep) (%motion-lock-joint :keep)
  (%pogo-joint :keep) (%revolute-joint :keep) (%prismatic-joint :keep) (%weld-joint :keep)
  (%wheel-joint :keep))

(defun copy-joint-sim-into (dst src)
  "*dst = *src for joint-sim (memcpy in box2d): the base slots and the union
member of SRC's type, copied into DST's own member object. Allocates only the
first time DST holds that joint type. Returns DST."
  (declare (type joint-sim dst src))
  (%copy-joint-sim-base dst src)
  (macrolet ((dispatch ()
               `(ecase (joint-sim-type src)
                  ,@(loop for (key struct) in *joint-members*
                          for accessor = (intern (format nil "JOINT-SIM-~a" struct))
                          collect `(,key (,(intern (format nil "COPY-~a-INTO" struct))
                                          (,accessor dst) (,accessor src))))
                  (:filter nil))))
    (dispatch))
  dst)

(defun reset-joint-sim (joint-sim type)
  "memset(jointSim, 0, sizeof(b2JointSim)) followed by jointSim->type = TYPE: zero
the base slots and the union member of TYPE. Call it with the joint type at the
point where box2d memsets (b2CreateJointInternal, b2CreateJointInGraph)."
  (declare (type joint-sim joint-sim) (type joint-type type))
  (%reset-joint-sim-base joint-sim)
  (setf (joint-sim-type joint-sim) type)
  (macrolet ((dispatch ()
               `(ecase type
                  ,@(loop for (key struct) in *joint-members*
                          collect `(,key (,(intern (format nil "RESET-~a" struct))
                                          (,(intern (format nil "JOINT-SIM-~a" struct)) joint-sim))))
                  (:filter nil))))
    (dispatch))
  joint-sim)

(define-array-type joint-sim-array :element-type joint-sim :constructor make-joint-sim
  :copier copy-joint-sim-into :documentation "b2Array(b2JointSim), by value (active union member)")

;;; ======================================================================
;;; Islands (island.h)

(define-flat-record contact-link (contact-id body-id-a body-id-b)
  :documentation "b2ContactLink INDEX of DATA: contact-id body-id-a body-id-b. SETF-able.")
(define-array-type contact-link-array :element-type i32 :value-type contact-link
  :documentation "b2Array(b2ContactLink), flat int32: 3 per link")

(define-flat-record joint-link (joint-id body-id-a body-id-b)
  :documentation "b2JointLink INDEX of DATA: joint-id body-id-a body-id-b. SETF-able.")
(define-array-type joint-link-array :element-type i32 :value-type joint-link
  :documentation "b2Array(b2JointLink), flat int32: 3 per link")

(define-b2-struct island
  "b2Island: in WORLD-ISLANDS at index ISLAND-ID. BODIES (body ids), CONTACTS
and JOINTS (links) are owned arrays: b2Array_Create / b2Array_Destroy on an
island become clearing them (storage kept). b2IslandSim {islandId} is just an
int: a solver set's ISLAND-SIMS is an INT-ARRAY of island ids."
  (set-index 0 :type i32)
  (local-index 0 :type i32)
  (island-id 0 :type i32)
  (constraint-remove-count 0 :type i32)
  (bodies (make-int-array) :type int-array)
  (contacts (make-contact-link-array) :type contact-link-array)
  (joints (make-joint-link-array) :type joint-link-array))

(define-copier copy-island-into island)
(define-resetter reset-island island
  (bodies (int-array-clear (island-bodies object)))
  (contacts (contact-link-array-clear (island-contacts object)))
  (joints (joint-link-array-clear (island-joints object))))
(define-array-type island-array :element-type island :constructor make-island
  :copier copy-island-into :documentation "b2Array(b2Island): WORLD-ISLANDS (sparse)")

;;; ======================================================================
;;; Solver sets (solver_set.h)

(define-b2-struct solver-set
  "b2SolverSet: in WORLD-SOLVER-SETS at index SET-INDEX (the solver set id pool;
0 static, 1 disabled, 2 awake, 3+ sleeping). BODY-SIMS and BODY-STATES are
parallel (same local index; states exist only in the awake set). ISLAND-SIMS
holds island ids. The arrays are owned: (b2SolverSet){0} and b2DestroySolverSet
become RESET-SOLVER-SET (clear, storage kept)."
  (body-sims (make-body-sim-array) :type body-sim-array)
  (body-states (make-body-state-array) :type body-state-array)
  (joint-sims (make-joint-sim-array) :type joint-sim-array)
  (contact-sims (make-contact-sim-array) :type contact-sim-array)
  (island-sims (make-int-array) :type int-array)
  (set-index 0 :type i32))

(define-copier copy-solver-set-into solver-set)
(define-resetter reset-solver-set solver-set
  (body-sims (body-sim-array-clear (solver-set-body-sims object)))
  (body-states (body-state-array-clear (solver-set-body-states object)))
  (joint-sims (joint-sim-array-clear (solver-set-joint-sims object)))
  (contact-sims (contact-sim-array-clear (solver-set-contact-sims object)))
  (island-sims (int-array-clear (solver-set-island-sims object))))
(define-array-type solver-set-array :element-type solver-set :constructor make-solver-set
  :copier copy-solver-set-into :documentation "b2Array(b2SolverSet): WORLD-SOLVER-SETS (sparse)")

;;; ======================================================================
;;; Contact constraints (contact_solver.h): the overflow (scalar) constraints

(define-b2-struct contact-constraint-point
  "b2ContactConstraintPoint"
  (anchor-a v2)
  (anchor-b v2)
  (base-separation 0f0 :type single-float)
  (relative-velocity 0f0 :type single-float)
  (normal-impulse 0f0 :type single-float)
  (tangent-impulse 0f0 :type single-float)
  (total-normal-impulse 0f0 :type single-float)
  (restitution-impulse 0f0 :type single-float)
  (normal-mass 0f0 :type single-float)
  (tangent-mass 0f0 :type single-float))

(define-b2-struct contact-constraint
  "b2ContactConstraint (overflow color only). INDEX-A / INDEX-B are base-1
awake body indices, 0 for null (static). POINT1 / POINT2 are points[0..1]; use
(contact-constraint-point-ref c i)."
  (index-a 0 :type i32)
  (index-b 0 :type i32)
  (point1 (make-contact-constraint-point) :type contact-constraint-point)
  (point2 (make-contact-constraint-point) :type contact-constraint-point)
  (normal v2)
  (inv-mass-a 0f0 :type single-float)
  (inv-mass-b 0f0 :type single-float)
  (inv-i-a 0f0 :type single-float)
  (inv-i-b 0f0 :type single-float)
  (friction 0f0 :type single-float)
  (restitution 0f0 :type single-float)
  (tangent-speed 0f0 :type single-float)
  (rolling-resistance 0f0 :type single-float)
  (rolling-mass 0f0 :type single-float)
  (rolling-impulse 0f0 :type single-float)
  (softness softness)
  (point-count 0 :type i32))

(declaim (inline contact-constraint-point-ref))
(defun contact-constraint-point-ref (constraint index)
  "constraint->points + INDEX"
  (declare (type contact-constraint constraint) (type (integer 0 1) index))
  (if (= index 0) (contact-constraint-point1 constraint) (contact-constraint-point2 constraint)))

(define-copier copy-contact-constraint-point-into contact-constraint-point)
(define-copier copy-contact-constraint-into contact-constraint
  :deep ((point1 copy-contact-constraint-point-into) (point2 copy-contact-constraint-point-into)))
(define-array-type contact-constraint-array :element-type contact-constraint
  :constructor make-contact-constraint :copier copy-contact-constraint-into
  :documentation "the overflow b2ContactConstraint array (box2d: arena-allocated per step)")

;;; ======================================================================
;;; Wide contact constraints (contact_solver_wide.inl: b2ContactConstraintWide)
;;;
;;; One f32-array of blocks, each FIELD-COUNT x LANES floats (AoSoA): field f of
;;; the block at float index BASE is BASE + f*LANES ... BASE + f*LANES + LANES-1,
;;; the layout of loom-math's WREF. Block b starts at
;;;     (wide-contact-block-base b) = +WIDE-CONTACT-BASE+ + b * FIELD-COUNT * LANES
;;; The C struct's int indexA[W], indexB[W] (base-1 awake body indices, 0 = null)
;;; live in a parallel s32-array: block b's index-a lanes at b*2*LANES, index-b
;;; at b*2*LANES + LANES -- what WGATHER-BODIES / WSCATTER-BODIES / WSOFT-MASK take.

(eval-when (:compile-toplevel :load-toplevel :execute)
  (defparameter *wide-contact-fields*
    '(:inv-mass-a :inv-mass-b :inv-i-a :inv-i-b
      :normal-x :normal-y
      :anchor-a1-x :anchor-a1-y :anchor-b1-x :anchor-b1-y
      :anchor-a2-x :anchor-a2-y :anchor-b2-x :anchor-b2-y
      :normal-mass1 :normal-mass2 :base-separation1 :base-separation2
      :normal-impulse1 :normal-impulse2 :total-normal-impulse1 :total-normal-impulse2
      :tangent-impulse1 :tangent-impulse2 :rolling-impulse
      :friction :tangent-speed :rolling-resistance :tangent-mass1 :tangent-mass2
      :restitution :relative-velocity1 :relative-velocity2
      :restitution-impulse1 :restitution-impulse2)
    "The float fields of b2ContactConstraintWide in C order (b2Vec2W fields as X, Y).")

  (defun wide-contact-field-index (field)
    "The field number of FIELD (a keyword of *WIDE-CONTACT-FIELDS*, or an integer)."
    (if (integerp field)
        field
        (or (position field *wide-contact-fields*)
            (error "Unknown wide contact constraint field ~s" field)))))

(macrolet ((def ()
             `(progn
                ,@(loop for f in *wide-contact-fields* for k from 0
                        for name = (intern (format nil "+WC-~a+" f))
                        collect `(defconstant ,name ,k ,(format nil "b2ContactConstraintWide field ~(~a~)" f))
                        collect `(eval-when (:compile-toplevel :load-toplevel :execute)
                                   (export ',name))))))
  (def))

(defconstant +wide-contact-field-count+ (length *wide-contact-fields*)
  "Float fields per b2ContactConstraintWide lane: 35.")
(defconstant +wide-contact-base+ 4
  "Float index of block 0 in the wide constraint array. With the array >= 128 KiB
(never moved by the GC, data at 16 mod 32) this makes every 8-wide block start
32-byte aligned (docs/perf-notes.md Q2 of loom-math).")

(defmacro wide-contact-block-base (block)
  "Float index of wide constraint block BLOCK in the current wide context."
  `(+ ,+wide-contact-base+ (* ,block ,+wide-contact-field-count+ (wlanes))))

(defmacro wide-contact-index-a (block)
  "Offset of block BLOCK's index-a lanes in the wide index array (WLANES int32s)."
  `(* ,block 2 (wlanes)))

(defmacro wide-contact-index-b (block)
  "Offset of block BLOCK's index-b lanes in the wide index array (WLANES int32s)."
  `(+ (* ,block 2 (wlanes)) (wlanes)))

(eval-when (:compile-toplevel :load-toplevel :execute)
  (defun %wc-field (field)
    (cond ((keywordp field) (wide-contact-field-index field))
          ((and (symbolp field) (constantp field)) (symbol-value field))
          (t field))))

(defmacro wcref (array base field)
  "cw->FIELD of the wide constraint block at float index BASE of ARRAY, in the
current wide context (WREF). FIELD is a keyword of *WIDE-CONTACT-FIELDS*
(:friction), a +WC-...+ constant or an integer; constants become literal offsets
so (f32.8-ref a (+ base k)) folds them into the address. Every field of a
4-wide block is 16-byte aligned (base 4, 35 x 4 floats per block), so this is
WREF-ALIGNED: MOVAPS, and a load feeding arithmetic is its memory operand.
SETF-able."
  `(wref-aligned ,array ,base ,(%wc-field field)))

(define-setf-expander wcref (array base field &environment env)
  (get-setf-expansion `(wref-aligned ,array ,base ,(%wc-field field)) env))

(defmacro wcv2-ref (array base field)
  "A b2Vec2W field (X at FIELD, Y at FIELD + 1), e.g. (wcv2-ref a base :normal-x). SETF-able."
  `(wv2-ref ,array ,base ,(%wc-field field) t))

(define-setf-expander wcv2-ref (array base field &environment env)
  (get-setf-expansion `(wv2-ref ,array ,base ,(%wc-field field) t) env))

(defun clear-wide-contact-block (floats indices block lanes)
  "memset of wide constraint BLOCK to zero (box2d zeroes the tail block of each
color so the prepare stage need not initialise unused lanes): its LANES-wide
float fields and its 2*LANES body indices."
  (declare (type f32-array floats) (type s32-array indices) (type array-index block)
           (type (member 4 8) lanes))
  (let ((base (+ +wide-contact-base+ (* block +wide-contact-field-count+ lanes))))
    (fill floats 0f0 :start base :end (+ base (* +wide-contact-field-count+ lanes)))
    (fill indices 0 :start (* block 2 lanes) :end (* (+ block 1) 2 lanes))
    nil))

;;; ======================================================================
;;; Constraint graph (constraint_graph.h)

(define-b2-struct graph-color
  "b2GraphColor. BODY-SET is indexed by body id (unused, empty, for the
overflow color). The C union {wideConstraints, overflowConstraints} becomes
WIDE-CONSTRAINT-START (first block of this color in the step context's wide
arrays, -1 if none) and OVERFLOW-CONSTRAINTS (overflow color only)."
  (body-set (create-bit-set 0) :type bit-set)
  (contact-sims (make-contact-sim-array) :type contact-sim-array)
  (joint-sims (make-joint-sim-array) :type joint-sim-array)
  (wide-constraint-start +null-index+ :type i32)
  (wide-constraint-count 0 :type i32)
  (overflow-constraints nil :type (or null contact-constraint-array)))

(define-b2-struct constraint-graph
  "b2ConstraintGraph: B2_GRAPH_COLOR_COUNT colors, the last the overflow."
  (colors (let ((v (make-array +graph-color-count+)))
            (dotimes (i +graph-color-count+ v) (setf (svref v i) (make-graph-color))))
          :type (simple-vector #.+graph-color-count+)))

(declaim (inline graph-color))
(defun graph-color (graph index)
  "graph->colors + INDEX"
  (declare (type constraint-graph graph) (type (integer 0 #.(1- +graph-color-count+)) index))
  (the graph-color (svref (constraint-graph-colors graph) index)))

;;; ======================================================================
;;; Broad phase (broad_phase.h)

(define-b2-struct cross-context
  "b2CrossContext (broad_phase.c). The seeds b2NodePair seeds[2*B2_CROSS_SEED_COUNT]
are node indices instead of node copies (the trees do not change while pairs are
found): seed i is (aref seeds (* 2 i)) in the dynamic tree and (aref seeds (1+ (* 2 i)))
in the static (i < STATIC-SEED-COUNT) or kinematic tree. The world is not stored."
  (seeds (make-array (* 4 +cross-seed-count+) :element-type 'i32 :initial-element 0)
         :type (simple-array i32 (#.(* 4 +cross-seed-count+))))
  (static-seed-count 0 :type i32)
  (cross-move-count 0 :type i32)
  (dynamic-move-count 0 :type i32))

(define-b2-struct broad-phase
  "b2BroadPhase. TREES has one dynamic tree per body type (index = body type).
MOVED-SIBLINGS is scratch (box2d: arena), grown as needed, never shrunk."
  (trees (vector (create-dynamic-tree 16) (create-dynamic-tree 16) (create-dynamic-tree 16))
         :type (simple-vector #.+body-type-count+))
  (moved-siblings (make-array 0 :element-type 'i32) :type s32-array)
  (cross-context (make-cross-context) :type cross-context)
  (pair-set (create-set 32) :type hash-set)
  ;; the test hook *CANDIDATE-FILTER* (broad-phase.lisp), read by BEGIN-PAIRS
  ;; on the stepping thread so that worker threads see it too
  (candidate-filter nil :type (or null function))
  ;; the pair and tree rebuild task closures (broad-phase.lisp), made on first use
  (cross-pairs-callback nil :type (or null function))
  (self-pairs-callback nil :type (or null function))
  (update-trees-fcn nil :type (or null function)))

(declaim (inline broad-phase-tree))
(defun broad-phase-tree (broad-phase body-type)
  "bp->trees + BODY-TYPE"
  (declare (type broad-phase broad-phase) (type body-type body-type))
  (the dynamic-tree (svref (broad-phase-trees broad-phase) body-type)))

;;; ======================================================================
;;; Sensors (sensor.h)

(define-flat-record sensor-hit (sensor-id visitor-id)
  :documentation "b2SensorHit INDEX of DATA: sensor-id visitor-id. SETF-able.")
(define-array-type sensor-hit-array :element-type i32 :value-type sensor-hit
  :documentation "b2Array(b2SensorHit), flat int32: 2 per hit")

(define-flat-record visitor (shape-id generation)
  :documentation "b2Visitor INDEX of DATA: shape-id generation (u16 stored in an int32). SETF-able.")
(define-array-type visitor-array :element-type i32 :value-type visitor
  :documentation "b2Array(b2Visitor), flat int32: 2 per visitor")

(define-b2-struct sensor
  "b2Sensor: in the dense WORLD-SENSORS at the shape's SENSOR-INDEX. The three
visitor arrays are owned; box2d swaps OVERLAPS1 and OVERLAPS2 each step (ROTATEF
the slots). A sensor removed by remove-swap keeps its arrays for reuse."
  (hits (make-visitor-array) :type visitor-array)
  (overlaps1 (make-visitor-array) :type visitor-array)
  (overlaps2 (make-visitor-array) :type visitor-array)
  (shape-id 0 :type i32))

(define-copier copy-sensor-into sensor)
(define-array-type sensor-array :element-type sensor :constructor make-sensor
  :copier copy-sensor-into :documentation "b2Array(b2Sensor): WORLD-SENSORS (dense)")

(define-b2-struct sensor-task-context
  "b2SensorTaskContext"
  (event-bits (create-bit-set 128) :type bit-set))

(define-copier copy-sensor-task-context-into sensor-task-context)
(define-array-type sensor-task-context-array :element-type sensor-task-context
  :constructor make-sensor-task-context :copier copy-sensor-task-context-into
  :documentation "b2Array(b2SensorTaskContext): one per worker")

;;; ======================================================================
;;; Per-worker storage (physics_world.h: b2TaskContext)

(define-b2-struct task-context
  "b2TaskContext: per worker (WORLD-TASK-CONTEXTS has WORLD-WORKER-COUNT of
them; worker I only touches context I during a parallel stage). Bit sets are
created as in b2CreateWorkerContexts. CONTINUOUS is the worker's
b2ContinuousContext scratch (solver.lisp; a C local of b2SolveContinuous),
made on first use."
  (sensor-hits (make-sensor-hit-array 8) :type sensor-hit-array)
  (pair-keys (make-u64-array) :type u64-array)
  (contact-state-bit-set (create-bit-set 1024) :type bit-set)
  (hit-event-bit-set (create-bit-set 1024) :type bit-set)
  (has-hit-events nil :type boolean)
  (joint-state-bit-set (create-bit-set 1024) :type bit-set)
  (enlarged-sim-bit-set (create-bit-set 256) :type bit-set)
  (awake-island-bit-set (create-bit-set 256) :type bit-set)
  (split-sleep-time 0f0 :type single-float)
  (split-island-id +null-index+ :type i32)
  (recycled-contact-count 0 :type i32)
  (continuous nil :type t))

(define-copier copy-task-context-into task-context)
(define-array-type task-context-array :element-type task-context :constructor make-task-context
  :copier copy-task-context-into :documentation "b2Array(b2TaskContext): one per worker")

;;; ======================================================================
;;; Solver work units (solver.h)

(define-b2-struct solver-block
  "b2SyncBlock = b2SolverBlock + its atomic syncIndex (padding dropped).
SYNC-INDEX is a word so SB-EXT:ATOMIC-INCF / COMPARE-AND-SWAP work on it."
  (start-index 0 :type i32)
  (count 0 :type u16)
  (block-type 0 :type u8)
  (color-index 0 :type u8)
  (sync-index 0 :type sb-ext:word))

(define-b2-struct solver-stage
  "b2SolverStage. The C pointer BLOCKS is (BLOCKS, BLOCK-START): the stage's
blocks are BLOCK-COUNT consecutive elements of the solver-block-array BLOCKS from
BLOCK-START. COLOR-INDEX is 255 (UINT8_MAX) when the stage has no color."
  (type 0 :type (integer 0 8))
  (blocks nil :type (or null solver-block-array))
  (block-start 0 :type i32)
  (block-count 0 :type i32)
  (color-index 255 :type u8)
  (completion-count 0 :type sb-ext:word))

(define-copier copy-solver-block-into solver-block)
(define-copier copy-solver-stage-into solver-stage)
(define-array-type solver-block-array :element-type solver-block :constructor make-solver-block
  :copier copy-solver-block-into :documentation "b2SyncBlock[] (box2d: arena-allocated per step)")
(define-array-type solver-stage-array :element-type solver-stage :constructor make-solver-stage
  :copier copy-solver-stage-into :documentation "b2SolverStage[] (box2d: arena-allocated per step)")

(define-b2-struct contact-span
  "b2ContactPrepareSpan / b2ContactCollideSpan: CONTACTS are the contact sims
of a color (or of the awake set), starting at flat index START. COUNT is unused
for collide spans. The sentinel span has START = total and CONTACTS NIL."
  (start 0 :type i32)
  (count 0 :type i32)
  (contacts nil :type (or null contact-sim-array)))

(define-b2-struct joint-span
  "b2JointPrepareSpan"
  (start 0 :type i32)
  (count 0 :type i32)
  (joints nil :type (or null joint-sim-array)))

(defun %make-spans (n maker)
  (let ((v (make-array n)))
    (dotimes (i n v) (setf (svref v i) (funcall maker)))))

;;; ======================================================================
;;; Step context (solver.h)

(define-b2-struct step-context
  "b2StepContext, owned by the world and reused every step. Per-step scratch
that box2d takes from its arena (bullet bodies, wide and overflow constraints,
blocks, stages, spans, moved siblings) is kept here in arrays that only ever grow,
so a warmed-up step allocates nothing. Thread fields (semaphores, task arrays,
padding) are dropped; atomics are words. STATES is the awake set's body state
data and SIMS its body sim array (box2d's shortcuts), refreshed each step."
  (phase :idle :type step-phase)
  (pairs-updated nil :type boolean)
  (solve-skipped nil :type boolean)
  (awake-body-count 0 :type i32)
  (collide-contact-count 0 :type i32)
  ;; time step
  (dt 0f0 :type single-float)
  (inv-dt 0f0 :type single-float)
  (h 0f0 :type single-float)
  (inv-h 0f0 :type single-float)
  (sub-step-count 0 :type i32)
  (contact-softness softness)
  (static-softness softness)
  (restitution-threshold 0f0 :type single-float)
  (max-linear-velocity 0f0 :type single-float)
  (world nil :type (or null world))
  (graph nil :type (or null constraint-graph))
  (states (make-array 0 :element-type 'single-float) :type f32-array)
  (sims nil :type (or null body-sim-array))
  ;; enlarged shapes and bullets
  (enlarged-shapes (make-array 0 :element-type 'i32) :type s32-array)
  (enlarged-shape-count 0 :type i32)
  (bullet-bodies (make-array 0 :element-type 'i32) :type s32-array)
  (bullet-body-count 0 :type sb-ext:word)
  (any-restitution 0 :type sb-ext:word)
  ;; spans: B2_GRAPH_COLOR_COUNT + 2 collide spans, + 1 prepare spans
  (collide-spans (%make-spans (+ +graph-color-count+ 2) #'make-contact-span)
                 :type (simple-vector #.(+ +graph-color-count+ 2)))
  (contact-prepare-spans (%make-spans (+ +graph-color-count+ 1) #'make-contact-span)
                         :type (simple-vector #.(+ +graph-color-count+ 1)))
  (joint-prepare-spans (%make-spans (+ +graph-color-count+ 1) #'make-joint-span)
                       :type (simple-vector #.(+ +graph-color-count+ 1)))
  ;; wide contact constraints: floats and body indices (see the wide section)
  (wide-contact-constraints (make-array 0 :element-type 'single-float) :type f32-array)
  (wide-contact-indices (make-array 0 :element-type 'i32) :type s32-array)
  (wide-contact-count 0 :type i32)
  (overflow-contacts (make-contact-constraint-array) :type contact-constraint-array)
  (joint-count 0 :type i32)
  (active-color-count 0 :type i32)
  (worker-count 0 :type i32)
  ;; solver stages and blocks
  (stages (make-solver-stage-array) :type solver-stage-array)
  (stage-count 0 :type i32)
  (body-blocks (make-solver-block-array) :type solver-block-array)
  (contact-blocks (make-solver-block-array) :type solver-block-array)
  (joint-blocks (make-solver-block-array) :type solver-block-array)
  (graph-blocks (make-solver-block-array) :type solver-block-array)
  (enable-warm-starting nil :type boolean)
  (atomic-sync-bits 0 :type sb-ext:word))

(defun ensure-wide-contact-capacity (context block-count lanes)
  "Make the step context's wide constraint arrays hold BLOCK-COUNT blocks of
LANES lanes (box2d: b2StackAlloc). Grows only (to at least 2x, and at least
32768 + 4 floats so the float array is never moved by the GC); returns CONTEXT."
  (declare (type step-context context) (type array-index block-count) (type (member 4 8) lanes))
  (let ((floats (+ +wide-contact-base+ (* block-count +wide-contact-field-count+ lanes)))
        (ints (* block-count 2 lanes)))
    (when (< (length (step-context-wide-contact-constraints context)) floats)
      (setf (step-context-wide-contact-constraints context)
            (make-array (max floats (+ 32768 +wide-contact-base+)
                             (* 2 (length (step-context-wide-contact-constraints context))))
                        :element-type 'single-float :initial-element 0f0)))
    (when (< (length (step-context-wide-contact-indices context)) ints)
      (setf (step-context-wide-contact-indices context)
            (make-array (max ints (* 2 (length (step-context-wide-contact-indices context))))
                        :element-type 'i32 :initial-element 0))))
  context)

;;; ======================================================================
;;; The world (physics_world.h)

(define-b2-struct world
  "b2World. Arrays indexed by ids (BODIES, SHAPES, CHAIN-SHAPES, CONTACTS,
JOINTS, ISLANDS, SOLVER-SETS) are sparse and parallel to their id pools;
FAT-AABBS is parallel to SHAPES. Not ported: the arena stack, profile, recording,
scheduler, debug-draw bit sets. Contexts of C callbacks are closed over instead
(PRE-SOLVE-FCN ...). SENSOR-END-EVENTS and CONTACT-END-EVENTS are the two double
buffers, selected by END-EVENT-ARRAY-INDEX."
  (broad-phase (make-broad-phase) :type broad-phase)
  (constraint-graph (make-constraint-graph) :type constraint-graph)
  (body-id-pool (create-id-pool) :type id-pool)
  (bodies (make-body-array) :type body-array)
  (solver-set-id-pool (create-id-pool) :type id-pool)
  (solver-sets (make-solver-set-array) :type solver-set-array)
  (joint-id-pool (create-id-pool) :type id-pool)
  (joints (make-joint-array) :type joint-array)
  (contact-id-pool (create-id-pool) :type id-pool)
  (contacts (make-contact-array) :type contact-array)
  (island-id-pool (create-id-pool) :type id-pool)
  (islands (make-island-array) :type island-array)
  (shape-id-pool (create-id-pool) :type id-pool)
  (chain-id-pool (create-id-pool) :type id-pool)
  (shapes (make-shape-array) :type shape-array)
  (fat-aabbs (make-aabb-array) :type aabb-array)
  (chain-shapes (make-chain-shape-array) :type chain-shape-array)
  (sensors (make-sensor-array) :type sensor-array)
  (task-contexts (make-task-context-array) :type task-context-array)
  (sensor-task-contexts (make-sensor-task-context-array) :type sensor-task-context-array)
  (body-move-events (make-body-move-event-array) :type body-move-event-array)
  (sensor-begin-events (make-sensor-begin-touch-event-array) :type sensor-begin-touch-event-array)
  (contact-begin-events (make-contact-begin-touch-event-array) :type contact-begin-touch-event-array)
  (sensor-end-events (vector (make-sensor-end-touch-event-array) (make-sensor-end-touch-event-array))
                     :type (simple-vector 2))
  (contact-end-events (vector (make-contact-end-touch-event-array) (make-contact-end-touch-event-array))
                      :type (simple-vector 2))
  (end-event-array-index 0 :type (integer 0 1))
  (contact-hit-events (make-contact-hit-event-array) :type contact-hit-event-array)
  (joint-events (make-joint-event-array) :type joint-event-array)
  (step-index 0 :type u64)
  (split-island-id +null-index+ :type i32)
  (gravity v2)
  (hit-event-threshold 0f0 :type single-float)
  (restitution-threshold 0f0 :type single-float)
  (restitution-iterations 0 :type i32)
  (enable-restitution-propagation nil :type boolean)
  (max-linear-speed 0f0 :type single-float)
  (contact-speed 0f0 :type single-float)
  (contact-hertz 0f0 :type single-float)
  (contact-damping-ratio 0f0 :type single-float)
  (contact-recycle-distance 0f0 :type single-float)
  (friction-callback nil :type (or null function))
  (restitution-callback nil :type (or null function))
  (generation 0 :type u16)
  (max-capacity (make-capacity) :type capacity)
  (pre-solve-fcn nil :type (or null function))
  (pre-continuous-fcn nil :type (or null function))
  (custom-filter-fcn nil :type (or null function))
  (worker-count 1 :type i32)
  (simd-width 4 :type (member 4 8))
  (enqueue-task-fcn nil :type (or null function))
  (finish-task-fcn nil :type (or null function))
  (user-task-context nil :type t)
  (step-context (make-step-context) :type step-context)
  ;; port-side per-world state (see the slot users): task.c's STEP-DRIVER
  ;; (world.lisp), the built-in SCHEDULER (scheduler.lisp, made on the first
  ;; step when USE-SCHEDULER), the solver's preallocated task closures
  ;; (solver.lisp), b2SplitIsland's scratch (island.lisp) and the sensor
  ;; overlap task closure (sensor.lisp)
  (step-driver nil :type t)
  (use-scheduler nil :type boolean)
  (scheduler nil :type t)
  (solver-scratch nil :type t)
  (split-scratch nil :type t)
  (sensor-callback nil :type (or null function))
  (user-data nil :type t)
  (inv-h 0f0 :type single-float)
  (inv-dt 0f0 :type single-float)
  (world-id 0 :type u16)
  (enable-sleep nil :type boolean)
  (locked nil :type boolean)
  (enable-warm-starting nil :type boolean)
  (enable-continuous nil :type boolean)
  (in-use nil :type boolean))

(defvar *worlds* (make-array +max-worlds+ :initial-element nil)
  "b2_worlds[B2_MAX_WORLDS]: world WORLD-ID is (svref *worlds* world-id), or NIL
before its first creation. A destroyed world stays here with IN-USE false so its
GENERATION survives, as in box2d.")
(declaim (type (simple-vector #.+max-worlds+) *worlds*))

;;; ------------------------------------------------------------ body.h inlines
;;; Owned by body.lisp (which exports them) but defined here, before their
;;; first callers (sensor.lisp, shape.lisp), so that they are inlined
;;; everywhere: GET-BODY-TRANSFORM-QUICK returns double-floats, which a full
;;; call would box.

(declaim (inline %body-solver-set %body-ref))
(defun %body-solver-set (world set-index)
  (declare (type world world) (type i32 set-index))
  (solver-set-array-ref (world-solver-sets world) set-index))
(defun %body-ref (world body-id)
  (declare (type world world) (type i32 body-id))
  (body-array-ref (world-bodies world) body-id))

(declaim (inline get-body-sim))
(defun get-body-sim (world body)
  "b2GetBodySim: the body sim of BODY in its solver set."
  (declare (type world world) (type body body))
  (body-sim-array-ref (solver-set-body-sims (%body-solver-set world (body-set-index body)))
                      (body-local-index body)))

(declaim (inline get-body-state))
(defun get-body-state (world body)
  "b2GetBodyState: for an awake BODY, the index of its state in the awake set's
flat state array, else NIL; second value: that array's data vector (the
STATES argument of BODY-STATE-LINEAR-VELOCITY etc.)."
  (declare (type world world) (type body body))
  (let ((states (body-state-array-data (solver-set-body-states (%body-solver-set world +awake-set+)))))
    (values (if (= (body-set-index body) +awake-set+) (body-local-index body) nil)
            states)))

(declaim (inline get-body-transform-quick))
(defun get-body-transform-quick (world body)
  "b2GetBodyTransformQuick: the world transform of BODY (px py double, c s)."
  (declare (type world world) (type body body))
  (body-sim-transform (get-body-sim world body)))
