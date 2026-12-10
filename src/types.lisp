;;;; types.lisp -- the public types of types.h and id.h, and types.c (the defaults)
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; See DATA-MODEL.md for the rules every later file follows. In short:
;;;;
;;;; IDS are integers, never objects, so making, storing, comparing and passing
;;;; them never allocates (as long as they are fixnums, i.e. for any realistic
;;;; index). The body/shape/chain/joint id is exactly box2d's b2Store*Id u64:
;;;;     bits 32..63 index1 (int32 bit pattern) | 16..31 world0 | 0..15 generation
;;;; so b2Store*Id / b2Load*Id are the identity. A world id is b2StoreWorldId's
;;;; u32 (index1 << 16 | generation). A contact id has a u32 generation, so it
;;;; cannot use that layout; it is
;;;;     bits 39..63 index1 | 32..38 world0 (< B2_MAX_WORLDS = 128) | 0..31 generation
;;;; and STORE-CONTACT-ID / LOAD-CONTACT-ID convert to box2d's three uint32s.
;;;; index1 is the 1-based index (0 = null), exactly as in box2d. B2_ID_EQUALS
;;;; is ID= (integer =); B2_IS_NULL is <KIND>-ID-NULL-P; the null id is 0.
;;;;
;;;; ENUMS: body type and shape type index arrays in box2d (broad-phase trees,
;;;; the contact registry) and the body type is packed into proxy keys, so both
;;;; are integer constants (+STATIC-BODY+ ..., +CIRCLE-SHAPE+ ...). Joint types
;;;; and task types are keywords.
;;;;
;;;; DEFS are DEFVSTRUCTs (vectors inline, see collision-types.lisp). A b2Pos
;;;; member is a double v2; a b2Transform an XF of singles. The joint defs
;;;; :INCLUDE JOINT-DEF, so box2d's def.base.bodyIdA is (joint-def-body-id-a def)
;;;; on any joint def. Embedded structs (material, filter, capacity) are owned
;;;; sub-objects; copy them with the COPY-*-INTO copiers, never share them.
;;;;
;;;; CALLBACKS are function objects (closures replace void* context); the
;;;; signatures are in the docstrings of the callback types below.

(in-package #:loom-box2d/internal)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(+default-category-bits+ +default-mask-bits+ +secret-cookie+ +name-length+
            define-wxf-accessor define-b2-substruct define-copier
            ;; ids
            world-id body-id shape-id chain-id joint-id contact-id
            make-world-id world-id-index1 world-id-generation world-id-null-p
            store-world-id load-world-id +null-world-id+
            make-body-id body-id-index1 body-id-world0 body-id-generation body-id-null-p
            store-body-id load-body-id +null-body-id+
            make-shape-id shape-id-index1 shape-id-world0 shape-id-generation shape-id-null-p
            store-shape-id load-shape-id +null-shape-id+
            make-chain-id chain-id-index1 chain-id-world0 chain-id-generation chain-id-null-p
            store-chain-id load-chain-id +null-chain-id+
            make-joint-id joint-id-index1 joint-id-world0 joint-id-generation joint-id-null-p
            store-joint-id load-joint-id +null-joint-id+
            make-contact-id contact-id-index1 contact-id-world0 contact-id-generation
            contact-id-null-p store-contact-id load-contact-id +null-contact-id+
            id=
            ;; enums
            body-type +static-body+ +kinematic-body+ +dynamic-body+ +body-type-count+
            shape-type +circle-shape+ +capsule-shape+ +segment-shape+ +polygon-shape+
            +chain-segment-shape+ +shape-type-count+
            joint-type task-type
            ;; callbacks
            friction-callback restitution-callback custom-filter-callback pre-solve-callback
            pre-continuous-callback overlap-result-callback cast-result-callback
            plane-result-callback task-callback enqueue-task-callback finish-task-callback
            ;; filters
            should-filters-collide
            ;; defaults
            default-world-def default-body-def default-filter default-query-filter
            default-shape-def default-surface-material default-chain-def
            default-distance-joint-def default-filter-joint-def default-motor-joint-def
            default-mover-joint-def default-pogo-joint-def default-prismatic-joint-def
            default-revolute-joint-def default-weld-joint-def default-motion-lock-joint-def
            default-wheel-joint-def default-explosion-def)))

(declaim #.*optimize-default*)

;;; ------------------------------------------------------------ constants

(defconstant +default-category-bits+ 1 "B2_DEFAULT_CATEGORY_BITS")
(defconstant +default-mask-bits+ #xFFFFFFFFFFFFFFFF "B2_DEFAULT_MASK_BITS (UINT64_MAX)")
(defconstant +secret-cookie+ 1152023 "B2_SECRET_COOKIE: the internalValue of a valid def")
(defconstant +name-length+ 10 "B2_NAME_LENGTH: body names keep at most this many characters")

;;; ------------------------------------------------------------ struct helpers

(defmacro define-b2-substruct (name parent &rest slots)
  "Like DEFINE-B2-STRUCT, for a struct that :INCLUDEs PARENT (box2d's `base`
member). Accessors of PARENT's slots work on instances of NAME."
  `(progn
     (declaim (inline ,(intern (format nil "MAKE-~a" name))))
     (defvstruct (,name (:include ,parent) (:constructor ,(intern (format nil "MAKE-~a" name)))
                        (:copier nil))
       ,@slots)
     (eval-when (:compile-toplevel :load-toplevel :execute)
       (export-struct ',name))
     ',name))

(defmacro define-wxf-accessor (accessor)
  "A b2WorldTransform member of a DEFVSTRUCT is stored as two composite slots,
NAME-P (a v2 of doubles) and NAME-Q (a rot of singles), because DEFVSTRUCT
stores one element type per composite. This defines ACCESSOR, reading the four
values px py c s (the XF of a world transform) and SETF-able, from the readers
ACCESSOR-P.X ACCESSOR-P.Y ACCESSOR-Q.C ACCESSOR-Q.S. Exported."
  (let ((readers (mapcar (lambda (f) (intern (format nil "~a-~a" accessor f)))
                         '("P.X" "P.Y" "Q.C" "Q.S"))))
    `(progn
       (eval-when (:compile-toplevel :load-toplevel :execute)
         (export ',accessor))
       (defmacro ,accessor (object)
         "The world transform (px py c s) of OBJECT. SETF-able."
         (let ((o (gensym "O")))
           (list '%seq (list (list o object))
                 (cons 'values (mapcar (lambda (r) (list r o)) ',readers)))))
       (define-setf-expander ,accessor (object)
         (let ((o (gensym "O")) (stores (loop repeat 4 collect (gensym "V"))))
           (values (list o) (list object) stores
                   (list 'progn
                         (cons 'setf (loop for r in ',readers for s in stores
                                           append (list (list r o) s)))
                         (cons 'values stores))
                   (list ',accessor o))))
       ',accessor)))

(eval-when (:compile-toplevel :load-toplevel :execute)
  (defun %copier-slot-form (dsd deep)
    (let* ((accessor (sb-kernel:dsd-accessor-name dsd))
           (name (sb-kernel:dsd-name dsd))
           (spec (find name deep :key #'first :test #'string=)))
      (cond (spec `(,(second spec) (,accessor dst) (,accessor src)))
            ((%fixed-numeric-array-type-p (sb-kernel:dsd-type dsd))
             `(replace (,accessor dst) (,accessor src)))
            ((sb-kernel:dsd-read-only dsd)
             (error "DEFINE-COPIER: slot ~a is read-only" name))
            (t `(setf (,accessor dst) (,accessor src)))))))

(defmacro define-copier (name type &key deep skip)
  "Like DEFINE-STRUCT-COPIER (containers.lisp): (NAME dst src) is C's
`*dst = *src` for a struct stored by value, returning DST. In addition,
DEEP is a list of (SLOT COPIER): the slot holds an embedded struct that C stores
by value (a b2Manifold in a b2ContactSim), so it is copied with
(COPIER (slot dst) (slot src)) instead of being shared. SKIP lists slots left
untouched (handled by the caller). Slot names compare by name."
  (let ((dd (sb-kernel:find-defstruct-description type)))
    `(progn
       (declaim (inline ,name))
       (defun ,name (dst src)
         ,(format nil "*dst = *src for ~(~a~)~@[; embedded structs copied deep: ~(~{~a~^ ~}~)~]."
                  type (mapcar #'first deep))
         (declare (type ,type dst src))
         ,@(loop for dsd in (sb-kernel:dd-slots dd)
                 unless (member (sb-kernel:dsd-name dsd) skip :test #'string=)
                   collect (%copier-slot-form dsd deep))
         dst))))

;;; ------------------------------------------------------------ ids (id.h)

(deftype world-id () "b2WorldId, stored as b2StoreWorldId: index1 << 16 | generation" '(unsigned-byte 32))
(deftype body-id () "b2BodyId, stored as b2StoreBodyId (see the file header)" '(unsigned-byte 64))
(deftype shape-id () "b2ShapeId, stored as b2StoreShapeId" '(unsigned-byte 64))
(deftype chain-id () "b2ChainId, stored as b2StoreChainId" '(unsigned-byte 64))
(deftype joint-id () "b2JointId, stored as b2StoreJointId" '(unsigned-byte 64))
(deftype contact-id ()
  "b2ContactId: index1 << 39 | world0 << 32 | generation (u32). See the file header."
  '(unsigned-byte 64))

(defconstant +null-world-id+ 0 "b2_nullWorldId")
(defconstant +null-body-id+ 0 "b2_nullBodyId")
(defconstant +null-shape-id+ 0 "b2_nullShapeId")
(defconstant +null-chain-id+ 0 "b2_nullChainId")
(defconstant +null-joint-id+ 0 "b2_nullJointId")
(defconstant +null-contact-id+ 0 "b2_nullContactId")

(declaim (inline %int32))
(defun %int32 (u)
  "The int32_t with the bit pattern of the uint32 U."
  (declare (type u32 u))
  (- (logxor u #x80000000) #x80000000))

(declaim (inline make-world-id world-id-index1 world-id-generation world-id-null-p
                 store-world-id load-world-id id=))
(defun make-world-id (index1 generation)
  "A b2WorldId {index1, generation}."
  (declare (type u16 index1 generation))
  (logior (ash index1 16) generation))
(defun world-id-index1 (id) "id.index1 (1-based world index, 0 = null)"
  (declare (type world-id id)) (ldb (byte 16 16) id))
(defun world-id-generation (id) "id.generation" (declare (type world-id id)) (ldb (byte 16 0) id))
(defun world-id-null-p (id) "B2_IS_NULL" (declare (type world-id id)) (= 0 (world-id-index1 id)))
(defun store-world-id (id) "b2StoreWorldId: the identity" (declare (type world-id id)) id)
(defun load-world-id (x) "b2LoadWorldId: the identity" (declare (type u32 x)) x)
(defun id= (a b)
  "B2_ID_EQUALS: same index1, world0 and generation. Do not mix id kinds."
  (declare (type (unsigned-byte 64) a b))
  (= a b))

(macrolet ((def (kind c-name)
             (flet ((s (fmt) (intern (format nil fmt kind))))
               `(progn
                  (declaim (inline ,(s "MAKE-~a-ID") ,(s "~a-ID-INDEX1") ,(s "~a-ID-WORLD0")
                                   ,(s "~a-ID-GENERATION") ,(s "~a-ID-NULL-P")
                                   ,(s "STORE-~a-ID") ,(s "LOAD-~a-ID")))
                  (defun ,(s "MAKE-~a-ID") (index1 world0 generation)
                    ,(format nil "A b2~aId {index1, world0, generation}; index1 is an int32." c-name)
                    (declare (type i32 index1) (type u16 world0 generation))
                    (logior (ash (ldb (byte 32 0) index1) 32) (ash world0 16) generation))
                  (defun ,(s "~a-ID-INDEX1") (id)
                    "id.index1: the 1-based index (int32), 0 for a null id."
                    (declare (type (unsigned-byte 64) id))
                    (%int32 (ldb (byte 32 32) id)))
                  (defun ,(s "~a-ID-WORLD0") (id)
                    "id.world0: the 0-based world index."
                    (declare (type (unsigned-byte 64) id))
                    (ldb (byte 16 16) id))
                  (defun ,(s "~a-ID-GENERATION") (id)
                    "id.generation"
                    (declare (type (unsigned-byte 64) id))
                    (ldb (byte 16 0) id))
                  (defun ,(s "~a-ID-NULL-P") (id)
                    "B2_IS_NULL: index1 is zero."
                    (declare (type (unsigned-byte 64) id))
                    (= 0 (ldb (byte 32 32) id)))
                  (defun ,(s "STORE-~a-ID") (id)
                    ,(format nil "b2Store~aId: the identity (the id is stored in this format)." c-name)
                    (declare (type (unsigned-byte 64) id))
                    id)
                  (defun ,(s "LOAD-~a-ID") (x)
                    ,(format nil "b2Load~aId: the identity." c-name)
                    (declare (type (unsigned-byte 64) x))
                    x)))))
  (def "BODY" "Body")
  (def "SHAPE" "Shape")
  (def "CHAIN" "Chain")
  (def "JOINT" "Joint"))

(defconstant +contact-id-world-bits+ (integer-length (1- +max-worlds+))
  "Bits for world0 in a contact id: B2_MAX_WORLDS = 128 worlds need 7.")

(declaim (inline make-contact-id contact-id-index1 contact-id-world0 contact-id-generation
                 contact-id-null-p store-contact-id load-contact-id))
(defun make-contact-id (index1 world0 generation)
  "A b2ContactId {index1, world0, generation}. index1 must be in [0, 2^25)
(a fixnum id, hence allocation-free, below 2^23), world0 below B2_MAX_WORLDS."
  (declare (type (integer 0 #.(1- (ash 1 25))) index1)
           (type (integer 0 #.(1- +max-worlds+)) world0) (type u32 generation))
  (logior (ash index1 (+ 32 +contact-id-world-bits+)) (ash world0 32) generation))
(defun contact-id-index1 (id) "id.index1 (1-based, 0 = null)"
  (declare (type contact-id id)) (ash id (- (+ 32 +contact-id-world-bits+))))
(defun contact-id-world0 (id) "id.world0"
  (declare (type contact-id id)) (ldb (byte +contact-id-world-bits+ 32) id))
(defun contact-id-generation (id) "id.generation (uint32)"
  (declare (type contact-id id)) (ldb (byte 32 0) id))
(defun contact-id-null-p (id) "B2_IS_NULL" (declare (type contact-id id)) (= 0 (contact-id-index1 id)))
(defun store-contact-id (id)
  "b2StoreContactId: the three uint32 values[0..2] = index1, world0, generation."
  (declare (type contact-id id))
  (values (contact-id-index1 id) (contact-id-world0 id) (contact-id-generation id)))
(defun load-contact-id (v0 v1 v2)
  "b2LoadContactId from values[0..2]. Valid ids only (index1 >= 0, world0 < 128)."
  (declare (type u32 v0 v1 v2))
  (let ((index1 (%int32 v0)) (world0 (ldb (byte 16 0) v1)))
    (b2-assert (and (<= 0 index1) (< world0 +max-worlds+)))
    (make-contact-id index1 world0 v2)))

;;; ------------------------------------------------------------ enums

(defconstant +static-body+ 0 "b2_staticBody")
(defconstant +kinematic-body+ 1 "b2_kinematicBody")
(defconstant +dynamic-body+ 2 "b2_dynamicBody")
(defconstant +body-type-count+ 3 "b2_bodyTypeCount")
(deftype body-type () "b2BodyType: +STATIC-BODY+ +KINEMATIC-BODY+ +DYNAMIC-BODY+" '(integer 0 2))

(defconstant +circle-shape+ 0 "b2_circleShape")
(defconstant +capsule-shape+ 1 "b2_capsuleShape")
(defconstant +segment-shape+ 2 "b2_segmentShape")
(defconstant +polygon-shape+ 3 "b2_polygonShape")
(defconstant +chain-segment-shape+ 4 "b2_chainSegmentShape")
(defconstant +shape-type-count+ 5 "b2_shapeTypeCount")
(deftype shape-type () "b2ShapeType: +CIRCLE-SHAPE+ ... +CHAIN-SEGMENT-SHAPE+" '(integer 0 4))

(deftype joint-type ()
  "b2JointType, as keywords (listed in box2d's enum order)."
  '(member :distance :filter :motor :mover :pogo :prismatic :revolute :weld :wheel :motion-lock))

(deftype task-type ()
  "b2TaskType"
  '(member :pairs :collide :tree-rebuild :island-split :solver :finalize :continuous :sensors))

;;; ------------------------------------------------------------ callbacks
;;; All are function objects; box2d's void* context arguments are dropped
;;; (close over what you need). Slots holding them are (or null function).

(deftype friction-callback ()
  "b2FrictionCallbackFcn: (lambda (friction-a user-material-id-a friction-b user-material-id-b))
-> single-float. Frictions single-float, material ids u64."
  'function)
(deftype restitution-callback ()
  "b2RestitutionCallbackFcn: same signature as FRICTION-CALLBACK."
  'function)
(deftype custom-filter-callback ()
  "b2CustomFilterCallbackFcn: (lambda (shape-id-a shape-id-b)) -> generalized boolean,
false to disable the collision."
  'function)
(deftype pre-solve-callback ()
  "b2PreSolveCallbackFcn: (lambda (shape-id-a shape-id-b manifold)); may modify MANIFOLD
(set its point count to 0 to disable the contact). Return value ignored."
  'function)
(deftype pre-continuous-callback ()
  "b2PreContinuousCallbackFcn: (lambda (shape-id-a shape-id-b px py nx ny)) -> generalized
boolean, false to skip the time of impact. PX PY double (b2Pos), NX NY single."
  'function)
(deftype overlap-result-callback ()
  "b2OverlapResultCallbackFcn: (lambda (shape-id)) -> generalized boolean, false to stop."
  'function)
(deftype cast-result-callback ()
  "b2CastResultCallbackFcn: (lambda (shape-id px py nx ny fraction)) -> single-float:
-1 filter, 0 terminate, fraction clip, 1 continue. PX PY double, the rest single."
  'function)
(deftype plane-result-callback ()
  "b2PlaneResultCallbackFcn: (lambda (shape-id plane-result)) -> generalized boolean."
  'function)
(deftype task-callback ()
  "b2TaskCallbackFcn: (lambda ()) -- the task context is closed over."
  'function)
(deftype enqueue-task-callback ()
  "b2EnqueueTaskCallbackFcn: (lambda (task)) where TASK is a TASK-CALLBACK; returns a
user task object, or NIL if the task was executed already. The user context is closed over."
  'function)
(deftype finish-task-callback ()
  "b2FinishTaskCallbackFcn: (lambda (user-task)) waits for a task returned by enqueue."
  'function)

;;; ------------------------------------------------------------ world

(define-b2-struct ray-result
  "b2RayResult. POINT is a world position (double)."
  (shape-id 0 :type shape-id)
  (point v2 double-float)
  (normal v2)
  (fraction 0f0 :type single-float)
  (node-visits 0 :type i32)
  (leaf-visits 0 :type i32)
  (hit nil :type boolean))

(define-b2-struct capacity
  "b2Capacity"
  (static-shape-count 0 :type i32)
  (dynamic-shape-count 0 :type i32)
  (static-body-count 0 :type i32)
  (dynamic-body-count 0 :type i32)
  (contact-count 0 :type i32)
  (arena-byte-count 0 :type i32))

(define-b2-struct world-def
  "b2WorldDef. CAPACITY is an owned b2Capacity. Callbacks are function objects;
USER-TASK-CONTEXT and USER-DATA any Lisp object."
  (gravity v2)
  (restitution-threshold 0f0 :type single-float)
  (restitution-iterations 0 :type i32)
  (enable-restitution-propagation nil :type boolean)
  (hit-event-threshold 0f0 :type single-float)
  (contact-hertz 0f0 :type single-float)
  (contact-damping-ratio 0f0 :type single-float)
  (contact-speed 0f0 :type single-float)
  (maximum-linear-speed 0f0 :type single-float)
  (friction-callback nil :type (or null function))
  (restitution-callback nil :type (or null function))
  (enable-sleep nil :type boolean)
  (enable-continuous nil :type boolean)
  (worker-count 0 :type i32)
  (enqueue-task nil :type (or null function))
  (finish-task nil :type (or null function))
  (user-task-context nil :type t)
  (user-data nil :type t)
  (capacity (make-capacity) :type capacity)
  (internal-value 0 :type i32))

;;; ------------------------------------------------------------ bodies

(define-b2-struct body-def
  "b2BodyDef. POSITION is a b2Pos (double). NAME is NIL or a string (box2d keeps
at most B2_NAME_LENGTH characters)."
  (type 0 :type body-type)
  (position v2 double-float)
  (rotation rot)
  (linear-velocity v2)
  (angular-velocity 0f0 :type single-float)
  (linear-damping 0f0 :type single-float)
  (angular-damping 0f0 :type single-float)
  (gravity-scale 0f0 :type single-float)
  (sleep-threshold 0f0 :type single-float)
  (safety-factor 0f0 :type single-float)
  (name nil :type (or null string))
  (user-data nil :type t)
  (fixed-rotation nil :type boolean)
  (enable-sleep nil :type boolean)
  (is-awake nil :type boolean)
  (is-bullet nil :type boolean)
  (is-enabled nil :type boolean)
  (allow-fast-rotation nil :type boolean)
  (enable-contact-recycling nil :type boolean)
  (internal-value 0 :type i32))

;;; ------------------------------------------------------------ shapes

(define-b2-struct filter
  "b2Filter"
  (category-bits 0 :type u64)
  (mask-bits 0 :type u64)
  (group-index 0 :type i32))

(define-b2-struct query-filter
  "b2QueryFilter"
  (category-bits 0 :type u64)
  (mask-bits 0 :type u64))

(define-b2-struct surface-material
  "b2SurfaceMaterial"
  (friction 0f0 :type single-float)
  (restitution 0f0 :type single-float)
  (rolling-resistance 0f0 :type single-float)
  (tangent-speed 0f0 :type single-float)
  (user-material-id 0 :type u64)
  (custom-color 0 :type u32))

(define-copier copy-filter-into filter)
(define-copier copy-query-filter-into query-filter)
(define-copier copy-surface-material-into surface-material)
(define-copier copy-capacity-into capacity)
(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(copy-filter-into copy-query-filter-into copy-surface-material-into copy-capacity-into)))

(declaim (inline should-filters-collide))
(defun should-filters-collide (filter-a filter-b)
  "b2ShouldFiltersCollide"
  (declare (type filter filter-a filter-b))
  (if (and (= (filter-group-index filter-a) (filter-group-index filter-b))
           (/= (filter-group-index filter-a) 0))
      (> (filter-group-index filter-a) 0)
      (and (/= 0 (logand (filter-mask-bits filter-a) (filter-category-bits filter-b)))
           (/= 0 (logand (filter-category-bits filter-a) (filter-mask-bits filter-b))))))

(define-b2-struct shape-def
  "b2ShapeDef. MATERIAL and FILTER are owned sub-objects."
  (user-data nil :type t)
  (material (make-surface-material) :type surface-material)
  (density 0f0 :type single-float)
  (filter (make-filter) :type filter)
  (enable-custom-filtering nil :type boolean)
  (is-sensor nil :type boolean)
  (enable-sensor-events nil :type boolean)
  (enable-contact-events nil :type boolean)
  (enable-hit-events nil :type boolean)
  (enable-pre-solve-events nil :type boolean)
  (invoke-contact-creation nil :type boolean)
  (update-body-mass nil :type boolean)
  (internal-value 0 :type i32))

(define-b2-struct chain-def
  "b2ChainDef. POINTS is a flat single-float array x0 y0 x1 y1 ... holding (at
least) POINT-COUNT points, or NIL. MATERIALS is a vector of (at least)
MATERIAL-COUNT SURFACE-MATERIALs. Both are cloned by the chain creation."
  (user-data nil :type t)
  (points nil :type (or null (simple-array single-float (*))))
  (point-count 0 :type i32)
  (ghost1 v2)
  (ghost2 v2)
  (materials #() :type simple-vector)
  (material-count 0 :type i32)
  (filter (make-filter) :type filter)
  (is-loop nil :type boolean)
  (enable-sensor-events nil :type boolean)
  (internal-value 0 :type i32))

;;; ------------------------------------------------------------ joints

(define-b2-struct joint-def
  "b2JointDef, the base of every joint def (included, not embedded: the
accessors JOINT-DEF-* work on every joint def)."
  (user-data nil :type t)
  (body-id-a 0 :type body-id)
  (body-id-b 0 :type body-id)
  (local-frame-a xf)
  (local-frame-b xf)
  (force-threshold 0f0 :type single-float)
  (torque-threshold 0f0 :type single-float)
  (constraint-hertz 0f0 :type single-float)
  (constraint-damping-ratio 0f0 :type single-float)
  (draw-scale 0f0 :type single-float)
  (collide-connected nil :type boolean))

(define-b2-substruct distance-joint-def joint-def
  "b2DistanceJointDef"
  (length 0f0 :type single-float)
  (enable-spring nil :type boolean)
  (lower-spring-force 0f0 :type single-float)
  (upper-spring-force 0f0 :type single-float)
  (hertz 0f0 :type single-float)
  (damping-ratio 0f0 :type single-float)
  (enable-limit nil :type boolean)
  (min-length 0f0 :type single-float)
  (max-length 0f0 :type single-float)
  (enable-motor nil :type boolean)
  (max-motor-force 0f0 :type single-float)
  (motor-speed 0f0 :type single-float)
  (internal-value 0 :type i32))

(define-b2-substruct filter-joint-def joint-def
  "b2FilterJointDef"
  (internal-value 0 :type i32))

(define-b2-substruct motor-joint-def joint-def
  "b2MotorJointDef"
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
  (internal-value 0 :type i32))

(define-b2-substruct mover-joint-def joint-def
  "b2MoverJointDef"
  (linear-velocity v2)
  (max-velocity-force v2)
  (internal-value 0 :type i32))

(define-b2-substruct pogo-joint-def joint-def
  "b2PogoJointDef"
  (normal v2)
  (hertz 0f0 :type single-float)
  (damping-ratio 0f0 :type single-float)
  (rest-length 0f0 :type single-float)
  (max-tension-force 0f0 :type single-float)
  (max-compression-force 0f0 :type single-float)
  (impulse 0f0 :type single-float)
  (velocity 0f0 :type single-float)
  (internal-value 0 :type i32))

(define-b2-substruct prismatic-joint-def joint-def
  "b2PrismaticJointDef"
  (enable-spring nil :type boolean)
  (hertz 0f0 :type single-float)
  (damping-ratio 0f0 :type single-float)
  (target-translation 0f0 :type single-float)
  (enable-limit nil :type boolean)
  (lower-translation 0f0 :type single-float)
  (upper-translation 0f0 :type single-float)
  (enable-motor nil :type boolean)
  (max-motor-force 0f0 :type single-float)
  (motor-speed 0f0 :type single-float)
  (internal-value 0 :type i32))

(define-b2-substruct revolute-joint-def joint-def
  "b2RevoluteJointDef"
  (target-angle 0f0 :type single-float)
  (enable-spring nil :type boolean)
  (hertz 0f0 :type single-float)
  (damping-ratio 0f0 :type single-float)
  (max-spring-torque 0f0 :type single-float)
  (enable-limit nil :type boolean)
  (lower-angle 0f0 :type single-float)
  (upper-angle 0f0 :type single-float)
  (enable-motor nil :type boolean)
  (max-motor-torque 0f0 :type single-float)
  (motor-speed 0f0 :type single-float)
  (internal-value 0 :type i32))

(define-b2-substruct weld-joint-def joint-def
  "b2WeldJointDef"
  (linear-hertz 0f0 :type single-float)
  (angular-hertz 0f0 :type single-float)
  (linear-damping-ratio 0f0 :type single-float)
  (angular-damping-ratio 0f0 :type single-float)
  (internal-value 0 :type i32))

(define-b2-substruct motion-lock-joint-def joint-def
  "b2MotionLockJointDef"
  (lock-linear-x nil :type boolean)
  (lock-linear-y nil :type boolean)
  (internal-value 0 :type i32))

(define-b2-substruct wheel-joint-def joint-def
  "b2WheelJointDef"
  (enable-spring nil :type boolean)
  (hertz 0f0 :type single-float)
  (damping-ratio 0f0 :type single-float)
  (enable-limit nil :type boolean)
  (lower-translation 0f0 :type single-float)
  (upper-translation 0f0 :type single-float)
  (enable-motor nil :type boolean)
  (max-motor-torque 0f0 :type single-float)
  (motor-speed 0f0 :type single-float)
  (internal-value 0 :type i32))

(define-b2-struct explosion-def
  "b2ExplosionDef. POSITION is a b2Pos (double)."
  (mask-bits 0 :type u64)
  (position v2 double-float)
  (radius 0f0 :type single-float)
  (falloff 0f0 :type single-float)
  (impulse-per-length 0f0 :type single-float))

;;; ------------------------------------------------------------ tasks

(define-b2-struct task
  "b2Task (the pull model). FCN is a TASK-CALLBACK; CONTEXT any object."
  (fcn nil :type (or null function))
  (context nil :type t)
  (type :pairs :type task-type)
  (deferred nil :type boolean))

(define-b2-struct task-batch
  "b2TaskBatch. TASKS and JOIN-TASKS are vectors of TASK (the first COUNT /
JOIN-COUNT are used)."
  (tasks #() :type simple-vector)
  (count 0 :type i32)
  (join-tasks #() :type simple-vector)
  (join-count 0 :type i32))

;;; ------------------------------------------------------------ counters
;;; b2Profile (timings) is not ported: PORTING.md excludes timer.c profiling.

(define-b2-struct counters
  "b2Counters. COLOR-COUNTS has B2_GRAPH_COLOR_COUNT entries."
  (byte-count 0 :type (integer 0 #.most-positive-fixnum))
  (body-count 0 :type i32)
  (shape-count 0 :type i32)
  (contact-count 0 :type i32)
  (joint-count 0 :type i32)
  (island-count 0 :type i32)
  (stack-used 0 :type i32)
  (static-tree-height 0 :type i32)
  (tree-height 0 :type i32)
  (task-count 0 :type i32)
  (enqueue-count 0 :type i32)
  (color-counts (make-array +graph-color-count+ :element-type 'i32 :initial-element 0)
                :type (simple-array i32 (#.+graph-color-count+)))
  (awake-contact-count 0 :type i32)
  (recycled-contact-count 0 :type i32))

;;; ------------------------------------------------------------ events
;;; box2d's b2SensorEvents / b2ContactEvents / b2BodyEvents / b2JointEvents are
;;; (pointer, count) views of the world's event arrays; the Lisp accessors
;;; return the arrays themselves (as multiple values where there are several).

(define-b2-struct sensor-begin-touch-event
  "b2SensorBeginTouchEvent"
  (sensor-shape-id 0 :type shape-id)
  (visitor-shape-id 0 :type shape-id))

(define-b2-struct sensor-end-touch-event
  "b2SensorEndTouchEvent"
  (sensor-shape-id 0 :type shape-id)
  (visitor-shape-id 0 :type shape-id))

(define-b2-struct contact-begin-touch-event
  "b2ContactBeginTouchEvent"
  (shape-id-a 0 :type shape-id)
  (shape-id-b 0 :type shape-id)
  (contact-id 0 :type contact-id))

(define-b2-struct contact-end-touch-event
  "b2ContactEndTouchEvent"
  (shape-id-a 0 :type shape-id)
  (shape-id-b 0 :type shape-id)
  (contact-id 0 :type contact-id))

(define-b2-struct contact-hit-event
  "b2ContactHitEvent. POINT is a b2Pos (double)."
  (shape-id-a 0 :type shape-id)
  (shape-id-b 0 :type shape-id)
  (contact-id 0 :type contact-id)
  (point v2 double-float)
  (normal v2)
  (approach-speed 0f0 :type single-float))

(define-b2-struct body-move-event
  "b2BodyMoveEvent. TRANSFORM is a b2WorldTransform: (body-move-event-transform e)
gives px py (double) c s (single), SETF-able."
  (user-data nil :type t)
  (transform-p v2 double-float)
  (transform-q rot)
  (body-id 0 :type body-id)
  (fell-asleep nil :type boolean))
(define-wxf-accessor body-move-event-transform)

(define-b2-struct joint-event
  "b2JointEvent"
  (joint-id 0 :type joint-id)
  (user-data nil :type t))

(define-b2-struct contact-data
  "b2ContactData. MANIFOLD is an owned b2Manifold."
  (contact-id 0 :type contact-id)
  (shape-id-a 0 :type shape-id)
  (shape-id-b 0 :type shape-id)
  (manifold (make-manifold) :type manifold))

(macrolet ((def (name)
             (let ((copier (intern (format nil "COPY-~a-INTO" name)))
                   (array (intern (format nil "~a-ARRAY" name))))
               `(progn
                  (define-copier ,copier ,name)
                  (eval-when (:compile-toplevel :load-toplevel :execute) (export ',copier))
                  (define-array-type ,array :element-type ,name
                    :constructor ,(intern (format nil "MAKE-~a" name)) :copier ,copier
                    :documentation ,(format nil "b2Array(b2~a), by value" name))))))
  (def sensor-begin-touch-event)
  (def sensor-end-touch-event)
  (def contact-begin-touch-event)
  (def contact-end-touch-event)
  (def contact-hit-event)
  (def body-move-event)
  (def joint-event))

;;; ------------------------------------------------------------ defaults (types.c, joint.c)
;;; Exactly the values of box2d's b2Default*Def; tested bit for bit against C.

(defun default-world-def ()
  "b2DefaultWorldDef"
  (let ((length-units (the single-float (length-units-per-meter)))
        (def (make-world-def)))
    (setf (world-def-gravity def) (values 0.0f0 -10.0f0)
          (world-def-hit-event-threshold def) (* 1.0f0 length-units)
          (world-def-restitution-threshold def) (* 1.0f0 length-units)
          (world-def-restitution-iterations def) 2
          (world-def-enable-restitution-propagation def) nil
          (world-def-contact-speed def) (* 3.0f0 length-units)
          (world-def-contact-hertz def) 30.0f0
          (world-def-contact-damping-ratio def) 10.0f0
          ;; 400 meters per second, faster than the speed of sound
          (world-def-maximum-linear-speed def) (* 400.0f0 length-units)
          (world-def-enable-sleep def) t
          (world-def-enable-continuous def) t
          (world-def-internal-value def) +secret-cookie+)
    def))

(defun default-body-def ()
  "b2DefaultBodyDef"
  (let ((def (make-body-def)))
    (setf (body-def-type def) +static-body+
          (body-def-rotation def) (with-arithmetic (:f32) (rot-identity))
          (body-def-safety-factor def) 0.5f0
          (body-def-sleep-threshold def) (* 0.05f0 (the single-float (length-units-per-meter)))
          (body-def-gravity-scale def) 1.0f0
          (body-def-enable-sleep def) t
          (body-def-enable-contact-recycling def) t
          (body-def-is-awake def) t
          (body-def-is-enabled def) t
          (body-def-internal-value def) +secret-cookie+)
    def))

(defun default-filter ()
  "b2DefaultFilter"
  (make-filter :category-bits +default-category-bits+ :mask-bits +default-mask-bits+ :group-index 0))

(defun default-query-filter ()
  "b2DefaultQueryFilter"
  (make-query-filter :category-bits +default-category-bits+ :mask-bits +default-mask-bits+))

(defun default-surface-material ()
  "b2DefaultSurfaceMaterial"
  (make-surface-material :friction 0.6f0))

(defun default-shape-def ()
  "b2DefaultShapeDef"
  (make-shape-def :material (make-surface-material :friction 0.6f0)
                  :density 1.0f0
                  :filter (default-filter)
                  :update-body-mass t
                  :invoke-contact-creation t
                  :internal-value +secret-cookie+))

(defun default-chain-def ()
  "b2DefaultChainDef. box2d points MATERIALS at one static default material; here
it is a fresh vector of one default material."
  (let ((def (make-chain-def :materials (vector (make-surface-material :friction 0.6f0))
                             :material-count 1
                             :filter (default-filter)
                             :internal-value +secret-cookie+))
        (inf sb-ext:single-float-positive-infinity))
    ;; using infinity as a sentinel
    (setf (chain-def-ghost1 def) (values inf inf)
          (chain-def-ghost2 def) (values inf inf))
    def))

(defun %set-default-joint-def (def)
  "b2DefaultJointDef (static in joint.c), applied to the base slots of DEF."
  (declare (type joint-def def))
  (setf (joint-def-local-frame-a def) (with-arithmetic (:f32) (xf-identity))
        (joint-def-local-frame-b def) (with-arithmetic (:f32) (xf-identity))
        (joint-def-force-threshold def) +flt-max+
        (joint-def-torque-threshold def) +flt-max+
        (joint-def-constraint-hertz def) 60.0f0
        (joint-def-constraint-damping-ratio def) 2.0f0
        (joint-def-draw-scale def) (the single-float (length-units-per-meter)))
  def)

(defun default-distance-joint-def ()
  "b2DefaultDistanceJointDef"
  (let ((def (%set-default-joint-def (make-distance-joint-def))))
    (setf (distance-joint-def-lower-spring-force def) (- +flt-max+)
          (distance-joint-def-upper-spring-force def) +flt-max+
          (distance-joint-def-length def) 1.0f0
          (distance-joint-def-max-length def) (huge)
          (distance-joint-def-internal-value def) +secret-cookie+)
    def))

(defun default-filter-joint-def ()
  "b2DefaultFilterJointDef"
  (let ((def (%set-default-joint-def (make-filter-joint-def))))
    (setf (filter-joint-def-internal-value def) +secret-cookie+)
    def))

(defun default-motor-joint-def ()
  "b2DefaultMotorJointDef"
  (let ((def (%set-default-joint-def (make-motor-joint-def))))
    (setf (motor-joint-def-internal-value def) +secret-cookie+)
    def))

(defun default-mover-joint-def ()
  "b2DefaultMoverJointDef"
  (let ((def (%set-default-joint-def (make-mover-joint-def))))
    (setf (mover-joint-def-internal-value def) +secret-cookie+)
    def))

(defun default-pogo-joint-def ()
  "b2DefaultPogoJointDef"
  (let ((def (%set-default-joint-def (make-pogo-joint-def))))
    (setf (pogo-joint-def-internal-value def) +secret-cookie+)
    def))

(defun default-prismatic-joint-def ()
  "b2DefaultPrismaticJointDef"
  (let ((def (%set-default-joint-def (make-prismatic-joint-def))))
    (setf (prismatic-joint-def-internal-value def) +secret-cookie+)
    def))

(defun default-revolute-joint-def ()
  "b2DefaultRevoluteJointDef"
  (let ((def (%set-default-joint-def (make-revolute-joint-def))))
    (setf (revolute-joint-def-max-spring-torque def) +flt-max+
          (revolute-joint-def-internal-value def) +secret-cookie+)
    def))

(defun default-weld-joint-def ()
  "b2DefaultWeldJointDef"
  (let ((def (%set-default-joint-def (make-weld-joint-def))))
    (setf (weld-joint-def-internal-value def) +secret-cookie+)
    def))

(defun default-motion-lock-joint-def ()
  "b2DefaultMotionLockJointDef"
  (let ((def (%set-default-joint-def (make-motion-lock-joint-def))))
    (setf (motion-lock-joint-def-internal-value def) +secret-cookie+)
    def))

(defun default-wheel-joint-def ()
  "b2DefaultWheelJointDef"
  (let ((def (%set-default-joint-def (make-wheel-joint-def))))
    (setf (wheel-joint-def-enable-spring def) t
          (wheel-joint-def-hertz def) 1.0f0
          (wheel-joint-def-damping-ratio def) 0.7f0
          (wheel-joint-def-internal-value def) +secret-cookie+)
    def))

(defun default-explosion-def ()
  "b2DefaultExplosionDef"
  (make-explosion-def :mask-bits +default-mask-bits+))
