;;;; joint.lisp -- joints: creation, destruction, the generic joint API and
;;;;   the joint solver dispatch (joint.c, the declarations of joint.h)
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; The structs (JOINT, JOINT-SIM and its per-type members) are in
;;;; world-types.lisp (DATA-MODEL.md 4.8, 4.9). The joint types' own files
;;;; (distance-joint.lisp ... wheel-joint.lisp) provide, for each type T,
;;;; PREPARE-T-JOINT, WARM-START-T-JOINT, SOLVE-T-JOINT and GET-T-JOINT-FORCE /
;;;; -TORQUE, called here by their contract names. The default joint defs of
;;;; joint.c (b2DefaultDistanceJointDef ...) are in types.lisp.
;;;;
;;;; Bookkeeping is box2d's: joint id allocation, the order in which the body
;;;; joint lists are linked, the solver set or graph color a joint lands in,
;;;; island linking and waking, and the remove-swap fix-ups.
;;;;
;;;; Deviations in structure (not in arithmetic or bookkeeping):
;;;;
;;;;  - The static b2CreateJoint is %CREATE-JOINT; it returns the joint and the
;;;;    joint sim as two values (C's b2JointPair).
;;;;  - memset(jointSim, 0, ...) is RESET-JOINT-SIM with the joint's type, so
;;;;    the union member of that type exists (zeroed) from creation on. The
;;;;    per-type `joint->fooJoint = (b2FooJoint){0}` is RESET-FOO-JOINT.
;;;;  - Functions returning b2Vec2 / b2Transform return multiple values;
;;;;    b2Joint_GetConstraintTuning and b2GetJointReaction return
;;;;    (values hertz damping-ratio) / (values force torque) instead of
;;;;    writing through pointers.
;;;;  - b2SolverBlock arguments are SOLVER-BLOCK objects.
;;;;  - B2_REC_* (recording), b2DrawJoint and tracy zones are not ported.
;;;;    b2ValidateSolverSets is called only with :LOOM-BOX2D-DEBUG.

(in-package #:loom-box2d)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(;; joint.h internals
            get-joint-full-id get-joint-sim get-joint-sim-check-type
            destroy-joint-internal
            prepare-joint warm-start-joint solve-joint
            prepare-joints-overflow warm-start-joints-overflow solve-joints-overflow
            prepare-joints-task warm-start-joints-task solve-joints-task
            get-joint-reaction
            ;; creation and destruction
            create-distance-joint create-filter-joint create-motor-joint create-mover-joint
            create-pogo-joint create-prismatic-joint create-revolute-joint create-weld-joint
            create-wheel-joint create-motion-lock-joint destroy-joint
            ;; b2Joint_* API
            joint-get-type joint-get-body-a joint-get-body-b joint-get-world
            joint-set-local-frame-a joint-get-local-frame-a
            joint-set-local-frame-b joint-get-local-frame-b
            joint-set-collide-connected joint-get-collide-connected
            joint-set-user-data joint-get-user-data joint-wake-bodies
            joint-get-constraint-force joint-get-constraint-torque
            joint-get-linear-separation joint-get-angular-separation
            joint-set-constraint-tuning joint-get-constraint-tuning
            joint-set-force-threshold joint-get-force-threshold
            joint-set-torque-threshold joint-get-torque-threshold)))

(declaim #.*optimize-default*)

;;; ======================================================================
;;; Local helpers

(defmacro %joint-check-input (block condition &optional result)
  "B2_CHECK_INPUT / B2_CHECK_INPUT_RETURN: return RESULT from BLOCK if
CONDITION is false (after a B2_ASSERT, active only in debug builds)."
  `(unless ,condition
     (b2-assert ,condition)
     (return-from ,block ,result)))

(defmacro %joint-validate (form)
  "A call of a B2_ENABLE_VALIDATION validator: compiled only with :LOOM-BOX2D-DEBUG."
  #+loom-box2d-debug form
  #-loom-box2d-debug (declare (ignore form))
  #-loom-box2d-debug nil)

(defmacro %with-joint ((world joint) joint-id &body forms)
  "Bind WORLD (b2GetWorld) and JOINT (b2GetJointFullId) for the public JOINT-ID."
  `(let* ((,world (get-world (joint-id-world0 ,joint-id)))
          (,joint (get-joint-full-id ,world ,joint-id)))
     (declare (type world ,world) (type joint ,joint) (ignorable ,joint))
     ,@forms))

(defmacro %with-joint-sim ((world joint sim) joint-id &body forms)
  "As %WITH-JOINT, also binding SIM (b2GetJointSim)."
  `(%with-joint (,world ,joint) ,joint-id
     (let ((,sim (get-joint-sim ,world ,joint)))
       (declare (type joint-sim ,sim))
       ,@forms)))

;;; ======================================================================
;;; Lookup

(defun get-joint-full-id (world joint-id)
  "b2GetJointFullId: the joint of the public JOINT-ID."
  (declare (type world world) (type joint-id joint-id))
  (let* ((id (1- (joint-id-index1 joint-id)))
         (joint (joint-array-ref (world-joints world) id)))
    (b2-assert (and (= (joint-joint-id joint) id)
                    (= (joint-generation joint) (joint-id-generation joint-id))))
    joint))

(defun get-joint-sim (world joint)
  "b2GetJointSim: JOINT's sim, in its graph color when awake, else in its
solver set."
  (declare (type world world) (type joint joint))
  (if (= (joint-set-index joint) +awake-set+)
      (progn
        (b2-assert (and (<= 0 (joint-color-index joint)) (< (joint-color-index joint) +graph-color-count+)))
        (joint-sim-array-ref (graph-color-joint-sims
                              (graph-color (world-constraint-graph world) (joint-color-index joint)))
                             (joint-local-index joint)))
      (joint-sim-array-ref (solver-set-joint-sims
                            (solver-set-array-ref (world-solver-sets world) (joint-set-index joint)))
                           (joint-local-index joint))))

(defun get-joint-sim-check-type (joint-id type)
  "b2GetJointSimCheckType: the sim of the public JOINT-ID, which must be of
joint TYPE; NIL when the world is locked."
  (declare (type joint-id joint-id) (type joint-type type) (ignorable type))
  (let ((world (get-world (joint-id-world0 joint-id))))
    (b2-assert (not (world-locked world)))
    (when (world-locked world)
      (return-from get-joint-sim-check-type nil))
    (let ((joint (get-joint-full-id world joint-id)))
      (b2-assert (eq (joint-type joint) type))
      (let ((joint-sim (get-joint-sim world joint)))
        (b2-assert (eq (joint-sim-type joint-sim) type))
        joint-sim))))

;;; ======================================================================
;;; Creation

(defun %destroy-contacts-between-bodies (world body-a body-b)
  "b2DestroyContactsBetweenBodies (static): destroy every contact between
BODY-A and BODY-B, walking the shorter contact list."
  (declare (type world world) (type body body-a body-b))
  (let ((contact-key 0) (other-body-id 0))
    (declare (type i32 contact-key other-body-id))
    ;; use the smaller of the two contact lists
    (if (< (body-contact-count body-a) (body-contact-count body-b))
        (setf contact-key (body-head-contact-key body-a)
              other-body-id (body-id body-b))
        (setf contact-key (body-head-contact-key body-b)
              other-body-id (body-id body-a)))
    (let ((contacts (world-contacts world)))
      ;; destroy the contacts
      (loop while (/= contact-key +null-index+)
            do (let* ((contact-id (ash contact-key -1))
                      (edge-index (logand contact-key 1))
                      (contact (contact-array-ref contacts contact-id)))
                 (setf contact-key (contact-edge-next-key contact edge-index))
                 (let ((other-edge-index (logxor edge-index 1)))
                   (when (= (contact-edge-body-id contact other-edge-index) other-body-id)
                     ;; Careful, this removes the contact from the current doubly linked list
                     (destroy-contact world contact)))))))
  (%joint-validate (validate-solver-sets world))
  nil)

(defun %is-valid-joint-def (def)
  "b2IsValidJointDef (static)"
  (declare (type joint-def def))
  (and (xf-valid-p (joint-def-local-frame-a def))
       (xf-valid-p (joint-def-local-frame-b def))
       (valid-float-p (joint-def-force-threshold def)) (>= (joint-def-force-threshold def) 0f0)
       (valid-float-p (joint-def-torque-threshold def)) (>= (joint-def-torque-threshold def) 0f0)
       (valid-float-p (joint-def-constraint-hertz def)) (>= (joint-def-constraint-hertz def) 0f0)
       (valid-float-p (joint-def-constraint-damping-ratio def))
       (>= (joint-def-constraint-damping-ratio def) 0f0)
       (valid-float-p (joint-def-draw-scale def))))

(defun %emplace-zero-joint-sim (world set-index joint joint-id body-id-a body-id-b type)
  "The emplace + memset + id fields of b2CreateJoint for a joint stored in
solver set SET-INDEX (not the awake set)."
  (declare (type world world) (type i32 set-index joint-id body-id-a body-id-b)
           (type joint joint) (type joint-type type))
  (let ((set (solver-set-array-ref (world-solver-sets world) set-index)))
    (setf (joint-set-index joint) set-index
          (joint-local-index joint) (joint-sim-array-count (solver-set-joint-sims set)))
    (let ((joint-sim (joint-sim-array-emplace (solver-set-joint-sims set))))
      (reset-joint-sim joint-sim type)
      (setf (joint-sim-joint-id joint-sim) joint-id
            (joint-sim-body-id-a joint-sim) body-id-a
            (joint-sim-body-id-b joint-sim) body-id-b)
      joint-sim)))

(defun %create-joint (world def type)
  "b2CreateJoint (static): create a joint of TYPE from the base def DEF: id,
body joint lists, solver set or graph color, island link. Returns the joint
and its (zeroed) sim as two values; the caller fills the type's member."
  (declare (type world world) (type joint-def def) (type joint-type type))
  (b2-assert (xf-valid-p (joint-def-local-frame-a def)))
  (b2-assert (xf-valid-p (joint-def-local-frame-b def)))
  (b2-assert (= (world-world-id world) (body-id-world0 (joint-def-body-id-a def))))
  (b2-assert (= (world-world-id world) (body-id-world0 (joint-def-body-id-b def))))
  (b2-assert (not (id= (joint-def-body-id-a def) (joint-def-body-id-b def))))
  (let ((body-a (get-body-full-id world (joint-def-body-id-a def)))
        (body-b (get-body-full-id world (joint-def-body-id-b def))))
    ;; If the joint prevents collisions, then destroy all contacts between attached bodies.
    ;; Do this first so world arrays are not disturbed in the following code.
    (unless (joint-def-collide-connected def)
      (%destroy-contacts-between-bodies world body-a body-b))
    (let* ((body-id-a (body-id body-a))
           (body-id-b (body-id body-b))
           (max-set-index (max (body-set-index body-a) (body-set-index body-b)))
           ;; Create joint id and joint
           (joint-id (alloc-id (world-joint-id-pool world)))
           (joints (world-joints world)))
      (declare (type i32 body-id-a body-id-b max-set-index joint-id))
      (when (= joint-id (joint-array-count joints))
        ;; b2Array_Push( world->joints, (b2Joint){ 0 } ): every field is set
        ;; below except the generation, which starts at zero
        (setf (joint-generation (joint-array-emplace joints)) 0))
      (let ((joint (joint-array-ref joints joint-id))
            (joint-sim nil))
        (setf (joint-joint-id joint) joint-id
              (joint-user-data joint) (joint-def-user-data def)
              (joint-generation joint) (ldb (byte 16 0) (1+ (joint-generation joint)))
              (joint-set-index joint) +null-index+
              (joint-color-index joint) +null-index+
              (joint-local-index joint) +null-index+
              (joint-island-id joint) +null-index+
              (joint-island-index joint) +null-index+
              (joint-draw-scale joint) (joint-def-draw-scale def)
              (joint-type joint) type
              (joint-collide-connected joint) (joint-def-collide-connected def))

        ;; Doubly linked list on bodyA
        (setf (joint-edge-body-id joint 0) body-id-a
              (joint-edge-prev-key joint 0) +null-index+
              (joint-edge-next-key joint 0) (body-head-joint-key body-a))
        (let ((key-a (logior (ash joint-id 1) 0)))
          (when (/= (body-head-joint-key body-a) +null-index+)
            (let ((joint-a (joint-array-ref joints (ash (body-head-joint-key body-a) -1))))
              (setf (joint-edge-prev-key joint-a (logand (body-head-joint-key body-a) 1)) key-a)))
          (setf (body-head-joint-key body-a) key-a)
          (incf (body-joint-count body-a)))

        ;; Doubly linked list on bodyB
        (setf (joint-edge-body-id joint 1) body-id-b
              (joint-edge-prev-key joint 1) +null-index+
              (joint-edge-next-key joint 1) (body-head-joint-key body-b))
        (let ((key-b (logior (ash joint-id 1) 1)))
          (when (/= (body-head-joint-key body-b) +null-index+)
            (let ((joint-b (joint-array-ref joints (ash (body-head-joint-key body-b) -1))))
              (setf (joint-edge-prev-key joint-b (logand (body-head-joint-key body-b) 1)) key-b)))
          (setf (body-head-joint-key body-b) key-b)
          (incf (body-joint-count body-b)))

        (cond ((or (= (body-set-index body-a) +disabled-set+)
                   (= (body-set-index body-b) +disabled-set+))
               ;; if either body is disabled, create in disabled set
               (setf joint-sim (%emplace-zero-joint-sim world +disabled-set+ joint joint-id
                                                        body-id-a body-id-b type)))
              ((and (/= (body-type body-a) +dynamic-body+)
                    (/= (body-type body-b) +dynamic-body+))
               ;; joint is not attached to a dynamic body
               (setf joint-sim (%emplace-zero-joint-sim world +static-set+ joint joint-id
                                                        body-id-a body-id-b type)))
              ((or (= (body-set-index body-a) +awake-set+)
                   (= (body-set-index body-b) +awake-set+))
               ;; if either body is sleeping, wake it
               (when (>= max-set-index +first-sleeping-set+)
                 (wake-solver-set world max-set-index))
               (setf (joint-set-index joint) +awake-set+)
               (setf joint-sim (create-joint-in-graph world joint))
               (setf (joint-sim-joint-id joint-sim) joint-id
                     (joint-sim-body-id-a joint-sim) body-id-a
                     (joint-sim-body-id-b joint-sim) body-id-b))
              (t
               ;; joint connected between sleeping and/or static bodies
               (b2-assert (or (>= (body-set-index body-a) +first-sleeping-set+)
                              (>= (body-set-index body-b) +first-sleeping-set+)))
               (b2-assert (or (/= (body-set-index body-a) +static-set+)
                              (/= (body-set-index body-b) +static-set+)))
               ;; joint should go into the sleeping set (not static set)
               (let ((set-index max-set-index))
                 (declare (type i32 set-index))
                 ;; the ids must be set to accommodate the merge below
                 (setf joint-sim (%emplace-zero-joint-sim world set-index joint joint-id
                                                          body-id-a body-id-b type))
                 (when (and (/= (body-set-index body-a) (body-set-index body-b))
                            (>= (body-set-index body-a) +first-sleeping-set+)
                            (>= (body-set-index body-b) +first-sleeping-set+))
                   ;; merge sleeping sets
                   (merge-solver-sets world (body-set-index body-a) (body-set-index body-b))
                   (b2-assert (= (body-set-index body-a) (body-set-index body-b)))
                   ;; fix potentially invalid set index
                   (setf set-index (body-set-index body-a))
                   ;; Careful! The joint sim was moved by the set merge.
                   (setf joint-sim (joint-sim-array-ref
                                    (solver-set-joint-sims (solver-set-array-ref (world-solver-sets world)
                                                                                 set-index))
                                    (joint-local-index joint))))
                 (b2-assert (= (joint-set-index joint) set-index)))))

        (let ((joint-sim joint-sim))
          (declare (type joint-sim joint-sim))
          (setf (joint-sim-local-frame-a joint-sim) (joint-def-local-frame-a def)
                (joint-sim-local-frame-b joint-sim) (joint-def-local-frame-b def)
                (joint-sim-type joint-sim) type
                (joint-sim-constraint-hertz joint-sim) (joint-def-constraint-hertz def)
                (joint-sim-constraint-damping-ratio joint-sim) (joint-def-constraint-damping-ratio def)
                (joint-sim-constraint-softness joint-sim) (softness 0f0 1f0 0f0))
          (b2-assert (and (valid-float-p (joint-def-force-threshold def))
                          (>= (joint-def-force-threshold def) 0f0)))
          (b2-assert (and (valid-float-p (joint-def-torque-threshold def))
                          (>= (joint-def-torque-threshold def) 0f0)))
          (setf (joint-sim-force-threshold joint-sim) (joint-def-force-threshold def)
                (joint-sim-torque-threshold joint-sim) (joint-def-torque-threshold def))
          (b2-assert (= (joint-sim-joint-id joint-sim) joint-id))
          (b2-assert (= (joint-sim-body-id-a joint-sim) body-id-a))
          (b2-assert (= (joint-sim-body-id-b joint-sim) body-id-b))

          (when (> (joint-set-index joint) +disabled-set+)
            ;; Add edge to island graph
            (link-joint world joint))

          (%joint-validate (validate-solver-sets world))

          (values joint joint-sim))))))

(defmacro %define-create-joint (name c-name def-type joint-type (def-var sim-var world-var) checks
                                &body fill)
  "Define the public b2CreateXJoint NAME: CHECKS (B2_CHECK_INPUT_RETURN
conditions on DEF-VAR; (:assert x) is a plain B2_ASSERT), the locked check,
%CREATE-JOINT, then FILL with SIM-VAR bound to the new joint sim. Returns the
new joint id."
  (let ((world-id (gensym "WORLD-ID")) (joint (gensym "JOINT")))
    `(defun ,name (,world-id ,def-var)
       ,(format nil "~a: create a ~(~a~) joint from DEF; returns its JOINT-ID, or
+NULL-JOINT-ID+ for invalid input or a locked world." c-name joint-type)
       (declare (type world-id ,world-id) (type ,def-type ,def-var))
       ;; B2_CHECK_DEF
       (b2-assert (= (,(intern (format nil "~a-INTERNAL-VALUE" def-type)) ,def-var) +secret-cookie+))
       (%joint-check-input ,name (%is-valid-joint-def ,def-var) +null-joint-id+)
       ,@(loop for c in checks
               collect (if (and (consp c) (eq (first c) :assert))
                           `(b2-assert ,(second c))
                           `(%joint-check-input ,name ,c +null-joint-id+)))
       (let ((,world-var (get-world-from-id ,world-id)))
         (declare (type world ,world-var))
         (b2-assert (not (world-locked ,world-var)))
         (when (world-locked ,world-var)
           (return-from ,name +null-joint-id+))
         (multiple-value-bind (,joint ,sim-var) (%create-joint ,world-var ,def-var ,joint-type)
           (declare (type joint ,joint) (type joint-sim ,sim-var))
           ,@fill
           (make-joint-id (1+ (joint-sim-joint-id ,sim-var)) (world-world-id ,world-var)
                          (joint-generation ,joint)))))))

(%define-create-joint create-distance-joint "b2CreateDistanceJoint" distance-joint-def :distance
    (def sim world)
    ((and (valid-float-p (distance-joint-def-length def)) (> (distance-joint-def-length def) 0f0))
     (valid-float-p (distance-joint-def-hertz def))
     (valid-float-p (distance-joint-def-damping-ratio def))
     (valid-float-p (distance-joint-def-min-length def))
     (valid-float-p (distance-joint-def-max-length def))
     (valid-float-p (distance-joint-def-max-motor-force def))
     (valid-float-p (distance-joint-def-motor-speed def))
     (valid-float-p (distance-joint-def-lower-spring-force def))
     (valid-float-p (distance-joint-def-upper-spring-force def))
     (:assert (<= (distance-joint-def-lower-spring-force def)
                  (distance-joint-def-upper-spring-force def))))
  (let ((j (joint-sim-distance-joint sim)))
    (reset-distance-joint j)
    (setf (distance-joint-length j) (max-float (distance-joint-def-length def) (linear-slop))
          (distance-joint-hertz j) (distance-joint-def-hertz def)
          (distance-joint-damping-ratio j) (distance-joint-def-damping-ratio def)
          (distance-joint-min-length j) (max-float (distance-joint-def-min-length def) (linear-slop))
          (distance-joint-max-length j) (max-float (distance-joint-def-min-length def)
                                                   (distance-joint-def-max-length def))
          (distance-joint-max-motor-force j) (distance-joint-def-max-motor-force def)
          (distance-joint-motor-speed j) (distance-joint-def-motor-speed def)
          (distance-joint-enable-spring j) (distance-joint-def-enable-spring def)
          (distance-joint-lower-spring-force j) (min-float (distance-joint-def-lower-spring-force def)
                                                           (distance-joint-def-upper-spring-force def))
          (distance-joint-upper-spring-force j) (max-float (distance-joint-def-lower-spring-force def)
                                                           (distance-joint-def-upper-spring-force def))
          (distance-joint-enable-limit j) (distance-joint-def-enable-limit def)
          (distance-joint-enable-motor j) (distance-joint-def-enable-motor def)
          (distance-joint-impulse j) 0f0
          (distance-joint-lower-impulse j) 0f0
          (distance-joint-upper-impulse j) 0f0
          (distance-joint-motor-impulse j) 0f0)))

(%define-create-joint create-filter-joint "b2CreateFilterJoint" filter-joint-def :filter
    (def sim world)
    ())

(%define-create-joint create-motor-joint "b2CreateMotorJoint" motor-joint-def :motor
    (def sim world)
    ((v2-valid-p (motor-joint-def-linear-velocity def))
     (valid-float-p (motor-joint-def-max-velocity-force def))
     (valid-float-p (motor-joint-def-angular-velocity def))
     (valid-float-p (motor-joint-def-max-velocity-torque def))
     (valid-float-p (motor-joint-def-linear-hertz def))
     (valid-float-p (motor-joint-def-linear-damping-ratio def))
     (valid-float-p (motor-joint-def-max-spring-force def))
     (valid-float-p (motor-joint-def-angular-hertz def))
     (valid-float-p (motor-joint-def-angular-damping-ratio def))
     (valid-float-p (motor-joint-def-max-spring-torque def)))
  (let ((j (joint-sim-motor-joint sim)))
    (reset-motor-joint j)
    (setf (motor-joint-linear-velocity j) (motor-joint-def-linear-velocity def)
          (motor-joint-max-velocity-force j) (motor-joint-def-max-velocity-force def)
          (motor-joint-angular-velocity j) (motor-joint-def-angular-velocity def)
          (motor-joint-max-velocity-torque j) (motor-joint-def-max-velocity-torque def)
          (motor-joint-linear-hertz j) (motor-joint-def-linear-hertz def)
          (motor-joint-linear-damping-ratio j) (motor-joint-def-linear-damping-ratio def)
          (motor-joint-max-spring-force j) (motor-joint-def-max-spring-force def)
          (motor-joint-angular-hertz j) (motor-joint-def-angular-hertz def)
          (motor-joint-angular-damping-ratio j) (motor-joint-def-angular-damping-ratio def)
          (motor-joint-max-spring-torque j) (motor-joint-def-max-spring-torque def))))

(%define-create-joint create-mover-joint "b2CreateMoverJoint" mover-joint-def :mover
    (def sim world)
    ((v2-valid-p (mover-joint-def-linear-velocity def))
     (v2-valid-p (mover-joint-def-max-velocity-force def)))
  (let ((j (joint-sim-mover-joint sim)))
    (reset-mover-joint j)
    (setf (mover-joint-linear-velocity j) (mover-joint-def-linear-velocity def)
          (mover-joint-max-velocity-force j) (mover-joint-def-max-velocity-force def))))

(%define-create-joint create-pogo-joint "b2CreatePogoJoint" pogo-joint-def :pogo
    (def sim world)
    ((v2-valid-p (pogo-joint-def-normal def))
     (and (valid-float-p (pogo-joint-def-rest-length def)) (>= (pogo-joint-def-rest-length def) 0f0))
     (and (valid-float-p (pogo-joint-def-hertz def)) (>= (pogo-joint-def-hertz def) 0f0))
     (and (valid-float-p (pogo-joint-def-damping-ratio def)) (>= (pogo-joint-def-damping-ratio def) 0f0))
     (and (valid-float-p (pogo-joint-def-max-tension-force def))
          (>= (pogo-joint-def-max-tension-force def) 0f0))
     (and (valid-float-p (pogo-joint-def-max-compression-force def))
          (>= (pogo-joint-def-max-compression-force def) 0f0))
     (valid-float-p (pogo-joint-def-impulse def))
     (valid-float-p (pogo-joint-def-velocity def)))
  (let ((j (joint-sim-pogo-joint sim)))
    (reset-pogo-joint j)
    (setf (pogo-joint-rest-length j) (pogo-joint-def-rest-length def)
          (pogo-joint-hertz j) (pogo-joint-def-hertz def)
          (pogo-joint-damping-ratio j) (pogo-joint-def-damping-ratio def)
          (pogo-joint-max-tension-force j) (pogo-joint-def-max-tension-force def)
          (pogo-joint-max-compression-force j) (pogo-joint-def-max-compression-force def)
          (pogo-joint-normal j) (pogo-joint-def-normal def)
          (pogo-joint-impulse j) (pogo-joint-def-impulse def)
          (pogo-joint-velocity j) (pogo-joint-def-velocity def))))

(%define-create-joint create-prismatic-joint "b2CreatePrismaticJoint" prismatic-joint-def :prismatic
    (def sim world)
    ((valid-float-p (prismatic-joint-def-hertz def))
     (valid-float-p (prismatic-joint-def-damping-ratio def))
     (valid-float-p (prismatic-joint-def-target-translation def))
     (valid-float-p (prismatic-joint-def-lower-translation def))
     (valid-float-p (prismatic-joint-def-upper-translation def))
     (valid-float-p (prismatic-joint-def-max-motor-force def))
     (valid-float-p (prismatic-joint-def-motor-speed def))
     (:assert (<= (prismatic-joint-def-lower-translation def)
                  (prismatic-joint-def-upper-translation def))))
  (let ((j (joint-sim-prismatic-joint sim)))
    (reset-prismatic-joint j)
    (setf (prismatic-joint-hertz j) (prismatic-joint-def-hertz def)
          (prismatic-joint-damping-ratio j) (prismatic-joint-def-damping-ratio def)
          (prismatic-joint-target-translation j) (prismatic-joint-def-target-translation def)
          (prismatic-joint-lower-translation j) (min-float (prismatic-joint-def-lower-translation def)
                                                           (prismatic-joint-def-upper-translation def))
          (prismatic-joint-upper-translation j) (max-float (prismatic-joint-def-lower-translation def)
                                                           (prismatic-joint-def-upper-translation def))
          (prismatic-joint-max-motor-force j) (prismatic-joint-def-max-motor-force def)
          (prismatic-joint-motor-speed j) (prismatic-joint-def-motor-speed def)
          (prismatic-joint-enable-spring j) (prismatic-joint-def-enable-spring def)
          (prismatic-joint-enable-limit j) (prismatic-joint-def-enable-limit def)
          (prismatic-joint-enable-motor j) (prismatic-joint-def-enable-motor def))))

(%define-create-joint create-revolute-joint "b2CreateRevoluteJoint" revolute-joint-def :revolute
    (def sim world)
    ((valid-float-p (revolute-joint-def-target-angle def))
     (valid-float-p (revolute-joint-def-hertz def))
     (valid-float-p (revolute-joint-def-damping-ratio def))
     (valid-float-p (revolute-joint-def-max-spring-torque def))
     (valid-float-p (revolute-joint-def-lower-angle def))
     (valid-float-p (revolute-joint-def-upper-angle def))
     (valid-float-p (revolute-joint-def-max-motor-torque def))
     (valid-float-p (revolute-joint-def-motor-speed def))
     (:assert (<= (revolute-joint-def-lower-angle def) (revolute-joint-def-upper-angle def))))
  (let ((j (joint-sim-revolute-joint sim)))
    (reset-revolute-joint j)
    (setf (revolute-joint-target-angle j) (clamp (revolute-joint-def-target-angle def)
                                                 (- +b2-pi+) +b2-pi+)
          (revolute-joint-hertz j) (revolute-joint-def-hertz def)
          (revolute-joint-damping-ratio j) (revolute-joint-def-damping-ratio def)
          (revolute-joint-max-spring-torque j) (max-float 0f0 (revolute-joint-def-max-spring-torque def)))
    (let ((lower-angle (min-float (revolute-joint-def-lower-angle def) (revolute-joint-def-upper-angle def)))
          (upper-angle (max-float (revolute-joint-def-lower-angle def) (revolute-joint-def-upper-angle def))))
      (declare (type single-float lower-angle upper-angle))
      (setf (revolute-joint-lower-angle j) (clamp lower-angle (* -0.99f0 +b2-pi+) (* 0.99f0 +b2-pi+))
            (revolute-joint-upper-angle j) (clamp upper-angle (* -0.99f0 +b2-pi+) (* 0.99f0 +b2-pi+))))
    (setf (revolute-joint-max-motor-torque j) (revolute-joint-def-max-motor-torque def)
          (revolute-joint-motor-speed j) (revolute-joint-def-motor-speed def)
          (revolute-joint-enable-spring j) (revolute-joint-def-enable-spring def)
          (revolute-joint-enable-limit j) (revolute-joint-def-enable-limit def)
          (revolute-joint-enable-motor j) (revolute-joint-def-enable-motor def))))

(%define-create-joint create-weld-joint "b2CreateWeldJoint" weld-joint-def :weld
    (def sim world)
    ((valid-float-p (weld-joint-def-linear-hertz def))
     (valid-float-p (weld-joint-def-angular-hertz def))
     (valid-float-p (weld-joint-def-linear-damping-ratio def))
     (valid-float-p (weld-joint-def-angular-damping-ratio def)))
  (let ((j (joint-sim-weld-joint sim)))
    (reset-weld-joint j)
    (setf (weld-joint-linear-hertz j) (weld-joint-def-linear-hertz def)
          (weld-joint-linear-damping-ratio j) (weld-joint-def-linear-damping-ratio def)
          (weld-joint-angular-hertz j) (weld-joint-def-angular-hertz def)
          (weld-joint-angular-damping-ratio j) (weld-joint-def-angular-damping-ratio def)
          (weld-joint-linear-impulse j) (values 0f0 0f0)
          (weld-joint-angular-impulse j) 0f0)))

(%define-create-joint create-wheel-joint "b2CreateWheelJoint" wheel-joint-def :wheel
    (def sim world)
    ((valid-float-p (wheel-joint-def-hertz def))
     (valid-float-p (wheel-joint-def-damping-ratio def))
     (valid-float-p (wheel-joint-def-lower-translation def))
     (valid-float-p (wheel-joint-def-upper-translation def))
     (valid-float-p (wheel-joint-def-max-motor-torque def))
     (valid-float-p (wheel-joint-def-motor-speed def))
     (:assert (<= (wheel-joint-def-lower-translation def) (wheel-joint-def-upper-translation def))))
  (let ((j (joint-sim-wheel-joint sim)))
    (reset-wheel-joint j)
    (setf (wheel-joint-perp-mass j) 0f0
          (wheel-joint-axial-mass j) 0f0
          (wheel-joint-motor-impulse j) 0f0
          (wheel-joint-lower-impulse j) 0f0
          (wheel-joint-upper-impulse j) 0f0
          (wheel-joint-lower-translation j) (min-float (wheel-joint-def-lower-translation def)
                                                       (wheel-joint-def-upper-translation def))
          (wheel-joint-upper-translation j) (max-float (wheel-joint-def-lower-translation def)
                                                       (wheel-joint-def-upper-translation def))
          (wheel-joint-max-motor-torque j) (wheel-joint-def-max-motor-torque def)
          (wheel-joint-motor-speed j) (wheel-joint-def-motor-speed def)
          (wheel-joint-hertz j) (wheel-joint-def-hertz def)
          (wheel-joint-damping-ratio j) (wheel-joint-def-damping-ratio def)
          (wheel-joint-enable-spring j) (wheel-joint-def-enable-spring def)
          (wheel-joint-enable-limit j) (wheel-joint-def-enable-limit def)
          (wheel-joint-enable-motor j) (wheel-joint-def-enable-motor def))))

(%define-create-joint create-motion-lock-joint "b2CreateMotionLockJoint" motion-lock-joint-def :motion-lock
    (def sim world)
    ()
  (let ((j (joint-sim-motion-lock-joint sim)))
    (reset-motion-lock-joint j)
    (setf (sbit (motion-lock-joint-lock-linear j) 0) (if (motion-lock-joint-def-lock-linear-x def) 1 0)
          (sbit (motion-lock-joint-lock-linear j) 1) (if (motion-lock-joint-def-lock-linear-y def) 1 0))))

;;; ======================================================================
;;; Destruction

(defmacro %unlink-joint-edge (world joint edge body)
  "Remove JOINT's edge EDGE from BODY's doubly linked joint list."
  (let ((prev (gensym "PREV")) (next (gensym "NEXT")) (joints (gensym "JOINTS")))
    `(let ((,prev (joint-edge-prev-key ,joint ,edge))
           (,next (joint-edge-next-key ,joint ,edge))
           (,joints (world-joints ,world)))
       (declare (type i32 ,prev ,next))
       (when (/= ,prev +null-index+)
         (setf (joint-edge-next-key (joint-array-ref ,joints (ash ,prev -1)) (logand ,prev 1)) ,next))
       (when (/= ,next +null-index+)
         (setf (joint-edge-prev-key (joint-array-ref ,joints (ash ,next -1)) (logand ,next 1)) ,prev))
       (when (= (body-head-joint-key ,body) (logior (ash (joint-joint-id ,joint) 1) ,edge))
         (setf (body-head-joint-key ,body) ,next))
       (decf (body-joint-count ,body)))))

(defun destroy-joint-internal (world joint)
  "b2DestroyJointInternal: unlink JOINT from its bodies and island, remove its
sim from its set or graph color, free its id (keeping the generation) and
wake both bodies."
  (declare (type world world) (type joint joint))
  (let* ((joint-id (joint-joint-id joint))
         (body-a (body-array-ref (world-bodies world) (joint-edge-body-id joint 0)))
         (body-b (body-array-ref (world-bodies world) (joint-edge-body-id joint 1))))
    (declare (type i32 joint-id))
    ;; Remove from body A
    (%unlink-joint-edge world joint 0 body-a)
    ;; Remove from body B
    (%unlink-joint-edge world joint 1 body-b)

    (if (/= (joint-island-id joint) +null-index+)
        (progn
          (b2-assert (> (joint-set-index joint) +disabled-set+))
          (unlink-joint world joint))
        (b2-assert (<= (joint-set-index joint) +disabled-set+)))

    ;; Remove joint from solver set that owns it
    (let ((set-index (joint-set-index joint))
          (local-index (joint-local-index joint)))
      (declare (type i32 set-index local-index))
      (if (= set-index +awake-set+)
          (remove-joint-from-graph world (joint-edge-body-id joint 0) (joint-edge-body-id joint 1)
                                   (joint-color-index joint) local-index)
          (let* ((set (solver-set-array-ref (world-solver-sets world) set-index))
                 (moved-index (joint-sim-array-remove-swap (solver-set-joint-sims set) local-index)))
            (when (/= moved-index +null-index+)
              ;; Fix moved joint
              (let* ((moved-joint-sim (joint-sim-array-ref (solver-set-joint-sims set) local-index))
                     (moved-joint (joint-array-ref (world-joints world) (joint-sim-joint-id moved-joint-sim))))
                (b2-assert (= (joint-local-index moved-joint) moved-index))
                (setf (joint-local-index moved-joint) local-index))))))

    ;; Free joint and id (preserve joint generation)
    (setf (joint-set-index joint) +null-index+
          (joint-local-index joint) +null-index+
          (joint-color-index joint) +null-index+
          (joint-joint-id joint) +null-index+)
    (free-id (world-joint-id-pool world) joint-id)

    (wake-body world body-a)
    (wake-body world body-b)

    (%joint-validate (validate-solver-sets world)))
  nil)

(defun destroy-joint (joint-id)
  "b2DestroyJoint"
  (declare (type joint-id joint-id))
  (let ((world (get-world (joint-id-world0 joint-id))))
    (b2-assert (not (world-locked world)))
    (when (world-locked world)
      (return-from destroy-joint nil))
    (destroy-joint-internal world (get-joint-full-id world joint-id)))
  nil)

;;; ======================================================================
;;; The b2Joint_* API

(defun joint-get-type (joint-id)
  "b2Joint_GetType: the joint type keyword."
  (declare (type joint-id joint-id))
  (%with-joint (world joint) joint-id
    (joint-type joint)))

(defun joint-get-body-a (joint-id)
  "b2Joint_GetBodyA"
  (declare (type joint-id joint-id))
  (%with-joint (world joint) joint-id
    (make-body-id* world (joint-edge-body-id joint 0))))

(defun joint-get-body-b (joint-id)
  "b2Joint_GetBodyB"
  (declare (type joint-id joint-id))
  (%with-joint (world joint) joint-id
    (make-body-id* world (joint-edge-body-id joint 1))))

(defun joint-get-world (joint-id)
  "b2Joint_GetWorld"
  (declare (type joint-id joint-id))
  (let ((world (get-world (joint-id-world0 joint-id))))
    (make-world-id (1+ (joint-id-world0 joint-id)) (world-generation world))))

(defvfun joint-set-local-frame-a (joint-id (local-frame xf single-float))
  "b2Joint_SetLocalFrameA"
  (declare (type joint-id joint-id))
  (%joint-check-input %joint-set-local-frame-a (xf-valid-p local-frame))
  (%with-joint-sim (world joint joint-sim) joint-id
    (setf (joint-sim-local-frame-a joint-sim) local-frame))
  nil)

(defun joint-get-local-frame-a (joint-id)
  "b2Joint_GetLocalFrameA: (values px py c s)."
  (declare (type joint-id joint-id))
  (%with-joint-sim (world joint joint-sim) joint-id
    (joint-sim-local-frame-a joint-sim)))

(defvfun joint-set-local-frame-b (joint-id (local-frame xf single-float))
  "b2Joint_SetLocalFrameB"
  (declare (type joint-id joint-id))
  (%joint-check-input %joint-set-local-frame-b (xf-valid-p local-frame))
  (%with-joint-sim (world joint joint-sim) joint-id
    (setf (joint-sim-local-frame-b joint-sim) local-frame))
  nil)

(defun joint-get-local-frame-b (joint-id)
  "b2Joint_GetLocalFrameB: (values px py c s)."
  (declare (type joint-id joint-id))
  (%with-joint-sim (world joint joint-sim) joint-id
    (joint-sim-local-frame-b joint-sim)))

(defun joint-set-collide-connected (joint-id should-collide)
  "b2Joint_SetCollideConnected: enabling marks the proxies of the dynamic
body (the one with fewer shapes when both are dynamic) as moved so pairs are
found again; disabling destroys the contacts between the bodies."
  (declare (type joint-id joint-id))
  (let ((world (get-world-locked (joint-id-world0 joint-id)))
        (should-collide (and should-collide t)))
    (unless world
      (return-from joint-set-collide-connected nil))
    (let ((joint (get-joint-full-id world joint-id)))
      (when (eq (joint-collide-connected joint) should-collide)
        (return-from joint-set-collide-connected nil))
      (setf (joint-collide-connected joint) should-collide)
      (let ((body-a (body-array-ref (world-bodies world) (joint-edge-body-id joint 0)))
            (body-b (body-array-ref (world-bodies world) (joint-edge-body-id joint 1))))
        (if should-collide
            (let* ((type-a (body-type body-a))
                   (type-b (body-type body-b))
                   (shape-id (cond ((and (= type-a +dynamic-body+) (= type-b +dynamic-body+))
                                    (if (< (body-shape-count body-a) (body-shape-count body-b))
                                        (body-head-shape-id body-a)
                                        (body-head-shape-id body-b)))
                                   ((= type-a +dynamic-body+) (body-head-shape-id body-a))
                                   ((= type-b +dynamic-body+) (body-head-shape-id body-b))
                                   (t +null-index+))))
              (declare (type i32 shape-id))
              (loop while (/= shape-id +null-index+)
                    do (let ((shape (shape-array-ref (world-shapes world) shape-id)))
                         (when (/= (shape-proxy-key shape) +null-index+)
                           (broad-phase-mark-proxy-moved-serial (world-broad-phase world)
                                                                (shape-proxy-key shape)))
                         (setf shape-id (shape-next-shape-id shape)))))
            (%destroy-contacts-between-bodies world body-a body-b)))))
  nil)

(defun joint-get-collide-connected (joint-id)
  "b2Joint_GetCollideConnected"
  (declare (type joint-id joint-id))
  (%with-joint (world joint) joint-id
    (joint-collide-connected joint)))

(defun joint-set-user-data (joint-id user-data)
  "b2Joint_SetUserData"
  (declare (type joint-id joint-id))
  (%with-joint (world joint) joint-id
    (setf (joint-user-data joint) user-data))
  nil)

(defun joint-get-user-data (joint-id)
  "b2Joint_GetUserData"
  (declare (type joint-id joint-id))
  (%with-joint (world joint) joint-id
    (joint-user-data joint)))

(defun joint-wake-bodies (joint-id)
  "b2Joint_WakeBodies"
  (declare (type joint-id joint-id))
  (let ((world (get-world-locked (joint-id-world0 joint-id))))
    (unless world
      (return-from joint-wake-bodies nil))
    (let* ((joint (get-joint-full-id world joint-id))
           (body-a (body-array-ref (world-bodies world) (joint-edge-body-id joint 0)))
           (body-b (body-array-ref (world-bodies world) (joint-edge-body-id joint 1))))
      (wake-body world body-a)
      (wake-body world body-b)))
  nil)

(defun get-joint-reaction (sim inv-time-step)
  "b2GetJointReaction: the magnitudes of SIM's linear and angular impulses
times INV-TIME-STEP, as (values force torque)."
  (declare (type joint-sim sim) (type single-float inv-time-step))
  (let ((linear-impulse 0f0)
        (angular-impulse 0f0))
    (declare (type single-float linear-impulse angular-impulse))
    (case (joint-sim-type sim)
      (:distance
       (let ((joint (joint-sim-distance-joint sim)))
         (setf linear-impulse (abs-float (+ (- (+ (distance-joint-impulse joint)
                                                  (distance-joint-lower-impulse joint))
                                               (distance-joint-upper-impulse joint))
                                            (distance-joint-motor-impulse joint))))))
      (:motor
       (let ((joint (joint-sim-motor-joint sim)))
         (setf linear-impulse (v2-length (v2+ (motor-joint-linear-velocity-impulse joint)
                                              (motor-joint-linear-spring-impulse joint)))
               angular-impulse (abs-float (+ (motor-joint-angular-velocity-impulse joint)
                                             (motor-joint-angular-spring-impulse joint))))))
      (:mover
       (setf linear-impulse (v2-length (mover-joint-linear-velocity-impulse (joint-sim-mover-joint sim)))))
      (:motion-lock
       (setf linear-impulse (v2-length (motion-lock-joint-linear-impulse (joint-sim-motion-lock-joint sim)))))
      (:pogo
       (setf linear-impulse (abs-float (pogo-joint-impulse (joint-sim-pogo-joint sim)))))
      (:prismatic
       (let* ((joint (joint-sim-prismatic-joint sim))
              (perp-impulse (prismatic-joint-impulse.x joint))
              (axial-impulse (- (+ (prismatic-joint-motor-impulse joint) (prismatic-joint-lower-impulse joint))
                                (prismatic-joint-upper-impulse joint))))
         (declare (type single-float perp-impulse axial-impulse))
         (setf linear-impulse (fsqrt (+ (* perp-impulse perp-impulse) (* axial-impulse axial-impulse)))
               angular-impulse (abs-float (prismatic-joint-impulse.y joint)))))
      (:revolute
       (let ((joint (joint-sim-revolute-joint sim)))
         (setf linear-impulse (v2-length (revolute-joint-linear-impulse joint))
               angular-impulse (abs-float (- (+ (revolute-joint-motor-impulse joint)
                                                (revolute-joint-lower-impulse joint))
                                             (revolute-joint-upper-impulse joint))))))
      (:weld
       (let ((joint (joint-sim-weld-joint sim)))
         (setf linear-impulse (v2-length (weld-joint-linear-impulse joint))
               angular-impulse (abs-float (weld-joint-angular-impulse joint)))))
      (:wheel
       (let* ((joint (joint-sim-wheel-joint sim))
              (perp-impulse (wheel-joint-perp-impulse joint))
              (axial-impulse (- (+ (wheel-joint-spring-impulse joint) (wheel-joint-lower-impulse joint))
                                (wheel-joint-upper-impulse joint))))
         (declare (type single-float perp-impulse axial-impulse))
         (setf linear-impulse (fsqrt (+ (* perp-impulse perp-impulse) (* axial-impulse axial-impulse)))
               angular-impulse (abs-float (wheel-joint-motor-impulse joint))))))
    (values (* linear-impulse inv-time-step)
            (* angular-impulse inv-time-step))))

(defun %get-joint-constraint-force (world joint)
  "b2GetJointConstraintForce (static): (values fx fy) from the joint type's getter."
  (declare (type world world) (type joint joint))
  (let ((base (get-joint-sim world joint)))
    (ecase (joint-type joint)
      (:distance (get-distance-joint-force world base))
      (:motor (get-motor-joint-force world base))
      (:mover (get-mover-joint-force world base))
      (:motion-lock (get-motion-lock-joint-force world base))
      (:filter (values 0f0 0f0))
      (:pogo (get-pogo-joint-force world base))
      (:prismatic (get-prismatic-joint-force world base))
      (:revolute (get-revolute-joint-force world base))
      (:weld (get-weld-joint-force world base))
      (:wheel (get-wheel-joint-force world base)))))

(defun %get-joint-constraint-torque (world joint)
  "b2GetJointConstraintTorque (static): the joint type's torque getter. The
types box2d does not list (mover, pogo) hit its default case: B2_ASSERT, 0."
  (declare (type world world) (type joint joint))
  (let ((base (get-joint-sim world joint)))
    (case (joint-type joint)
      (:distance 0f0)
      (:motor (get-motor-joint-torque world base))
      (:filter 0f0)
      (:motion-lock 0f0)
      (:prismatic (get-prismatic-joint-torque world base))
      (:revolute (get-revolute-joint-torque world base))
      (:weld (get-weld-joint-torque world base))
      (:wheel (get-wheel-joint-torque world base))
      (t (b2-assert nil) 0f0))))

(defun joint-get-constraint-force (joint-id)
  "b2Joint_GetConstraintForce: (values fx fy)."
  (declare (type joint-id joint-id))
  (%with-joint (world joint) joint-id
    (%get-joint-constraint-force world joint)))

(defun joint-get-constraint-torque (joint-id)
  "b2Joint_GetConstraintTorque"
  (declare (type joint-id joint-id))
  (%with-joint (world joint) joint-id
    (%get-joint-constraint-torque world joint)))

(defmacro %axial-separation (enable-limit lower upper axis-a dp perp-a)
  "The prismatic / wheel case of b2Joint_GetLinearSeparation."
  `(let ((perpendicular-separation (abs-float (v2-dot ,perp-a ,dp)))
         (limit-separation 0f0))
     (declare (type single-float perpendicular-separation limit-separation))
     (when ,enable-limit
       (let ((translation (v2-dot ,axis-a ,dp)))
         (declare (type single-float translation))
         (when (< translation ,lower)
           (setf limit-separation (- ,lower translation)))
         (when (< ,upper translation)
           (setf limit-separation (- translation ,upper)))))
     (fsqrt (+ (* perpendicular-separation perpendicular-separation)
               (* limit-separation limit-separation)))))

(defun joint-get-linear-separation (joint-id)
  "b2Joint_GetLinearSeparation: the joint's linear constraint error, computed
relative to anchor A so it stays in single precision far from the origin."
  (declare (type joint-id joint-id))
  (%with-joint-sim (world joint base) joint-id
    (vlet* (((wxf-a xf) (get-body-transform world (joint-edge-body-id joint 0)))
            ((frame-a xf) (joint-sim-local-frame-a base))
            ((frame-b xf) (joint-sim-local-frame-b base))
            ((origin xf) (wxf-mul wxf-a frame-a))
            ((xf-a xf) (wxf-to-relative wxf-a (v2 origin.px origin.py)))
            ((xf-b xf) (wxf-to-relative (get-body-transform world (joint-edge-body-id joint 1))
                                        (v2 origin.px origin.py)))
            ((pa v2) (xf-point xf-a (v2 frame-a.px frame-a.py)))
            ((pb v2) (xf-point xf-b (v2 frame-b.px frame-b.py)))
            ((dp v2) (v2- pb pa)))
      (declare (type double-float wxf-a.px wxf-a.py origin.px origin.py)
               (type single-float wxf-a.c wxf-a.s frame-a.px frame-a.py frame-a.c frame-a.s
                     frame-b.px frame-b.py frame-b.c frame-b.s origin.c origin.s
                     xf-a.px xf-a.py xf-a.c xf-a.s xf-b.px xf-b.py xf-b.c xf-b.s
                     pa.x pa.y pb.x pb.y dp.x dp.y))
      (ecase (joint-type joint)
        (:distance
         (let ((distance-joint (joint-sim-distance-joint base))
               (length (v2-length dp)))
           (declare (type single-float length))
           (if (distance-joint-enable-spring distance-joint)
               (if (distance-joint-enable-limit distance-joint)
                   (cond ((< length (distance-joint-min-length distance-joint))
                          (- (distance-joint-min-length distance-joint) length))
                         ((> length (distance-joint-max-length distance-joint))
                          (- length (distance-joint-max-length distance-joint)))
                         (t 0f0))
                   0f0)
               (abs-float (- length (distance-joint-length distance-joint))))))
        (:motor 0f0)
        (:filter 0f0)
        (:motion-lock
         (let ((lock (motion-lock-joint-lock-linear (joint-sim-motion-lock-joint base))))
           (vlet* (((local-delta v2) (rot-inv-rotate (rot-mul (rot xf-a.c xf-a.s) (rot frame-a.c frame-a.s))
                                                     dp)))
             (declare (type single-float local-delta.x local-delta.y))
             (setf local-delta.x (if (= (sbit lock 0) 1) local-delta.x 0f0)
                   local-delta.y (if (= (sbit lock 1) 1) local-delta.y 0f0))
             (v2-length local-delta))))
        (:prismatic
         (let ((j (joint-sim-prismatic-joint base)))
           (vlet* (((axis-a v2) (rot-rotate (rot xf-a.c xf-a.s) (v2 1f0 0f0)))
                   ((perp-a v2) (v2-left-perp axis-a)))
             (declare (type single-float axis-a.x axis-a.y perp-a.x perp-a.y))
             (%axial-separation (prismatic-joint-enable-limit j) (prismatic-joint-lower-translation j)
                                (prismatic-joint-upper-translation j) axis-a dp perp-a))))
        (:revolute (v2-length dp))
        (:weld
         (if (= (weld-joint-linear-hertz (joint-sim-weld-joint base)) 0f0)
             (v2-length dp)
             0f0))
        (:wheel
         (let ((j (joint-sim-wheel-joint base)))
           (vlet* (((axis-a v2) (rot-rotate (rot xf-a.c xf-a.s) (v2 1f0 0f0)))
                   ((perp-a v2) (v2-left-perp axis-a)))
             (declare (type single-float axis-a.x axis-a.y perp-a.x perp-a.y))
             (%axial-separation (wheel-joint-enable-limit j) (wheel-joint-lower-translation j)
                                (wheel-joint-upper-translation j) axis-a dp perp-a))))
        ;; mover, pogo: box2d's default case
        ((:mover :pogo) (b2-assert nil) 0f0)))))

(defun joint-get-angular-separation (joint-id)
  "b2Joint_GetAngularSeparation: the joint's angular constraint error."
  (declare (type joint-id joint-id))
  (%with-joint-sim (world joint base) joint-id
    (multiple-value-bind (pax pay qac qas) (get-body-transform world (joint-edge-body-id joint 0))
      (declare (ignore pax pay))
      (multiple-value-bind (pbx pby qbc qbs) (get-body-transform world (joint-edge-body-id joint 1))
        (declare (ignore pbx pby))
        (let ((relative-angle (rot-relative-angle (rot qac qas) (rot qbc qbs))))
          (declare (type single-float relative-angle))
          (ecase (joint-type joint)
            (:distance 0f0)
            (:motor 0f0)
            (:filter 0f0)
            (:motion-lock 0f0)
            (:prismatic relative-angle)
            (:revolute
             (let ((revolute-joint (joint-sim-revolute-joint base)))
               (if (revolute-joint-enable-limit revolute-joint)
                   (let ((angle relative-angle))
                     (cond ((< angle (revolute-joint-lower-angle revolute-joint))
                            (- (revolute-joint-lower-angle revolute-joint) angle))
                           ((< (revolute-joint-upper-angle revolute-joint) angle)
                            (- angle (revolute-joint-upper-angle revolute-joint)))
                           (t 0f0)))
                   0f0)))
            (:weld
             (if (= (weld-joint-angular-hertz (joint-sim-weld-joint base)) 0f0)
                 relative-angle
                 0f0))
            (:wheel 0f0)
            ;; mover, pogo: box2d's default case
            ((:mover :pogo) (b2-assert nil) 0f0)))))))

(defun joint-set-constraint-tuning (joint-id hertz damping-ratio)
  "b2Joint_SetConstraintTuning"
  (declare (type joint-id joint-id))
  (%joint-check-input joint-set-constraint-tuning (and (valid-float-p hertz) (>= hertz 0f0)))
  (%joint-check-input joint-set-constraint-tuning
                      (and (valid-float-p damping-ratio) (>= damping-ratio 0f0)))
  (%with-joint-sim (world joint base) joint-id
    (setf (joint-sim-constraint-hertz base) hertz
          (joint-sim-constraint-damping-ratio base) damping-ratio))
  nil)

(defun joint-get-constraint-tuning (joint-id)
  "b2Joint_GetConstraintTuning: (values hertz damping-ratio)."
  (declare (type joint-id joint-id))
  (%with-joint-sim (world joint base) joint-id
    (values (joint-sim-constraint-hertz base) (joint-sim-constraint-damping-ratio base))))

(defun joint-set-force-threshold (joint-id threshold)
  "b2Joint_SetForceThreshold"
  (declare (type joint-id joint-id))
  (%joint-check-input joint-set-force-threshold (and (valid-float-p threshold) (>= threshold 0f0)))
  (%with-joint-sim (world joint base) joint-id
    (setf (joint-sim-force-threshold base) threshold))
  nil)

(defun joint-get-force-threshold (joint-id)
  "b2Joint_GetForceThreshold"
  (declare (type joint-id joint-id))
  (%with-joint-sim (world joint base) joint-id
    (joint-sim-force-threshold base)))

(defun joint-set-torque-threshold (joint-id threshold)
  "b2Joint_SetTorqueThreshold"
  (declare (type joint-id joint-id))
  (%joint-check-input joint-set-torque-threshold (and (valid-float-p threshold) (>= threshold 0f0)))
  (%with-joint-sim (world joint base) joint-id
    (setf (joint-sim-torque-threshold base) threshold))
  nil)

(defun joint-get-torque-threshold (joint-id)
  "b2Joint_GetTorqueThreshold"
  (declare (type joint-id joint-id))
  (%with-joint-sim (world joint base) joint-id
    (joint-sim-torque-threshold base)))

;;; ======================================================================
;;; Solver dispatch (per step: no allocation)

(defun prepare-joint (joint context)
  "b2PrepareJoint: the constraint softness from the joint's tuning (hertz
clamped to a quarter of the sub-step rate), then the type's prepare."
  (declare (type joint-sim joint) (type step-context context))
  ;; Clamp joint hertz based on the time step to reduce jitter.
  (let ((hertz (min-float (joint-sim-constraint-hertz joint) (* 0.25f0 (step-context-inv-h context)))))
    (declare (type single-float hertz))
    (setf (joint-sim-constraint-softness joint)
          (make-soft hertz (joint-sim-constraint-damping-ratio joint) (step-context-h context))))
  (ecase (joint-sim-type joint)
    (:distance (prepare-distance-joint joint context))
    (:motor (prepare-motor-joint joint context))
    (:mover (prepare-mover-joint joint context))
    (:filter nil)
    (:pogo (prepare-pogo-joint joint context))
    (:prismatic (prepare-prismatic-joint joint context))
    (:revolute (prepare-revolute-joint joint context))
    (:weld (prepare-weld-joint joint context))
    (:wheel (prepare-wheel-joint joint context))
    (:motion-lock (prepare-motion-lock-joint joint context)))
  nil)

(defun warm-start-joint (joint context)
  "b2WarmStartJoint"
  (declare (type joint-sim joint) (type step-context context))
  (ecase (joint-sim-type joint)
    (:distance (warm-start-distance-joint joint context))
    (:motor (warm-start-motor-joint joint context))
    (:mover (warm-start-mover-joint joint context))
    (:filter nil)
    (:pogo (warm-start-pogo-joint joint context))
    (:prismatic (warm-start-prismatic-joint joint context))
    (:revolute (warm-start-revolute-joint joint context))
    (:weld (warm-start-weld-joint joint context))
    (:wheel (warm-start-wheel-joint joint context))
    (:motion-lock (warm-start-motion-lock-joint joint context)))
  nil)

(defun solve-joint (joint context use-bias)
  "b2SolveJoint (the motor and mover joints take no USE-BIAS)."
  (declare (type joint-sim joint) (type step-context context))
  (ecase (joint-sim-type joint)
    (:distance (solve-distance-joint joint context use-bias))
    (:motor (solve-motor-joint joint context))
    (:mover (solve-mover-joint joint context))
    (:filter nil)
    (:pogo (solve-pogo-joint joint context use-bias))
    (:prismatic (solve-prismatic-joint joint context use-bias))
    (:revolute (solve-revolute-joint joint context use-bias))
    (:weld (solve-weld-joint joint context use-bias))
    (:wheel (solve-wheel-joint joint context use-bias))
    (:motion-lock (solve-motion-lock-joint joint context use-bias)))
  nil)

(defun prepare-joints-overflow (context)
  "b2PrepareJoints_Overflow: prepare the joints of the overflow color."
  (declare (type step-context context))
  (let ((joints (graph-color-joint-sims (graph-color (step-context-graph context) +overflow-index+))))
    (dotimes (i (joint-sim-array-count joints))
      (prepare-joint (joint-sim-array-ref joints i) context)))
  nil)

(defun warm-start-joints-overflow (context)
  "b2WarmStartJoints_Overflow"
  (declare (type step-context context))
  (let ((joints (graph-color-joint-sims (graph-color (step-context-graph context) +overflow-index+))))
    (dotimes (i (joint-sim-array-count joints))
      (warm-start-joint (joint-sim-array-ref joints i) context)))
  nil)

(defun solve-joints-overflow (context use-bias)
  "b2SolveJoints_Overflow"
  (declare (type step-context context))
  (let ((joints (graph-color-joint-sims (graph-color (step-context-graph context) +overflow-index+))))
    (dotimes (i (joint-sim-array-count joints))
      (solve-joint (joint-sim-array-ref joints i) context use-bias)))
  nil)

(defun prepare-joints-task (block context)
  "b2PrepareJointsTask: prepare the joints [start, start + count) of BLOCK,
indexing all awake joints across the colors' prepare spans."
  (declare (type solver-block block) (type step-context context))
  (let* ((spans (step-context-joint-prepare-spans context))
         (index (solver-block-start-index block))
         (end-index (+ (solver-block-start-index block) (solver-block-count block)))
         ;; Find color for start index. Linear search but fast.
         (color-index 0))
    (declare (type i32 index end-index color-index))
    (loop while (<= (joint-span-start (svref spans (1+ color-index))) index)
          do (incf color-index))
    ;; Loop over block
    (loop while (< index end-index)
          do (let* ((span (svref spans color-index))
                    (color-start (joint-span-start span))
                    (color-end-index (min (joint-span-start (svref spans (1+ color-index))) end-index))
                    (joints (joint-span-joints span)))
               (declare (type i32 color-start color-end-index))
               ;; Loop over color
               (loop while (< index color-end-index)
                     do (b2-assert (and (<= 0 (- index color-start))
                                        (< (- index color-start) (joint-span-count span))))
                        (prepare-joint (joint-sim-array-ref joints (- index color-start)) context)
                        (incf index))
               ;; Advance to next color
               (incf color-index))))
  nil)

(defun warm-start-joints-task (block context)
  "b2WarmStartJointsTask: warm start the joints of BLOCK in its color."
  (declare (type solver-block block) (type step-context context))
  (let ((joints (graph-color-joint-sims (graph-color (step-context-graph context)
                                                     (solver-block-color-index block)))))
    (loop for i from (solver-block-start-index block)
            below (+ (solver-block-start-index block) (solver-block-count block))
          do (warm-start-joint (joint-sim-array-ref joints i) context)))
  nil)

(defun solve-joints-task (block context use-bias worker-index)
  "b2SolveJointsTask: solve the joints of BLOCK in its color; with USE-BIAS,
flag in the worker's joint state bit set every joint whose reaction reaches
its force or torque threshold (for the joint events)."
  (declare (type solver-block block) (type step-context context) (type i32 worker-index))
  (let* ((color (graph-color (step-context-graph context) (solver-block-color-index block)))
         (joints (graph-color-joint-sims color))
         (joint-state-bit-set (task-context-joint-state-bit-set
                               (task-context-array-ref (world-task-contexts (step-context-world context))
                                                       worker-index))))
    (b2-assert (and (<= 0 (solver-block-start-index block))
                    (<= (+ (solver-block-start-index block) (solver-block-count block))
                        (joint-sim-array-count joints))))
    (loop for i from (solver-block-start-index block)
            below (+ (solver-block-start-index block) (solver-block-count block))
          do (let ((joint (joint-sim-array-ref joints i)))
               (solve-joint joint context use-bias)
               (when (and use-bias
                          (or (< (joint-sim-force-threshold joint) +flt-max+)
                              (< (joint-sim-torque-threshold joint) +flt-max+))
                          (not (get-bit joint-state-bit-set (joint-sim-joint-id joint))))
                 (multiple-value-bind (force torque) (get-joint-reaction joint (step-context-inv-h context))
                   (declare (type single-float force torque))
                   ;; Check thresholds. A zero threshold means all awake joints get reported.
                   (when (or (>= force (joint-sim-force-threshold joint))
                             (>= torque (joint-sim-torque-threshold joint)))
                     ;; Flag this joint for processing.
                     (set-bit joint-state-bit-set (joint-sim-joint-id joint))))))))
  nil)
