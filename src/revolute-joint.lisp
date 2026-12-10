;;;; revolute-joint.lisp -- the revolute joint (revolute_joint.c)
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; Every function of revolute_joint.c except b2DrawRevoluteJoint (debug draw)
;;;; and the B2_REC recording calls. The joint data is the REVOLUTE-JOINT member
;;;; of the joint sim (DATA-MODEL.md 4.9). Body states are the flat floats of
;;;; DATA-MODEL.md 4.3: C's stack copy of b2_identityBodyState for a body
;;;; without an awake state (index B2_NULL_INDEX) is read as the
;;;; IDENTITY-BODY-STATE values and never written back, exactly as C only
;;;; writes a state that has b2_dynamicFlag (the dummy has no flags).
;;;;
;;;; Names: b2RevoluteJoint_EnableSpring / _EnableLimit / _EnableMotor are
;;;; REVOLUTE-JOINT-ENABLE-SPRING* / -LIMIT* / -MOTOR* (the names without * are
;;;; slot accessors of the REVOLUTE-JOINT struct).

(in-package #:loom-box2d)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(revolute-joint-enable-spring* revolute-joint-is-spring-enabled
            revolute-joint-set-spring-hertz revolute-joint-get-spring-hertz
            revolute-joint-set-spring-damping-ratio revolute-joint-get-spring-damping-ratio
            revolute-joint-set-target-angle revolute-joint-get-target-angle
            revolute-joint-enable-limit* revolute-joint-is-limit-enabled
            revolute-joint-get-lower-limit revolute-joint-get-upper-limit revolute-joint-set-limits
            revolute-joint-enable-motor* revolute-joint-is-motor-enabled
            revolute-joint-set-target-motor-speed revolute-joint-get-target-motor-speed
            revolute-joint-set-max-motor-torque revolute-joint-get-max-motor-torque
            revolute-joint-set-max-spring-torque revolute-joint-get-max-spring-torque
            revolute-joint-get-current-angle revolute-joint-get-current-speed
            revolute-joint-get-current-motor-torque
            get-revolute-joint-force get-revolute-joint-torque
            prepare-revolute-joint warm-start-revolute-joint solve-revolute-joint)))

(declaim #.*optimize-default*)

;;; ======================================================================
;;; Local helpers

(defmacro %revolute-check-input (block condition)
  "B2_CHECK_INPUT: return NIL from BLOCK if CONDITION is false (after a B2_ASSERT)."
  `(unless ,condition
     (b2-assert ,condition)
     (return-from ,block nil)))

(defmacro %revolute (joint-id)
  "b2GetJointSimCheckType(jointId, b2_revoluteJoint)->revoluteJoint"
  `(joint-sim-revolute-joint (get-joint-sim-check-type ,joint-id :revolute)))

(defmacro %revolute-state (states index)
  "The 8 values of body state INDEX of the flat STATES, or b2_identityBodyState
when INDEX is B2_NULL_INDEX (C's dummyState for static bodies)."
  `(if (= ,index +null-index+)
       (identity-body-state)
       (body-state-values ,states ,index)))

(defmacro %revolute-dynamic-p (flags)
  "stateX->flags & b2_dynamicFlag, FLAGS being the state's flags slot (a float)."
  `(logtest (f32-bits ,flags) +dynamic-flag+))

;;; ======================================================================
;;; Public API

(defun revolute-joint-enable-spring* (joint-id enable-spring)
  "b2RevoluteJoint_EnableSpring (named with * because REVOLUTE-JOINT-ENABLE-SPRING
is the slot accessor)"
  (let ((joint (%revolute joint-id)))
    (unless (eq (not enable-spring) (not (revolute-joint-enable-spring joint)))
      (setf (revolute-joint-enable-spring joint) (and enable-spring t)
            (revolute-joint-spring-impulse joint) 0f0)))
  nil)

(defun revolute-joint-is-spring-enabled (joint-id)
  "b2RevoluteJoint_IsSpringEnabled"
  (revolute-joint-enable-spring (%revolute joint-id)))

(defun revolute-joint-set-spring-hertz (joint-id hertz)
  "b2RevoluteJoint_SetSpringHertz"
  (%revolute-check-input revolute-joint-set-spring-hertz (valid-float-p hertz))
  (setf (revolute-joint-hertz (%revolute joint-id)) hertz)
  nil)

(defun revolute-joint-get-spring-hertz (joint-id)
  "b2RevoluteJoint_GetSpringHertz"
  (revolute-joint-hertz (%revolute joint-id)))

(defun revolute-joint-set-spring-damping-ratio (joint-id damping-ratio)
  "b2RevoluteJoint_SetSpringDampingRatio"
  (%revolute-check-input revolute-joint-set-spring-damping-ratio (valid-float-p damping-ratio))
  (setf (revolute-joint-damping-ratio (%revolute joint-id)) damping-ratio)
  nil)

(defun revolute-joint-get-spring-damping-ratio (joint-id)
  "b2RevoluteJoint_GetSpringDampingRatio"
  (revolute-joint-damping-ratio (%revolute joint-id)))

(defun revolute-joint-set-target-angle (joint-id angle)
  "b2RevoluteJoint_SetTargetAngle"
  (%revolute-check-input revolute-joint-set-target-angle (valid-float-p angle))
  (setf (revolute-joint-target-angle (%revolute joint-id)) angle)
  nil)

(defun revolute-joint-get-target-angle (joint-id)
  "b2RevoluteJoint_GetTargetAngle"
  (revolute-joint-target-angle (%revolute joint-id)))

(defun revolute-joint-enable-limit* (joint-id enable-limit)
  "b2RevoluteJoint_EnableLimit (named with * because REVOLUTE-JOINT-ENABLE-LIMIT
is the slot accessor)"
  (let ((joint (%revolute joint-id)))
    (unless (eq (not enable-limit) (not (revolute-joint-enable-limit joint)))
      (setf (revolute-joint-enable-limit joint) (and enable-limit t)
            (revolute-joint-lower-impulse joint) 0f0
            (revolute-joint-upper-impulse joint) 0f0)))
  nil)

(defun revolute-joint-is-limit-enabled (joint-id)
  "b2RevoluteJoint_IsLimitEnabled"
  (revolute-joint-enable-limit (%revolute joint-id)))

(defun revolute-joint-get-lower-limit (joint-id)
  "b2RevoluteJoint_GetLowerLimit"
  (revolute-joint-lower-angle (%revolute joint-id)))

(defun revolute-joint-get-upper-limit (joint-id)
  "b2RevoluteJoint_GetUpperLimit"
  (revolute-joint-upper-angle (%revolute joint-id)))

(defun revolute-joint-set-limits (joint-id lower upper)
  "b2RevoluteJoint_SetLimits: the limits are ordered and clamped to +-0.99 pi."
  (%revolute-check-input revolute-joint-set-limits (valid-float-p lower))
  (%revolute-check-input revolute-joint-set-limits (valid-float-p upper))
  (b2-assert (<= lower upper))
  (let ((joint (%revolute joint-id)))
    (declare (type single-float lower upper))
    (with-arithmetic (:f32)
      (let ((lower-angle (min-float lower upper))
            (upper-angle (max-float lower upper))
            (lo (* -0.99f0 +b2-pi+))
            (hi (* 0.99f0 +b2-pi+)))
        (setf (revolute-joint-lower-angle joint) (clamp lower-angle lo hi)
              (revolute-joint-upper-angle joint) (clamp upper-angle lo hi)))))
  nil)

(defun revolute-joint-enable-motor* (joint-id enable-motor)
  "b2RevoluteJoint_EnableMotor (named with * because REVOLUTE-JOINT-ENABLE-MOTOR
is the slot accessor)"
  (let ((joint (%revolute joint-id)))
    (unless (eq (not enable-motor) (not (revolute-joint-enable-motor joint)))
      (setf (revolute-joint-enable-motor joint) (and enable-motor t)
            (revolute-joint-motor-impulse joint) 0f0)))
  nil)

(defun revolute-joint-is-motor-enabled (joint-id)
  "b2RevoluteJoint_IsMotorEnabled"
  (revolute-joint-enable-motor (%revolute joint-id)))

(defun revolute-joint-set-target-motor-speed (joint-id motor-speed)
  "b2RevoluteJoint_SetTargetMotorSpeed"
  (%revolute-check-input revolute-joint-set-target-motor-speed (valid-float-p motor-speed))
  (setf (revolute-joint-motor-speed (%revolute joint-id)) motor-speed)
  nil)

(defun revolute-joint-get-target-motor-speed (joint-id)
  "b2RevoluteJoint_GetTargetMotorSpeed"
  (revolute-joint-motor-speed (%revolute joint-id)))

(defun revolute-joint-set-max-motor-torque (joint-id torque)
  "b2RevoluteJoint_SetMaxMotorTorque"
  (%revolute-check-input revolute-joint-set-max-motor-torque (valid-float-p torque))
  (setf (revolute-joint-max-motor-torque (%revolute joint-id)) torque)
  nil)

(defun revolute-joint-get-max-motor-torque (joint-id)
  "b2RevoluteJoint_GetMaxMotorTorque"
  (revolute-joint-max-motor-torque (%revolute joint-id)))

(defun revolute-joint-set-max-spring-torque (joint-id torque)
  "b2RevoluteJoint_SetMaxSpringTorque: stored as b2MaxFloat(0, TORQUE)."
  (%revolute-check-input revolute-joint-set-max-spring-torque (valid-float-p torque))
  (let ((torque torque))
    (declare (type single-float torque))
    (setf (revolute-joint-max-spring-torque (%revolute joint-id)) (max-float 0f0 torque)))
  nil)

(defun revolute-joint-get-max-spring-torque (joint-id)
  "b2RevoluteJoint_GetMaxSpringTorque"
  (revolute-joint-max-spring-torque (%revolute joint-id)))

(defun revolute-joint-get-current-angle (joint-id)
  "b2RevoluteJoint_GetCurrentAngle: the angle of frame B relative to frame A."
  (let ((world (get-world (joint-id-world0 joint-id)))
        (joint-sim (get-joint-sim-check-type joint-id :revolute)))
    (with-arithmetic (:f32)
      (multiple-value-bind (pax pay qac qas) (get-body-transform world (joint-sim-body-id-a joint-sim))
        (declare (ignore pax pay) (type single-float qac qas))
        (multiple-value-bind (pbx pby qbc qbs) (get-body-transform world (joint-sim-body-id-b joint-sim))
          (declare (ignore pbx pby) (type single-float qbc qbs))
          (vlet* (((qa rot) (rot-mul (rot qac qas) (xf-q (joint-sim-local-frame-a joint-sim))))
                  ((qb rot) (rot-mul (rot qbc qbs) (xf-q (joint-sim-local-frame-b joint-sim)))))
            (rot-relative-angle qa qb)))))))

(defun revolute-joint-get-current-speed (joint-id)
  "b2RevoluteJoint_GetCurrentSpeed: wB - wA (w = 0 for a body without a state)."
  (let* ((world (get-world (joint-id-world0 joint-id)))
         (base (get-joint-sim-check-type joint-id :revolute))
         (body-a (body-array-ref (world-bodies world) (joint-sim-body-id-a base)))
         (body-b (body-array-ref (world-bodies world) (joint-sim-body-id-b base))))
    (multiple-value-bind (index-a states) (get-body-state world body-a)
      (let* ((index-b (get-body-state world body-b))
             (wa (if index-a (body-state-angular-velocity states index-a) 0f0))
             (wb (if index-b (body-state-angular-velocity states index-b) 0f0)))
        (declare (type single-float wa wb))
        (- wb wa)))))

(defun revolute-joint-get-current-motor-torque (joint-id)
  "b2RevoluteJoint_GetCurrentMotorTorque"
  (let ((world (get-world (joint-id-world0 joint-id)))
        (joint (%revolute joint-id)))
    (* (world-inv-h world) (revolute-joint-motor-impulse joint))))

;;; ======================================================================
;;; Solver

(defun get-revolute-joint-force (world base)
  "b2GetRevoluteJointForce: inv_h * linearImpulse, as 2 values."
  (declare (type world world) (type joint-sim base))
  (with-arithmetic (:f32)
    (v2-scale (world-inv-h world) (revolute-joint-linear-impulse (joint-sim-revolute-joint base)))))

(defun get-revolute-joint-torque (world base)
  "b2GetRevoluteJointTorque"
  (declare (type world world) (type joint-sim base))
  (let ((revolute (joint-sim-revolute-joint base)))
    (* (world-inv-h world)
       (- (+ (+ (revolute-joint-spring-impulse revolute) (revolute-joint-motor-impulse revolute))
             (revolute-joint-lower-impulse revolute))
          (revolute-joint-upper-impulse revolute)))))

(defun prepare-revolute-joint (base context)
  "b2PrepareRevoluteJoint"
  (declare #.*optimize-hot*)
  (declare (type joint-sim base) (type step-context context))
  (b2-assert (eq (joint-sim-type base) :revolute))
  (with-arithmetic (:f32)
    (let* (;; chase body id to the solver set where the body lives
           (world (the world (step-context-world context)))
           (body-a (body-array-ref (world-bodies world) (joint-sim-body-id-a base)))
           (body-b (body-array-ref (world-bodies world) (joint-sim-body-id-b base)))
           (set-a (solver-set-array-ref (world-solver-sets world) (body-set-index body-a)))
           (set-b (solver-set-array-ref (world-solver-sets world) (body-set-index body-b)))
           (local-index-a (body-local-index body-a))
           (local-index-b (body-local-index body-b))
           (body-sim-a (body-sim-array-ref (solver-set-body-sims set-a) local-index-a))
           (body-sim-b (body-sim-array-ref (solver-set-body-sims set-b) local-index-b))
           (ma (body-sim-inv-mass body-sim-a))
           (ia (body-sim-inv-inertia body-sim-a))
           (mb (body-sim-inv-mass body-sim-b))
           (ib (body-sim-inv-inertia body-sim-b))
           (joint (joint-sim-revolute-joint base)))
      (b2-assert (or (= (body-set-index body-a) +awake-set+) (= (body-set-index body-b) +awake-set+)))
      (setf (joint-sim-inv-mass-a base) ma
            (joint-sim-inv-mass-b base) mb
            (joint-sim-inv-i-a base) ia
            (joint-sim-inv-i-b base) ib)
      (setf (revolute-joint-index-a joint)
            (if (= (body-set-index body-a) +awake-set+) local-index-a +null-index+)
            (revolute-joint-index-b joint)
            (if (= (body-set-index body-b) +awake-set+) local-index-b +null-index+))
      ;; Compute joint anchor frames with world space rotation, relative to center of mass.
      ;; pf = rot(xf.q, f.p - lc)
      (vlet* (((qa rot) (body-sim-transform-q body-sim-a))
              ((qb rot) (body-sim-transform-q body-sim-b)))
        (setf (revolute-joint-frame-a joint)
              (make-xf (rot-rotate qa (v2- (xf-p (joint-sim-local-frame-a base))
                                           (body-sim-local-center body-sim-a)))
                       (rot-mul qa (xf-q (joint-sim-local-frame-a base))))
              (revolute-joint-frame-b joint)
              (make-xf (rot-rotate qb (v2- (xf-p (joint-sim-local-frame-b base))
                                           (body-sim-local-center body-sim-b)))
                       (rot-mul qb (xf-q (joint-sim-local-frame-b base))))))
      ;; Compute the initial center delta. Incremental position updates are relative to this.
      (setf (revolute-joint-delta-center joint)
            (pos-sub (body-sim-center body-sim-b) (body-sim-center body-sim-a)))
      (let ((k (+ ia ib)))
        (setf (revolute-joint-axial-mass joint) (if (> k 0f0) (/ 1f0 k) 0f0)))
      (setf (revolute-joint-spring-softness joint)
            (make-soft (revolute-joint-hertz joint) (revolute-joint-damping-ratio joint)
                       (step-context-h context)))
      (if (not (step-context-enable-warm-starting context))
          (setf (revolute-joint-linear-impulse joint) (v2 0f0 0f0)
                (revolute-joint-spring-impulse joint) 0f0
                (revolute-joint-motor-impulse joint) 0f0
                (revolute-joint-lower-impulse joint) 0f0
                (revolute-joint-upper-impulse joint) 0f0)
          (let ((max-spring-impulse (* (step-context-h context) (revolute-joint-max-spring-torque joint)))
                (max-motor-impulse (* (step-context-h context) (revolute-joint-max-motor-torque joint))))
            (setf (revolute-joint-spring-impulse joint)
                  (clamp (revolute-joint-spring-impulse joint) (- max-spring-impulse) max-spring-impulse))
            (setf (revolute-joint-motor-impulse joint)
                  (clamp (revolute-joint-motor-impulse joint) (- max-motor-impulse) max-motor-impulse))))))
  nil)

(defun warm-start-revolute-joint (base context)
  "b2WarmStartRevoluteJoint"
  (declare #.*optimize-hot*)
  (declare (type joint-sim base) (type step-context context))
  (b2-assert (eq (joint-sim-type base) :revolute))
  (with-arithmetic (:f32)
    (let* ((ma (joint-sim-inv-mass-a base))
           (mb (joint-sim-inv-mass-b base))
           (ia (joint-sim-inv-i-a base))
           (ib (joint-sim-inv-i-b base))
           (joint (joint-sim-revolute-joint base))
           (states (step-context-states context))
           (index-a (revolute-joint-index-a joint))
           (index-b (revolute-joint-index-b joint)))
      (vlet* (((sa body-state) (%revolute-state states index-a))
              ((sb body-state) (%revolute-state states index-b))
              ((ra v2) (rot-rotate (rot sa.qc sa.qs) (xf-p (revolute-joint-frame-a joint))))
              ((rb v2) (rot-rotate (rot sb.qc sb.qs) (xf-p (revolute-joint-frame-b joint))))
              ((linear-impulse v2) (revolute-joint-linear-impulse joint))
              (axial-impulse (- (+ (+ (revolute-joint-spring-impulse joint)
                                      (revolute-joint-motor-impulse joint))
                                   (revolute-joint-lower-impulse joint))
                                (revolute-joint-upper-impulse joint))))
        (when (%revolute-dynamic-p sa.flags)
          (setf (body-state-linear-velocity states index-a)
                (v2-mul-sub (v2 sa.vx sa.vy) ma linear-impulse)
                (body-state-angular-velocity states index-a)
                (- sa.w (* ia (+ (v2-cross ra linear-impulse) axial-impulse)))))
        (when (%revolute-dynamic-p sb.flags)
          (setf (body-state-linear-velocity states index-b)
                (v2-mul-add (v2 sb.vx sb.vy) mb linear-impulse)
                (body-state-angular-velocity states index-b)
                (+ sb.w (* ib (+ (v2-cross rb linear-impulse) axial-impulse))))))))
  nil)

(defmacro %revolute-limit-softness (c bias mass-scale impulse-scale base context use-bias)
  "The bias / softness choice of a revolute limit row: speculative when C > 0,
soft when USE-BIAS, else rigid with no bias."
  `(cond ((> ,c 0f0)
          ;; speculation
          (setf ,bias (* ,c (step-context-inv-h ,context))))
         (,use-bias
          (vlet* (((soft softness) (joint-sim-constraint-softness ,base)))
            (setf ,bias (* soft.bias-rate ,c)
                  ,mass-scale soft.mass-scale
                  ,impulse-scale soft.impulse-scale)))))

(defun solve-revolute-joint (base context use-bias)
  "b2SolveRevoluteJoint"
  (declare #.*optimize-hot*)
  (declare (type joint-sim base) (type step-context context))
  (b2-assert (eq (joint-sim-type base) :revolute))
  (with-arithmetic (:f32)
    (let* ((ma (joint-sim-inv-mass-a base))
           (mb (joint-sim-inv-mass-b base))
           (ia (joint-sim-inv-i-a base))
           (ib (joint-sim-inv-i-b base))
           (joint (joint-sim-revolute-joint base))
           (states (step-context-states context))
           (index-a (revolute-joint-index-a joint))
           (index-b (revolute-joint-index-b joint)))
      (vlet* (((sa body-state) (%revolute-state states index-a))
              ((sb body-state) (%revolute-state states index-b))
              ((va v2) (v2 sa.vx sa.vy))
              (wa sa.w)
              ((vb v2) (v2 sb.vx sb.vy))
              (wb sb.w)
              ((qa rot) (rot-mul (rot sa.qc sa.qs) (xf-q (revolute-joint-frame-a joint))))
              ((qb rot) (rot-mul (rot sb.qc sb.qs) (xf-q (revolute-joint-frame-b joint))))
              ((rel-q rot) (rot-inv-mul qa qb))
              ;; current anchors
              ((ra v2) (rot-rotate (rot sa.qc sa.qs) (xf-p (revolute-joint-frame-a joint))))
              ((rb v2) (rot-rotate (rot sb.qc sb.qs) (xf-p (revolute-joint-frame-b joint))))
              ((linear-cdot v2) (v2- (v2+ vb (v2-cross-sv wb rb)) (v2+ va (v2-cross-sv wa ra))))
              (angular-cdot (- wb wa))
              (axial-impulse 0f0)
              (k (+ ia ib))
              (fixed-rotation (= k 0f0)))
        (declare (type single-float va.x va.y wa vb.x vb.y wb angular-cdot axial-impulse))
        ;; Solve spring.
        (when (and (revolute-joint-enable-spring joint) (not fixed-rotation))
          (vlet* ((joint-angle (rot-angle rel-q))
                  (joint-angle-delta (unwind-angle (- joint-angle (revolute-joint-target-angle joint))))
                  (c joint-angle-delta)
                  ((soft softness) (revolute-joint-spring-softness joint))
                  (bias (* soft.bias-rate c))
                  (mass-scale soft.mass-scale)
                  (impulse-scale soft.impulse-scale)
                  (cdot angular-cdot)
                  (max-impulse (* (step-context-h context) (revolute-joint-max-spring-torque joint)))
                  (old-impulse (revolute-joint-spring-impulse joint))
                  (impulse (- (* (* (- mass-scale) (revolute-joint-axial-mass joint)) (+ cdot bias))
                              (* impulse-scale old-impulse)))
                  (new-impulse (+ old-impulse impulse)))
            (declare (type single-float impulse new-impulse))
            (when (or (< new-impulse (- max-impulse)) (< max-impulse new-impulse))
              (setf new-impulse (clamp new-impulse (- max-impulse) max-impulse)
                    impulse (- new-impulse old-impulse)))
            (setf (revolute-joint-spring-impulse joint) new-impulse)
            (setf angular-cdot (+ angular-cdot (* k impulse))
                  axial-impulse (+ axial-impulse impulse))))
        ;; Solve motor constraint.
        (when (and (revolute-joint-enable-motor joint) (not fixed-rotation))
          (let* ((cdot (- angular-cdot (revolute-joint-motor-speed joint)))
                 (old-impulse (revolute-joint-motor-impulse joint))
                 (max-impulse (* (step-context-h context) (revolute-joint-max-motor-torque joint)))
                 (impulse (clamp (* (- (revolute-joint-axial-mass joint)) cdot)
                                 (- (- max-impulse) old-impulse) (- max-impulse old-impulse))))
            (setf (revolute-joint-motor-impulse joint) (+ old-impulse impulse))
            (setf angular-cdot (+ angular-cdot (* k impulse))
                  axial-impulse (+ axial-impulse impulse))))
        (when (and (revolute-joint-enable-limit joint) (not fixed-rotation))
          (let ((joint-angle (rot-angle rel-q)))
            ;; Lower limit
            (let ((c (- joint-angle (revolute-joint-lower-angle joint)))
                  (bias 0f0)
                  (mass-scale 1f0)
                  (impulse-scale 0f0))
              (declare (type single-float bias mass-scale impulse-scale))
              (%revolute-limit-softness c bias mass-scale impulse-scale base context use-bias)
              (let* ((cdot angular-cdot)
                     (old-impulse (revolute-joint-lower-impulse joint))
                     (impulse (max-float (- (* (* (- mass-scale) (revolute-joint-axial-mass joint))
                                               (+ cdot bias))
                                            (* impulse-scale old-impulse))
                                         (- old-impulse))))
                (setf (revolute-joint-lower-impulse joint) (+ old-impulse impulse))
                (setf angular-cdot (+ angular-cdot (* k impulse))
                      axial-impulse (+ axial-impulse impulse))))
            ;; Upper limit
            ;; Note: signs are flipped to keep C positive when the constraint is satisfied.
            ;; This also keeps the impulse positive when the limit is active.
            (let ((c (- (revolute-joint-upper-angle joint) joint-angle))
                  (bias 0f0)
                  (mass-scale 1f0)
                  (impulse-scale 0f0))
              (declare (type single-float bias mass-scale impulse-scale))
              (%revolute-limit-softness c bias mass-scale impulse-scale base context use-bias)
              ;; sign flipped on Cdot
              (let* ((cdot (- angular-cdot))
                     (old-impulse (revolute-joint-upper-impulse joint))
                     (impulse (max-float (- (* (* (- mass-scale) (revolute-joint-axial-mass joint))
                                               (+ cdot bias))
                                            (* impulse-scale old-impulse))
                                         (- old-impulse))))
                (setf (revolute-joint-upper-impulse joint) (+ old-impulse impulse))
                ;; sign flipped on applied impulse
                (setf axial-impulse (- axial-impulse impulse))))))
        ;; Solve point-to-point constraint
        (vlet* (((cdot v2) (v2-mul-add linear-cdot axial-impulse
                                       (v2+ (v2-cross-sv ia ra) (v2-cross-sv ib rb))))
                ((bias v2) (v2 0f0 0f0))
                (mass-scale 1f0)
                (impulse-scale 0f0))
          (declare (type single-float bias.x bias.y mass-scale impulse-scale))
          (when use-bias
            (vlet* (((dca v2) (v2 sa.dpx sa.dpy))
                    ((dcb v2) (v2 sb.dpx sb.dpy))
                    ((separation v2) (v2+ (v2+ (v2- dcb dca) (v2- rb ra))
                                          (revolute-joint-delta-center joint)))
                    ((soft softness) (joint-sim-constraint-softness base)))
              (setf bias (v2-scale soft.bias-rate separation)
                    mass-scale soft.mass-scale
                    impulse-scale soft.impulse-scale)))
          (vlet* ((k-cxx (+ (+ (+ ma mb) (* (* ra.y ra.y) ia)) (* (* rb.y rb.y) ib)))
                  (k-cyx (- (* (* (- ra.y) ra.x) ia) (* (* rb.y rb.x) ib)))
                  (k-cyy (+ (+ (+ ma mb) (* (* ra.x ra.x) ia)) (* (* rb.x rb.x) ib)))
                  ((b v2) (m22-solve (m22 k-cxx k-cyx k-cyx k-cyy) (v2+ cdot bias)))
                  ((li v2) (revolute-joint-linear-impulse joint))
                  ((impulse v2) (v2 (- (* (- mass-scale) b.x) (* impulse-scale li.x))
                                    (- (* (- mass-scale) b.y) (* impulse-scale li.y)))))
            (setf (revolute-joint-linear-impulse joint) (v2 (+ li.x impulse.x) (+ li.y impulse.y)))
            (setf va (v2-mul-sub va ma impulse)
                  wa (- wa (* ia (+ (v2-cross ra impulse) axial-impulse)))
                  vb (v2-mul-add vb mb impulse)
                  wb (+ wb (* ib (+ (v2-cross rb impulse) axial-impulse))))))
        (when (%revolute-dynamic-p sa.flags)
          (setf (body-state-linear-velocity states index-a) va
                (body-state-angular-velocity states index-a) wa))
        (when (%revolute-dynamic-p sb.flags)
          (setf (body-state-linear-velocity states index-b) vb
                (body-state-angular-velocity states index-b) wb)))))
  nil)
