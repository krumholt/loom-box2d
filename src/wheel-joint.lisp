;;;; wheel-joint.lisp -- the wheel joint (wheel_joint.c)
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; Every function of wheel_joint.c except b2DrawWheelJoint (debug draw), the
;;;; B2_REC recording calls and the #if 0 b2WheelJoint_Dump. The joint data is
;;;; the WHEEL-JOINT member of the joint sim (DATA-MODEL.md 4.9). Body states
;;;; are the flat floats of DATA-MODEL.md 4.3: C's stack copy of
;;;; b2_identityBodyState for a body without an awake state (index
;;;; B2_NULL_INDEX) is read as the IDENTITY-BODY-STATE values and never written
;;;; back, exactly as C only writes a state that has b2_dynamicFlag.
;;;;
;;;; Names: b2WheelJoint_EnableSpring / _EnableLimit / _EnableMotor are
;;;; WHEEL-JOINT-ENABLE-SPRING* / -LIMIT* / -MOTOR* (the names without * are
;;;; slot accessors of the WHEEL-JOINT struct).

(in-package #:loom-box2d)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(wheel-joint-enable-spring* wheel-joint-is-spring-enabled
            wheel-joint-set-spring-hertz wheel-joint-get-spring-hertz
            wheel-joint-set-spring-damping-ratio wheel-joint-get-spring-damping-ratio
            wheel-joint-enable-limit* wheel-joint-is-limit-enabled
            wheel-joint-get-lower-limit wheel-joint-get-upper-limit wheel-joint-set-limits
            wheel-joint-enable-motor* wheel-joint-is-motor-enabled
            wheel-joint-set-target-motor-speed wheel-joint-get-target-motor-speed
            wheel-joint-get-current-motor-torque
            wheel-joint-set-max-motor-torque wheel-joint-get-max-motor-torque
            get-wheel-joint-force get-wheel-joint-torque
            prepare-wheel-joint warm-start-wheel-joint solve-wheel-joint)))

(declaim #.*optimize-default*)

;;; ======================================================================
;;; Local helpers

(defmacro %wheel-check-input (block condition)
  "B2_CHECK_INPUT: return NIL from BLOCK if CONDITION is false (after a B2_ASSERT)."
  `(unless ,condition
     (b2-assert ,condition)
     (return-from ,block nil)))

(defmacro %wheel (joint-id)
  "b2GetJointSimCheckType(jointId, b2_wheelJoint)->wheelJoint"
  `(joint-sim-wheel-joint (get-joint-sim-check-type ,joint-id :wheel)))

(defmacro %wheel-state (states index)
  "The 8 values of body state INDEX of the flat STATES, or b2_identityBodyState
when INDEX is B2_NULL_INDEX (C's dummyState for static bodies)."
  `(if (= ,index +null-index+)
       (identity-body-state)
       (body-state-values ,states ,index)))

(defmacro %wheel-dynamic-p (flags)
  "stateX->flags & b2_dynamicFlag, FLAGS being the state's flags slot (a float)."
  `(logtest (f32-bits ,flags) +dynamic-flag+))

;;; ======================================================================
;;; Public API

(defun wheel-joint-enable-spring* (joint-id enable-spring)
  "b2WheelJoint_EnableSpring (named with * because WHEEL-JOINT-ENABLE-SPRING is
the slot accessor)"
  (let ((joint (%wheel joint-id)))
    (unless (eq (not enable-spring) (not (wheel-joint-enable-spring joint)))
      (setf (wheel-joint-enable-spring joint) (and enable-spring t)
            (wheel-joint-spring-impulse joint) 0f0)))
  nil)

(defun wheel-joint-is-spring-enabled (joint-id)
  "b2WheelJoint_IsSpringEnabled"
  (wheel-joint-enable-spring (%wheel joint-id)))

(defun wheel-joint-set-spring-hertz (joint-id hertz)
  "b2WheelJoint_SetSpringHertz"
  (%wheel-check-input wheel-joint-set-spring-hertz (valid-float-p hertz))
  (setf (wheel-joint-hertz (%wheel joint-id)) hertz)
  nil)

(defun wheel-joint-get-spring-hertz (joint-id)
  "b2WheelJoint_GetSpringHertz"
  (wheel-joint-hertz (%wheel joint-id)))

(defun wheel-joint-set-spring-damping-ratio (joint-id damping-ratio)
  "b2WheelJoint_SetSpringDampingRatio"
  (%wheel-check-input wheel-joint-set-spring-damping-ratio (valid-float-p damping-ratio))
  (setf (wheel-joint-damping-ratio (%wheel joint-id)) damping-ratio)
  nil)

(defun wheel-joint-get-spring-damping-ratio (joint-id)
  "b2WheelJoint_GetSpringDampingRatio"
  (wheel-joint-damping-ratio (%wheel joint-id)))

(defun wheel-joint-enable-limit* (joint-id enable-limit)
  "b2WheelJoint_EnableLimit (named with * because WHEEL-JOINT-ENABLE-LIMIT is the
slot accessor)"
  (let ((joint (%wheel joint-id)))
    (unless (eq (not enable-limit) (not (wheel-joint-enable-limit joint)))
      (setf (wheel-joint-lower-impulse joint) 0f0
            (wheel-joint-upper-impulse joint) 0f0
            (wheel-joint-enable-limit joint) (and enable-limit t))))
  nil)

(defun wheel-joint-is-limit-enabled (joint-id)
  "b2WheelJoint_IsLimitEnabled"
  (wheel-joint-enable-limit (%wheel joint-id)))

(defun wheel-joint-get-lower-limit (joint-id)
  "b2WheelJoint_GetLowerLimit"
  (wheel-joint-lower-translation (%wheel joint-id)))

(defun wheel-joint-get-upper-limit (joint-id)
  "b2WheelJoint_GetUpperLimit"
  (wheel-joint-upper-translation (%wheel joint-id)))

(defun wheel-joint-set-limits (joint-id lower upper)
  "b2WheelJoint_SetLimits: the limits are stored ordered."
  (%wheel-check-input wheel-joint-set-limits (valid-float-p lower))
  (%wheel-check-input wheel-joint-set-limits (valid-float-p upper))
  (b2-assert (<= lower upper))
  (let ((joint (%wheel joint-id)))
    (declare (type single-float lower upper))
    (setf (wheel-joint-lower-translation joint) (min-float lower upper)
          (wheel-joint-upper-translation joint) (max-float lower upper)))
  nil)

(defun wheel-joint-enable-motor* (joint-id enable-motor)
  "b2WheelJoint_EnableMotor (named with * because WHEEL-JOINT-ENABLE-MOTOR is the
slot accessor)"
  (let ((joint (%wheel joint-id)))
    (unless (eq (not enable-motor) (not (wheel-joint-enable-motor joint)))
      (setf (wheel-joint-motor-impulse joint) 0f0
            (wheel-joint-enable-motor joint) (and enable-motor t))))
  nil)

(defun wheel-joint-is-motor-enabled (joint-id)
  "b2WheelJoint_IsMotorEnabled"
  (wheel-joint-enable-motor (%wheel joint-id)))

(defun wheel-joint-set-target-motor-speed (joint-id motor-speed)
  "b2WheelJoint_SetTargetMotorSpeed"
  (%wheel-check-input wheel-joint-set-target-motor-speed (valid-float-p motor-speed))
  (setf (wheel-joint-motor-speed (%wheel joint-id)) motor-speed)
  nil)

(defun wheel-joint-get-target-motor-speed (joint-id)
  "b2WheelJoint_GetTargetMotorSpeed"
  (wheel-joint-motor-speed (%wheel joint-id)))

(defun wheel-joint-get-current-motor-torque (joint-id)
  "b2WheelJoint_GetCurrentMotorTorque"
  (let ((world (get-world (joint-id-world0 joint-id)))
        (joint (%wheel joint-id)))
    (* (world-inv-h world) (wheel-joint-motor-impulse joint))))

(defun wheel-joint-set-max-motor-torque (joint-id torque)
  "b2WheelJoint_SetMaxMotorTorque"
  (%wheel-check-input wheel-joint-set-max-motor-torque (valid-float-p torque))
  (setf (wheel-joint-max-motor-torque (%wheel joint-id)) torque)
  nil)

(defun wheel-joint-get-max-motor-torque (joint-id)
  "b2WheelJoint_GetMaxMotorTorque"
  (wheel-joint-max-motor-torque (%wheel joint-id)))

;;; ======================================================================
;;; Solver

(defun get-wheel-joint-force (world base)
  "b2GetWheelJointForce: the constraint force in world coordinates, as 2 values."
  (declare (type world world) (type joint-sim base))
  (multiple-value-bind (px py qc qs) (get-body-transform world (joint-sim-body-id-a base))
    (declare (ignore px py) (type single-float qc qs))
    (with-arithmetic (:f32)
      (let ((joint (joint-sim-wheel-joint base))
            (inv-h (world-inv-h world)))
        (vlet* (((local-axis-a v2) (rot-rotate (xf-q (joint-sim-local-frame-a base)) (v2 1f0 0f0)))
                ((axis-a v2) (rot-rotate (rot qc qs) local-axis-a))
                ((perp-a v2) (v2-left-perp axis-a))
                (perp-force (* inv-h (wheel-joint-perp-impulse joint)))
                (axial-force (* inv-h (- (+ (wheel-joint-spring-impulse joint)
                                            (wheel-joint-lower-impulse joint))
                                         (wheel-joint-upper-impulse joint)))))
          (v2+ (v2-scale perp-force perp-a) (v2-scale axial-force axis-a)))))))

(defun get-wheel-joint-torque (world base)
  "b2GetWheelJointTorque"
  (declare (type world world) (type joint-sim base))
  (* (world-inv-h world) (wheel-joint-motor-impulse (joint-sim-wheel-joint base))))

(defun prepare-wheel-joint (base context)
  "b2PrepareWheelJoint"
  (declare #.*optimize-hot*)
  (declare (type joint-sim base) (type step-context context))
  (b2-assert (eq (joint-sim-type base) :wheel))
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
           (joint (joint-sim-wheel-joint base)))
      (b2-assert (or (= (body-set-index body-a) +awake-set+) (= (body-set-index body-b) +awake-set+)))
      (setf (joint-sim-inv-mass-a base) ma
            (joint-sim-inv-mass-b base) mb
            (joint-sim-inv-i-a base) ia
            (joint-sim-inv-i-b base) ib)
      (setf (wheel-joint-index-a joint)
            (if (= (body-set-index body-a) +awake-set+) local-index-a +null-index+)
            (wheel-joint-index-b joint)
            (if (= (body-set-index body-b) +awake-set+) local-index-b +null-index+))
      ;; Compute joint anchor frames with world space rotation, relative to center of mass
      (vlet* (((qa rot) (body-sim-transform-q body-sim-a))
              ((qb rot) (body-sim-transform-q body-sim-b)))
        (setf (wheel-joint-frame-a joint)
              (make-xf (rot-rotate qa (v2- (xf-p (joint-sim-local-frame-a base))
                                           (body-sim-local-center body-sim-a)))
                       (rot-mul qa (xf-q (joint-sim-local-frame-a base))))
              (wheel-joint-frame-b joint)
              (make-xf (rot-rotate qb (v2- (xf-p (joint-sim-local-frame-b base))
                                           (body-sim-local-center body-sim-b)))
                       (rot-mul qb (xf-q (joint-sim-local-frame-b base))))))
      ;; Compute the initial center delta. Incremental position updates are relative to this.
      (setf (wheel-joint-delta-center joint)
            (pos-sub (body-sim-center body-sim-b) (body-sim-center body-sim-a)))
      (vlet* (((ra v2) (xf-p (wheel-joint-frame-a joint)))
              ((rb v2) (xf-p (wheel-joint-frame-b joint)))
              ((d v2) (v2+ (wheel-joint-delta-center joint) (v2- rb ra)))
              ((axis-a v2) (rot-rotate (xf-q (wheel-joint-frame-a joint)) (v2 1f0 0f0)))
              ((perp-a v2) (v2-left-perp axis-a))
              ;; perpendicular constraint (keep wheel on line)
              (s1 (v2-cross (v2+ d ra) perp-a))
              (s2 (v2-cross rb perp-a))
              (kp (+ (+ (+ ma mb) (* (* ia s1) s1)) (* (* ib s2) s2)))
              ;; spring constraint
              (a1 (v2-cross (v2+ d ra) axis-a))
              (a2 (v2-cross rb axis-a))
              (ka (+ (+ (+ ma mb) (* (* ia a1) a1)) (* (* ib a2) a2)))
              (km (+ ia ib)))
        (setf (wheel-joint-perp-mass joint) (if (> kp 0f0) (/ 1f0 kp) 0f0)
              (wheel-joint-axial-mass joint) (if (> ka 0f0) (/ 1f0 ka) 0f0))
        (setf (wheel-joint-spring-softness joint)
              (make-soft (wheel-joint-hertz joint) (wheel-joint-damping-ratio joint)
                         (step-context-h context)))
        (setf (wheel-joint-motor-mass joint) (if (> km 0f0) (/ 1f0 km) 0f0)))
      (unless (step-context-enable-warm-starting context)
        (setf (wheel-joint-perp-impulse joint) 0f0
              (wheel-joint-spring-impulse joint) 0f0
              (wheel-joint-motor-impulse joint) 0f0
              (wheel-joint-lower-impulse joint) 0f0
              (wheel-joint-upper-impulse joint) 0f0))))
  nil)

(defun warm-start-wheel-joint (base context)
  "b2WarmStartWheelJoint"
  (declare #.*optimize-hot*)
  (declare (type joint-sim base) (type step-context context))
  (b2-assert (eq (joint-sim-type base) :wheel))
  (with-arithmetic (:f32)
    (let* ((ma (joint-sim-inv-mass-a base))
           (mb (joint-sim-inv-mass-b base))
           (ia (joint-sim-inv-i-a base))
           (ib (joint-sim-inv-i-b base))
           (joint (joint-sim-wheel-joint base))
           (states (step-context-states context))
           (index-a (wheel-joint-index-a joint))
           (index-b (wheel-joint-index-b joint)))
      (vlet* (((sa body-state) (%wheel-state states index-a))
              ((sb body-state) (%wheel-state states index-b))
              ((ra v2) (rot-rotate (rot sa.qc sa.qs) (xf-p (wheel-joint-frame-a joint))))
              ((rb v2) (rot-rotate (rot sb.qc sb.qs) (xf-p (wheel-joint-frame-b joint))))
              ((d v2) (v2+ (v2+ (v2- (v2 sb.dpx sb.dpy) (v2 sa.dpx sa.dpy))
                                (wheel-joint-delta-center joint))
                           (v2- rb ra)))
              ((axis-a0 v2) (rot-rotate (xf-q (wheel-joint-frame-a joint)) (v2 1f0 0f0)))
              ((axis-a v2) (rot-rotate (rot sa.qc sa.qs) axis-a0))
              ((perp-a v2) (v2-left-perp axis-a))
              (a1 (v2-cross (v2+ d ra) axis-a))
              (a2 (v2-cross rb axis-a))
              (s1 (v2-cross (v2+ d ra) perp-a))
              (s2 (v2-cross rb perp-a))
              (axial-impulse (- (+ (wheel-joint-spring-impulse joint) (wheel-joint-lower-impulse joint))
                                (wheel-joint-upper-impulse joint)))
              (perp-impulse (wheel-joint-perp-impulse joint))
              (motor-impulse (wheel-joint-motor-impulse joint))
              ((p v2) (v2+ (v2-scale axial-impulse axis-a) (v2-scale perp-impulse perp-a)))
              (la (+ (+ (* axial-impulse a1) (* perp-impulse s1)) motor-impulse))
              (lb (+ (+ (* axial-impulse a2) (* perp-impulse s2)) motor-impulse)))
        (when (%wheel-dynamic-p sa.flags)
          (setf (body-state-linear-velocity states index-a) (v2-mul-sub (v2 sa.vx sa.vy) ma p)
                (body-state-angular-velocity states index-a) (- sa.w (* ia la))))
        (when (%wheel-dynamic-p sb.flags)
          (setf (body-state-linear-velocity states index-b) (v2-mul-add (v2 sb.vx sb.vy) mb p)
                (body-state-angular-velocity states index-b) (+ sb.w (* ib lb)))))))
  nil)

(defmacro %wheel-apply-axial (impulse axis a1 a2 va wa vb wb ma ia mb ib &key flipped)
  "Apply an impulse along AXIS to the velocity locals (P = impulse * axis, LA, LB),
with the signs flipped for an upper limit."
  `(vlet* (((p v2) (v2-scale ,impulse ,axis))
           (la (* ,impulse ,a1))
           (lb (* ,impulse ,a2)))
     ,(if flipped
          `(setf ,va (v2-mul-add ,va ,ma p)
                 ,wa (+ ,wa (* ,ia la))
                 ,vb (v2-mul-sub ,vb ,mb p)
                 ,wb (- ,wb (* ,ib lb)))
          `(setf ,va (v2-mul-sub ,va ,ma p)
                 ,wa (- ,wa (* ,ia la))
                 ,vb (v2-mul-add ,vb ,mb p)
                 ,wb (+ ,wb (* ,ib lb))))))

(defmacro %wheel-limit-softness (c bias mass-scale impulse-scale base context use-bias)
  "The bias / softness choice of a wheel limit row: speculative when C > 0, soft
when USE-BIAS, else rigid with no bias."
  `(cond ((> ,c 0f0)
          ;; speculation
          (setf ,bias (* ,c (step-context-inv-h ,context))))
         (,use-bias
          (vlet* (((soft softness) (joint-sim-constraint-softness ,base)))
            (setf ,bias (* soft.bias-rate ,c)
                  ,mass-scale soft.mass-scale
                  ,impulse-scale soft.impulse-scale)))))

(defun solve-wheel-joint (base context use-bias)
  "b2SolveWheelJoint"
  (declare #.*optimize-hot*)
  (declare (type joint-sim base) (type step-context context))
  (b2-assert (eq (joint-sim-type base) :wheel))
  (with-arithmetic (:f32)
    (let* ((ma (joint-sim-inv-mass-a base))
           (mb (joint-sim-inv-mass-b base))
           (ia (joint-sim-inv-i-a base))
           (ib (joint-sim-inv-i-b base))
           (joint (joint-sim-wheel-joint base))
           (states (step-context-states context))
           (index-a (wheel-joint-index-a joint))
           (index-b (wheel-joint-index-b joint)))
      (vlet* (((sa body-state) (%wheel-state states index-a))
              ((sb body-state) (%wheel-state states index-b))
              ((va v2) (v2 sa.vx sa.vy))
              (wa sa.w)
              ((vb v2) (v2 sb.vx sb.vy))
              (wb sb.w)
              (fixed-rotation (= (+ ia ib) 0f0))
              ;; current anchors
              ((ra v2) (rot-rotate (rot sa.qc sa.qs) (xf-p (wheel-joint-frame-a joint))))
              ((rb v2) (rot-rotate (rot sb.qc sb.qs) (xf-p (wheel-joint-frame-b joint))))
              ((d v2) (v2+ (v2+ (v2- (v2 sb.dpx sb.dpy) (v2 sa.dpx sa.dpy))
                                (wheel-joint-delta-center joint))
                           (v2- rb ra)))
              ((axis-a0 v2) (rot-rotate (xf-q (wheel-joint-frame-a joint)) (v2 1f0 0f0)))
              ((axis-a v2) (rot-rotate (rot sa.qc sa.qs) axis-a0))
              (translation (v2-dot axis-a d))
              (a1 (v2-cross (v2+ d ra) axis-a))
              (a2 (v2-cross rb axis-a)))
        (declare (type single-float va.x va.y wa vb.x vb.y wb))
        ;; motor constraint
        (when (and (wheel-joint-enable-motor joint) (not fixed-rotation))
          (let* ((cdot (- (- wb wa) (wheel-joint-motor-speed joint)))
                 (impulse (* (- (wheel-joint-motor-mass joint)) cdot))
                 (old-impulse (wheel-joint-motor-impulse joint))
                 (max-impulse (* (step-context-h context) (wheel-joint-max-motor-torque joint))))
            (declare (type single-float impulse))
            (setf (wheel-joint-motor-impulse joint)
                  (clamp (+ (wheel-joint-motor-impulse joint) impulse) (- max-impulse) max-impulse))
            (setf impulse (- (wheel-joint-motor-impulse joint) old-impulse))
            (setf wa (- wa (* ia impulse))
                  wb (+ wb (* ib impulse)))))
        ;; spring constraint
        (when (wheel-joint-enable-spring joint)
          ;; This is a real spring and should be applied even during relax
          (vlet* ((c translation)
                  ((soft softness) (wheel-joint-spring-softness joint))
                  (bias (* soft.bias-rate c))
                  (mass-scale soft.mass-scale)
                  (impulse-scale soft.impulse-scale)
                  (cdot (- (+ (v2-dot axis-a (v2- vb va)) (* a2 wb)) (* a1 wa)))
                  (impulse (- (* (* (- mass-scale) (wheel-joint-axial-mass joint)) (+ cdot bias))
                              (* impulse-scale (wheel-joint-spring-impulse joint)))))
            (setf (wheel-joint-spring-impulse joint) (+ (wheel-joint-spring-impulse joint) impulse))
            (%wheel-apply-axial impulse axis-a a1 a2 va wa vb wb ma ia mb ib)))
        (when (wheel-joint-enable-limit joint)
          ;; Lower limit
          (let ((c (- translation (wheel-joint-lower-translation joint)))
                (bias 0f0)
                (mass-scale 1f0)
                (impulse-scale 0f0))
            (declare (type single-float bias mass-scale impulse-scale))
            (%wheel-limit-softness c bias mass-scale impulse-scale base context use-bias)
            (let* ((cdot (- (+ (v2-dot axis-a (v2- vb va)) (* a2 wb)) (* a1 wa)))
                   (impulse (- (* (* (- mass-scale) (wheel-joint-axial-mass joint)) (+ cdot bias))
                               (* impulse-scale (wheel-joint-lower-impulse joint))))
                   (old-impulse (wheel-joint-lower-impulse joint)))
              (declare (type single-float impulse))
              (setf (wheel-joint-lower-impulse joint) (max-float (+ old-impulse impulse) 0f0))
              (setf impulse (- (wheel-joint-lower-impulse joint) old-impulse))
              (%wheel-apply-axial impulse axis-a a1 a2 va wa vb wb ma ia mb ib)))
          ;; Upper limit
          ;; Note: signs are flipped to keep C positive when the constraint is satisfied.
          ;; This also keeps the impulse positive when the limit is active.
          (let ((c (- (wheel-joint-upper-translation joint) translation)) ; sign flipped
                (bias 0f0)
                (mass-scale 1f0)
                (impulse-scale 0f0))
            (declare (type single-float bias mass-scale impulse-scale))
            (%wheel-limit-softness c bias mass-scale impulse-scale base context use-bias)
            ;; sign flipped on Cdot
            (let* ((cdot (- (+ (v2-dot axis-a (v2- va vb)) (* a1 wa)) (* a2 wb)))
                   (impulse (- (* (* (- mass-scale) (wheel-joint-axial-mass joint)) (+ cdot bias))
                               (* impulse-scale (wheel-joint-upper-impulse joint))))
                   (old-impulse (wheel-joint-upper-impulse joint)))
              (declare (type single-float impulse))
              (setf (wheel-joint-upper-impulse joint) (max-float (+ old-impulse impulse) 0f0))
              (setf impulse (- (wheel-joint-upper-impulse joint) old-impulse))
              ;; sign flipped on applied impulse
              (%wheel-apply-axial impulse axis-a a1 a2 va wa vb wb ma ia mb ib :flipped t))))
        ;; point to line constraint
        (vlet* (((perp-a v2) (v2-left-perp axis-a))
                (bias 0f0)
                (mass-scale 1f0)
                (impulse-scale 0f0))
          (declare (type single-float bias mass-scale impulse-scale))
          (when use-bias
            (vlet* ((c (v2-dot perp-a d))
                    ((soft softness) (joint-sim-constraint-softness base)))
              (setf bias (* soft.bias-rate c)
                    mass-scale soft.mass-scale
                    impulse-scale soft.impulse-scale)))
          (vlet* ((s1 (v2-cross (v2+ d ra) perp-a))
                  (s2 (v2-cross rb perp-a))
                  (cdot (- (+ (v2-dot perp-a (v2- vb va)) (* s2 wb)) (* s1 wa)))
                  (impulse (- (* (* (- mass-scale) (wheel-joint-perp-mass joint)) (+ cdot bias))
                              (* impulse-scale (wheel-joint-perp-impulse joint)))))
            (setf (wheel-joint-perp-impulse joint) (+ (wheel-joint-perp-impulse joint) impulse))
            (%wheel-apply-axial impulse perp-a s1 s2 va wa vb wb ma ia mb ib)))
        (when (%wheel-dynamic-p sa.flags)
          (setf (body-state-linear-velocity states index-a) va
                (body-state-angular-velocity states index-a) wa))
        (when (%wheel-dynamic-p sb.flags)
          (setf (body-state-linear-velocity states index-b) vb
                (body-state-angular-velocity states index-b) wb)))))
  nil)
