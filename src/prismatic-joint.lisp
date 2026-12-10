;;;; prismatic-joint.lisp -- the prismatic joint (prismatic_joint.c)
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; Every function of prismatic_joint.c except b2DrawPrismaticJoint (debug
;;;; draw) and the B2_REC recording calls. The joint data is the
;;;; PRISMATIC-JOINT member of the joint sim (DATA-MODEL.md 4.9). Body states
;;;; are the flat floats of DATA-MODEL.md 4.3: C's stack copy of
;;;; b2_identityBodyState for a body without an awake state (index
;;;; B2_NULL_INDEX) is read as the IDENTITY-BODY-STATE values and never written
;;;; back, exactly as C only writes a state that has b2_dynamicFlag.
;;;;
;;;; Names: b2PrismaticJoint_EnableSpring / _EnableLimit / _EnableMotor are
;;;; PRISMATIC-JOINT-ENABLE-SPRING* / -LIMIT* / -MOTOR* (the names without * are
;;;; slot accessors of the PRISMATIC-JOINT struct).

(in-package #:loom-box2d)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(prismatic-joint-enable-spring* prismatic-joint-is-spring-enabled
            prismatic-joint-set-spring-hertz prismatic-joint-get-spring-hertz
            prismatic-joint-set-spring-damping-ratio prismatic-joint-get-spring-damping-ratio
            prismatic-joint-set-target-translation prismatic-joint-get-target-translation
            prismatic-joint-enable-limit* prismatic-joint-is-limit-enabled
            prismatic-joint-get-lower-limit prismatic-joint-get-upper-limit prismatic-joint-set-limits
            prismatic-joint-enable-motor* prismatic-joint-is-motor-enabled
            prismatic-joint-set-target-motor-speed prismatic-joint-get-target-motor-speed
            prismatic-joint-get-current-motor-force
            prismatic-joint-set-max-motor-force prismatic-joint-get-max-motor-force
            prismatic-joint-get-current-translation prismatic-joint-get-current-speed
            get-prismatic-joint-force get-prismatic-joint-torque
            prepare-prismatic-joint warm-start-prismatic-joint solve-prismatic-joint)))

(declaim #.*optimize-default*)

;;; ======================================================================
;;; Local helpers

(defmacro %prismatic-check-input (block condition)
  "B2_CHECK_INPUT: return NIL from BLOCK if CONDITION is false (after a B2_ASSERT)."
  `(unless ,condition
     (b2-assert ,condition)
     (return-from ,block nil)))

(defmacro %prismatic (joint-id)
  "b2GetJointSimCheckType(jointId, b2_prismaticJoint)->prismaticJoint"
  `(joint-sim-prismatic-joint (get-joint-sim-check-type ,joint-id :prismatic)))

(defmacro %prismatic-state (states index)
  "The 8 values of body state INDEX of the flat STATES, or b2_identityBodyState
when INDEX is B2_NULL_INDEX (C's dummyState for static bodies)."
  `(if (= ,index +null-index+)
       (identity-body-state)
       (body-state-values ,states ,index)))

(defmacro %prismatic-dynamic-p (flags)
  "stateX->flags & b2_dynamicFlag, FLAGS being the state's flags slot (a float)."
  `(logtest (f32-bits ,flags) +dynamic-flag+))

;;; ======================================================================
;;; Public API

(defun prismatic-joint-enable-spring* (joint-id enable-spring)
  "b2PrismaticJoint_EnableSpring (named with * because PRISMATIC-JOINT-ENABLE-SPRING
is the slot accessor)"
  (let ((joint (%prismatic joint-id)))
    (unless (eq (not enable-spring) (not (prismatic-joint-enable-spring joint)))
      (setf (prismatic-joint-enable-spring joint) (and enable-spring t)
            (prismatic-joint-spring-impulse joint) 0f0)))
  nil)

(defun prismatic-joint-is-spring-enabled (joint-id)
  "b2PrismaticJoint_IsSpringEnabled"
  (prismatic-joint-enable-spring (%prismatic joint-id)))

(defun prismatic-joint-set-spring-hertz (joint-id hertz)
  "b2PrismaticJoint_SetSpringHertz"
  (%prismatic-check-input prismatic-joint-set-spring-hertz (valid-float-p hertz))
  (setf (prismatic-joint-hertz (%prismatic joint-id)) hertz)
  nil)

(defun prismatic-joint-get-spring-hertz (joint-id)
  "b2PrismaticJoint_GetSpringHertz"
  (prismatic-joint-hertz (%prismatic joint-id)))

(defun prismatic-joint-set-spring-damping-ratio (joint-id damping-ratio)
  "b2PrismaticJoint_SetSpringDampingRatio"
  (%prismatic-check-input prismatic-joint-set-spring-damping-ratio (valid-float-p damping-ratio))
  (setf (prismatic-joint-damping-ratio (%prismatic joint-id)) damping-ratio)
  nil)

(defun prismatic-joint-get-spring-damping-ratio (joint-id)
  "b2PrismaticJoint_GetSpringDampingRatio"
  (prismatic-joint-damping-ratio (%prismatic joint-id)))

(defun prismatic-joint-set-target-translation (joint-id translation)
  "b2PrismaticJoint_SetTargetTranslation"
  (%prismatic-check-input prismatic-joint-set-target-translation (valid-float-p translation))
  (setf (prismatic-joint-target-translation (%prismatic joint-id)) translation)
  nil)

(defun prismatic-joint-get-target-translation (joint-id)
  "b2PrismaticJoint_GetTargetTranslation"
  (prismatic-joint-target-translation (%prismatic joint-id)))

(defun prismatic-joint-enable-limit* (joint-id enable-limit)
  "b2PrismaticJoint_EnableLimit (named with * because PRISMATIC-JOINT-ENABLE-LIMIT
is the slot accessor)"
  (let ((joint (%prismatic joint-id)))
    (unless (eq (not enable-limit) (not (prismatic-joint-enable-limit joint)))
      (setf (prismatic-joint-enable-limit joint) (and enable-limit t)
            (prismatic-joint-lower-impulse joint) 0f0
            (prismatic-joint-upper-impulse joint) 0f0)))
  nil)

(defun prismatic-joint-is-limit-enabled (joint-id)
  "b2PrismaticJoint_IsLimitEnabled"
  (prismatic-joint-enable-limit (%prismatic joint-id)))

(defun prismatic-joint-get-lower-limit (joint-id)
  "b2PrismaticJoint_GetLowerLimit"
  (prismatic-joint-lower-translation (%prismatic joint-id)))

(defun prismatic-joint-get-upper-limit (joint-id)
  "b2PrismaticJoint_GetUpperLimit"
  (prismatic-joint-upper-translation (%prismatic joint-id)))

(defun prismatic-joint-set-limits (joint-id lower upper)
  "b2PrismaticJoint_SetLimits: the limits are stored ordered."
  (%prismatic-check-input prismatic-joint-set-limits (valid-float-p lower))
  (%prismatic-check-input prismatic-joint-set-limits (valid-float-p upper))
  (b2-assert (<= lower upper))
  (let ((joint (%prismatic joint-id)))
    (declare (type single-float lower upper))
    (setf (prismatic-joint-lower-translation joint) (min-float lower upper)
          (prismatic-joint-upper-translation joint) (max-float lower upper)))
  nil)

(defun prismatic-joint-enable-motor* (joint-id enable-motor)
  "b2PrismaticJoint_EnableMotor (named with * because PRISMATIC-JOINT-ENABLE-MOTOR
is the slot accessor)"
  (let ((joint (%prismatic joint-id)))
    (unless (eq (not enable-motor) (not (prismatic-joint-enable-motor joint)))
      (setf (prismatic-joint-enable-motor joint) (and enable-motor t)
            (prismatic-joint-motor-impulse joint) 0f0)))
  nil)

(defun prismatic-joint-is-motor-enabled (joint-id)
  "b2PrismaticJoint_IsMotorEnabled"
  (prismatic-joint-enable-motor (%prismatic joint-id)))

(defun prismatic-joint-set-target-motor-speed (joint-id motor-speed)
  "b2PrismaticJoint_SetTargetMotorSpeed"
  (%prismatic-check-input prismatic-joint-set-target-motor-speed (valid-float-p motor-speed))
  (setf (prismatic-joint-motor-speed (%prismatic joint-id)) motor-speed)
  nil)

(defun prismatic-joint-get-target-motor-speed (joint-id)
  "b2PrismaticJoint_GetTargetMotorSpeed"
  (prismatic-joint-motor-speed (%prismatic joint-id)))

(defun prismatic-joint-get-current-motor-force (joint-id)
  "b2PrismaticJoint_GetCurrentMotorForce"
  (let ((world (get-world (joint-id-world0 joint-id)))
        (joint (%prismatic joint-id)))
    (* (world-inv-h world) (prismatic-joint-motor-impulse joint))))

(defun prismatic-joint-set-max-motor-force (joint-id force)
  "b2PrismaticJoint_SetMaxMotorForce"
  (%prismatic-check-input prismatic-joint-set-max-motor-force (valid-float-p force))
  (setf (prismatic-joint-max-motor-force (%prismatic joint-id)) force)
  nil)

(defun prismatic-joint-get-max-motor-force (joint-id)
  "b2PrismaticJoint_GetMaxMotorForce"
  (prismatic-joint-max-motor-force (%prismatic joint-id)))

(defun prismatic-joint-get-current-translation (joint-id)
  "b2PrismaticJoint_GetCurrentTranslation: the translation of frame B along the
axis of frame A. Computed relative to body A so it stays in float precision far
from the origin."
  (let ((world (get-world (joint-id-world0 joint-id)))
        (joint-sim (get-joint-sim-check-type joint-id :prismatic)))
    (with-arithmetic (:f32)
      (vlet* (((wxf-a xf) (get-body-transform world (joint-sim-body-id-a joint-sim)))
              ((wxf-b xf) (get-body-transform world (joint-sim-body-id-b joint-sim)))
              ((transform-a xf) (wxf-to-relative wxf-a (v2 wxf-a.px wxf-a.py)))
              ((transform-b xf) (wxf-to-relative wxf-b (v2 wxf-a.px wxf-a.py)))
              ((local-axis-a v2) (rot-rotate (xf-q (joint-sim-local-frame-a joint-sim)) (v2 1f0 0f0)))
              ((axis-a v2) (rot-rotate (xf-q transform-a) local-axis-a))
              ((pa v2) (xf-point transform-a (xf-p (joint-sim-local-frame-a joint-sim))))
              ((pb v2) (xf-point transform-b (xf-p (joint-sim-local-frame-b joint-sim))))
              ((d v2) (v2- pb pa)))
        (declare (type double-float wxf-a.px wxf-a.py wxf-b.px wxf-b.py)
                 (type single-float wxf-a.c wxf-a.s wxf-b.c wxf-b.s))
        (v2-dot d axis-a)))))

(defun prismatic-joint-get-current-speed (joint-id)
  "b2PrismaticJoint_GetCurrentSpeed: the rate of change of the translation."
  (let* ((world (get-world (joint-id-world0 joint-id)))
         (joint (get-joint-full-id world joint-id))
         (base (progn (b2-assert (eq (joint-type joint) :prismatic))
                      (get-joint-sim world joint)))
         (body-a (body-array-ref (world-bodies world) (joint-sim-body-id-a base)))
         (body-b (body-array-ref (world-bodies world) (joint-sim-body-id-b base)))
         (body-sim-a (get-body-sim world body-a))
         (body-sim-b (get-body-sim world body-b)))
    (b2-assert (eq (joint-sim-type base) :prismatic))
    (multiple-value-bind (index-a states) (get-body-state world body-a)
      (let ((index-b (get-body-state world body-b)))
        (with-arithmetic (:f32)
          (vlet* (((qa rot) (body-sim-transform-q body-sim-a))
                  ((qb rot) (body-sim-transform-q body-sim-b))
                  ((local-axis-a v2) (rot-rotate (xf-q (joint-sim-local-frame-a base)) (v2 1f0 0f0)))
                  ((axis-a v2) (rot-rotate qa local-axis-a))
                  ((ra v2) (rot-rotate qa (v2- (xf-p (joint-sim-local-frame-a base))
                                               (body-sim-local-center body-sim-a))))
                  ((rb v2) (rot-rotate qb (v2- (xf-p (joint-sim-local-frame-b base))
                                               (body-sim-local-center body-sim-b))))
                  ;; Difference the centers in double so the speed stays exact far from the origin
                  ((dc v2) (pos-sub (body-sim-center body-sim-b) (body-sim-center body-sim-a)))
                  ((d v2) (v2+ dc (v2- rb ra)))
                  ((va v2) (if index-a (body-state-linear-velocity states index-a) (v2 0f0 0f0)))
                  ((vb v2) (if index-b (body-state-linear-velocity states index-b) (v2 0f0 0f0)))
                  (wa (if index-a (body-state-angular-velocity states index-a) 0f0))
                  (wb (if index-b (body-state-angular-velocity states index-b) 0f0))
                  ((v-rel v2) (v2- (v2+ vb (v2-cross-sv wb rb)) (v2+ va (v2-cross-sv wa ra)))))
            (declare (type single-float va.x va.y vb.x vb.y wa wb))
            (+ (v2-dot d (v2-cross-sv wa axis-a)) (v2-dot axis-a v-rel))))))))

;;; ======================================================================
;;; Solver

(defun get-prismatic-joint-force (world base)
  "b2GetPrismaticJointForce: the constraint force in world coordinates, as 2 values."
  (declare (type world world) (type joint-sim base))
  (multiple-value-bind (px py qc qs) (get-body-transform world (joint-sim-body-id-a base))
    (declare (ignore px py) (type single-float qc qs))
    (with-arithmetic (:f32)
      (let ((joint (joint-sim-prismatic-joint base))
            (inv-h (world-inv-h world)))
        (vlet* (((local-axis-a v2) (rot-rotate (xf-q (joint-sim-local-frame-a base)) (v2 1f0 0f0)))
                ((axis-a v2) (rot-rotate (rot qc qs) local-axis-a))
                ((perp-a v2) (v2-left-perp axis-a))
                (perp-force (* inv-h (v2-x (prismatic-joint-impulse joint))))
                (axial-force (* inv-h (- (+ (prismatic-joint-motor-impulse joint)
                                            (prismatic-joint-lower-impulse joint))
                                         (prismatic-joint-upper-impulse joint)))))
          (v2+ (v2-scale perp-force perp-a) (v2-scale axial-force axis-a)))))))

(defun get-prismatic-joint-torque (world base)
  "b2GetPrismaticJointTorque"
  (declare (type world world) (type joint-sim base))
  (* (world-inv-h world) (v2-y (prismatic-joint-impulse (joint-sim-prismatic-joint base)))))

(defun prepare-prismatic-joint (base context)
  "b2PreparePrismaticJoint"
  (declare #.*optimize-hot*)
  (declare (type joint-sim base) (type step-context context))
  (b2-assert (eq (joint-sim-type base) :prismatic))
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
           (joint (joint-sim-prismatic-joint base)))
      (b2-assert (or (= (body-set-index body-a) +awake-set+) (= (body-set-index body-b) +awake-set+)))
      (setf (joint-sim-inv-mass-a base) (body-sim-inv-mass body-sim-a)
            (joint-sim-inv-mass-b base) (body-sim-inv-mass body-sim-b)
            (joint-sim-inv-i-a base) (body-sim-inv-inertia body-sim-a)
            (joint-sim-inv-i-b base) (body-sim-inv-inertia body-sim-b))
      (setf (prismatic-joint-index-a joint)
            (if (= (body-set-index body-a) +awake-set+) local-index-a +null-index+)
            (prismatic-joint-index-b joint)
            (if (= (body-set-index body-b) +awake-set+) local-index-b +null-index+))
      ;; Compute joint anchor frames with world space rotation, relative to center of mass
      (vlet* (((qa rot) (body-sim-transform-q body-sim-a))
              ((qb rot) (body-sim-transform-q body-sim-b)))
        (setf (prismatic-joint-frame-a joint)
              (make-xf (rot-rotate qa (v2- (xf-p (joint-sim-local-frame-a base))
                                           (body-sim-local-center body-sim-a)))
                       (rot-mul qa (xf-q (joint-sim-local-frame-a base))))
              (prismatic-joint-frame-b joint)
              (make-xf (rot-rotate qb (v2- (xf-p (joint-sim-local-frame-b base))
                                           (body-sim-local-center body-sim-b)))
                       (rot-mul qb (xf-q (joint-sim-local-frame-b base))))))
      ;; Compute the initial center delta. Incremental position updates are relative to this.
      (setf (prismatic-joint-delta-center joint)
            (pos-sub (body-sim-center body-sim-b) (body-sim-center body-sim-a)))
      (setf (prismatic-joint-spring-softness joint)
            (make-soft (prismatic-joint-hertz joint) (prismatic-joint-damping-ratio joint)
                       (step-context-h context)))
      (unless (step-context-enable-warm-starting context)
        (setf (prismatic-joint-impulse joint) (v2 0f0 0f0)
              (prismatic-joint-spring-impulse joint) 0f0
              (prismatic-joint-motor-impulse joint) 0f0
              (prismatic-joint-lower-impulse joint) 0f0
              (prismatic-joint-upper-impulse joint) 0f0))))
  nil)

(defun warm-start-prismatic-joint (base context)
  "b2WarmStartPrismaticJoint"
  (declare #.*optimize-hot*)
  (declare (type joint-sim base) (type step-context context))
  (b2-assert (eq (joint-sim-type base) :prismatic))
  (with-arithmetic (:f32)
    (let* ((ma (joint-sim-inv-mass-a base))
           (mb (joint-sim-inv-mass-b base))
           (ia (joint-sim-inv-i-a base))
           (ib (joint-sim-inv-i-b base))
           (joint (joint-sim-prismatic-joint base))
           (states (step-context-states context))
           (index-a (prismatic-joint-index-a joint))
           (index-b (prismatic-joint-index-b joint)))
      (vlet* (((sa body-state) (%prismatic-state states index-a))
              ((sb body-state) (%prismatic-state states index-b))
              ((ra v2) (rot-rotate (rot sa.qc sa.qs) (xf-p (prismatic-joint-frame-a joint))))
              ((rb v2) (rot-rotate (rot sb.qc sb.qs) (xf-p (prismatic-joint-frame-b joint))))
              ((d v2) (v2+ (v2+ (v2- (v2 sb.dpx sb.dpy) (v2 sa.dpx sa.dpy))
                                (prismatic-joint-delta-center joint))
                           (v2- rb ra)))
              ((axis-a0 v2) (rot-rotate (xf-q (prismatic-joint-frame-a joint)) (v2 1f0 0f0)))
              ((axis-a v2) (rot-rotate (rot sa.qc sa.qs) axis-a0))
              ;; impulse is applied at anchor point on body B
              (a1 (v2-cross (v2+ ra d) axis-a))
              (a2 (v2-cross rb axis-a))
              (axial-impulse (- (+ (+ (prismatic-joint-spring-impulse joint)
                                      (prismatic-joint-motor-impulse joint))
                                   (prismatic-joint-lower-impulse joint))
                                (prismatic-joint-upper-impulse joint)))
              ;; perpendicular constraint
              ((perp-a v2) (v2-left-perp axis-a))
              (s1 (v2-cross (v2+ ra d) perp-a))
              (s2 (v2-cross rb perp-a))
              ((impulse v2) (prismatic-joint-impulse joint))
              (perp-impulse impulse.x)
              (angle-impulse impulse.y)
              ((p v2) (v2+ (v2-scale axial-impulse axis-a) (v2-scale perp-impulse perp-a)))
              (la (+ (+ (* axial-impulse a1) (* perp-impulse s1)) angle-impulse))
              (lb (+ (+ (* axial-impulse a2) (* perp-impulse s2)) angle-impulse)))
        (when (%prismatic-dynamic-p sa.flags)
          (setf (body-state-linear-velocity states index-a) (v2-mul-sub (v2 sa.vx sa.vy) ma p)
                (body-state-angular-velocity states index-a) (- sa.w (* ia la))))
        (when (%prismatic-dynamic-p sb.flags)
          (setf (body-state-linear-velocity states index-b) (v2-mul-add (v2 sb.vx sb.vy) mb p)
                (body-state-angular-velocity states index-b) (+ sb.w (* ib lb)))))))
  nil)

(defmacro %prismatic-apply-axial (impulse axis-a a1 a2 va wa vb wb ma ia mb ib &key flipped)
  "Apply an axial impulse to the velocity locals (P = impulse * axis, LA, LB),
with the signs flipped for an upper limit."
  `(vlet* (((p v2) (v2-scale ,impulse ,axis-a))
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

(defmacro %prismatic-limit-softness (c bias mass-scale impulse-scale
                                     (soft-bias-rate soft-mass-scale soft-impulse-scale)
                                     context use-bias)
  "The bias / softness choice of a prismatic limit row: speculative (clamped to
b2GetLengthUnitsPerMeter()) when C > 0, soft when USE-BIAS, else rigid."
  `(cond ((> ,c 0f0)
          ;; speculation
          (let ((safe (the single-float (length-units-per-meter))))
            (setf ,bias (* (min-float ,c safe) (step-context-inv-h ,context)))))
         (,use-bias
          (setf ,bias (* ,soft-bias-rate ,c)
                ,mass-scale ,soft-mass-scale
                ,impulse-scale ,soft-impulse-scale))))

(defun solve-prismatic-joint (base context use-bias)
  "b2SolvePrismaticJoint"
  (declare #.*optimize-hot*)
  (declare (type joint-sim base) (type step-context context))
  (b2-assert (eq (joint-sim-type base) :prismatic))
  (with-arithmetic (:f32)
    (let* ((ma (joint-sim-inv-mass-a base))
           (mb (joint-sim-inv-mass-b base))
           (ia (joint-sim-inv-i-a base))
           (ib (joint-sim-inv-i-b base))
           (joint (joint-sim-prismatic-joint base))
           (states (step-context-states context))
           (index-a (prismatic-joint-index-a joint))
           (index-b (prismatic-joint-index-b joint)))
      (vlet* (((sa body-state) (%prismatic-state states index-a))
              ((sb body-state) (%prismatic-state states index-b))
              ((va v2) (v2 sa.vx sa.vy))
              (wa sa.w)
              ((vb v2) (v2 sb.vx sb.vy))
              (wb sb.w)
              ((qa rot) (rot-mul (rot sa.qc sa.qs) (xf-q (prismatic-joint-frame-a joint))))
              ((qb rot) (rot-mul (rot sb.qc sb.qs) (xf-q (prismatic-joint-frame-b joint))))
              ((rel-q rot) (rot-inv-mul qa qb))
              ;; current anchors
              ((ra v2) (rot-rotate (rot sa.qc sa.qs) (xf-p (prismatic-joint-frame-a joint))))
              ((rb v2) (rot-rotate (rot sb.qc sb.qs) (xf-p (prismatic-joint-frame-b joint))))
              ((d v2) (v2+ (v2+ (v2- (v2 sb.dpx sb.dpy) (v2 sa.dpx sa.dpy))
                                (prismatic-joint-delta-center joint))
                           (v2- rb ra)))
              ((axis-a0 v2) (rot-rotate (xf-q (prismatic-joint-frame-a joint)) (v2 1f0 0f0)))
              ((axis-a v2) (rot-rotate (rot sa.qc sa.qs) axis-a0))
              (translation (v2-dot axis-a d))
              ;; These scalars are for torques generated by axial forces
              (a1 (v2-cross (v2+ ra d) axis-a))
              (a2 (v2-cross rb axis-a))
              (k (+ (+ (+ ma mb) (* (* ia a1) a1)) (* (* ib a2) a2)))
              (axial-mass (if (> k 0f0) (/ 1f0 k) 0f0))
              ((softness softness) (joint-sim-constraint-softness base)))
        (declare (type single-float va.x va.y wa vb.x vb.y wb))
        ;; spring constraint
        (when (prismatic-joint-enable-spring joint)
          ;; This is a real spring and should be applied even during relax
          (vlet* ((c (- translation (prismatic-joint-target-translation joint)))
                  ((soft softness) (prismatic-joint-spring-softness joint))
                  (bias (* soft.bias-rate c))
                  (mass-scale soft.mass-scale)
                  (impulse-scale soft.impulse-scale)
                  (cdot (- (+ (v2-dot axis-a (v2- vb va)) (* a2 wb)) (* a1 wa)))
                  (delta-impulse (- (* (* (- mass-scale) axial-mass) (+ cdot bias))
                                    (* impulse-scale (prismatic-joint-spring-impulse joint)))))
            (setf (prismatic-joint-spring-impulse joint)
                  (+ (prismatic-joint-spring-impulse joint) delta-impulse))
            (%prismatic-apply-axial delta-impulse axis-a a1 a2 va wa vb wb ma ia mb ib)))
        ;; Solve motor constraint
        (when (prismatic-joint-enable-motor joint)
          (let* ((cdot (- (+ (v2-dot axis-a (v2- vb va)) (* a2 wb)) (* a1 wa)))
                 (impulse (* axial-mass (- (prismatic-joint-motor-speed joint) cdot)))
                 (old-impulse (prismatic-joint-motor-impulse joint))
                 (max-impulse (* (step-context-h context) (prismatic-joint-max-motor-force joint))))
            (declare (type single-float impulse))
            (setf (prismatic-joint-motor-impulse joint)
                  (clamp (+ (prismatic-joint-motor-impulse joint) impulse) (- max-impulse) max-impulse))
            (setf impulse (- (prismatic-joint-motor-impulse joint) old-impulse))
            (%prismatic-apply-axial impulse axis-a a1 a2 va wa vb wb ma ia mb ib)))
        (when (prismatic-joint-enable-limit joint)
          ;; Clamp the speculative distance to a reasonable value
          (let ((speculative-distance (* 0.25f0 (- (prismatic-joint-upper-translation joint)
                                                   (prismatic-joint-lower-translation joint)))))
            ;; Lower limit
            (let ((c (- translation (prismatic-joint-lower-translation joint))))
              (if (< c speculative-distance)
                  (let ((bias 0f0)
                        (mass-scale 1f0)
                        (impulse-scale 0f0))
                    (declare (type single-float bias mass-scale impulse-scale))
                    (%prismatic-limit-softness c bias mass-scale impulse-scale
                                               (softness.bias-rate softness.mass-scale softness.impulse-scale)
                                               context use-bias)
                    (let* ((old-impulse (prismatic-joint-lower-impulse joint))
                           (cdot (- (+ (v2-dot axis-a (v2- vb va)) (* a2 wb)) (* a1 wa)))
                           (delta-impulse (- (* (* (- axial-mass) mass-scale) (+ cdot bias))
                                             (* impulse-scale old-impulse))))
                      (declare (type single-float delta-impulse))
                      (setf (prismatic-joint-lower-impulse joint) (max-float (+ old-impulse delta-impulse) 0f0))
                      (setf delta-impulse (- (prismatic-joint-lower-impulse joint) old-impulse))
                      (%prismatic-apply-axial delta-impulse axis-a a1 a2 va wa vb wb ma ia mb ib)))
                  (setf (prismatic-joint-lower-impulse joint) 0f0)))
            ;; Upper limit
            ;; Note: signs are flipped to keep C positive when the constraint is satisfied.
            ;; This also keeps the impulse positive when the limit is active.
            (let ((c (- (prismatic-joint-upper-translation joint) translation))) ; sign flipped
              (if (< c speculative-distance)
                  (let ((bias 0f0)
                        (mass-scale 1f0)
                        (impulse-scale 0f0))
                    (declare (type single-float bias mass-scale impulse-scale))
                    (%prismatic-limit-softness c bias mass-scale impulse-scale
                                               (softness.bias-rate softness.mass-scale softness.impulse-scale)
                                               context use-bias)
                    (let* ((old-impulse (prismatic-joint-upper-impulse joint))
                           ;; sign flipped
                           (cdot (- (+ (v2-dot axis-a (v2- va vb)) (* a1 wa)) (* a2 wb)))
                           (delta-impulse (- (* (* (- axial-mass) mass-scale) (+ cdot bias))
                                             (* impulse-scale old-impulse))))
                      (declare (type single-float delta-impulse))
                      (setf (prismatic-joint-upper-impulse joint) (max-float (+ old-impulse delta-impulse) 0f0))
                      (setf delta-impulse (- (prismatic-joint-upper-impulse joint) old-impulse))
                      ;; sign flipped
                      (%prismatic-apply-axial delta-impulse axis-a a1 a2 va wa vb wb ma ia mb ib
                                              :flipped t)))
                  (setf (prismatic-joint-upper-impulse joint) 0f0)))))
        ;; Solve the prismatic constraint in block form
        (vlet* (((perp-a v2) (v2-left-perp axis-a))
                ;; These scalars are for torques generated by the perpendicular constraint force
                (s1 (v2-cross (v2+ d ra) perp-a))
                (s2 (v2-cross rb perp-a))
                ((cdot v2) (v2 (- (+ (v2-dot perp-a (v2- vb va)) (* s2 wb)) (* s1 wa))
                               (- wb wa)))
                ((bias v2) (v2 0f0 0f0))
                (mass-scale 1f0)
                (impulse-scale 0f0))
          (declare (type single-float bias.x bias.y mass-scale impulse-scale))
          (when use-bias
            (setf bias (v2-scale softness.bias-rate (v2 (v2-dot perp-a d) (rot-angle rel-q)))
                  mass-scale softness.mass-scale
                  impulse-scale softness.impulse-scale))
          (vlet* ((k11 (+ (+ (+ ma mb) (* (* ia s1) s1)) (* (* ib s2) s2)))
                  (k12 (+ (* ia s1) (* ib s2)))
                  (k22 (+ ia ib)))
            (declare (type single-float k22))
            (when (= k22 0f0)
              ;; For bodies with fixed rotation.
              (setf k22 1f0))
            (vlet* (((b v2) (m22-solve (m22 k11 k12 k12 k22) (v2+ cdot bias)))
                    ((ji v2) (prismatic-joint-impulse joint))
                    ((delta-impulse v2) (v2 (- (* (- mass-scale) b.x) (* impulse-scale ji.x))
                                            (- (* (- mass-scale) b.y) (* impulse-scale ji.y))))
                    ((p v2) (progn (setf (prismatic-joint-impulse joint)
                                         (v2 (+ ji.x delta-impulse.x) (+ ji.y delta-impulse.y)))
                                   (v2-scale delta-impulse.x perp-a)))
                    (la (+ (* delta-impulse.x s1) delta-impulse.y))
                    (lb (+ (* delta-impulse.x s2) delta-impulse.y)))
              (setf va (v2-mul-sub va ma p)
                    wa (- wa (* ia la))
                    vb (v2-mul-add vb mb p)
                    wb (+ wb (* ib lb))))))
        (b2-assert (and (v2-valid-p va) (valid-float-p wa) (v2-valid-p vb) (valid-float-p wb)))
        (when (%prismatic-dynamic-p sa.flags)
          (setf (body-state-linear-velocity states index-a) va
                (body-state-angular-velocity states index-a) wa))
        (when (%prismatic-dynamic-p sb.flags)
          (setf (body-state-linear-velocity states index-b) vb
                (body-state-angular-velocity states index-b) wb)))))
  nil)
