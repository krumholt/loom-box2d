;;;; distance-joint.lisp -- the distance joint (distance_joint.c)
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; The solver functions take (base context) / (base context use-bias) as in C:
;;;; BASE is the JOINT-SIM, its union member (joint-sim-distance-joint base) holds
;;;; the solver temporaries (DATA-MODEL.md 4.9), CONTEXT the STEP-CONTEXT whose
;;;; STATES are the awake set's flat body states (DATA-MODEL.md 4.3).
;;;;
;;;; Deviations in structure (not in arithmetic):
;;;;  - C points a static body's state at a local copy of b2_identityBodyState.
;;;;    Here a +NULL-INDEX+ state index reads the identity values (zero velocity,
;;;;    zero delta position, delta rotation (1, 0), flags 0) through
;;;;    %DISTANCE-JOINT-STATE; nothing is written back for it, as in C where
;;;;    its flags lack b2_dynamicFlag.
;;;;  - b2DistanceJoint_EnableSpring / _EnableLimit / _EnableMotor are
;;;;    DISTANCE-JOINT-ENABLE-SPRING* etc.: the names without * are the slot
;;;;    accessors of the DISTANCE-JOINT struct.
;;;;  - b2DistanceJoint_GetSpringForceRange returns (values lower upper).
;;;;  - B2_REC_* (recording) and b2DrawDistanceJoint (debug draw) are not ported.

(in-package #:loom-box2d)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(prepare-distance-joint warm-start-distance-joint solve-distance-joint
            get-distance-joint-force
            distance-joint-set-rest-length distance-joint-get-rest-length
            distance-joint-enable-limit* distance-joint-is-limit-enabled
            distance-joint-set-limits distance-joint-get-lower-limit distance-joint-get-upper-limit
            distance-joint-get-current-length
            distance-joint-enable-spring* distance-joint-is-spring-enabled
            distance-joint-set-spring-force-range distance-joint-get-spring-force-range
            distance-joint-set-spring-hertz distance-joint-set-spring-damping-ratio
            distance-joint-get-spring-hertz distance-joint-get-spring-damping-ratio
            distance-joint-get-spring-force
            distance-joint-enable-motor* distance-joint-is-motor-enabled
            distance-joint-set-target-motor-speed distance-joint-get-target-motor-speed
            distance-joint-get-current-motor-force
            distance-joint-set-max-motor-force distance-joint-get-max-motor-force)))

(declaim #.*optimize-default*)

;;; ------------------------------------------------------------------ helpers

(defmacro %distance-joint-check-input (block condition &optional result)
  "B2_CHECK_INPUT / B2_CHECK_INPUT_RETURN: return RESULT from BLOCK when
CONDITION is false (after a B2_ASSERT, active only in debug builds)."
  ;; COORDINATOR: B2_CHECK_INPUT has no shared port in core.lisp; this is local.
  `(unless ,condition
     (b2-assert ,condition)
     (return-from ,block ,result)))

(defmacro %distance-joint-state (field states index)
  "stateX->FIELD (:V linear velocity, :W angular velocity, :DP delta position,
:DQ delta rotation) of body state INDEX of the flat STATES, or of
b2_identityBodyState (the dummy state of a static body) for +NULL-INDEX+."
  (let ((i (gensym "I")))
    `(let ((,i ,index))
       (declare (type i32 ,i))
       (if (= ,i +null-index+)
           ,(ecase field
              (:v '(values 0f0 0f0))
              (:w 0f0)
              (:dp '(values 0f0 0f0))
              (:dq '(values 1f0 0f0)))
           ,(ecase field
              (:v `(body-state-linear-velocity ,states ,i))
              (:w `(body-state-angular-velocity ,states ,i))
              (:dp `(body-state-delta-position ,states ,i))
              (:dq `(body-state-delta-rotation ,states ,i)))))))

(defmacro %distance-joint-dynamic-p (states index)
  "stateX->flags & b2_dynamicFlag; false for the dummy state (+NULL-INDEX+)."
  (let ((i (gensym "I")))
    `(let ((,i ,index))
       (declare (type i32 ,i))
       (and (/= ,i +null-index+) (logtest (body-state-flags ,states ,i) +dynamic-flag+)))))

;;; ------------------------------------------------------------------ public API

(defun distance-joint-set-rest-length (joint-id length)
  "b2DistanceJoint_SetRestLength"
  (declare (type joint-id joint-id) (type single-float length))
  (%distance-joint-check-input distance-joint-set-rest-length (valid-float-p length))
  (let* ((base (get-joint-sim-check-type joint-id :distance))
         (joint (joint-sim-distance-joint base)))
    (setf (distance-joint-length joint) (clamp length (linear-slop) (huge))
          (distance-joint-impulse joint) 0f0
          (distance-joint-lower-impulse joint) 0f0
          (distance-joint-upper-impulse joint) 0f0))
  nil)

(defun distance-joint-get-rest-length (joint-id)
  "b2DistanceJoint_GetRestLength"
  (declare (type joint-id joint-id))
  (distance-joint-length (joint-sim-distance-joint (get-joint-sim-check-type joint-id :distance))))

(defun distance-joint-enable-limit* (joint-id enable-limit)
  "b2DistanceJoint_EnableLimit (named with * because DISTANCE-JOINT-ENABLE-LIMIT
is the struct slot accessor)."
  (declare (type joint-id joint-id))
  (setf (distance-joint-enable-limit
         (joint-sim-distance-joint (get-joint-sim-check-type joint-id :distance)))
        (and enable-limit t))
  nil)

(defun distance-joint-is-limit-enabled (joint-id)
  "b2DistanceJoint_IsLimitEnabled"
  (declare (type joint-id joint-id))
  (distance-joint-enable-limit (joint-sim-distance-joint (get-joint-sim-check-type joint-id :distance))))

(defun distance-joint-set-limits (joint-id min-length max-length)
  "b2DistanceJoint_SetLimits"
  (declare (type joint-id joint-id) (type single-float min-length max-length))
  (%distance-joint-check-input distance-joint-set-limits (valid-float-p min-length))
  (%distance-joint-check-input distance-joint-set-limits (valid-float-p max-length))
  (let* ((base (get-joint-sim-check-type joint-id :distance))
         (joint (joint-sim-distance-joint base)))
    (let ((min-length (clamp min-length (linear-slop) (huge)))
          (max-length (clamp max-length (linear-slop) (huge))))
      (setf (distance-joint-min-length joint) (min-float min-length max-length)
            (distance-joint-max-length joint) (max-float min-length max-length))))
  nil)

(defun distance-joint-get-lower-limit (joint-id)
  "b2DistanceJoint_GetLowerLimit"
  (declare (type joint-id joint-id))
  (distance-joint-min-length (joint-sim-distance-joint (get-joint-sim-check-type joint-id :distance))))

(defun distance-joint-get-upper-limit (joint-id)
  "b2DistanceJoint_GetUpperLimit"
  (declare (type joint-id joint-id))
  (distance-joint-max-length (joint-sim-distance-joint (get-joint-sim-check-type joint-id :distance))))

(defun distance-joint-get-current-length (joint-id)
  "b2DistanceJoint_GetCurrentLength: 0 while the world is locked."
  (declare (type joint-id joint-id))
  (let ((base (get-joint-sim-check-type joint-id :distance))
        (world (get-world (joint-id-world0 joint-id))))
    (b2-assert (not (world-locked world)))
    (when (world-locked world)
      (return-from distance-joint-get-current-length 0f0))
    ;; Relative to body A so the difference stays in float precision far from the origin
    (with-arithmetic (:f32)
      (vlet* (((wxf-a xf) (get-body-transform world (joint-sim-body-id-a base)))
              ((transform-a xf) (wxf-to-relative wxf-a (v2 wxf-a.px wxf-a.py)))
              ((transform-b xf) (wxf-to-relative (get-body-transform world (joint-sim-body-id-b base))
                                                 (v2 wxf-a.px wxf-a.py)))
              ((pa v2) (xf-point transform-a (xf-p (joint-sim-local-frame-a base))))
              ((pb v2) (xf-point transform-b (xf-p (joint-sim-local-frame-b base))))
              ((d v2) (v2- pb pa)))
        (v2-length d)))))

(defun distance-joint-enable-spring* (joint-id enable-spring)
  "b2DistanceJoint_EnableSpring (named with * because DISTANCE-JOINT-ENABLE-SPRING
is the struct slot accessor)."
  (declare (type joint-id joint-id))
  (setf (distance-joint-enable-spring
         (joint-sim-distance-joint (get-joint-sim-check-type joint-id :distance)))
        (and enable-spring t))
  nil)

(defun distance-joint-is-spring-enabled (joint-id)
  "b2DistanceJoint_IsSpringEnabled"
  (declare (type joint-id joint-id))
  (distance-joint-enable-spring (joint-sim-distance-joint (get-joint-sim-check-type joint-id :distance))))

(defun distance-joint-set-spring-force-range (joint-id lower-force upper-force)
  "b2DistanceJoint_SetSpringForceRange"
  (declare (type joint-id joint-id) (type single-float lower-force upper-force))
  (%distance-joint-check-input distance-joint-set-spring-force-range (valid-float-p lower-force))
  (%distance-joint-check-input distance-joint-set-spring-force-range (valid-float-p upper-force))
  (b2-assert (<= lower-force upper-force))
  (let ((joint (joint-sim-distance-joint (get-joint-sim-check-type joint-id :distance))))
    (setf (distance-joint-lower-spring-force joint) (min-float lower-force upper-force)
          (distance-joint-upper-spring-force joint) (max-float lower-force upper-force)))
  nil)

(defun distance-joint-get-spring-force-range (joint-id)
  "b2DistanceJoint_GetSpringForceRange: (values lower-force upper-force)."
  (declare (type joint-id joint-id))
  (let ((joint (joint-sim-distance-joint (get-joint-sim-check-type joint-id :distance))))
    (values (distance-joint-lower-spring-force joint) (distance-joint-upper-spring-force joint))))

(defun distance-joint-set-spring-hertz (joint-id hertz)
  "b2DistanceJoint_SetSpringHertz"
  (declare (type joint-id joint-id) (type single-float hertz))
  (%distance-joint-check-input distance-joint-set-spring-hertz (valid-float-p hertz))
  (setf (distance-joint-hertz (joint-sim-distance-joint (get-joint-sim-check-type joint-id :distance)))
        hertz)
  nil)

(defun distance-joint-set-spring-damping-ratio (joint-id damping-ratio)
  "b2DistanceJoint_SetSpringDampingRatio"
  (declare (type joint-id joint-id) (type single-float damping-ratio))
  (%distance-joint-check-input distance-joint-set-spring-damping-ratio (valid-float-p damping-ratio))
  (setf (distance-joint-damping-ratio
         (joint-sim-distance-joint (get-joint-sim-check-type joint-id :distance)))
        damping-ratio)
  nil)

(defun distance-joint-get-spring-hertz (joint-id)
  "b2DistanceJoint_GetSpringHertz"
  (declare (type joint-id joint-id))
  (distance-joint-hertz (joint-sim-distance-joint (get-joint-sim-check-type joint-id :distance))))

(defun distance-joint-get-spring-damping-ratio (joint-id)
  "b2DistanceJoint_GetSpringDampingRatio"
  (declare (type joint-id joint-id))
  (distance-joint-damping-ratio (joint-sim-distance-joint (get-joint-sim-check-type joint-id :distance))))

(defun distance-joint-get-spring-force (joint-id)
  "b2DistanceJoint_GetSpringForce: the spring impulse over the sub-step, or 0
when the spring is disabled."
  (declare (type joint-id joint-id))
  (let* ((world (get-world (joint-id-world0 joint-id)))
         (joint (joint-sim-distance-joint (get-joint-sim-check-type joint-id :distance))))
    (if (distance-joint-enable-spring joint)
        (* (distance-joint-impulse joint) (world-inv-h world))
        0f0)))

(defun distance-joint-enable-motor* (joint-id enable-motor)
  "b2DistanceJoint_EnableMotor (named with * because DISTANCE-JOINT-ENABLE-MOTOR
is the struct slot accessor). Resets the motor impulse when the flag changes."
  (declare (type joint-id joint-id))
  (let ((joint (joint-sim-distance-joint (get-joint-sim-check-type joint-id :distance)))
        (enable-motor (and enable-motor t)))
    (unless (eq enable-motor (distance-joint-enable-motor joint))
      (setf (distance-joint-enable-motor joint) enable-motor
            (distance-joint-motor-impulse joint) 0f0)))
  nil)

(defun distance-joint-is-motor-enabled (joint-id)
  "b2DistanceJoint_IsMotorEnabled"
  (declare (type joint-id joint-id))
  (distance-joint-enable-motor (joint-sim-distance-joint (get-joint-sim-check-type joint-id :distance))))

(defun distance-joint-set-target-motor-speed (joint-id motor-speed)
  "b2DistanceJoint_SetTargetMotorSpeed"
  (declare (type joint-id joint-id) (type single-float motor-speed))
  (%distance-joint-check-input distance-joint-set-target-motor-speed (valid-float-p motor-speed))
  (setf (distance-joint-motor-speed (joint-sim-distance-joint (get-joint-sim-check-type joint-id :distance)))
        motor-speed)
  nil)

(defun distance-joint-get-target-motor-speed (joint-id)
  "b2DistanceJoint_GetTargetMotorSpeed"
  (declare (type joint-id joint-id))
  (distance-joint-motor-speed (joint-sim-distance-joint (get-joint-sim-check-type joint-id :distance))))

(defun distance-joint-get-current-motor-force (joint-id)
  "b2DistanceJoint_GetCurrentMotorForce"
  (declare (type joint-id joint-id))
  (let ((world (get-world (joint-id-world0 joint-id)))
        (base (get-joint-sim-check-type joint-id :distance)))
    (* (world-inv-h world) (distance-joint-motor-impulse (joint-sim-distance-joint base)))))

(defun distance-joint-set-max-motor-force (joint-id force)
  "b2DistanceJoint_SetMaxMotorForce"
  (declare (type joint-id joint-id) (type single-float force))
  (%distance-joint-check-input distance-joint-set-max-motor-force (valid-float-p force))
  (setf (distance-joint-max-motor-force
         (joint-sim-distance-joint (get-joint-sim-check-type joint-id :distance)))
        force)
  nil)

(defun distance-joint-get-max-motor-force (joint-id)
  "b2DistanceJoint_GetMaxMotorForce"
  (declare (type joint-id joint-id))
  (distance-joint-max-motor-force (joint-sim-distance-joint (get-joint-sim-check-type joint-id :distance))))

;;; ------------------------------------------------------------------ joint.h internals

(defun get-distance-joint-force (world base)
  "b2GetDistanceJointForce: the constraint force along the joint axis, from the
impulses of the last sub-step. Returns (values fx fy)."
  (declare (type world world) (type joint-sim base))
  (let ((joint (joint-sim-distance-joint base)))
    (with-arithmetic (:f32)
      (vlet* (((world-transform-a xf) (get-body-transform world (joint-sim-body-id-a base)))
              ((base-p v2) (v2 world-transform-a.px world-transform-a.py))
              ((transform-a xf) (wxf-to-relative world-transform-a base-p))
              ((world-transform-b xf) (get-body-transform world (joint-sim-body-id-b base)))
              ((transform-b xf) (wxf-to-relative world-transform-b base-p))
              ((pa v2) (xf-point transform-a (xf-p (joint-sim-local-frame-a base))))
              ((pb v2) (xf-point transform-b (xf-p (joint-sim-local-frame-b base))))
              ((d v2) (v2- pb pa))
              ((axis v2) (v2-normalize d))
              (force (f* (f+ (f- (f+ (distance-joint-impulse joint) (distance-joint-lower-impulse joint))
                                 (distance-joint-upper-impulse joint))
                             (distance-joint-motor-impulse joint))
                         (world-inv-h world))))
        (v2-scale force axis)))))

;;; ------------------------------------------------------------------ solver

;; 1-D constrained system
;; m (v2 - v1) = lambda
;; v2 + (beta/h) * x1 + gamma * lambda = 0, gamma has units of inverse mass.
;; x2 = x1 + h * v2
;;
;; C = norm(p2 - p1) - L
;; u = (p2 - p1) / norm(p2 - p1)
;; Cdot = dot(u, v2 + cross(w2, r2) - v1 - cross(w1, r1))
;; J = [-u -cross(r1, u) u cross(r2, u)]
;; K = J * invM * JT
;;   = invMass1 + invI1 * cross(r1, u)^2 + invMass2 + invI2 * cross(r2, u)^2

(defun prepare-distance-joint (base context)
  "b2PrepareDistanceJoint: chase the bodies to their solver sets, store the
inverse masses, the awake state indices, the anchors relative to the centers of
mass, the center delta, the axial mass and the spring softness, and reset the
impulses that must not be warm started."
  (declare #.*optimize-hot*)
  (declare (type joint-sim base) (type step-context context))
  (b2-assert (eq (joint-sim-type base) :distance))
  ;; chase body id to the solver set where the body lives
  (let* ((world (the world (step-context-world context)))
         (body-a (body-array-ref (world-bodies world) (joint-sim-body-id-a base)))
         (body-b (body-array-ref (world-bodies world) (joint-sim-body-id-b base))))
    (b2-assert (or (= (body-set-index body-a) +awake-set+) (= (body-set-index body-b) +awake-set+)))
    (let* ((set-a (solver-set-array-ref (world-solver-sets world) (body-set-index body-a)))
           (set-b (solver-set-array-ref (world-solver-sets world) (body-set-index body-b)))
           (local-index-a (body-local-index body-a))
           (local-index-b (body-local-index body-b))
           (body-sim-a (body-sim-array-ref (solver-set-body-sims set-a) local-index-a))
           (body-sim-b (body-sim-array-ref (solver-set-body-sims set-b) local-index-b))
           (ma (body-sim-inv-mass body-sim-a))
           (ia (body-sim-inv-inertia body-sim-a))
           (mb (body-sim-inv-mass body-sim-b))
           (ib (body-sim-inv-inertia body-sim-b))
           (joint (joint-sim-distance-joint base)))
      (setf (joint-sim-inv-mass-a base) ma
            (joint-sim-inv-mass-b base) mb
            (joint-sim-inv-i-a base) ia
            (joint-sim-inv-i-b base) ib)
      (setf (distance-joint-index-a joint)
            (if (= (body-set-index body-a) +awake-set+) local-index-a +null-index+)
            (distance-joint-index-b joint)
            (if (= (body-set-index body-b) +awake-set+) local-index-b +null-index+))
      (with-arithmetic (:f32)
        ;; initial anchors in world space
        (setf (distance-joint-anchor-a joint)
              (rot-rotate (body-sim-transform-q body-sim-a)
                          (v2- (xf-p (joint-sim-local-frame-a base)) (body-sim-local-center body-sim-a)))
              (distance-joint-anchor-b joint)
              (rot-rotate (body-sim-transform-q body-sim-b)
                          (v2- (xf-p (joint-sim-local-frame-b base)) (body-sim-local-center body-sim-b)))
              (distance-joint-delta-center joint)
              (pos-sub (body-sim-center body-sim-b) (body-sim-center body-sim-a)))
        (vlet* (((ra v2) (distance-joint-anchor-a joint))
                ((rb v2) (distance-joint-anchor-b joint))
                ((separation v2) (v2+ (v2- rb ra) (distance-joint-delta-center joint)))
                ((axis v2) (v2-normalize separation))
                ;; compute effective mass
                (cra (v2-cross ra axis))
                (crb (v2-cross rb axis))
                (k (f+ (f+ (f+ ma mb) (f* (f* ia cra) cra)) (f* (f* ib crb) crb))))
          (setf (distance-joint-axial-mass joint) (if (> k 0f0) (f/ 1f0 k) 0f0))))
      (setf (distance-joint-distance-softness joint)
            (make-soft (distance-joint-hertz joint) (distance-joint-damping-ratio joint)
                       (step-context-h context)))
      (if (not (step-context-enable-warm-starting context))
          (setf (distance-joint-impulse joint) 0f0
                (distance-joint-lower-impulse joint) 0f0
                (distance-joint-upper-impulse joint) 0f0
                (distance-joint-motor-impulse joint) 0f0)
          (let ((soft (and (distance-joint-enable-spring joint)
                           (or (< (distance-joint-min-length joint) (distance-joint-max-length joint))
                               (not (distance-joint-enable-limit joint))))))
            (when (and soft (not (> (distance-joint-hertz joint) 0f0)))
              (setf (distance-joint-impulse joint) 0f0))
            (when (or (not soft) (not (distance-joint-enable-limit joint)))
              (setf (distance-joint-lower-impulse joint) 0f0
                    (distance-joint-upper-impulse joint) 0f0))
            (when (or (not soft) (not (distance-joint-enable-motor joint)))
              (setf (distance-joint-motor-impulse joint) 0f0))))))
  nil)

(defun warm-start-distance-joint (base context)
  "b2WarmStartDistanceJoint: apply the accumulated axial impulse."
  (declare #.*optimize-hot*)
  (declare (type joint-sim base) (type step-context context))
  (b2-assert (eq (joint-sim-type base) :distance))
  (let* ((ma (joint-sim-inv-mass-a base))
         (mb (joint-sim-inv-mass-b base))
         (ia (joint-sim-inv-i-a base))
         (ib (joint-sim-inv-i-b base))
         (joint (joint-sim-distance-joint base))
         (states (step-context-states context))
         (index-a (distance-joint-index-a joint))
         (index-b (distance-joint-index-b joint)))
    (with-arithmetic (:f32)
      (vlet* (((ra v2) (rot-rotate (%distance-joint-state :dq states index-a) (distance-joint-anchor-a joint)))
              ((rb v2) (rot-rotate (%distance-joint-state :dq states index-b) (distance-joint-anchor-b joint)))
              ((ds v2) (v2+ (v2- (%distance-joint-state :dp states index-b)
                                 (%distance-joint-state :dp states index-a))
                            (v2- rb ra)))
              ((separation v2) (v2+ (distance-joint-delta-center joint) ds))
              ((axis v2) (v2-normalize separation))
              (axial-impulse (f+ (f- (f+ (distance-joint-impulse joint) (distance-joint-lower-impulse joint))
                                     (distance-joint-upper-impulse joint))
                                 (distance-joint-motor-impulse joint)))
              ((p v2) (v2-scale axial-impulse axis)))
        (when (%distance-joint-dynamic-p states index-a)
          (setf (body-state-linear-velocity states index-a)
                (v2-mul-sub (body-state-linear-velocity states index-a) ma p))
          (setf (body-state-angular-velocity states index-a)
                (f- (body-state-angular-velocity states index-a) (f* ia (v2-cross ra p)))))
        (when (%distance-joint-dynamic-p states index-b)
          (setf (body-state-linear-velocity states index-b)
                (v2-mul-add (body-state-linear-velocity states index-b) mb p))
          (setf (body-state-angular-velocity states index-b)
                (f+ (body-state-angular-velocity states index-b) (f* ib (v2-cross rb p))))))))
  nil)

(defun solve-distance-joint (base context use-bias)
  "b2SolveDistanceJoint: the soft path (spring, motor, lower and upper limits)
when the spring is enabled and the limits are apart or disabled, else the rigid
length constraint."
  (declare #.*optimize-hot*)
  (declare (type joint-sim base) (type step-context context))
  (b2-assert (eq (joint-sim-type base) :distance))
  (let* ((ma (joint-sim-inv-mass-a base))
         (mb (joint-sim-inv-mass-b base))
         (ia (joint-sim-inv-i-a base))
         (ib (joint-sim-inv-i-b base))
         (joint (joint-sim-distance-joint base))
         (states (step-context-states context))
         (index-a (distance-joint-index-a joint))
         (index-b (distance-joint-index-b joint)))
    (with-arithmetic (:f32)
      (vlet* (((va v2) (%distance-joint-state :v states index-a))
              (wa (%distance-joint-state :w states index-a))
              ((vb v2) (%distance-joint-state :v states index-b))
              (wb (%distance-joint-state :w states index-b))
              ;; current anchors
              ((ra v2) (rot-rotate (%distance-joint-state :dq states index-a) (distance-joint-anchor-a joint)))
              ((rb v2) (rot-rotate (%distance-joint-state :dq states index-b) (distance-joint-anchor-b joint)))
              ;; current separation
              ((ds v2) (v2+ (v2- (%distance-joint-state :dp states index-b)
                                 (%distance-joint-state :dp states index-a))
                            (v2- rb ra)))
              ((separation v2) (v2+ (distance-joint-delta-center joint) ds))
              (current-length (v2-length separation))
              ((axis v2) (v2-normalize separation)))
        (declare (type single-float wa wb))
        (macrolet ((apply-impulse (p)
                     `(progn (setf va (v2-mul-sub va ma ,p))
                             (setf wa (f- wa (f* ia (v2-cross ra ,p))))
                             (setf vb (v2-mul-add vb mb ,p))
                             (setf wb (f+ wb (f* ib (v2-cross rb ,p))))))
                   (relative-velocity ()
                     ;; vr = (vB - vA) + (cross(wB, rB) - cross(wA, rA))
                     `(v2+ (v2- vb va) (v2- (v2-cross-sv wb rb) (v2-cross-sv wa ra)))))
          ;; joint is soft if
          ;; - spring is enabled
          ;; - and (joint limit is disabled or limits are not equal)
          (if (and (distance-joint-enable-spring joint)
                   (or (< (distance-joint-min-length joint) (distance-joint-max-length joint))
                       (not (distance-joint-enable-limit joint))))
              (progn
                ;; spring
                (when (> (distance-joint-hertz joint) 0f0)
                  ;; Cdot = dot(u, v + cross(w, r))
                  (vlet* (((vr v2) (relative-velocity))
                          (cdot (v2-dot axis vr))
                          (c (f- current-length (distance-joint-length joint)))
                          ((soft softness) (distance-joint-distance-softness joint))
                          (bias (f* soft.bias-rate c))
                          (m (f* soft.mass-scale (distance-joint-axial-mass joint)))
                          (old-impulse (distance-joint-impulse joint))
                          (impulse (f- (f* (fneg m) (f+ cdot bias)) (f* soft.impulse-scale old-impulse)))
                          (h (step-context-h context)))
                    (setf (distance-joint-impulse joint)
                          (clamp (f+ (distance-joint-impulse joint) impulse)
                                 (f* (distance-joint-lower-spring-force joint) h)
                                 (f* (distance-joint-upper-spring-force joint) h)))
                    (setf impulse (f- (distance-joint-impulse joint) old-impulse))
                    (vlet* (((p v2) (v2-scale impulse axis)))
                      (apply-impulse p))))
                (when (distance-joint-enable-motor joint)
                  (vlet* (((vr v2) (relative-velocity))
                          (cdot (v2-dot axis vr))
                          (impulse (f* (distance-joint-axial-mass joint)
                                       (f- (distance-joint-motor-speed joint) cdot)))
                          (old-impulse (distance-joint-motor-impulse joint))
                          (max-impulse (f* (step-context-h context) (distance-joint-max-motor-force joint))))
                    (setf (distance-joint-motor-impulse joint)
                          (clamp (f+ (distance-joint-motor-impulse joint) impulse) (fneg max-impulse) max-impulse))
                    (setf impulse (f- (distance-joint-motor-impulse joint) old-impulse))
                    (vlet* (((p v2) (v2-scale impulse axis)))
                      (apply-impulse p))))
                (when (distance-joint-enable-limit joint)
                  ;; lower limit
                  (vlet* (((vr v2) (relative-velocity))
                          (cdot (v2-dot axis vr))
                          (c (f- current-length (distance-joint-min-length joint)))
                          (bias 0f0)
                          (mass-scale 1f0)
                          (impulse-scale 0f0))
                    (cond ((> c 0f0)
                           ;; speculative
                           (setf bias (f* c (step-context-inv-h context))))
                          (use-bias
                           (vlet* (((soft softness) (joint-sim-constraint-softness base)))
                             (setf bias (f* soft.bias-rate c)
                                   mass-scale soft.mass-scale
                                   impulse-scale soft.impulse-scale))))
                    (let* ((impulse (f- (f* (f* (fneg mass-scale) (distance-joint-axial-mass joint))
                                            (f+ cdot bias))
                                        (f* impulse-scale (distance-joint-lower-impulse joint))))
                           (new-impulse (max-float 0f0 (f+ (distance-joint-lower-impulse joint) impulse))))
                      (setf impulse (f- new-impulse (distance-joint-lower-impulse joint)))
                      (setf (distance-joint-lower-impulse joint) new-impulse)
                      (vlet* (((p v2) (v2-scale impulse axis)))
                        (apply-impulse p))))
                  ;; upper
                  (vlet* (((vr v2) (v2+ (v2- va vb) (v2- (v2-cross-sv wa ra) (v2-cross-sv wb rb))))
                          (cdot (v2-dot axis vr))
                          (c (f- (distance-joint-max-length joint) current-length))
                          (bias 0f0)
                          (mass-scale 1f0)
                          (impulse-scale 0f0))
                    (cond ((> c 0f0)
                           ;; speculative
                           (setf bias (f* c (step-context-inv-h context))))
                          (use-bias
                           (vlet* (((soft softness) (joint-sim-constraint-softness base)))
                             (setf bias (f* soft.bias-rate c)
                                   mass-scale soft.mass-scale
                                   impulse-scale soft.impulse-scale))))
                    (let* ((impulse (f- (f* (f* (fneg mass-scale) (distance-joint-axial-mass joint))
                                            (f+ cdot bias))
                                        (f* impulse-scale (distance-joint-upper-impulse joint))))
                           (new-impulse (max-float 0f0 (f+ (distance-joint-upper-impulse joint) impulse))))
                      (setf impulse (f- new-impulse (distance-joint-upper-impulse joint)))
                      (setf (distance-joint-upper-impulse joint) new-impulse)
                      (vlet* (((p v2) (v2-scale (fneg impulse) axis)))
                        (apply-impulse p))))))
              ;; rigid constraint
              (vlet* (((vr v2) (relative-velocity))
                      (cdot (v2-dot axis vr))
                      (c (f- current-length (distance-joint-length joint)))
                      (bias 0f0)
                      (mass-scale 1f0)
                      (impulse-scale 0f0))
                (when use-bias
                  (vlet* (((soft softness) (joint-sim-constraint-softness base)))
                    (setf bias (f* soft.bias-rate c)
                          mass-scale soft.mass-scale
                          impulse-scale soft.impulse-scale)))
                (let ((impulse (f- (f* (f* (fneg mass-scale) (distance-joint-axial-mass joint)) (f+ cdot bias))
                                   (f* impulse-scale (distance-joint-impulse joint)))))
                  (setf (distance-joint-impulse joint) (f+ (distance-joint-impulse joint) impulse))
                  (vlet* (((p v2) (v2-scale impulse axis)))
                    (apply-impulse p))))))
        (when (%distance-joint-dynamic-p states index-a)
          (setf (body-state-linear-velocity states index-a) va
                (body-state-angular-velocity states index-a) wa))
        (when (%distance-joint-dynamic-p states index-b)
          (setf (body-state-linear-velocity states index-b) vb
                (body-state-angular-velocity states index-b) wb)))))
  nil)
