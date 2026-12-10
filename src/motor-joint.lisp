;;;; motor-joint.lisp -- the motor joint (motor_joint.c)
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; As in distance-joint.lisp: the solver functions take (base context), BASE
;;;; being the JOINT-SIM whose member (joint-sim-motor-joint base) holds the
;;;; solver temporaries; a static body's state (+NULL-INDEX+) reads as
;;;; b2_identityBodyState and is never written. b2SolveMotorJoint has no
;;;; useBias parameter in C, so SOLVE-MOTOR-JOINT takes (base context).
;;;;
;;;; b2MotorJoint_SetLinearVelocity is a DEFVFUN taking the velocity as a v2;
;;;; b2MotorJoint_GetLinearVelocity returns (values vx vy).
;;;; B2_REC_* (recording) is not ported (the motor joint has no debug draw).

(in-package #:loom-box2d)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(prepare-motor-joint warm-start-motor-joint solve-motor-joint
            get-motor-joint-force get-motor-joint-torque
            motor-joint-set-linear-velocity motor-joint-get-linear-velocity
            motor-joint-set-angular-velocity motor-joint-get-angular-velocity
            motor-joint-set-max-velocity-torque motor-joint-get-max-velocity-torque
            motor-joint-set-max-velocity-force motor-joint-get-max-velocity-force
            motor-joint-set-linear-hertz motor-joint-get-linear-hertz
            motor-joint-set-linear-damping-ratio motor-joint-get-linear-damping-ratio
            motor-joint-set-angular-hertz motor-joint-get-angular-hertz
            motor-joint-set-angular-damping-ratio motor-joint-get-angular-damping-ratio
            motor-joint-set-max-spring-force motor-joint-get-max-spring-force
            motor-joint-set-max-spring-torque motor-joint-get-max-spring-torque)))

(declaim #.*optimize-default*)

;;; ------------------------------------------------------------------ helpers

(defmacro %motor-joint-check-input (block condition &optional result)
  "B2_CHECK_INPUT: return RESULT from BLOCK when CONDITION is false (after a
B2_ASSERT, active only in debug builds)."
  ;; COORDINATOR: B2_CHECK_INPUT has no shared port in core.lisp; this is local.
  `(unless ,condition
     (b2-assert ,condition)
     (return-from ,block ,result)))

(defmacro %motor-joint-state (field states index)
  "stateX->FIELD (:V :W :DP :DQ) of body state INDEX of STATES, or of
b2_identityBodyState for +NULL-INDEX+ (see %DISTANCE-JOINT-STATE)."
  (let ((i (gensym "I")))
    `(let ((,i ,index))
       (declare (type i32 ,i))
       (if (= ,i +null-index+)
           ,(ecase field
              (:v '(values 0f0 0f0)) (:w 0f0) (:dp '(values 0f0 0f0)) (:dq '(values 1f0 0f0)))
           ,(ecase field
              (:v `(body-state-linear-velocity ,states ,i))
              (:w `(body-state-angular-velocity ,states ,i))
              (:dp `(body-state-delta-position ,states ,i))
              (:dq `(body-state-delta-rotation ,states ,i)))))))

(defmacro %motor-joint-dynamic-p (states index)
  "stateX->flags & b2_dynamicFlag; false for the dummy state (+NULL-INDEX+)."
  (let ((i (gensym "I")))
    `(let ((,i ,index))
       (declare (type i32 ,i))
       (and (/= ,i +null-index+) (logtest (body-state-flags ,states ,i) +dynamic-flag+)))))

(defmacro %motor-joint-member (joint-id)
  `(joint-sim-motor-joint (get-joint-sim-check-type ,joint-id :motor)))

;;; ------------------------------------------------------------------ public API

(defvfun motor-joint-set-linear-velocity (joint-id (velocity v2 single-float))
  "b2MotorJoint_SetLinearVelocity"
  (declare (type joint-id joint-id))
  (%motor-joint-check-input %motor-joint-set-linear-velocity (v2-valid-p velocity))
  (setf (motor-joint-linear-velocity (%motor-joint-member joint-id)) velocity)
  nil)

(defun motor-joint-get-linear-velocity (joint-id)
  "b2MotorJoint_GetLinearVelocity: (values vx vy)."
  (declare (type joint-id joint-id))
  (motor-joint-linear-velocity (%motor-joint-member joint-id)))

(defun motor-joint-set-angular-velocity (joint-id velocity)
  "b2MotorJoint_SetAngularVelocity"
  (declare (type joint-id joint-id) (type single-float velocity))
  (%motor-joint-check-input motor-joint-set-angular-velocity (valid-float-p velocity))
  (setf (motor-joint-angular-velocity (%motor-joint-member joint-id)) velocity)
  nil)

(defun motor-joint-get-angular-velocity (joint-id)
  "b2MotorJoint_GetAngularVelocity"
  (declare (type joint-id joint-id))
  (motor-joint-angular-velocity (%motor-joint-member joint-id)))

(defun motor-joint-set-max-velocity-torque (joint-id max-torque)
  "b2MotorJoint_SetMaxVelocityTorque"
  (declare (type joint-id joint-id) (type single-float max-torque))
  (%motor-joint-check-input motor-joint-set-max-velocity-torque (valid-float-p max-torque))
  (setf (motor-joint-max-velocity-torque (%motor-joint-member joint-id)) max-torque)
  nil)

(defun motor-joint-get-max-velocity-torque (joint-id)
  "b2MotorJoint_GetMaxVelocityTorque"
  (declare (type joint-id joint-id))
  (motor-joint-max-velocity-torque (%motor-joint-member joint-id)))

(defun motor-joint-set-max-velocity-force (joint-id max-force)
  "b2MotorJoint_SetMaxVelocityForce"
  (declare (type joint-id joint-id) (type single-float max-force))
  (%motor-joint-check-input motor-joint-set-max-velocity-force (valid-float-p max-force))
  (setf (motor-joint-max-velocity-force (%motor-joint-member joint-id)) max-force)
  nil)

(defun motor-joint-get-max-velocity-force (joint-id)
  "b2MotorJoint_GetMaxVelocityForce"
  (declare (type joint-id joint-id))
  (motor-joint-max-velocity-force (%motor-joint-member joint-id)))

(defun motor-joint-set-linear-hertz (joint-id hertz)
  "b2MotorJoint_SetLinearHertz"
  (declare (type joint-id joint-id) (type single-float hertz))
  (%motor-joint-check-input motor-joint-set-linear-hertz (valid-float-p hertz))
  (setf (motor-joint-linear-hertz (%motor-joint-member joint-id)) hertz)
  nil)

(defun motor-joint-get-linear-hertz (joint-id)
  "b2MotorJoint_GetLinearHertz"
  (declare (type joint-id joint-id))
  (motor-joint-linear-hertz (%motor-joint-member joint-id)))

(defun motor-joint-set-linear-damping-ratio (joint-id damping)
  "b2MotorJoint_SetLinearDampingRatio"
  (declare (type joint-id joint-id) (type single-float damping))
  (%motor-joint-check-input motor-joint-set-linear-damping-ratio (valid-float-p damping))
  (setf (motor-joint-linear-damping-ratio (%motor-joint-member joint-id)) damping)
  nil)

(defun motor-joint-get-linear-damping-ratio (joint-id)
  "b2MotorJoint_GetLinearDampingRatio"
  (declare (type joint-id joint-id))
  (motor-joint-linear-damping-ratio (%motor-joint-member joint-id)))

(defun motor-joint-set-angular-hertz (joint-id hertz)
  "b2MotorJoint_SetAngularHertz"
  (declare (type joint-id joint-id) (type single-float hertz))
  (%motor-joint-check-input motor-joint-set-angular-hertz (valid-float-p hertz))
  (setf (motor-joint-angular-hertz (%motor-joint-member joint-id)) hertz)
  nil)

(defun motor-joint-get-angular-hertz (joint-id)
  "b2MotorJoint_GetAngularHertz"
  (declare (type joint-id joint-id))
  (motor-joint-angular-hertz (%motor-joint-member joint-id)))

(defun motor-joint-set-angular-damping-ratio (joint-id damping)
  "b2MotorJoint_SetAngularDampingRatio"
  (declare (type joint-id joint-id) (type single-float damping))
  (%motor-joint-check-input motor-joint-set-angular-damping-ratio (valid-float-p damping))
  (setf (motor-joint-angular-damping-ratio (%motor-joint-member joint-id)) damping)
  nil)

(defun motor-joint-get-angular-damping-ratio (joint-id)
  "b2MotorJoint_GetAngularDampingRatio"
  (declare (type joint-id joint-id))
  (motor-joint-angular-damping-ratio (%motor-joint-member joint-id)))

(defun motor-joint-set-max-spring-force (joint-id max-force)
  "b2MotorJoint_SetMaxSpringForce: clamped to be non-negative."
  (declare (type joint-id joint-id) (type single-float max-force))
  (%motor-joint-check-input motor-joint-set-max-spring-force (valid-float-p max-force))
  (setf (motor-joint-max-spring-force (%motor-joint-member joint-id)) (max-float 0f0 max-force))
  nil)

(defun motor-joint-get-max-spring-force (joint-id)
  "b2MotorJoint_GetMaxSpringForce"
  (declare (type joint-id joint-id))
  (motor-joint-max-spring-force (%motor-joint-member joint-id)))

(defun motor-joint-set-max-spring-torque (joint-id max-torque)
  "b2MotorJoint_SetMaxSpringTorque: clamped to be non-negative."
  (declare (type joint-id joint-id) (type single-float max-torque))
  (%motor-joint-check-input motor-joint-set-max-spring-torque (valid-float-p max-torque))
  (setf (motor-joint-max-spring-torque (%motor-joint-member joint-id)) (max-float 0f0 max-torque))
  nil)

(defun motor-joint-get-max-spring-torque (joint-id)
  "b2MotorJoint_GetMaxSpringTorque"
  (declare (type joint-id joint-id))
  (motor-joint-max-spring-torque (%motor-joint-member joint-id)))

;;; ------------------------------------------------------------------ joint.h internals

(defun get-motor-joint-force (world base)
  "b2GetMotorJointForce: (values fx fy) of the velocity and spring impulses."
  (declare (type world world) (type joint-sim base))
  (let ((joint (joint-sim-motor-joint base)))
    (with-arithmetic (:f32)
      (v2-scale (world-inv-h world)
                (v2+ (motor-joint-linear-velocity-impulse joint) (motor-joint-linear-spring-impulse joint))))))

(defun get-motor-joint-torque (world base)
  "b2GetMotorJointTorque"
  (declare (type world world) (type joint-sim base))
  (let ((joint (joint-sim-motor-joint base)))
    (* (world-inv-h world)
       (+ (motor-joint-angular-velocity-impulse joint) (motor-joint-angular-spring-impulse joint)))))

;;; ------------------------------------------------------------------ solver

;; Point-to-point constraint
;; C = p2 - p1
;; Cdot = v2 - v1
;;      = v2 + cross(w2, r2) - v1 - cross(w1, r1)
;; J = [-I -r1_skew I r2_skew ]
;; Identity used:
;; w k % (rx i + ry j) = w * (-ry i + rx j)
;;
;; Angle constraint
;; C = angle2 - angle1 - referenceAngle
;; Cdot = w2 - w1
;; J = [0 0 -1 0 0 1]
;; K = invI1 + invI2

(defmacro %motor-joint-linear-mass (ma mb ia ib rax ray rbx rby)
  "The inverse of the 2x2 point constraint mass matrix (b2GetInverse22 of kl),
with kl filled as box2d does: cx.x, cx.y, cy.x = cx.y, cy.y."
  `(let* ((kl-cxx (f+ (f+ (f+ ,ma ,mb) (f* (f* ,ray ,ray) ,ia)) (f* (f* ,rby ,rby) ,ib)))
          (kl-cxy (f- (f* (f* (fneg ,ray) ,rax) ,ia) (f* (f* ,rby ,rbx) ,ib)))
          (kl-cyx kl-cxy)
          (kl-cyy (f+ (f+ (f+ ,ma ,mb) (f* (f* ,rax ,rax) ,ia)) (f* (f* ,rbx ,rbx) ,ib))))
     (m22-inverse (m22 kl-cxx kl-cxy kl-cyx kl-cyy))))

(defun prepare-motor-joint (base context)
  "b2PrepareMotorJoint: inverse masses, awake state indices, joint frames in
world rotation relative to the centers of mass, the center delta, the springs,
the linear and angular masses, and the impulse resets."
  (declare #.*optimize-hot*)
  (declare (type joint-sim base) (type step-context context))
  (b2-assert (eq (joint-sim-type base) :motor))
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
           (joint (joint-sim-motor-joint base)))
      (setf (joint-sim-inv-mass-a base) ma
            (joint-sim-inv-mass-b base) mb
            (joint-sim-inv-i-a base) ia
            (joint-sim-inv-i-b base) ib)
      (setf (motor-joint-index-a joint)
            (if (= (body-set-index body-a) +awake-set+) local-index-a +null-index+)
            (motor-joint-index-b joint)
            (if (= (body-set-index body-b) +awake-set+) local-index-b +null-index+))
      (with-arithmetic (:f32)
        ;; Compute joint anchor frames with world space rotation, relative to center of mass
        (setf (motor-joint-frame-a joint)
              (make-xf (rot-rotate (body-sim-transform-q body-sim-a)
                                   (v2- (xf-p (joint-sim-local-frame-a base)) (body-sim-local-center body-sim-a)))
                       (rot-mul (body-sim-transform-q body-sim-a) (xf-q (joint-sim-local-frame-a base))))
              (motor-joint-frame-b joint)
              (make-xf (rot-rotate (body-sim-transform-q body-sim-b)
                                   (v2- (xf-p (joint-sim-local-frame-b base)) (body-sim-local-center body-sim-b)))
                       (rot-mul (body-sim-transform-q body-sim-b) (xf-q (joint-sim-local-frame-b base)))))
        ;; Compute the initial center delta. Incremental position updates are relative to this.
        (setf (motor-joint-delta-center joint) (pos-sub (body-sim-center body-sim-b) (body-sim-center body-sim-a)))
        (setf (motor-joint-linear-spring joint)
              (make-soft (motor-joint-linear-hertz joint) (motor-joint-linear-damping-ratio joint)
                         (step-context-h context))
              (motor-joint-angular-spring joint)
              (make-soft (motor-joint-angular-hertz joint) (motor-joint-angular-damping-ratio joint)
                         (step-context-h context)))
        (vlet* (((ra v2) (xf-p (motor-joint-frame-a joint)))
                ((rb v2) (xf-p (motor-joint-frame-b joint))))
          (setf (motor-joint-linear-mass joint) (%motor-joint-linear-mass ma mb ia ib ra.x ra.y rb.x rb.y)))
        (let ((ka (f+ ia ib)))
          (setf (motor-joint-angular-mass joint) (if (> ka 0f0) (f/ 1f0 ka) 0f0))))
      (if (not (step-context-enable-warm-starting context))
          (setf (motor-joint-linear-velocity-impulse joint) (values 0f0 0f0)
                (motor-joint-angular-velocity-impulse joint) 0f0
                (motor-joint-linear-spring-impulse joint) (values 0f0 0f0)
                (motor-joint-angular-spring-impulse joint) 0f0)
          (progn
            (unless (and (> (motor-joint-max-spring-force joint) 0f0) (> (motor-joint-linear-hertz joint) 0f0))
              (setf (motor-joint-linear-spring-impulse joint) (values 0f0 0f0)))
            (unless (> (motor-joint-max-velocity-force joint) 0f0)
              (setf (motor-joint-linear-velocity-impulse joint) (values 0f0 0f0)))
            (unless (and (> (motor-joint-max-spring-torque joint) 0f0) (> (motor-joint-angular-hertz joint) 0f0))
              (setf (motor-joint-angular-spring-impulse joint) 0f0))
            (unless (> (motor-joint-max-velocity-torque joint) 0f0)
              (setf (motor-joint-angular-velocity-impulse joint) 0f0))))))
  nil)

(defun warm-start-motor-joint (base context)
  "b2WarmStartMotorJoint: apply the accumulated velocity and spring impulses."
  (declare #.*optimize-hot*)
  (declare (type joint-sim base) (type step-context context))
  (b2-assert (eq (joint-sim-type base) :motor))
  (let* ((ma (joint-sim-inv-mass-a base))
         (mb (joint-sim-inv-mass-b base))
         (ia (joint-sim-inv-i-a base))
         (ib (joint-sim-inv-i-b base))
         (joint (joint-sim-motor-joint base))
         (states (step-context-states context))
         (index-a (motor-joint-index-a joint))
         (index-b (motor-joint-index-b joint)))
    (with-arithmetic (:f32)
      (vlet* (((ra v2) (rot-rotate (%motor-joint-state :dq states index-a) (xf-p (motor-joint-frame-a joint))))
              ((rb v2) (rot-rotate (%motor-joint-state :dq states index-b) (xf-p (motor-joint-frame-b joint))))
              ((linear-impulse v2) (v2+ (motor-joint-linear-velocity-impulse joint)
                                        (motor-joint-linear-spring-impulse joint)))
              (angular-impulse (f+ (motor-joint-angular-velocity-impulse joint)
                                   (motor-joint-angular-spring-impulse joint))))
        (when (%motor-joint-dynamic-p states index-a)
          (setf (body-state-linear-velocity states index-a)
                (v2-mul-sub (body-state-linear-velocity states index-a) ma linear-impulse))
          (setf (body-state-angular-velocity states index-a)
                (f- (body-state-angular-velocity states index-a)
                    (f* ia (f+ (v2-cross ra linear-impulse) angular-impulse)))))
        (when (%motor-joint-dynamic-p states index-b)
          (setf (body-state-linear-velocity states index-b)
                (v2-mul-add (body-state-linear-velocity states index-b) mb linear-impulse))
          (setf (body-state-angular-velocity states index-b)
                (f+ (body-state-angular-velocity states index-b)
                    (f* ib (f+ (v2-cross rb linear-impulse) angular-impulse))))))))
  nil)

(defun solve-motor-joint (base context)
  "b2SolveMotorJoint: angular spring, angular velocity, linear spring and
linear velocity, each clamped by its maximum force or torque."
  (declare #.*optimize-hot*)
  (declare (type joint-sim base) (type step-context context))
  (b2-assert (eq (joint-sim-type base) :motor))
  (let* ((ma (joint-sim-inv-mass-a base))
         (mb (joint-sim-inv-mass-b base))
         (ia (joint-sim-inv-i-a base))
         (ib (joint-sim-inv-i-b base))
         (joint (joint-sim-motor-joint base))
         (states (step-context-states context))
         (index-a (motor-joint-index-a joint))
         (index-b (motor-joint-index-b joint))
         (h (step-context-h context)))
    (with-arithmetic (:f32)
      (vlet* (((va v2) (%motor-joint-state :v states index-a))
              (wa (%motor-joint-state :w states index-a))
              ((vb v2) (%motor-joint-state :v states index-b))
              (wb (%motor-joint-state :w states index-b)))
        (declare (type single-float wa wb))
        ;; angular spring
        (when (and (> (motor-joint-max-spring-torque joint) 0f0) (> (motor-joint-angular-hertz joint) 0f0))
          (vlet* (((qa rot) (rot-mul (%motor-joint-state :dq states index-a) (xf-q (motor-joint-frame-a joint))))
                  ((qb rot) (rot-mul (%motor-joint-state :dq states index-b) (xf-q (motor-joint-frame-b joint))))
                  ((rel-q rot) (rot-inv-mul qa qb))
                  (c (rot-angle rel-q))
                  ((spring softness) (motor-joint-angular-spring joint))
                  (bias (f* spring.bias-rate c))
                  (mass-scale spring.mass-scale)
                  (impulse-scale spring.impulse-scale)
                  (cdot (f- wb wa))
                  (max-impulse (f* h (motor-joint-max-spring-torque joint)))
                  (old-impulse (motor-joint-angular-spring-impulse joint))
                  (impulse (f- (f* (f* (fneg mass-scale) (motor-joint-angular-mass joint)) (f+ cdot bias))
                               (f* impulse-scale old-impulse))))
            (setf (motor-joint-angular-spring-impulse joint)
                  (clamp (f+ old-impulse impulse) (fneg max-impulse) max-impulse))
            (setf impulse (f- (motor-joint-angular-spring-impulse joint) old-impulse))
            (setf wa (f- wa (f* ia impulse)))
            (setf wb (f+ wb (f* ib impulse)))))
        ;; angular velocity
        (when (> (motor-joint-max-velocity-torque joint) 0f0)
          (let* ((cdot (f- (f- wb wa) (motor-joint-angular-velocity joint)))
                 (impulse (f* (fneg (motor-joint-angular-mass joint)) cdot))
                 (max-impulse (f* h (motor-joint-max-velocity-torque joint)))
                 (old-impulse (motor-joint-angular-velocity-impulse joint)))
            (setf (motor-joint-angular-velocity-impulse joint)
                  (clamp (f+ old-impulse impulse) (fneg max-impulse) max-impulse))
            (setf impulse (f- (motor-joint-angular-velocity-impulse joint) old-impulse))
            (setf wa (f- wa (f* ia impulse)))
            (setf wb (f+ wb (f* ib impulse)))))
        (vlet* (((ra v2) (rot-rotate (%motor-joint-state :dq states index-a) (xf-p (motor-joint-frame-a joint))))
                ((rb v2) (rot-rotate (%motor-joint-state :dq states index-b) (xf-p (motor-joint-frame-b joint)))))
          ;; linear spring
          (when (and (> (motor-joint-max-spring-force joint) 0f0) (> (motor-joint-linear-hertz joint) 0f0))
            (vlet* (((dca v2) (%motor-joint-state :dp states index-a))
                    ((dcb v2) (%motor-joint-state :dp states index-b))
                    ((c v2) (v2+ (v2+ (v2- dcb dca) (v2- rb ra)) (motor-joint-delta-center joint)))
                    ((spring softness) (motor-joint-linear-spring joint))
                    ((bias v2) (v2-scale spring.bias-rate c))
                    (mass-scale spring.mass-scale)
                    (impulse-scale spring.impulse-scale)
                    ((cdot v2) (v2- (v2+ vb (v2-cross-sv wb rb)) (v2+ va (v2-cross-sv wa ra)))))
              (setf cdot (v2+ cdot bias))
              ;; Updating the effective mass here may be overkill
              (setf (motor-joint-linear-mass joint) (%motor-joint-linear-mass ma mb ia ib ra.x ra.y rb.x rb.y))
              (vlet* (((b v2) (m22-mul-v (motor-joint-linear-mass joint) cdot))
                      ((old-impulse v2) (motor-joint-linear-spring-impulse joint))
                      ((impulse v2) (v2 (f- (f* (fneg mass-scale) b.x) (f* impulse-scale old-impulse.x))
                                        (f- (f* (fneg mass-scale) b.y) (f* impulse-scale old-impulse.y))))
                      (max-impulse (f* h (motor-joint-max-spring-force joint))))
                (setf (motor-joint-linear-spring-impulse joint)
                      (v2+ (motor-joint-linear-spring-impulse joint) impulse))
                (when (> (v2-length-squared (motor-joint-linear-spring-impulse joint)) (f* max-impulse max-impulse))
                  (setf (motor-joint-linear-spring-impulse joint)
                        (v2-normalize (motor-joint-linear-spring-impulse joint)))
                  (vlet* (((n v2) (motor-joint-linear-spring-impulse joint)))
                    (setf (motor-joint-linear-spring-impulse joint)
                          (v2 (f* n.x max-impulse) (f* n.y max-impulse)))))
                (setf impulse (v2- (motor-joint-linear-spring-impulse joint) old-impulse))
                (setf va (v2-mul-sub va ma impulse))
                (setf wa (f- wa (f* ia (v2-cross ra impulse))))
                (setf vb (v2-mul-add vb mb impulse))
                (setf wb (f+ wb (f* ib (v2-cross rb impulse)))))))
          ;; linear velocity
          (when (> (motor-joint-max-velocity-force joint) 0f0)
            (vlet* (((cdot v2) (v2- (v2+ vb (v2-cross-sv wb rb)) (v2+ va (v2-cross-sv wa ra)))))
              (setf cdot (v2- cdot (motor-joint-linear-velocity joint)))
              (vlet* (((b v2) (m22-mul-v (motor-joint-linear-mass joint) cdot))
                      ((impulse v2) (v2 (fneg b.x) (fneg b.y)))
                      ((old-impulse v2) (motor-joint-linear-velocity-impulse joint))
                      (max-impulse (f* h (motor-joint-max-velocity-force joint))))
                (setf (motor-joint-linear-velocity-impulse joint)
                      (v2+ (motor-joint-linear-velocity-impulse joint) impulse))
                (when (> (v2-length-squared (motor-joint-linear-velocity-impulse joint))
                         (f* max-impulse max-impulse))
                  (setf (motor-joint-linear-velocity-impulse joint)
                        (v2-normalize (motor-joint-linear-velocity-impulse joint)))
                  (vlet* (((n v2) (motor-joint-linear-velocity-impulse joint)))
                    (setf (motor-joint-linear-velocity-impulse joint)
                          (v2 (f* n.x max-impulse) (f* n.y max-impulse)))))
                (setf impulse (v2- (motor-joint-linear-velocity-impulse joint) old-impulse))
                (setf va (v2-mul-sub va ma impulse))
                (setf wa (f- wa (f* ia (v2-cross ra impulse))))
                (setf vb (v2-mul-add vb mb impulse))
                (setf wb (f+ wb (f* ib (v2-cross rb impulse))))))))
        (when (%motor-joint-dynamic-p states index-a)
          (setf (body-state-linear-velocity states index-a) va
                (body-state-angular-velocity states index-a) wa))
        (when (%motor-joint-dynamic-p states index-b)
          (setf (body-state-linear-velocity states index-b) vb
                (body-state-angular-velocity states index-b) wb)))))
  nil)
