;;;; motion-lock-joint.lisp -- the motion lock joint (motion_lock_joint.c)
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; As in distance-joint.lisp: the solver functions take (base context) /
;;;; (base context use-bias), BASE being the JOINT-SIM whose member
;;;; (joint-sim-motion-lock-joint base) holds the solver temporaries; a static
;;;; body's state (+NULL-INDEX+) reads as b2_identityBodyState and is never
;;;; written.
;;;;
;;;; Deviations in structure (not in arithmetic):
;;;;  - LOCK-LINEAR is a bit vector (DATA-MODEL.md 4.9): bit 1 is true.
;;;;  - b2SolveMotionLockJoint's small arrays (axisIndices, axes, sA, sB, rhs,
;;;;    impulses, oldImpulses; at most two entries) are scalar locals for slot 0
;;;;    and slot 1, so the solve does not allocate.
;;;; B2_REC_* (recording) and b2DrawMotionLockJoint (debug draw) are not ported.

(in-package #:loom-box2d)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(prepare-motion-lock-joint warm-start-motion-lock-joint solve-motion-lock-joint
            get-motion-lock-joint-force
            motion-lock-joint-enable-linear-lock motion-lock-joint-is-linear-lock-enabled)))

(declaim #.*optimize-default*)

;;; ------------------------------------------------------------------ helpers

(defmacro %motion-lock-joint-check-input (block condition &optional result)
  "B2_CHECK_INPUT / B2_CHECK_INPUT_RETURN: return RESULT from BLOCK when
CONDITION is false (after a B2_ASSERT, active only in debug builds)."
  ;; COORDINATOR: B2_CHECK_INPUT has no shared port in core.lisp; this is local.
  `(unless ,condition
     (b2-assert ,condition)
     (return-from ,block ,result)))

(defmacro %motion-lock-joint-state (field states index)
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

(defmacro %motion-lock-joint-dynamic-p (states index)
  "stateX->flags & b2_dynamicFlag; false for the dummy state (+NULL-INDEX+)."
  (let ((i (gensym "I")))
    `(let ((,i ,index))
       (declare (type i32 ,i))
       (and (/= ,i +null-index+) (logtest (body-state-flags ,states ,i) +dynamic-flag+)))))

(defmacro %motion-lock-joint-separation (joint states index-a index-b ra rb)
  "b2GetMotionLockSeparation (static inline): the anchor separation with the
incremental position updates, (values x y)."
  `(with-arithmetic (:f32)
     (vlet* (((dpa v2) (v2+ (%motion-lock-joint-state :dp ,states ,index-a)
                            (v2- ,ra (xf-p (motion-lock-joint-frame-a ,joint)))))
             ((dpb v2) (v2+ (%motion-lock-joint-state :dp ,states ,index-b)
                            (v2- ,rb (xf-p (motion-lock-joint-frame-b ,joint))))))
       (v2+ (motion-lock-joint-separation ,joint) (v2- dpb dpa)))))

;;; ------------------------------------------------------------------ public API

(defun motion-lock-joint-enable-linear-lock (joint-id axis flag)
  "b2MotionLockJoint_EnableLinearLock: lock (FLAG true) or free linear AXIS (0
is the x axis of frame A, 1 the y axis). Resets that impulse component when the
flag changes."
  (declare (type joint-id joint-id) (type i32 axis))
  (%motion-lock-joint-check-input motion-lock-joint-enable-linear-lock (and (<= 0 axis) (< axis 2)))
  (let* ((base (get-joint-sim-check-type joint-id :motion-lock))
         (joint (joint-sim-motion-lock-joint base))
         (lock-linear (motion-lock-joint-lock-linear joint))
         (bit (if flag 1 0)))
    (unless (= bit (sbit lock-linear axis))
      (setf (sbit lock-linear axis) bit)
      (if (= axis 0)
          (setf (motion-lock-joint-linear-impulse.x joint) 0f0)
          (setf (motion-lock-joint-linear-impulse.y joint) 0f0))))
  nil)

(defun motion-lock-joint-is-linear-lock-enabled (joint-id axis)
  "b2MotionLockJoint_IsLinearLockEnabled"
  (declare (type joint-id joint-id) (type i32 axis))
  (%motion-lock-joint-check-input motion-lock-joint-is-linear-lock-enabled (and (<= 0 axis) (< axis 2)) nil)
  (let ((base (get-joint-sim-check-type joint-id :motion-lock)))
    (= 1 (sbit (motion-lock-joint-lock-linear (joint-sim-motion-lock-joint base)) axis))))

;;; ------------------------------------------------------------------ joint.h internals

(defun get-motion-lock-joint-force (world base)
  "b2GetMotionLockJointForce: the linear impulse (in frame A) as a world force,
(values fx fy)."
  (declare (type world world) (type joint-sim base))
  (with-arithmetic (:f32)
    (vlet* (((transform-a xf) (get-body-transform world (joint-sim-body-id-a base)))
            ((force v2) (v2-scale (world-inv-h world)
                                  (motion-lock-joint-linear-impulse (joint-sim-motion-lock-joint base)))))
      (setf force (rot-rotate (xf-q (joint-sim-local-frame-a base)) force))
      (rot-rotate (xf-q transform-a) force))))

;;; ------------------------------------------------------------------ solver

(defun prepare-motion-lock-joint (base context)
  "b2PrepareMotionLockJoint: inverse masses, awake state indices, joint frames
in world rotation relative to the centers of mass, the anchor separation (taken
in world precision) and whether the linear block is diagonal."
  (declare #.*optimize-hot*)
  (declare (type joint-sim base) (type step-context context))
  (b2-assert (eq (joint-sim-type base) :motion-lock))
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
           (ia (body-sim-inv-inertia body-sim-a))
           (ib (body-sim-inv-inertia body-sim-b))
           (joint (joint-sim-motion-lock-joint base)))
      (setf (joint-sim-inv-mass-a base) (body-sim-inv-mass body-sim-a)
            (joint-sim-inv-mass-b base) (body-sim-inv-mass body-sim-b)
            (joint-sim-inv-i-a base) ia
            (joint-sim-inv-i-b base) ib)
      (setf (motion-lock-joint-index-a joint)
            (if (= (body-set-index body-a) +awake-set+) local-index-a +null-index+)
            (motion-lock-joint-index-b joint)
            (if (= (body-set-index body-b) +awake-set+) local-index-b +null-index+))
      (with-arithmetic (:f32)
        (setf (motion-lock-joint-frame-a joint)
              (make-xf (rot-rotate (body-sim-transform-q body-sim-a)
                                   (v2- (xf-p (joint-sim-local-frame-a base)) (body-sim-local-center body-sim-a)))
                       (rot-mul (body-sim-transform-q body-sim-a) (xf-q (joint-sim-local-frame-a base))))
              (motion-lock-joint-frame-b joint)
              (make-xf (rot-rotate (body-sim-transform-q body-sim-b)
                                   (v2- (xf-p (joint-sim-local-frame-b base)) (body-sim-local-center body-sim-b)))
                       (rot-mul (body-sim-transform-q body-sim-b) (xf-q (joint-sim-local-frame-b base)))))
        ;; The anchor difference is taken in world precision so a lock far from the center of body A
        ;; keeps its accuracy in double precision
        (vlet* (((pos-a v2) (pos-offset (body-sim-center body-sim-a) (xf-p (motion-lock-joint-frame-a joint))))
                ((pos-b v2) (pos-offset (body-sim-center body-sim-b) (xf-p (motion-lock-joint-frame-b joint)))))
          (setf (motion-lock-joint-separation joint) (pos-sub pos-b pos-a)))
        (vlet* (((rb v2) (xf-p (motion-lock-joint-frame-b joint)))
                (anchor-at-center-b (and (= rb.x 0f0) (= rb.y 0f0))))
          (setf (motion-lock-joint-diagonal joint)
                (and (= ia 0f0) (or (= ib 0f0) anchor-at-center-b)))))
      (unless (step-context-enable-warm-starting context)
        (setf (motion-lock-joint-linear-impulse joint) (values 0f0 0f0)))))
  nil)

(defun warm-start-motion-lock-joint (base context)
  "b2WarmStartMotionLockJoint: apply the accumulated linear impulse (stored in
frame A)."
  (declare #.*optimize-hot*)
  (declare (type joint-sim base) (type step-context context))
  (b2-assert (eq (joint-sim-type base) :motion-lock))
  (let* ((ma (joint-sim-inv-mass-a base))
         (mb (joint-sim-inv-mass-b base))
         (ia (joint-sim-inv-i-a base))
         (ib (joint-sim-inv-i-b base))
         (joint (joint-sim-motion-lock-joint base))
         (states (step-context-states context))
         (index-a (motion-lock-joint-index-a joint))
         (index-b (motion-lock-joint-index-b joint)))
    (with-arithmetic (:f32)
      (vlet* (((ra v2) (rot-rotate (%motion-lock-joint-state :dq states index-a)
                                   (xf-p (motion-lock-joint-frame-a joint))))
              ((rb v2) (rot-rotate (%motion-lock-joint-state :dq states index-b)
                                   (xf-p (motion-lock-joint-frame-b joint))))
              ((d v2) (%motion-lock-joint-separation joint states index-a index-b ra rb))
              ((qa rot) (rot-mul (%motion-lock-joint-state :dq states index-a)
                                 (xf-q (motion-lock-joint-frame-a joint))))
              ((p v2) (rot-rotate qa (motion-lock-joint-linear-impulse joint)))
              (la (v2-cross (v2+ ra d) p))
              (lb (v2-cross rb p)))
        (when (%motion-lock-joint-dynamic-p states index-a)
          (setf (body-state-linear-velocity states index-a)
                (v2-mul-sub (body-state-linear-velocity states index-a) ma p))
          (setf (body-state-angular-velocity states index-a)
                (f- (body-state-angular-velocity states index-a) (f* ia la))))
        (when (%motion-lock-joint-dynamic-p states index-b)
          (setf (body-state-linear-velocity states index-b)
                (v2-mul-add (body-state-linear-velocity states index-b) mb p))
          (setf (body-state-angular-velocity states index-b)
                (f+ (body-state-angular-velocity states index-b) (f* ib lb)))))))
  nil)

(defun solve-motion-lock-joint (base context use-bias)
  "b2SolveMotionLockJoint: solve the locked linear axes of frame A together
(1x1 or 2x2, or diagonal when no rotation couples them)."
  (declare #.*optimize-hot*)
  (declare (type joint-sim base) (type step-context context))
  (b2-assert (eq (joint-sim-type base) :motion-lock))
  (let* ((joint (joint-sim-motion-lock-joint base))
         (lock-linear (motion-lock-joint-lock-linear joint))
         ;; axisIndices[0..count): the locked axes in order
         (count (+ (sbit lock-linear 0) (sbit lock-linear 1)))
         (axis-index0 (if (= (sbit lock-linear 0) 1) 0 1))
         (axis-index1 1))
    (declare (type (integer 0 2) count axis-index0 axis-index1))
    (when (= count 0)
      (return-from solve-motion-lock-joint nil))
    (let* ((ma (joint-sim-inv-mass-a base))
           (mb (joint-sim-inv-mass-b base))
           (ia (joint-sim-inv-i-a base))
           (ib (joint-sim-inv-i-b base))
           (states (step-context-states context))
           (index-a (motion-lock-joint-index-a joint))
           (index-b (motion-lock-joint-index-b joint)))
      (with-arithmetic (:f32)
        (vlet* (((va v2) (%motion-lock-joint-state :v states index-a))
                (wa (%motion-lock-joint-state :w states index-a))
                ((vb v2) (%motion-lock-joint-state :v states index-b))
                (wb (%motion-lock-joint-state :w states index-b))
                (mass-scale 1f0)
                (impulse-scale 0f0)
                (bias-rate 0f0))
          (declare (type single-float wa wb mass-scale impulse-scale bias-rate))
          (when use-bias
            (vlet* (((soft softness) (joint-sim-constraint-softness base)))
              (setf mass-scale soft.mass-scale
                    impulse-scale soft.impulse-scale
                    bias-rate soft.bias-rate)))
          (vlet* (((ra v2) (rot-rotate (%motion-lock-joint-state :dq states index-a)
                                       (xf-p (motion-lock-joint-frame-a joint))))
                  ((rb v2) (rot-rotate (%motion-lock-joint-state :dq states index-b)
                                       (xf-p (motion-lock-joint-frame-b joint))))
                  ((d v2) (%motion-lock-joint-separation joint states index-a index-b ra rb))
                  ((rad v2) (v2+ ra d))
                  ((qa rot) (rot-mul (%motion-lock-joint-state :dq states index-a)
                                     (xf-q (motion-lock-joint-frame-a joint))))
                  ((v-rel v2) (v2- (v2+ vb (v2-cross-sv wb rb)) (v2+ va (v2-cross-sv wa rad))))
                  ;; slots 0 and 1 of axes, sA, sB, rhs
                  ((axis0 v2) (if (= axis-index0 0) (rot-x-axis qa) (rot-y-axis qa)))
                  ((axis1 v2) (rot-y-axis qa))
                  (sa0 (v2-cross rad axis0))
                  (sb0 (v2-cross rb axis0))
                  (rhs0 (f+ (v2-dot v-rel axis0) (f* bias-rate (v2-dot d axis0))))
                  (sa1 0f0)
                  (sb1 0f0)
                  (rhs1 0f0)
                  ((linear-impulse v2) (motion-lock-joint-linear-impulse joint))
                  (old-impulse0 linear-impulse.x)
                  (old-impulse1 linear-impulse.y)
                  (impulse0 0f0)
                  (impulse1 0f0)
                  (m (f+ ma mb)))
            (declare (type single-float sa1 sb1 rhs1 old-impulse0 old-impulse1 impulse0 impulse1))
            (when (= count 2)
              (setf sa1 (v2-cross rad axis1)
                    sb1 (v2-cross rb axis1)
                    rhs1 (f+ (v2-dot v-rel axis1) (f* bias-rate (v2-dot d axis1)))))
            (macrolet ((old-impulse (axis-index) `(if (= ,axis-index 0) old-impulse0 old-impulse1)))
              (if (motion-lock-joint-diagonal joint)
                  (let ((inv-m (if (> m 0f0) (f/ 1f0 m) 0f0)))
                    (setf impulse0 (f- (f* (f* (fneg mass-scale) inv-m) rhs0)
                                       (f* impulse-scale (old-impulse axis-index0))))
                    (when (= count 2)
                      (setf impulse1 (f- (f* (f* (fneg mass-scale) inv-m) rhs1)
                                         (f* impulse-scale (old-impulse axis-index1))))))
                  (let ((solution0 0f0)
                        (solution1 0f0))
                    (declare (type single-float solution0 solution1))
                    (if (= count 1)
                        (let ((k (f+ (f+ m (f* (f* ia sa0) sa0)) (f* (f* ib sb0) sb0))))
                          (setf solution0 (if (> k 0f0) (f/ rhs0 k) 0f0)))
                        (let ((k11 (f+ (f+ m (f* (f* ia sa0) sa0)) (f* (f* ib sb0) sb0)))
                              (k12 (f+ (f* (f* ia sa0) sa1) (f* (f* ib sb0) sb1)))
                              (k22 (f+ (f+ m (f* (f* ia sa1) sa1)) (f* (f* ib sb1) sb1))))
                          (multiple-value-setq (solution0 solution1)
                            (m22-solve (m22 k11 k12 k12 k22) (v2 rhs0 rhs1)))))
                    (setf impulse0 (f- (f* (fneg mass-scale) solution0)
                                       (f* impulse-scale (old-impulse axis-index0))))
                    (when (= count 2)
                      (setf impulse1 (f- (f* (fneg mass-scale) solution1)
                                         (f* impulse-scale (old-impulse axis-index1))))))))
            (vlet* (((p v2) (v2 0f0 0f0))
                    (la 0f0)
                    (lb 0f0))
              (declare (type single-float la lb))
              ;; i = 0
              (if (= axis-index0 0)
                  (setf old-impulse0 (f+ old-impulse0 impulse0))
                  (setf old-impulse1 (f+ old-impulse1 impulse0)))
              (setf p (v2-mul-add p impulse0 axis0))
              (setf la (f+ la (f* impulse0 sa0)))
              (setf lb (f+ lb (f* impulse0 sb0)))
              ;; i = 1
              (when (= count 2)
                (setf old-impulse1 (f+ old-impulse1 impulse1))
                (setf p (v2-mul-add p impulse1 axis1))
                (setf la (f+ la (f* impulse1 sa1)))
                (setf lb (f+ lb (f* impulse1 sb1))))
              (setf (motion-lock-joint-linear-impulse joint) (values old-impulse0 old-impulse1))
              (setf va (v2-mul-sub va ma p))
              (setf wa (f- wa (f* ia la)))
              (setf vb (v2-mul-add vb mb p))
              (setf wb (f+ wb (f* ib lb)))))
          (when (%motion-lock-joint-dynamic-p states index-a)
            (setf (body-state-linear-velocity states index-a) va
                  (body-state-angular-velocity states index-a) wa))
          (when (%motion-lock-joint-dynamic-p states index-b)
            (setf (body-state-linear-velocity states index-b) vb
                  (body-state-angular-velocity states index-b) wb))))))
  nil)
