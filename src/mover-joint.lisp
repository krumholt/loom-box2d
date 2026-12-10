;;;; mover-joint.lisp -- the mover joint (mover_joint.c): drives the relative
;;;; linear velocity of two bodies, no rotation
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; As in distance-joint.lisp: the solver functions take (base context), BASE
;;;; being the JOINT-SIM whose member (joint-sim-mover-joint base) holds the
;;;; solver temporaries; a static body's state (+NULL-INDEX+) reads as
;;;; b2_identityBodyState and is never written. b2SolveMoverJoint has no useBias
;;;; parameter in C, so SOLVE-MOVER-JOINT takes (base context).
;;;;
;;;; b2MoverJoint_SetLinearVelocity / _SetMaxVelocityForce are DEFVFUNs taking
;;;; a v2; the getters return (values x y). The member's frameA / frameB are
;;;; never written by box2d's mover joint (they stay as created).
;;;; B2_REC_* (recording) is not ported (the mover joint has no debug draw).

(in-package #:loom-box2d)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(prepare-mover-joint warm-start-mover-joint solve-mover-joint
            get-mover-joint-force
            mover-joint-set-linear-velocity mover-joint-get-linear-velocity
            mover-joint-set-max-velocity-force mover-joint-get-max-velocity-force)))

(declaim #.*optimize-default*)

;;; ------------------------------------------------------------------ helpers

(defmacro %mover-joint-check-input (block condition &optional result)
  "B2_CHECK_INPUT: return RESULT from BLOCK when CONDITION is false (after a
B2_ASSERT, active only in debug builds)."
  ;; COORDINATOR: B2_CHECK_INPUT has no shared port in core.lisp; this is local.
  `(unless ,condition
     (b2-assert ,condition)
     (return-from ,block ,result)))

(defmacro %mover-joint-linear-velocity (states index)
  "stateX->linearVelocity of body state INDEX of STATES, or of
b2_identityBodyState (zero) for +NULL-INDEX+."
  (let ((i (gensym "I")))
    `(let ((,i ,index))
       (declare (type i32 ,i))
       (if (= ,i +null-index+)
           (values 0f0 0f0)
           (body-state-linear-velocity ,states ,i)))))

(defmacro %mover-joint-dynamic-p (states index)
  "stateX->flags & b2_dynamicFlag; false for the dummy state (+NULL-INDEX+)."
  (let ((i (gensym "I")))
    `(let ((,i ,index))
       (declare (type i32 ,i))
       (and (/= ,i +null-index+) (logtest (body-state-flags ,states ,i) +dynamic-flag+)))))

(defmacro %mover-joint-member (joint-id)
  `(joint-sim-mover-joint (get-joint-sim-check-type ,joint-id :mover)))

;;; ------------------------------------------------------------------ public API

(defvfun mover-joint-set-linear-velocity (joint-id (velocity v2 single-float))
  "b2MoverJoint_SetLinearVelocity"
  (declare (type joint-id joint-id))
  (%mover-joint-check-input %mover-joint-set-linear-velocity (v2-valid-p velocity))
  (setf (mover-joint-linear-velocity (%mover-joint-member joint-id)) velocity)
  nil)

(defun mover-joint-get-linear-velocity (joint-id)
  "b2MoverJoint_GetLinearVelocity: (values vx vy)."
  (declare (type joint-id joint-id))
  (mover-joint-linear-velocity (%mover-joint-member joint-id)))

(defvfun mover-joint-set-max-velocity-force (joint-id (max-force v2 single-float))
  "b2MoverJoint_SetMaxVelocityForce: the per-axis force limits."
  (declare (type joint-id joint-id))
  (%mover-joint-check-input %mover-joint-set-max-velocity-force (v2-valid-p max-force))
  (setf (mover-joint-max-velocity-force (%mover-joint-member joint-id)) max-force)
  nil)

(defun mover-joint-get-max-velocity-force (joint-id)
  "b2MoverJoint_GetMaxVelocityForce: (values fx fy)."
  (declare (type joint-id joint-id))
  (mover-joint-max-velocity-force (%mover-joint-member joint-id)))

;;; ------------------------------------------------------------------ joint.h internals

(defun get-mover-joint-force (world base)
  "b2GetMoverJointForce: (values fx fy)."
  (declare (type world world) (type joint-sim base))
  (with-arithmetic (:f32)
    (v2-scale (world-inv-h world) (mover-joint-linear-velocity-impulse (joint-sim-mover-joint base)))))

;;; ------------------------------------------------------------------ solver

(defun prepare-mover-joint (base context)
  "b2PrepareMoverJoint: inverse masses (no rotation: the inverse inertias are
0), awake state indices and the linear mass."
  (declare #.*optimize-hot*)
  (declare (type joint-sim base) (type step-context context))
  (b2-assert (eq (joint-sim-type base) :mover))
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
           (mb (body-sim-inv-mass body-sim-b))
           (joint (joint-sim-mover-joint base)))
      (setf (joint-sim-inv-mass-a base) ma
            (joint-sim-inv-mass-b base) mb
            (joint-sim-inv-i-a base) 0f0
            (joint-sim-inv-i-b base) 0f0)
      (setf (mover-joint-index-a joint)
            (if (= (body-set-index body-a) +awake-set+) local-index-a +null-index+)
            (mover-joint-index-b joint)
            (if (= (body-set-index body-b) +awake-set+) local-index-b +null-index+))
      (let ((k (+ ma mb)))
        (setf (mover-joint-linear-mass joint) (if (> k 0f0) (/ 1f0 k) 0f0)))
      (unless (step-context-enable-warm-starting context)
        (setf (mover-joint-linear-velocity-impulse joint) (values 0f0 0f0)))))
  nil)

(defun warm-start-mover-joint (base context)
  "b2WarmStartMoverJoint: apply the accumulated linear impulse."
  (declare #.*optimize-hot*)
  (declare (type joint-sim base) (type step-context context))
  (b2-assert (eq (joint-sim-type base) :mover))
  (let* ((ma (joint-sim-inv-mass-a base))
         (mb (joint-sim-inv-mass-b base))
         (joint (joint-sim-mover-joint base))
         (states (step-context-states context))
         (index-a (mover-joint-index-a joint))
         (index-b (mover-joint-index-b joint)))
    (with-arithmetic (:f32)
      (when (%mover-joint-dynamic-p states index-a)
        (setf (body-state-linear-velocity states index-a)
              (v2-mul-sub (body-state-linear-velocity states index-a) ma
                          (mover-joint-linear-velocity-impulse joint))))
      (when (%mover-joint-dynamic-p states index-b)
        (setf (body-state-linear-velocity states index-b)
              (v2-mul-add (body-state-linear-velocity states index-b) mb
                          (mover-joint-linear-velocity-impulse joint))))))
  nil)

(defun solve-mover-joint (base context)
  "b2SolveMoverJoint: drive the relative velocity to the target, the impulse
clamped per axis by the maximum force; no force resets the impulse."
  (declare #.*optimize-hot*)
  (declare (type joint-sim base) (type step-context context))
  (b2-assert (eq (joint-sim-type base) :mover))
  (let* ((ma (joint-sim-inv-mass-a base))
         (mb (joint-sim-inv-mass-b base))
         (joint (joint-sim-mover-joint base))
         (states (step-context-states context))
         (index-a (mover-joint-index-a joint))
         (index-b (mover-joint-index-b joint)))
    (with-arithmetic (:f32)
      (vlet* (((va v2) (%mover-joint-linear-velocity states index-a))
              ((vb v2) (%mover-joint-linear-velocity states index-b))
              ((max-force v2) (mover-joint-max-velocity-force joint)))
        ;; linear velocity
        (if (or (> max-force.x 0f0) (> max-force.y 0f0))
            (vlet* (((cdot v2) (v2- vb va)))
              (setf cdot (v2- cdot (mover-joint-linear-velocity joint)))
              (vlet* (((b v2) (v2-scale (mover-joint-linear-mass joint) cdot))
                      ((impulse v2) (v2 (fneg b.x) (fneg b.y)))
                      ((old-impulse v2) (mover-joint-linear-velocity-impulse joint)))
                (setf (mover-joint-linear-velocity-impulse joint)
                      (v2+ (mover-joint-linear-velocity-impulse joint) impulse))
                (vlet* (((max-impulse v2) (v2-scale (step-context-h context) max-force)))
                  ;; clamp x and y separately
                  (setf (mover-joint-linear-velocity-impulse joint)
                        (v2-clamp (mover-joint-linear-velocity-impulse joint) (v2-neg max-impulse) max-impulse)))
                (setf impulse (v2- (mover-joint-linear-velocity-impulse joint) old-impulse))
                (setf va (v2-mul-sub va ma impulse))
                (setf vb (v2-mul-add vb mb impulse))))
            (setf (mover-joint-linear-velocity-impulse joint) (values 0f0 0f0)))
        (when (%mover-joint-dynamic-p states index-a)
          (setf (body-state-linear-velocity states index-a) va))
        (when (%mover-joint-dynamic-p states index-b)
          (setf (body-state-linear-velocity states index-b) vb)))))
  nil)
