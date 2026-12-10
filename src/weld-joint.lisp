;;;; weld-joint.lisp -- the weld joint (weld_joint.c)
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; As in distance-joint.lisp: the solver functions take (base context) /
;;;; (base context use-bias), BASE being the JOINT-SIM whose member
;;;; (joint-sim-weld-joint base) holds the solver temporaries; a static body's
;;;; state (+NULL-INDEX+) reads as b2_identityBodyState and is never written.
;;;;
;;;; box2d compiles weld_joint.c with B2_WELD_BLOCK_SOLVE 0: only the separate
;;;; angular and linear solve is ported, not the 3x3 block solve.
;;;; B2_REC_* (recording) and b2DrawWeldJoint (debug draw) are not ported.

(in-package #:loom-box2d)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(prepare-weld-joint warm-start-weld-joint solve-weld-joint
            get-weld-joint-force get-weld-joint-torque
            weld-joint-set-linear-hertz weld-joint-get-linear-hertz
            weld-joint-set-linear-damping-ratio weld-joint-get-linear-damping-ratio
            weld-joint-set-angular-hertz weld-joint-get-angular-hertz
            weld-joint-set-angular-damping-ratio weld-joint-get-angular-damping-ratio)))

(declaim #.*optimize-default*)

;;; ------------------------------------------------------------------ helpers

(defmacro %weld-joint-check-input (block condition &optional result)
  "B2_CHECK_INPUT: return RESULT from BLOCK when CONDITION is false (after a
B2_ASSERT, active only in debug builds)."
  ;; COORDINATOR: B2_CHECK_INPUT has no shared port in core.lisp; this is local.
  `(unless ,condition
     (b2-assert ,condition)
     (return-from ,block ,result)))

(defmacro %weld-joint-state (field states index)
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

(defmacro %weld-joint-dynamic-p (states index)
  "stateX->flags & b2_dynamicFlag; false for the dummy state (+NULL-INDEX+)."
  (let ((i (gensym "I")))
    `(let ((,i ,index))
       (declare (type i32 ,i))
       (and (/= ,i +null-index+) (logtest (body-state-flags ,states ,i) +dynamic-flag+)))))

;;; ------------------------------------------------------------------ public API

(defun weld-joint-set-linear-hertz (joint-id hertz)
  "b2WeldJoint_SetLinearHertz"
  (declare (type joint-id joint-id) (type single-float hertz))
  (%weld-joint-check-input weld-joint-set-linear-hertz (valid-float-p hertz))
  (b2-assert (and (valid-float-p hertz) (>= hertz 0f0)))
  (setf (weld-joint-linear-hertz (joint-sim-weld-joint (get-joint-sim-check-type joint-id :weld))) hertz)
  nil)

(defun weld-joint-get-linear-hertz (joint-id)
  "b2WeldJoint_GetLinearHertz"
  (declare (type joint-id joint-id))
  (weld-joint-linear-hertz (joint-sim-weld-joint (get-joint-sim-check-type joint-id :weld))))

(defun weld-joint-set-linear-damping-ratio (joint-id damping-ratio)
  "b2WeldJoint_SetLinearDampingRatio"
  (declare (type joint-id joint-id) (type single-float damping-ratio))
  (%weld-joint-check-input weld-joint-set-linear-damping-ratio (valid-float-p damping-ratio))
  (b2-assert (and (valid-float-p damping-ratio) (>= damping-ratio 0f0)))
  (setf (weld-joint-linear-damping-ratio (joint-sim-weld-joint (get-joint-sim-check-type joint-id :weld)))
        damping-ratio)
  nil)

(defun weld-joint-get-linear-damping-ratio (joint-id)
  "b2WeldJoint_GetLinearDampingRatio"
  (declare (type joint-id joint-id))
  (weld-joint-linear-damping-ratio (joint-sim-weld-joint (get-joint-sim-check-type joint-id :weld))))

(defun weld-joint-set-angular-hertz (joint-id hertz)
  "b2WeldJoint_SetAngularHertz"
  (declare (type joint-id joint-id) (type single-float hertz))
  (%weld-joint-check-input weld-joint-set-angular-hertz (valid-float-p hertz))
  (b2-assert (and (valid-float-p hertz) (>= hertz 0f0)))
  (setf (weld-joint-angular-hertz (joint-sim-weld-joint (get-joint-sim-check-type joint-id :weld))) hertz)
  nil)

(defun weld-joint-get-angular-hertz (joint-id)
  "b2WeldJoint_GetAngularHertz"
  (declare (type joint-id joint-id))
  (weld-joint-angular-hertz (joint-sim-weld-joint (get-joint-sim-check-type joint-id :weld))))

(defun weld-joint-set-angular-damping-ratio (joint-id damping-ratio)
  "b2WeldJoint_SetAngularDampingRatio"
  (declare (type joint-id joint-id) (type single-float damping-ratio))
  (%weld-joint-check-input weld-joint-set-angular-damping-ratio (valid-float-p damping-ratio))
  (b2-assert (and (valid-float-p damping-ratio) (>= damping-ratio 0f0)))
  (setf (weld-joint-angular-damping-ratio (joint-sim-weld-joint (get-joint-sim-check-type joint-id :weld)))
        damping-ratio)
  nil)

(defun weld-joint-get-angular-damping-ratio (joint-id)
  "b2WeldJoint_GetAngularDampingRatio"
  (declare (type joint-id joint-id))
  (weld-joint-angular-damping-ratio (joint-sim-weld-joint (get-joint-sim-check-type joint-id :weld))))

;;; ------------------------------------------------------------------ joint.h internals

(defun get-weld-joint-force (world base)
  "b2GetWeldJointForce: (values fx fy)."
  (declare (type world world) (type joint-sim base))
  (with-arithmetic (:f32)
    (v2-scale (world-inv-h world) (weld-joint-linear-impulse (joint-sim-weld-joint base)))))

(defun get-weld-joint-torque (world base)
  "b2GetWeldJointTorque"
  (declare (type world world) (type joint-sim base))
  (* (world-inv-h world) (weld-joint-angular-impulse (joint-sim-weld-joint base))))

;;; ------------------------------------------------------------------ solver

;; Point-to-point constraint
;; C = p2 - p1
;; Cdot = v2 - v1
;;      = v2 + cross(w2, r2) - v1 - cross(w1, r1)
;; J = [-E -r1_skew E r2_skew ]
;; Identity used:
;; w k % (rx i + ry j) = w * (-ry i + rx j)
;;
;; Angle constraint
;; C = angle2 - angle1 - referenceAngle
;; Cdot = w2 - w1
;; J = [0 0 -1 0 0 1]
;; K = invI1 + invI2

(defun prepare-weld-joint (base context)
  "b2PrepareWeldJoint: inverse masses, awake state indices, joint frames in
world rotation relative to the centers of mass, the center delta, the angular
mass and the linear and angular springs (the constraint softness when a hertz
is 0)."
  (declare #.*optimize-hot*)
  (declare (type joint-sim base) (type step-context context))
  (b2-assert (eq (joint-sim-type base) :weld))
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
           (joint (joint-sim-weld-joint base)))
      (setf (joint-sim-inv-mass-a base) ma
            (joint-sim-inv-mass-b base) mb
            (joint-sim-inv-i-a base) ia
            (joint-sim-inv-i-b base) ib)
      (setf (weld-joint-index-a joint)
            (if (= (body-set-index body-a) +awake-set+) local-index-a +null-index+)
            (weld-joint-index-b joint)
            (if (= (body-set-index body-b) +awake-set+) local-index-b +null-index+))
      (with-arithmetic (:f32)
        ;; Compute joint anchor frames with world space rotation, relative to center of mass
        (setf (weld-joint-frame-a joint)
              (make-xf (rot-rotate (body-sim-transform-q body-sim-a)
                                   (v2- (xf-p (joint-sim-local-frame-a base)) (body-sim-local-center body-sim-a)))
                       (rot-mul (body-sim-transform-q body-sim-a) (xf-q (joint-sim-local-frame-a base))))
              (weld-joint-frame-b joint)
              (make-xf (rot-rotate (body-sim-transform-q body-sim-b)
                                   (v2- (xf-p (joint-sim-local-frame-b base)) (body-sim-local-center body-sim-b)))
                       (rot-mul (body-sim-transform-q body-sim-b) (xf-q (joint-sim-local-frame-b base)))))
        ;; Compute the initial center delta. Incremental position updates are relative to this.
        (setf (weld-joint-delta-center joint) (pos-sub (body-sim-center body-sim-b) (body-sim-center body-sim-a)))
        (let ((ka (f+ ia ib)))
          (setf (weld-joint-axial-mass joint) (if (> ka 0f0) (f/ 1f0 ka) 0f0))))
      (if (= (weld-joint-linear-hertz joint) 0f0)
          (setf (weld-joint-linear-spring joint) (joint-sim-constraint-softness base))
          (setf (weld-joint-linear-spring joint)
                (make-soft (weld-joint-linear-hertz joint) (weld-joint-linear-damping-ratio joint)
                           (step-context-h context))))
      (if (= (weld-joint-angular-hertz joint) 0f0)
          (setf (weld-joint-angular-spring joint) (joint-sim-constraint-softness base))
          (setf (weld-joint-angular-spring joint)
                (make-soft (weld-joint-angular-hertz joint) (weld-joint-angular-damping-ratio joint)
                           (step-context-h context))))
      (unless (step-context-enable-warm-starting context)
        (setf (weld-joint-linear-impulse joint) (values 0f0 0f0)
              (weld-joint-angular-impulse joint) 0f0))))
  nil)

(defun warm-start-weld-joint (base context)
  "b2WarmStartWeldJoint: apply the accumulated linear and angular impulses."
  (declare #.*optimize-hot*)
  (declare (type joint-sim base) (type step-context context))
  (let* ((ma (joint-sim-inv-mass-a base))
         (mb (joint-sim-inv-mass-b base))
         (ia (joint-sim-inv-i-a base))
         (ib (joint-sim-inv-i-b base))
         (joint (joint-sim-weld-joint base))
         (states (step-context-states context))
         (index-a (weld-joint-index-a joint))
         (index-b (weld-joint-index-b joint)))
    (with-arithmetic (:f32)
      (vlet* (((ra v2) (rot-rotate (%weld-joint-state :dq states index-a) (xf-p (weld-joint-frame-a joint))))
              ((rb v2) (rot-rotate (%weld-joint-state :dq states index-b) (xf-p (weld-joint-frame-b joint))))
              ((linear-impulse v2) (weld-joint-linear-impulse joint))
              (angular-impulse (weld-joint-angular-impulse joint)))
        (when (%weld-joint-dynamic-p states index-a)
          (setf (body-state-linear-velocity states index-a)
                (v2-mul-sub (body-state-linear-velocity states index-a) ma linear-impulse))
          (setf (body-state-angular-velocity states index-a)
                (f- (body-state-angular-velocity states index-a)
                    (f* ia (f+ (v2-cross ra linear-impulse) angular-impulse)))))
        (when (%weld-joint-dynamic-p states index-b)
          (setf (body-state-linear-velocity states index-b)
                (v2-mul-add (body-state-linear-velocity states index-b) mb linear-impulse))
          (setf (body-state-angular-velocity states index-b)
                (f+ (body-state-angular-velocity states index-b)
                    (f* ib (f+ (v2-cross rb linear-impulse) angular-impulse))))))))
  nil)

(defun solve-weld-joint (base context use-bias)
  "b2SolveWeldJoint: the angular constraint, then the linear point constraint
(2x2 solve), each soft with its spring when its hertz is positive or when
USE-BIAS."
  (declare #.*optimize-hot*)
  (declare (type joint-sim base) (type step-context context))
  (b2-assert (eq (joint-sim-type base) :weld))
  (let* ((ma (joint-sim-inv-mass-a base))
         (mb (joint-sim-inv-mass-b base))
         (ia (joint-sim-inv-i-a base))
         (ib (joint-sim-inv-i-b base))
         (joint (joint-sim-weld-joint base))
         (states (step-context-states context))
         (index-a (weld-joint-index-a joint))
         (index-b (weld-joint-index-b joint)))
    (with-arithmetic (:f32)
      (vlet* (((va v2) (%weld-joint-state :v states index-a))
              (wa (%weld-joint-state :w states index-a))
              ((vb v2) (%weld-joint-state :v states index-b))
              (wb (%weld-joint-state :w states index-b)))
        (declare (type single-float wa wb))
        ;; angular constraint
        (vlet* (((qa rot) (rot-mul (%weld-joint-state :dq states index-a) (xf-q (weld-joint-frame-a joint))))
                ((qb rot) (rot-mul (%weld-joint-state :dq states index-b) (xf-q (weld-joint-frame-b joint))))
                ((rel-q rot) (rot-inv-mul qa qb))
                (joint-angle (rot-angle rel-q))
                (bias 0f0)
                (mass-scale 1f0)
                (impulse-scale 0f0))
          (when (or use-bias (> (weld-joint-angular-hertz joint) 0f0))
            (vlet* ((c joint-angle)
                    ((spring softness) (weld-joint-angular-spring joint)))
              (setf bias (f* spring.bias-rate c)
                    mass-scale spring.mass-scale
                    impulse-scale spring.impulse-scale)))
          (let* ((cdot (f- wb wa))
                 (impulse (f- (f* (f* (fneg mass-scale) (weld-joint-axial-mass joint)) (f+ cdot bias))
                              (f* impulse-scale (weld-joint-angular-impulse joint)))))
            (setf (weld-joint-angular-impulse joint) (f+ (weld-joint-angular-impulse joint) impulse))
            (setf wa (f- wa (f* ia impulse)))
            (setf wb (f+ wb (f* ib impulse)))))
        ;; linear constraint
        (vlet* (((ra v2) (rot-rotate (%weld-joint-state :dq states index-a) (xf-p (weld-joint-frame-a joint))))
                ((rb v2) (rot-rotate (%weld-joint-state :dq states index-b) (xf-p (weld-joint-frame-b joint))))
                ((bias v2) (v2 0f0 0f0))
                (mass-scale 1f0)
                (impulse-scale 0f0))
          (when (or use-bias (> (weld-joint-linear-hertz joint) 0f0))
            (vlet* (((dca v2) (%weld-joint-state :dp states index-a))
                    ((dcb v2) (%weld-joint-state :dp states index-b))
                    ((c v2) (v2+ (v2+ (v2- dcb dca) (v2- rb ra)) (weld-joint-delta-center joint)))
                    ((spring softness) (weld-joint-linear-spring joint)))
              (setf bias (v2-scale spring.bias-rate c)
                    mass-scale spring.mass-scale
                    impulse-scale spring.impulse-scale)))
          (vlet* (((cdot v2) (v2- (v2+ vb (v2-cross-sv wb rb)) (v2+ va (v2-cross-sv wa ra))))
                  (k-cxx (f+ (f+ (f+ ma mb) (f* (f* ra.y ra.y) ia)) (f* (f* rb.y rb.y) ib)))
                  (k-cyx (f- (f* (f* (fneg ra.y) ra.x) ia) (f* (f* rb.y rb.x) ib)))
                  (k-cxy k-cyx)
                  (k-cyy (f+ (f+ (f+ ma mb) (f* (f* ra.x ra.x) ia)) (f* (f* rb.x rb.x) ib)))
                  ((b v2) (m22-solve (m22 k-cxx k-cxy k-cyx k-cyy) (v2+ cdot bias)))
                  ((linear-impulse v2) (weld-joint-linear-impulse joint))
                  ((impulse v2) (v2 (f- (f* (fneg mass-scale) b.x) (f* impulse-scale linear-impulse.x))
                                    (f- (f* (fneg mass-scale) b.y) (f* impulse-scale linear-impulse.y)))))
            (setf (weld-joint-linear-impulse joint) (v2+ linear-impulse impulse))
            (setf va (v2-mul-sub va ma impulse))
            (setf wa (f- wa (f* ia (v2-cross ra impulse))))
            (setf vb (v2-mul-add vb mb impulse))
            (setf wb (f+ wb (f* ib (v2-cross rb impulse))))))
        (b2-assert (v2-valid-p va))
        (b2-assert (valid-float-p wa))
        (b2-assert (v2-valid-p vb))
        (b2-assert (valid-float-p wb))
        (when (%weld-joint-dynamic-p states index-a)
          (setf (body-state-linear-velocity states index-a) va
                (body-state-angular-velocity states index-a) wa))
        (when (%weld-joint-dynamic-p states index-b)
          (setf (body-state-linear-velocity states index-b) vb
                (body-state-angular-velocity states index-b) wb)))))
  nil)
