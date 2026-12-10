;;;; pogo-joint.lisp -- the pogo joint (pogo_joint.c), a spring between a
;;;; contact and a joint
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; As in distance-joint.lisp: the solver functions take (base context) /
;;;; (base context use-bias), BASE being the JOINT-SIM whose member
;;;; (joint-sim-pogo-joint base) holds the solver temporaries; a static body's
;;;; state (+NULL-INDEX+) reads as b2_identityBodyState and is never written.
;;;; B2_REC_* (recording) is not ported (the pogo joint has no debug draw).

(in-package #:loom-box2d)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(prepare-pogo-joint warm-start-pogo-joint solve-pogo-joint
            get-pogo-joint-force
            pogo-joint-set-rest-length pogo-joint-get-rest-length
            pogo-joint-set-spring-hertz pogo-joint-get-spring-hertz
            pogo-joint-set-spring-damping-ratio pogo-joint-get-spring-damping-ratio
            pogo-joint-get-current-length pogo-joint-get-impulse pogo-joint-get-current-speed)))

(declaim #.*optimize-default*)

;;; ------------------------------------------------------------------ helpers

(defmacro %pogo-joint-check-input (block condition &optional result)
  "B2_CHECK_INPUT: return RESULT from BLOCK when CONDITION is false (after a
B2_ASSERT, active only in debug builds)."
  ;; COORDINATOR: B2_CHECK_INPUT has no shared port in core.lisp; this is local.
  `(unless ,condition
     (b2-assert ,condition)
     (return-from ,block ,result)))

(defmacro %pogo-joint-state (field states index)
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

(defmacro %pogo-joint-dynamic-p (states index)
  "stateX->flags & b2_dynamicFlag; false for the dummy state (+NULL-INDEX+)."
  (let ((i (gensym "I")))
    `(let ((,i ,index))
       (declare (type i32 ,i))
       (and (/= ,i +null-index+) (logtest (body-state-flags ,states ,i) +dynamic-flag+)))))

(defmacro %pogo-axis ()
  "b2_pogoAxis (static const): the local y axis."
  `(values 0f0 1f0))

(defmacro %pogo-joint-member (joint-id)
  `(joint-sim-pogo-joint (get-joint-sim-check-type ,joint-id :pogo)))

;;; ------------------------------------------------------------------ public API

(defun pogo-joint-set-rest-length (joint-id length)
  "b2PogoJoint_SetRestLength"
  (declare (type joint-id joint-id) (type single-float length))
  (%pogo-joint-check-input pogo-joint-set-rest-length (valid-float-p length))
  (setf (pogo-joint-rest-length (%pogo-joint-member joint-id)) length)
  nil)

(defun pogo-joint-get-rest-length (joint-id)
  "b2PogoJoint_GetRestLength"
  (declare (type joint-id joint-id))
  (pogo-joint-rest-length (%pogo-joint-member joint-id)))

(defun pogo-joint-get-spring-hertz (joint-id)
  "b2PogoJoint_GetSpringHertz"
  (declare (type joint-id joint-id))
  (pogo-joint-hertz (%pogo-joint-member joint-id)))

(defun pogo-joint-set-spring-hertz (joint-id hertz)
  "b2PogoJoint_SetSpringHertz"
  (declare (type joint-id joint-id) (type single-float hertz))
  (%pogo-joint-check-input pogo-joint-set-spring-hertz (valid-float-p hertz))
  (setf (pogo-joint-hertz (%pogo-joint-member joint-id)) hertz)
  nil)

(defun pogo-joint-set-spring-damping-ratio (joint-id damping-ratio)
  "b2PogoJoint_SetSpringDampingRatio"
  (declare (type joint-id joint-id) (type single-float damping-ratio))
  (%pogo-joint-check-input pogo-joint-set-spring-damping-ratio (valid-float-p damping-ratio))
  (setf (pogo-joint-damping-ratio (%pogo-joint-member joint-id)) damping-ratio)
  nil)

(defun pogo-joint-get-spring-damping-ratio (joint-id)
  "b2PogoJoint_GetSpringDampingRatio"
  (declare (type joint-id joint-id))
  (pogo-joint-damping-ratio (%pogo-joint-member joint-id)))

(defun pogo-joint-get-current-length (joint-id)
  "b2PogoJoint_GetCurrentLength: the anchor separation along the pogo axis of
frame B."
  (declare (type joint-id joint-id))
  (let ((world (get-world (joint-id-world0 joint-id)))
        (joint-sim (get-joint-sim-check-type joint-id :pogo)))
    ;; Relative to body A so the difference stays in float precision far from the origin
    (with-arithmetic (:f32)
      (vlet* (((wxf-a xf) (get-body-transform world (joint-sim-body-id-a joint-sim)))
              ((transform-a xf) (wxf-to-relative wxf-a (v2 wxf-a.px wxf-a.py)))
              ((transform-b xf) (wxf-to-relative (get-body-transform world (joint-sim-body-id-b joint-sim))
                                                 (v2 wxf-a.px wxf-a.py)))
              ((axis v2) (rot-rotate (xf-q (joint-sim-local-frame-b joint-sim)) (%pogo-axis))))
        (setf axis (rot-rotate (xf-q transform-b) axis))
        (vlet* (((pa v2) (xf-point transform-a (xf-p (joint-sim-local-frame-a joint-sim))))
                ((pb v2) (xf-point transform-b (xf-p (joint-sim-local-frame-b joint-sim))))
                ((d v2) (v2- pb pa)))
          (v2-dot d axis))))))

(defun pogo-joint-get-impulse (joint-id)
  "b2PogoJoint_GetImpulse"
  (declare (type joint-id joint-id))
  (pogo-joint-impulse (%pogo-joint-member joint-id)))

(defun pogo-joint-get-current-speed (joint-id)
  "b2PogoJoint_GetCurrentSpeed: the spring velocity of the position correction."
  (declare (type joint-id joint-id))
  (pogo-joint-velocity (%pogo-joint-member joint-id)))

;;; ------------------------------------------------------------------ joint.h internals

(defun get-pogo-joint-force (world base)
  "b2GetPogoJointForce: (values fx fy) along the joint normal."
  (declare (type world world) (type joint-sim base))
  (let ((joint (joint-sim-pogo-joint base)))
    (with-arithmetic (:f32)
      (v2-scale (f* (world-inv-h world) (pogo-joint-impulse joint)) (pogo-joint-normal joint)))))

;;; ------------------------------------------------------------------ solver

(defun prepare-pogo-joint (base context)
  "b2PreparePogoJoint: inverse masses, awake state indices, joint frames in
world rotation relative to the centers of mass, the center delta and the mass
along the normal."
  (declare #.*optimize-hot*)
  (declare (type joint-sim base) (type step-context context))
  (b2-assert (eq (joint-sim-type base) :pogo))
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
           (joint (joint-sim-pogo-joint base)))
      (setf (joint-sim-inv-mass-a base) ma
            (joint-sim-inv-mass-b base) mb
            (joint-sim-inv-i-a base) ia
            (joint-sim-inv-i-b base) ib)
      (setf (pogo-joint-index-a joint)
            (if (= (body-set-index body-a) +awake-set+) local-index-a +null-index+)
            (pogo-joint-index-b joint)
            (if (= (body-set-index body-b) +awake-set+) local-index-b +null-index+))
      (with-arithmetic (:f32)
        ;; Compute joint anchor frames with world space rotation, relative to center of mass
        (setf (pogo-joint-frame-a joint)
              (make-xf (rot-rotate (body-sim-transform-q body-sim-a)
                                   (v2- (xf-p (joint-sim-local-frame-a base)) (body-sim-local-center body-sim-a)))
                       (rot-mul (body-sim-transform-q body-sim-a) (xf-q (joint-sim-local-frame-a base))))
              (pogo-joint-frame-b joint)
              (make-xf (rot-rotate (body-sim-transform-q body-sim-b)
                                   (v2- (xf-p (joint-sim-local-frame-b base)) (body-sim-local-center body-sim-b)))
                       (rot-mul (body-sim-transform-q body-sim-b) (xf-q (joint-sim-local-frame-b base)))))
        ;; Compute the initial center delta. Incremental position updates are relative to this.
        (setf (pogo-joint-delta-center joint) (pos-sub (body-sim-center body-sim-b) (body-sim-center body-sim-a)))
        (vlet* (((ra v2) (xf-p (pogo-joint-frame-a joint)))
                ((rb v2) (xf-p (pogo-joint-frame-b joint)))
                ;; compute effective mass
                (cra (v2-cross ra (pogo-joint-normal joint)))
                (crb (v2-cross rb (pogo-joint-normal joint)))
                (k (f+ (f+ (f+ ma mb) (f* (f* ia cra) cra)) (f* (f* ib crb) crb))))
          (setf (pogo-joint-linear-mass joint) (if (> k 0f0) (f/ 1f0 k) 0f0))))
      (unless (step-context-enable-warm-starting context)
        (setf (pogo-joint-impulse joint) 0f0))))
  nil)

(defun warm-start-pogo-joint (base context)
  "b2WarmStartPogoJoint: apply the accumulated normal impulse (and drop it when
the spring is off)."
  (declare #.*optimize-hot*)
  (declare (type joint-sim base) (type step-context context))
  (b2-assert (eq (joint-sim-type base) :pogo))
  (let* ((ma (joint-sim-inv-mass-a base))
         (mb (joint-sim-inv-mass-b base))
         (ia (joint-sim-inv-i-a base))
         (ib (joint-sim-inv-i-b base))
         (joint (joint-sim-pogo-joint base)))
    (when (= (pogo-joint-hertz joint) 0f0)
      (setf (pogo-joint-impulse joint) 0f0)
      (return-from warm-start-pogo-joint nil))
    (let ((states (step-context-states context))
          (index-a (pogo-joint-index-a joint))
          (index-b (pogo-joint-index-b joint)))
      (with-arithmetic (:f32)
        (vlet* (((ra v2) (rot-rotate (%pogo-joint-state :dq states index-a) (xf-p (pogo-joint-frame-a joint))))
                ((rb v2) (rot-rotate (%pogo-joint-state :dq states index-b) (xf-p (pogo-joint-frame-b joint))))
                ((linear-impulse v2) (v2-scale (pogo-joint-impulse joint) (pogo-joint-normal joint))))
          (when (%pogo-joint-dynamic-p states index-a)
            (setf (body-state-linear-velocity states index-a)
                  (v2-mul-sub (body-state-linear-velocity states index-a) ma linear-impulse))
            (setf (body-state-angular-velocity states index-a)
                  (f- (body-state-angular-velocity states index-a) (f* ia (v2-cross ra linear-impulse)))))
          (when (%pogo-joint-dynamic-p states index-b)
            (setf (body-state-linear-velocity states index-b)
                  (v2-mul-add (body-state-linear-velocity states index-b) mb linear-impulse))
            (setf (body-state-angular-velocity states index-b)
                  (f+ (body-state-angular-velocity states index-b) (f* ib (v2-cross rb linear-impulse)))))))))
  nil)

(defun solve-pogo-joint (base context use-bias)
  "b2SolvePogoJoint: the normal impulse, clamped by the tension and compression
limits, with the pogo's own spring-damper position correction when USE-BIAS."
  (declare #.*optimize-hot*)
  (declare (type joint-sim base) (type step-context context))
  (b2-assert (eq (joint-sim-type base) :pogo))
  (let* ((ma (joint-sim-inv-mass-a base))
         (mb (joint-sim-inv-mass-b base))
         (ia (joint-sim-inv-i-a base))
         (ib (joint-sim-inv-i-b base))
         (joint (joint-sim-pogo-joint base)))
    (when (= (pogo-joint-hertz joint) 0f0)
      (setf (pogo-joint-impulse joint) 0f0)
      (return-from solve-pogo-joint nil))
    (let ((states (step-context-states context))
          (index-a (pogo-joint-index-a joint))
          (index-b (pogo-joint-index-b joint))
          (h (step-context-h context)))
      (with-arithmetic (:f32)
        (vlet* (((va v2) (%pogo-joint-state :v states index-a))
                (wa (%pogo-joint-state :w states index-a))
                ((vb v2) (%pogo-joint-state :v states index-b))
                (wb (%pogo-joint-state :w states index-b))
                ((ra v2) (rot-rotate (%pogo-joint-state :dq states index-a) (xf-p (pogo-joint-frame-a joint))))
                ((rb v2) (rot-rotate (%pogo-joint-state :dq states index-b) (xf-p (pogo-joint-frame-b joint))))
                (bias 0f0))
          (declare (type single-float wa wb bias))
          (when use-bias
            ;; This is a custom pogo position correction designed to avoid feeding velocity into
            ;; the mover body. Otherwise the mover can make huge jumps going up stairs. This still
            ;; works with continuous collision.
            (vlet* (((dca v2) (%pogo-joint-state :dp states index-a))
                    ((dcb v2) (%pogo-joint-state :dp states index-b))
                    ((d v2) (v2+ (v2+ (v2- dcb dca) (v2- rb ra)) (pogo-joint-delta-center joint)))
                    ;; The pogo axis is usually fixed as the world y-axis. Different than the ground normal.
                    ((pogo-axis v2) (rot-rotate (xf-q (pogo-joint-frame-b joint)) (%pogo-axis)))
                    (c (f- (v2-dot pogo-axis d) (pogo-joint-rest-length joint))))
              ;; This could be divided by dot(joint->normal, pogoAxis) to account for the constraint
              ;; direction, but I'd rather diminish the pogo recovery rate than risk making it huge.
              (setf (pogo-joint-velocity joint)
                    (spring-damper (pogo-joint-hertz joint) (pogo-joint-damping-ratio joint) c
                                   (pogo-joint-velocity joint) h))
              (setf bias (fneg (pogo-joint-velocity joint)))))
          (vlet* (((vr v2) (v2- (v2+ vb (v2-cross-sv wb rb)) (v2+ va (v2-cross-sv wa ra))))
                  (cdot (v2-dot (pogo-joint-normal joint) vr))
                  (max-tension-impulse (f* h (pogo-joint-max-tension-force joint)))
                  (max-compression-impulse (f* h (pogo-joint-max-compression-force joint)))
                  (old-impulse (pogo-joint-impulse joint))
                  (impulse (f* (fneg (pogo-joint-linear-mass joint)) (f+ cdot bias))))
            (setf (pogo-joint-impulse joint)
                  (clamp (f+ (pogo-joint-impulse joint) impulse) (fneg max-tension-impulse) max-compression-impulse))
            (setf impulse (f- (pogo-joint-impulse joint) old-impulse))
            (vlet* (((p v2) (v2-scale impulse (pogo-joint-normal joint))))
              (setf va (v2-mul-sub va ma p))
              (setf wa (f- wa (f* ia (v2-cross ra p))))
              (setf vb (v2-mul-add vb mb p))
              (setf wb (f+ wb (f* ib (v2-cross rb p))))))
          (when (%pogo-joint-dynamic-p states index-a)
            (setf (body-state-linear-velocity states index-a) va
                  (body-state-angular-velocity states index-a) wa))
          (when (%pogo-joint-dynamic-p states index-b)
            (setf (body-state-linear-velocity states index-b) vb
                  (body-state-angular-velocity states index-b) wb))))))
  nil)
