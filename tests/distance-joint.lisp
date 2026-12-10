;;;; tests for src/distance-joint.lisp
;;;;
;;;; This file also holds the golden driver shared by the tests of the distance,
;;;; motion-lock, motor, mover, pogo and weld joints (%JB-...): it rebuilds the
;;;; hand-made world of a case of tests/golden/<joint>.sexp (written by
;;;; tests/golden/distance-joint-harness.h) and replays the solver calls,
;;;; comparing the joint sim and the awake body states bit for bit after each.

(in-package #:loom-box2d/test)

;;; ------------------------------------------------------------ member field i/o

(eval-when (:compile-toplevel :load-toplevel :execute)
  (defun %jb-kind-width (kind)
    (ecase kind ((:f :i :b) 1) (:v2 2) (:soft 3) ((:xf :m22) 4) (:bits2 2))))

(defmacro %jb-define-member (name struct &rest fields)
  "Define %JB-LOAD-NAME (member list) and %JB-DUMP-NAME (member) over FIELDS,
each (SLOT KIND), in the order the golden C program dumps them. KIND is :F :I :B
(one value), :V2, :SOFT, :XF, :M22 (composites) or :BITS2 (a bool[2] stored as
a bit vector)."
  (let ((load (intern (format nil "%JB-LOAD-~a" name)))
        (dump (intern (format nil "%JB-DUMP-~a" name))))
    (flet ((accessor (slot) (intern (format nil "~a-~a" struct slot) :loom-box2d)))
      `(progn
         (defun ,load (m list)
           ,@(loop for (slot kind) in fields
                   for acc = (accessor slot)
                   collect (case kind
                             (:bits2 `(let ((v (,acc m)))
                                        (setf (sbit v 0) (if (pop list) 1 0)
                                              (sbit v 1) (if (pop list) 1 0))))
                             (t `(setf (,acc m)
                                       (values ,@(loop repeat (%jb-kind-width kind)
                                                       collect '(pop list)))))))
           (assert (null list))
           m)
         (defun ,dump (m)
           (append
            ,@(loop for (slot kind) in fields
                    for acc = (accessor slot)
                    collect (case kind
                              (:bits2 `(let ((v (,acc m)))
                                         (list (= 1 (sbit v 0)) (= 1 (sbit v 1)))))
                              (t `(multiple-value-list (,acc m)))))))))))

;;; ------------------------------------------------------------ world rebuild

(defun %jb-awake-states (world)
  (loom-box2d::body-state-array-data
   (solver-set-body-states (solver-set-array-ref (world-solver-sets world) +awake-set+))))

(defun %jb-set-state (states i values)
  (destructuring-bind (vx vy w flags dpx dpy qc qs) values
    (setf (body-state-linear-velocity states i) (values vx vy)
          (body-state-angular-velocity states i) w
          (body-state-flags states i) flags
          (body-state-delta-position states i) (values dpx dpy)
          (body-state-delta-rotation states i) (values qc qs))))

(defun %jb-load-bodies (world bodies)
  "Emplace BODIES (the golden dump) in WORLD in order, checking that each lands
at the local index C gave it."
  (loop for id from 0
        for (set-index local-index px py c s cx cy lcx lcy inv-mass inv-i state) in bodies
        do (let* ((body (%hand-body world id set-index))
                  (sim (get-body-sim world body)))
             (assert (= local-index (body-local-index body)))
             (setf (body-sim-transform sim) (values px py c s)
                   (body-sim-center sim) (values cx cy)
                   (body-sim-local-center sim) (values lcx lcy)
                   (body-sim-inv-mass sim) inv-mass
                   (body-sim-inv-inertia sim) inv-i)
             (when state
               (%jb-set-state (%jb-awake-states world) local-index state)))))

(defun %jb-set-states (world flat)
  (let ((states (%jb-awake-states world)))
    (loop for i from 0
          while flat
          do (%jb-set-state states i (subseq flat 0 8))
             (setf flat (nthcdr 8 flat)))))

(defun %jb-dump-states (world)
  (let* ((set (solver-set-array-ref (world-solver-sets world) +awake-set+))
         (n (loom-box2d::body-state-array-count (solver-set-body-states set)))
         (states (%jb-awake-states world)))
    (loop for i below n
          append (append (multiple-value-list (body-state-linear-velocity states i))
                         (list (body-state-angular-velocity states i)
                               (body-state-flags states i))
                         (multiple-value-list (body-state-delta-position states i))
                         (multiple-value-list (body-state-delta-rotation states i))))))

(defun %jb-dump-base4 (js)
  (list (joint-sim-inv-mass-a js) (joint-sim-inv-mass-b js) (joint-sim-inv-i-a js) (joint-sim-inv-i-b js)))

(defun %jb-equal-bits (a b)
  "Tree equality with floats compared as IS= does (bits and type)."
  (cond ((and (consp a) (consp b)) (and (%jb-equal-bits (car a) (car b)) (%jb-equal-bits (cdr a) (cdr b))))
        ((and (floatp a) (floatp b)) (same a b))
        (t (equal a b))))

;;; ------------------------------------------------------------ the driver

(defstruct (%jb-joint-fns (:constructor %jb-joint-fns (&key member prepare warm-start solve force torque load dump)))
  "How to run one joint type: the member accessor, the solver functions (SOLVE
takes use-bias), the force / torque getters and the member i/o."
  member prepare warm-start solve force torque load dump)

(defun %jb-build-case (type params bodies base)
  "Rebuild a golden case: (values world joint-sim context)."
  (destructuring-bind (h inv-h warm) params
    (let* ((world (%hand-world))
           (js (make-joint-sim))
           (context (make-step-context)))
      (%jb-load-bodies world bodies)
      (reset-joint-sim js type)
      (destructuring-bind (id-a id-b fa-px fa-py fa-c fa-s fb-px fb-py fb-c fb-s br ms is) base
        (setf (joint-sim-body-id-a js) id-a
              (joint-sim-body-id-b js) id-b
              (joint-sim-local-frame-a js) (values fa-px fa-py fa-c fa-s)
              (joint-sim-local-frame-b js) (values fb-px fb-py fb-c fb-s)
              (joint-sim-constraint-softness js) (values br ms is)))
      (setf (step-context-world context) world
            (step-context-states context) (%jb-awake-states world)
            (step-context-h context) h
            (step-context-inv-h context) inv-h
            (step-context-dt context) h
            (step-context-inv-dt context) inv-h
            (step-context-enable-warm-starting context) warm
            (world-inv-h world) inv-h)
      (values world js context))))

(defun %jb-run-step (fns world js context step)
  "Run one golden STEP; returns (values expected got), both NIL for :SET-STATES."
  (with-ieee-arithmetic ()
    (ecase (first step)
      ((:prepare :warm :solve)
       (ecase (first step)
         (:prepare (funcall (%jb-joint-fns-prepare fns) js context))
         (:warm (funcall (%jb-joint-fns-warm-start fns) js context))
         (:solve (funcall (%jb-joint-fns-solve fns) js context (second step))))
       (values (if (eq (first step) :solve) (cddr step) (cdr step))
               (list (%jb-dump-base4 js)
                     (funcall (%jb-joint-fns-dump fns) (funcall (%jb-joint-fns-member fns) js))
                     (%jb-dump-states world))))
      (:set-states (%jb-set-states world (second step)) (values nil nil))
      (:force (values (rest step)
                      (multiple-value-list (funcall (%jb-joint-fns-force fns) world js))))
      (:torque (values (rest step)
                       (list (funcall (%jb-joint-fns-torque fns) world js)))))))

(defun %jb-run-joint-golden (golden-name fns)
  "Replay every case of tests/golden/GOLDEN-NAME.sexp with FNS (a %JB-JOINT-FNS):
one check per case, reporting the first step that differs. Returns the number of
cases."
  (let ((cases 0))
    (dolist (form (read-golden golden-name) cases)
      (destructuring-bind (case-sym name type params bodies base member steps) form
        (declare (ignore case-sym))
        (incf cases)
        (multiple-value-bind (world js context) (%jb-build-case type params bodies base)
          (funcall (%jb-joint-fns-load fns) (funcall (%jb-joint-fns-member fns) js) member)
          (loop for step in steps
                for k from 0
                do (multiple-value-bind (expected got) (%jb-run-step fns world js context step)
                     (unless (%jb-equal-bits expected got)
                       (is= (values name k (first step) expected) (values name k (first step) got))
                       (return)))
                finally (is t)))))))

(defun %jb-no-allocation (golden-name fns case-name)
  "Prepare, warm start and solve of case CASE-NAME of GOLDEN-NAME must not cons
once warm."
  (destructuring-bind (case-sym name type params bodies base member steps)
      (find case-name (read-golden golden-name) :key #'second :test #'string=)
    (declare (ignore case-sym name steps))
    (multiple-value-bind (world js context) (%jb-build-case type params bodies base)
      (declare (ignore world))
      (funcall (%jb-joint-fns-load fns) (funcall (%jb-joint-fns-member fns) js) member)
      (flet ((cycle ()
               (with-ieee-arithmetic ()
                 (funcall (%jb-joint-fns-prepare fns) js context)
                 (funcall (%jb-joint-fns-warm-start fns) js context)
                 (funcall (%jb-joint-fns-solve fns) js context t)
                 (funcall (%jb-joint-fns-solve fns) js context nil))))
        (cycle)
        (let ((before (sb-ext:get-bytes-consed)))
          (dotimes (i 1000) (cycle))
          (is= 0 (- (sb-ext:get-bytes-consed) before)))))))

;;; ------------------------------------------------------------ distance joint

(%jb-define-member distance distance-joint
  (length :f) (hertz :f) (damping-ratio :f) (lower-spring-force :f) (upper-spring-force :f)
  (min-length :f) (max-length :f) (max-motor-force :f) (motor-speed :f)
  (impulse :f) (lower-impulse :f) (upper-impulse :f) (motor-impulse :f)
  (index-a :i) (index-b :i) (anchor-a :v2) (anchor-b :v2) (delta-center :v2)
  (distance-softness :soft) (axial-mass :f)
  (enable-spring :b) (enable-limit :b) (enable-motor :b))

(defparameter *jb-distance-fns*
  (%jb-joint-fns :member #'joint-sim-distance-joint
                 :prepare #'prepare-distance-joint
                 :warm-start #'warm-start-distance-joint
                 :solve #'solve-distance-joint
                 :force #'get-distance-joint-force
                 :load #'%jb-load-distance
                 :dump #'%jb-dump-distance))

(deftest distance-joint-solver-golden
  (is (< 50 (%jb-run-joint-golden "distance-joint" *jb-distance-fns*))))

(deftest distance-joint-solver-no-allocation
  (%jb-no-allocation "distance-joint" *jb-distance-fns* "f15-w1-l4-m1") ; spring, limit, motor
  (%jb-no-allocation "distance-joint" *jb-distance-fns* "rigid-l0"))

;;; ------------------------------------------------------------ the typed API (all six types)
;;; tests/golden/distance-joint-api.c: on a real world (a ground box and two
;;; dynamic boxes), one joint per type made with b2Create<Type>Joint, then a
;;; script of API calls and world steps. Needs the joint creation of joint.lisp,
;;; and the solver for the steps: skipped until those exist.

(defparameter *jb-step-functions*
  '(begin-solve begin-finalize begin-bullets end-bullets prepare-joint warm-start-joint solve-joint)
  "What a world step needs beyond stage 2b.")

(defun %jb-api-joint-def (type a b)
  "The joint def distance-joint-api.c makes for TYPE between bodies A and B."
  (let ((def (ecase type
               (:distance (let ((d (default-distance-joint-def)))
                            (setf (distance-joint-def-length d) 2f0
                                  (distance-joint-def-max-length d) 3f0)
                            d))
               (:weld (let ((d (default-weld-joint-def)))
                        (setf (weld-joint-def-linear-hertz d) 2f0)
                        d))
               (:motor (let ((d (default-motor-joint-def)))
                         (setf (motor-joint-def-max-velocity-force d) 100f0)
                         d))
               (:mover (default-mover-joint-def))
               (:pogo (let ((d (default-pogo-joint-def)))
                        (setf (pogo-joint-def-normal d) (values 0f0 1f0)
                              (pogo-joint-def-hertz d) 5f0
                              (pogo-joint-def-damping-ratio d) 0.7f0
                              (pogo-joint-def-rest-length d) 0.5f0
                              (pogo-joint-def-max-tension-force d) 100f0
                              (pogo-joint-def-max-compression-force d) 200f0
                              (pogo-joint-def-velocity d) 0.25f0)
                        d))
               (:motion-lock (let ((d (default-motion-lock-joint-def)))
                               (setf (motion-lock-joint-def-lock-linear-y d) t)
                               d)))))
    (setf (joint-def-body-id-a def) a
          (joint-def-body-id-b def) b
          (joint-def-local-frame-a def) (with-arithmetic (:f32) (make-xf (v2 0.2f0 0.1f0) (make-rot 0.4f0)))
          (joint-def-local-frame-b def) (with-arithmetic (:f32) (make-xf (v2 -0.1f0 0.3f0) (make-rot -0.2f0))))
    def))

(defun %jb-create-joint-fn (type)
  (intern (format nil "CREATE-~a-JOINT" type) :loom-box2d))

(defun %jb-api-setup (type)
  "The world of distance-joint-api.c with the joint of TYPE: (values world-id joint-id)."
  (with-ieee-arithmetic ()
    (let* ((world-id (create-world (default-world-def)))
           (body-def (default-body-def))
           (ground (create-body world-id body-def))
           (shape-def (default-shape-def))
           (box (make-polygon)))
      (create-polygon-shape ground shape-def (make-box 10f0 1f0 box))
      (setf (body-def-type body-def) +dynamic-body+
            (body-def-position body-def) (values -1d0 3d0))
      (let ((a (create-body world-id body-def)))
        (create-polygon-shape a shape-def (make-box 0.5f0 0.5f0 box))
        (setf (body-def-position body-def) (values 1d0 4d0)
              (body-def-rotation body-def) (with-arithmetic (:f32) (make-rot 0.3f0)))
        (let ((b (create-body world-id body-def)))
          (create-polygon-shape b shape-def (make-box 0.25f0 0.75f0 box))
          (values world-id
                  (funcall (%jb-create-joint-fn type) world-id (%jb-api-joint-def type a b))))))))

(defun %jb-run-api-golden (type test-name)
  "Replay the API script of joint TYPE from distance-joint-api.sexp, as far as
the ported code allows."
  (let ((missing (%missing 'get-joint-sim-check-type (%jb-create-joint-fn type))))
    (when missing
      (%skip test-name "not yet defined: ~{~(~a~)~^ ~}" missing)
      (return-from %jb-run-api-golden nil)))
  (let ((ops (cddr (find type (read-golden "distance-joint-api") :key #'second)))
        (step-missing (apply #'%missing *jb-step-functions*)))
    (multiple-value-bind (world-id joint-id) (%jb-api-setup type)
      (loop for op in ops
            for k from 0
            do (if (eq (first op) :step)
                   (if step-missing
                       (progn (%skip test-name "ran ~d of ~d operations; the rest needs a world step: ~{~(~a~)~^ ~}"
                                     k (length ops) step-missing)
                              (return))
                       (with-ieee-arithmetic () (world-step world-id (/ 1f0 60f0) 4)))
                   (destructuring-bind (name args results) op
                     (let ((got (with-ieee-arithmetic ()
                                  (multiple-value-list
                                   (apply (find-symbol (string-upcase name) :loom-box2d) joint-id args)))))
                       (when results
                         (is= (values-list (list* name k results)) (values-list (list* name k got))))))))
      (destroy-world world-id))))

(deftest distance-joint-api-golden
  (%jb-run-api-golden :distance 'distance-joint-api-golden))
