;;;; tests for src/prismatic-joint.lisp
;;;;
;;;; This file also holds the golden driver shared by the revolute, prismatic
;;;; and wheel joint tests (prefix %RPW-; this file is loaded first of the three).

(in-package #:loom-box2d/test)

;;; ------------------------------------------------------------ shared golden driver
;;;
;;; tests/golden/{revolute,prismatic,wheel}-joint.sexp: see the header of the
;;; C files. Each case is rebuilt by hand (two bodies with ids 0 and 1, sims and
;;; states from the dump, a joint sim from the BASE and MEMBER dumps), then the
;;; same calls are made and the member and both states compared bit for bit
;;; after every call.

(defmacro %rpw-define-member-io (load dump &rest fields)
  "Define (LOAD member list) and (DUMP member) for a joint member whose dump is
FIELDS in order: (accessor value-count)."
  `(progn
     (defun ,load (m list)
       (let ((l list))
         ,@(loop for (acc n) in fields
                 collect (if (= n 1)
                             `(setf (,acc m) (pop l))
                             `(setf (,acc m) (values ,@(loop repeat n collect '(pop l))))))
         (assert (null l))
         m))
     (defun ,dump (m)
       (append ,@(loop for (acc) in fields collect `(multiple-value-list (,acc m)))))))

(defun %rpw-load-base (js list)
  (destructuring-bind (a1 a2 a3 a4 b1 b2 b3 b4 ma mb ia ib s1 s2 s3) list
    (setf (joint-sim-local-frame-a js) (values a1 a2 a3 a4)
          (joint-sim-local-frame-b js) (values b1 b2 b3 b4)
          (joint-sim-inv-mass-a js) ma
          (joint-sim-inv-mass-b js) mb
          (joint-sim-inv-i-a js) ia
          (joint-sim-inv-i-b js) ib
          (joint-sim-constraint-softness js) (values s1 s2 s3))
    js))

(defun %rpw-dump-base (js)
  (append (multiple-value-list (joint-sim-local-frame-a js))
          (multiple-value-list (joint-sim-local-frame-b js))
          (list (joint-sim-inv-mass-a js) (joint-sim-inv-mass-b js)
                (joint-sim-inv-i-a js) (joint-sim-inv-i-b js))
          (multiple-value-list (joint-sim-constraint-softness js))))

(defun %rpw-awake-states (world)
  (loom-box2d::body-state-array-data
   (solver-set-body-states (solver-set-array-ref (world-solver-sets world) +awake-set+))))

(defun %rpw-load-world (body-specs)
  "A hand-built world with the bodies of BODY-SPECS (ids 0, 1 ...):
(setIndex localIndex type px py qc qs cx cy lcx lcy invMass invInertia STATE)."
  (let ((world (%hand-world)))
    (loop for spec in body-specs
          for id from 0
          do (destructuring-bind (set-index local-index type px py qc qs cx cy lcx lcy
                                  inv-mass inv-inertia state)
                 spec
               (let* ((body (%hand-body world id set-index :type type))
                      (sim (get-body-sim world body)))
                 (assert (= local-index (body-local-index body)))
                 (setf (loom-box2d::body-sim-transform sim) (values px py qc qs)
                       (loom-box2d::body-sim-center sim) (values cx cy)
                       (loom-box2d::body-sim-local-center sim) (values lcx lcy)
                       (loom-box2d::body-sim-inv-mass sim) inv-mass
                       (loom-box2d::body-sim-inv-inertia sim) inv-inertia)
                 (when state
                   (destructuring-bind (vx vy w flags dpx dpy dqc dqs) state
                     (setf (body-state-values (%rpw-awake-states world) local-index)
                           (values vx vy w (f32-from-bits flags) dpx dpy dqc dqs)))))))
    world))

(defun %rpw-dump-state (world body-id)
  (let ((body (loom-box2d::body-array-ref (world-bodies world) body-id)))
    (if (/= (body-set-index body) +awake-set+)
        nil
        (multiple-value-bind (vx vy w flags dpx dpy qc qs)
            (body-state-values (%rpw-awake-states world) (body-local-index body))
          (list vx vy w (f32-bits flags) dpx dpy qc qs)))))

(defmacro %rpw-is (what expected got)
  "Bit-exact comparison of two lists; returns true if they match."
  `(let ((e ,expected) (g ,got))
     (incf *checks*)
     (if (and (= (length e) (length g)) (every #'same e g))
         t
         (progn (report-failure ',got "~a~%     expected ~s~%     got      ~s" ,what e g)
                nil))))

(defun %rpw-op-name (op) (string-downcase (symbol-name op)))

(defun %rpw-run-golden (name type member-fn load-member dump-member
                        prepare warm-start solve force torque)
  "Run every case of the golden file NAME (see the C file header) through the
Lisp solver functions of a joint of TYPE."
  (dolist (form (read-golden name))
    (destructuring-bind (tag index config (h inv-h warm) body-a body-b base member steps
                         (fx fy tq) base-after)
        form
      (declare (ignore tag config))
      (let* ((world (%rpw-load-world (list body-a body-b)))
             (context (make-step-context))
             (js (make-joint-sim)))
        (setf (step-context-world context) world
              (step-context-h context) h
              (step-context-inv-h context) inv-h
              (step-context-enable-warm-starting context) warm
              (step-context-states context) (%rpw-awake-states world)
              (world-inv-h world) inv-h)
        (reset-joint-sim js type)
        (setf (joint-sim-body-id-a js) 0
              (joint-sim-body-id-b js) 1)
        (%rpw-load-base js base)
        (funcall load-member (funcall member-fn js) member)
        (with-ieee-arithmetic ()
          (block case
            (dolist (step steps)
              (destructuring-bind (op state-a state-b member-after) step
                (let ((op (%rpw-op-name op)))
                  (cond ((string= op "prepare") (funcall prepare js context))
                        ((string= op "warm") (funcall warm-start js context))
                        ((string= op "solve-t") (funcall solve js context t))
                        ((string= op "solve-nil") (funcall solve js context nil))
                        (t (error "unknown op ~a" op)))
                  (let ((what (format nil "~a case ~d after ~a" name index op)))
                    (unless (and (%rpw-is what (list state-a state-b)
                                          (list (%rpw-dump-state world 0) (%rpw-dump-state world 1)))
                                 (%rpw-is what member-after
                                          (funcall dump-member (funcall member-fn js))))
                      (return-from case))))))
            (%rpw-is (format nil "~a case ~d force/torque" name index)
                     (list fx fy tq)
                     (multiple-value-call #'list (funcall force world js) (funcall torque world js)))
            (%rpw-is (format nil "~a case ~d base" name index) base-after (%rpw-dump-base js))))))))

(defun %rpw-no-allocation (name type member-fn load-member prepare warm-start solve)
  "After a warm-up run of the first golden case, prepare / warm start / solve cons nothing."
  (destructuring-bind (tag index config (h inv-h warm) body-a body-b base member &rest more)
      (first (read-golden name))
    (declare (ignore tag index config more))
    (let ((world (%rpw-load-world (list body-a body-b)))
          (context (make-step-context))
          (js (make-joint-sim)))
      (setf (step-context-world context) world
            (step-context-h context) h
            (step-context-inv-h context) inv-h
            (step-context-enable-warm-starting context) warm
            (step-context-states context) (%rpw-awake-states world))
      (reset-joint-sim js type)
      (setf (joint-sim-body-id-a js) 0 (joint-sim-body-id-b js) 1)
      (%rpw-load-base js base)
      (funcall load-member (funcall member-fn js) member)
      (with-ieee-arithmetic ()
        (flet ((run ()
                 (funcall prepare js context)
                 (funcall warm-start js context)
                 (funcall solve js context t)
                 (funcall solve js context nil)))
          (run)
          (let ((before (sb-ext:get-bytes-consed)))
            (dotimes (i 100) (run))
            (is= 0 (- (sb-ext:get-bytes-consed) before))))))))

;;; ------------------------------------------------------------ shared API replay
;;;
;;; tests/golden/{revolute,prismatic,wheel}-joint-api.sexp: a real world with
;;; a static ground and two dynamic boxes, two joints made with the public API,
;;; then typed setter / getter calls and world steps (see the C file headers).
;;; Needs the whole step (joint.c, the solver), so it skips until integration.

(defparameter *rpw-api-needs*
  '(get-joint-sim-check-type get-joint-full-id get-joint-sim begin-solve begin-finalize
    prepare-joints-task warm-start-joints-task solve-joints-task
    prepare-contacts-overflow solve-contacts-overflow prepare-contacts-wide solve-contacts-wide)
  "Functions of other files the API replay needs (besides the CREATE-...-JOINT).")

(defun %rpw-sym (name)
  (or (find-symbol (string-upcase (string name)) :loom-box2d)
      (error "no symbol ~a in LOOM-BOX2D" name)))

(defun %rpw-make-rot (angle)
  (with-arithmetic (:f32) (make-rot angle)))

(defun %rpw-api-replay (test name create-joint load-def)
  "Replay tests/golden/NAME.sexp. CREATE-JOINT names the create function,
LOAD-DEF (def list) fills a default def of the joint type from the DEF fields."
  (let ((missing (apply #'%missing create-joint *rpw-api-needs*)))
    (when missing
      (return-from %rpw-api-replay
        (%skip test "needs ~{~(~a~)~^, ~} (integration)" missing))))
  (let ((world-id (%ext 'create-world (default-world-def)))
        (bodies (make-array 3 :fill-pointer 0))
        (joints (make-array 2 :fill-pointer 0)))
    (unwind-protect
         (with-ieee-arithmetic ()
           (dolist (form (read-golden name))
             (let ((tag (symbol-name (first form))))
               (cond
                 ((string= tag "BODY")
                  (destructuring-bind (type px py angle) (rest form)
                    (let ((def (default-body-def)))
                      (setf (body-def-type def) type
                            (body-def-position def) (values px py)
                            (body-def-rotation def) (%rpw-make-rot angle))
                      (let ((id (%ext 'create-body world-id def)))
                        (%ext 'create-polygon-shape id (default-shape-def)
                              (make-box 0.5f0 0.25f0 (make-polygon)))
                        (vector-push id bodies)))))
                 ((string= tag "JOINT")
                  (destructuring-bind (a b (fa-x fa-y fa-angle) (fb-x fb-y fb-angle) &rest def-fields)
                      (rest form)
                    (let ((def (funcall load-def def-fields)))
                      (multiple-value-bind (c s) (%rpw-make-rot fa-angle)
                        (setf (joint-def-local-frame-a def) (values fa-x fa-y c s)))
                      (multiple-value-bind (c s) (%rpw-make-rot fb-angle)
                        (setf (joint-def-local-frame-b def) (values fb-x fb-y c s)))
                      (setf (joint-def-body-id-a def) (aref bodies a)
                            (joint-def-body-id-b def) (aref bodies b))
                      (vector-push (%ext create-joint world-id def) joints))))
                 ((string= tag "CALL")
                  (destructuring-bind (j fn args result) (rest form)
                    (let ((got (multiple-value-list
                                (apply (symbol-function (%rpw-sym fn)) (aref joints j) args))))
                      (unless (and (symbolp result) (string= (symbol-name result) "VOID"))
                        (%rpw-is (format nil "~a ~(~a~)" name fn) result got)))))
                 ((string= tag "STEP")
                  (destructuring-bind (getters body-dumps) (rest form)
                    (%ext 'world-step world-id (/ 1f0 60f0) 4)
                    (dolist (g getters)
                      (destructuring-bind (j fn value) g
                        (%rpw-is (format nil "~a step ~(~a~)" name fn) (list value)
                                 (multiple-value-list (funcall (%rpw-sym fn) (aref joints j))))))
                    (loop for dump in body-dumps
                          for id across bodies
                          do (%rpw-is (format nil "~a step body" name) dump
                                      (multiple-value-call #'list
                                        (body-get-position id) (body-get-rotation id)
                                        (body-get-linear-velocity id) (body-get-angular-velocity id))))))
                 (t (error "unknown form ~s" form))))))
      (%ext 'destroy-world world-id))))

;;; ------------------------------------------------------------ prismatic joint

(%rpw-define-member-io %prismatic-load-member %prismatic-dump-member
  (prismatic-joint-impulse 2)
  (prismatic-joint-spring-impulse 1)
  (prismatic-joint-motor-impulse 1)
  (prismatic-joint-lower-impulse 1)
  (prismatic-joint-upper-impulse 1)
  (prismatic-joint-hertz 1)
  (prismatic-joint-damping-ratio 1)
  (prismatic-joint-target-translation 1)
  (prismatic-joint-max-motor-force 1)
  (prismatic-joint-motor-speed 1)
  (prismatic-joint-lower-translation 1)
  (prismatic-joint-upper-translation 1)
  (prismatic-joint-index-a 1)
  (prismatic-joint-index-b 1)
  (prismatic-joint-frame-a 4)
  (prismatic-joint-frame-b 4)
  (prismatic-joint-delta-center 2)
  (prismatic-joint-spring-softness 3)
  (prismatic-joint-enable-spring 1)
  (prismatic-joint-enable-limit 1)
  (prismatic-joint-enable-motor 1))

(deftest prismatic-joint-golden
  (%rpw-run-golden "prismatic-joint" :prismatic #'joint-sim-prismatic-joint
                   #'%prismatic-load-member #'%prismatic-dump-member
                   #'prepare-prismatic-joint #'warm-start-prismatic-joint #'solve-prismatic-joint
                   #'get-prismatic-joint-force #'get-prismatic-joint-torque))

(deftest prismatic-joint-no-allocation
  (%rpw-no-allocation "prismatic-joint" :prismatic #'joint-sim-prismatic-joint
                      #'%prismatic-load-member
                      #'prepare-prismatic-joint #'warm-start-prismatic-joint #'solve-prismatic-joint))

(defun %prismatic-api-def (fields)
  (destructuring-bind (enable-spring hertz damping-ratio target-translation enable-limit
                       lower-translation upper-translation enable-motor max-motor-force motor-speed)
      fields
    (let ((def (default-prismatic-joint-def)))
      (setf (prismatic-joint-def-enable-spring def) enable-spring
            (prismatic-joint-def-hertz def) hertz
            (prismatic-joint-def-damping-ratio def) damping-ratio
            (prismatic-joint-def-target-translation def) target-translation
            (prismatic-joint-def-enable-limit def) enable-limit
            (prismatic-joint-def-lower-translation def) lower-translation
            (prismatic-joint-def-upper-translation def) upper-translation
            (prismatic-joint-def-enable-motor def) enable-motor
            (prismatic-joint-def-max-motor-force def) max-motor-force
            (prismatic-joint-def-motor-speed def) motor-speed)
      def)))

(deftest prismatic-joint-api-golden
  (%rpw-api-replay 'prismatic-joint-api-golden "prismatic-joint-api" 'create-prismatic-joint
                   #'%prismatic-api-def))
