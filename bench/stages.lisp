;;;; Benchmark of the wide contact solver stages: the data of stages.c, the
;;;; timing method of loom-math/bench/harness.lisp (calibrate to >= 37.5 ms,
;;;; best of 7, VZEROUPPER before each measurement).
(require :asdf)
(push (merge-pathnames "../" (make-pathname :name nil :type nil :defaults *load-truename*)) asdf:*central-registry*)
(push (merge-pathnames "../../loom-math/" (make-pathname :name nil :type nil :defaults *load-truename*)) asdf:*central-registry*)
;; forced rebuild: never measure the debug fasls tests/run-debug.lisp leaves behind
(handler-bind ((warning #'muffle-warning))
  (asdf:load-system :loom-box2d/test :force '(:loom-math :loom-box2d :loom-box2d/test)))
(in-package :loom-box2d/test)

(defconstant +colors+ 10)
(defconstant +per-color+ 1000)
(defconstant +bodies+ 2048)

(defvar *seed* 12345)
(defun rnd () (setf *seed* (ldb (byte 32 0) (+ (* *seed* 1664525) 1013904223))))
(defun frand (lo hi) (+ lo (/ (* (- hi lo) (float (ash (rnd) -8) 1f0)) 16777216f0)))

(defun bench-world ()
  (let* ((world (%csw-make-world))
         (ctx (world-step-context world))
         (states (make-array (* 8 +bodies+) :element-type 'single-float)))
    (setf (step-context-states ctx) states
          (step-context-inv-h ctx) 240f0
          (step-context-contact-softness ctx) (make-soft 60f0 10f0 (/ 1f0 240f0))
          (step-context-static-softness ctx) (make-soft 120f0 10f0 (/ 1f0 240f0))
          (world-enable-warm-starting world) t
          (world-contact-speed world) 3f0
          (world-restitution-threshold world) 1f0)
    (set-bit-count-and-clear (task-context-hit-event-bit-set (task-context-array-ref (world-task-contexts world) 0))
                             (ash 1 14))
    (dotimes (i +bodies+)
      (let ((vx (frand -1f0 1f0)) (vy (frand -1f0 1f0)) (w (frand -1f0 1f0))
            (dx (frand -0.01f0 0.01f0)) (dy (frand -0.01f0 0.01f0)))
        (setf (body-state-values states i) (values vx vy w (f32-from-bits #x200) dx dy 1f0 0f0))))
    (let ((perm (make-array +bodies+)))
      (dotimes (c +colors+)
        (let ((sims (graph-color-contact-sims (graph-color (world-constraint-graph world) c))))
          (dotimes (i +bodies+) (setf (aref perm i) i))
          (loop for i from (1- +bodies+) above 0
                do (let ((j (mod (rnd) (1+ i)))) (rotatef (aref perm i) (aref perm j))))
          (dotimes (i +per-color+)
            (let* ((cs (contact-sim-array-emplace sims))
                   (m (contact-sim-manifold cs))
                   (ground (= 0 (mod i 8))))
              (setf (contact-sim-contact-id cs) (+ (* c +per-color+) i)
                    (contact-sim-encoded-body-sim-a cs) (aref perm (* 2 i))
                    (contact-sim-encoded-body-sim-b cs) (if ground -2 (aref perm (1+ (* 2 i))))
                    (contact-sim-sim-flags cs) 0
                    (contact-sim-inv-mass-a cs) 1f0 (contact-sim-inv-i-a cs) 2f0
                    (contact-sim-inv-mass-b cs) (if ground 0f0 1f0)
                    (contact-sim-inv-i-b cs) (if ground 0f0 2f0)
                    (contact-sim-friction cs) 0.6f0
                    (contact-sim-restitution cs) (if (= 0 (mod i 4)) 0.2f0 0f0)
                    (contact-sim-rolling-resistance cs) (if (= 0 (mod i 16)) 0.1f0 0f0)
                    (contact-sim-tangent-speed cs) 0f0)
              (let ((a (frand -3.14f0 3.14f0)))
                (setf (manifold-normal m) (values (cos a) (sin a))
                      (manifold-rolling-impulse m) 0f0
                      (manifold-point-count m) (+ 1 (logand (rnd) 1))))
              (dolist (p (list (manifold-point1 m) (manifold-point2 m)))
                (setf (manifold-point-anchor-a p) (values (frand -0.5f0 0.5f0) (frand -0.5f0 0.5f0))
                      (manifold-point-anchor-b p) (values (frand -0.5f0 0.5f0) (frand -0.5f0 0.5f0))
                      (manifold-point-separation p) (frand -0.01f0 0.005f0)
                      (manifold-point-normal-impulse p) (frand 0f0 1f0)
                      (manifold-point-tangent-impulse p) (frand -0.2f0 0.2f0)))))))
      world)))

(defun setup-wide (world lanes)
  (let* ((ctx (world-step-context world))
         (spans (step-context-contact-prepare-spans ctx))
         (nw (ceiling +per-color+ lanes))
         (total (* +colors+ nw)))
    (setf (world-simd-width world) lanes)
    (ensure-wide-contact-capacity ctx total lanes)
    (fill (step-context-wide-contact-constraints ctx) 0f0)
    (fill (step-context-wide-contact-indices ctx) 0)
    (dotimes (c +colors+)
      (let ((color (graph-color (world-constraint-graph world) c)) (span (svref spans c)))
        (setf (contact-span-start span) (* c nw) (contact-span-count span) +per-color+
              (contact-span-contacts span) (graph-color-contact-sims color)
              (graph-color-wide-constraint-start color) (* c nw)
              (graph-color-wide-constraint-count color) nw)))
    (setf (contact-span-start (svref spans +colors+)) total
          (contact-span-count (svref spans +colors+)) 0)
    total))

(defun run-colors (fn ctx block)
  (declare (function fn))
  (dotimes (c +colors+)
    (setf (solver-block-start-index block) 0
          (solver-block-count block) (graph-color-wide-constraint-count (graph-color (step-context-graph ctx) c))
          (solver-block-color-index block) c)
    (funcall fn block ctx)))

(defun now ()
  (multiple-value-bind (s ns) (sb-unix:clock-gettime sb-unix:clock-monotonic)
    (+ s (* ns 1d-9))))

(defun measure (name lanes fn ctx)
  (let ((block (make-solver-block :block-type +graph-contact-block+)) (reps 1))
    (flet ((time-reps (n)
             (vzeroupper)
             (let ((t0 (now))) (dotimes (r n) (run-colors fn ctx block)) (- (now) t0))))
      (loop while (< (time-reps reps) 0.0375d0) do (setf reps (* reps 4)))
      (let ((best (loop repeat 7 minimize (time-reps reps))))
        (format t "RESULT~clisp-~a~cw~d~c~,3f~%" #\Tab name #\Tab lanes #\Tab
                (/ (* 1d9 best) (* reps +colors+ +per-color+)))))))

(defun measure-prepare (lanes thunk)
  (let ((reps 1))
    (declare (function thunk))
    (flet ((time-reps (n) (vzeroupper) (let ((t0 (now))) (dotimes (r n) (funcall thunk)) (- (now) t0))))
      (loop while (< (time-reps reps) 0.0375d0) do (setf reps (* reps 4)))
      (let ((best (loop repeat 7 minimize (time-reps reps))))
        (format t "RESULT~clisp-prepare~cw~d~c~,3f~%" #\Tab #\Tab lanes #\Tab
                (/ (* 1d9 best) (* reps +colors+ +per-color+)))))))

(with-ieee-arithmetic ()
  (let ((world (bench-world)))
    (loop for (lanes . fns) in (list (list 4 #'prepare-contacts-wide/4 #'warm-start-contacts-wide
                                           #'push-contacts-wide #'solve-contacts-wide #'apply-restitution-wide)
                                     (list 8 #'prepare-contacts-wide/8 #'warm-start-contacts-wide
                                           #'push-contacts-wide #'solve-contacts-wide #'apply-restitution-wide))
          do (let* ((total (setup-wide world lanes))
                    (ctx (world-step-context world)))
               (funcall (first fns) (make-solver-block :start-index 0 :count total) ctx)
               (let ((all (make-solver-block :start-index 0 :count total)))
                 (measure-prepare lanes (lambda () (prepare-contacts-wide all ctx))))
               (loop for name in '("warm-start" "push" "solve" "restitution")
                     for fn in (rest fns)
                     do (measure name lanes fn ctx))))))
