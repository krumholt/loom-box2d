;;;; Pyramid benchmark across worker counts.
;;;;   sbcl --noinform --non-interactive --load bench/threads.lisp BASE STEPS SLEEP WORKERS...
;;;; BASE boxes wide, STEPS steps at 60 Hz with 4 sub-steps, sleeping on (SLEEP 1)
;;;; or off (0), for each worker count, at SIMD width 8 then 4. Best of TRIALS
;;;; (env LOOM_TRIALS, default 5) per configuration, microseconds per step. The
;;;; checksum covers every body's final position and rotation bits: it must be
;;;; the same for every worker count and width (box2d's determinism).
(require :asdf)
(push (merge-pathnames "../" (make-pathname :name nil :type nil :defaults *load-truename*)) asdf:*central-registry*)
(push (merge-pathnames "../../loom-math/" (make-pathname :name nil :type nil :defaults *load-truename*)) asdf:*central-registry*)
(handler-bind ((warning #'muffle-warning)) (asdf:load-system :loom-box2d :force t))
(in-package :loom-box2d/internal)

(defun now () (multiple-value-bind (s ns) (sb-unix:clock-gettime sb-unix:clock-monotonic) (+ s (* 1d-9 ns))))

(defun build-pyramid (base workers sleep)
  "The world of bench/pyramid.c; returns the world id and the body ids."
  (let* ((wd (default-world-def)))
    (setf (world-def-worker-count wd) workers
          (world-def-enable-sleep wd) sleep)
    (let* ((w (create-world wd))
           (bd (default-body-def)) (sd (default-shape-def))
           (gp (make-box 200f0 1f0 (make-polygon))) (box (make-box 0.5f0 0.5f0 (make-polygon)))
           (bodies '()))
      (setf (body-def-position bd) (values 0d0 -1d0))
      (create-polygon-shape (create-body w bd) sd gp)
      (dotimes (i base)
        (loop for j from i below base do
          (let ((d (default-body-def)))
            (setf (body-def-type d) +dynamic-body+
                  (body-def-position d)
                  (values (float (- (+ (* (float (- j i) 1f0) 1f0) (* (float i 1f0) 0.5f0)) (* (float base 1f0) 0.5f0)) 1d0)
                          (float (+ 0.5f0 (* (float i 1f0) 1f0)) 1d0)))
            (let ((body (create-body w d)))
              (create-polygon-shape body sd box)
              (push body bodies)))))
      (values w (nreverse bodies)))))

(defun checksum (bodies)
  "FNV-1a over the bits of every body's position and rotation."
  (let ((h #xcbf29ce484222325))
    (flet ((mix (bits)
             (setf h (ldb (byte 64 0) (* (logxor h (ldb (byte 64 0) bits)) #x100000001b3)))))
      (dolist (b bodies)
        (multiple-value-bind (x y) (body-get-position b)
          (mix (sb-kernel:double-float-bits x)) (mix (sb-kernel:double-float-bits y)))
        (multiple-value-bind (c s) (body-get-rotation b)
          (mix (ldb (byte 32 0) (sb-kernel:single-float-bits c)))
          (mix (ldb (byte 32 0) (sb-kernel:single-float-bits s))))))
    h))

(defun run (base steps sleep workers width trials)
  (set-simd-width width)
  (let ((best 1d9) (sum 0) (awake 0) (consed 0))
    (dotimes (trial trials)
      (multiple-value-bind (w bodies) (build-pyramid base workers sleep)
        ;; the first step makes the scheduler threads and grows the arrays
        (world-step w (/ 1f0 60f0) 4)
        (let ((c0 (sb-ext:get-bytes-consed)) (t0 (now)))
          (dotimes (s (- steps 1)) (world-step w (/ 1f0 60f0) 4))
          (let ((dt (/ (- (now) t0) (- steps 1))))
            (when (< dt best) (setf best dt)))
          (setf consed (- (sb-ext:get-bytes-consed) c0)))
        (setf sum (checksum bodies) awake (world-get-awake-body-count w))
        (destroy-world w)))
    (format t "~&Lisp base ~d sleep ~a /~d workers ~2d: ~8,1f us/step  checksum ~16,'0x awake ~d consed ~d~%"
            base (if sleep 1 0) width workers (* best 1d6) sum awake consed)
    (finish-output)
    best))

(let* ((args (rest sb-ext:*posix-argv*))
       (base (parse-integer (first args)))
       (steps (parse-integer (second args)))
       (sleep (string= (third args) "1"))
       (workers (mapcar #'parse-integer (cdddr args)))
       (trials (let ((e (sb-posix:getenv "LOOM_TRIALS"))) (if e (parse-integer e) 5))))
  (dolist (width '(8 4))
    (dolist (n workers)
      (with-ieee-arithmetic () (run base steps sleep n width trials)))))
