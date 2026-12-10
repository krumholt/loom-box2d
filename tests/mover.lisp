;;;; tests for src/mover.lisp (golden: tests/golden/mover.c)

(in-package #:loom-box2d/test)

(defun mover-planes (forms)
  "A simple-vector of COLLISION-PLANE from golden (nx ny offset limit push clip) lists."
  (coerce (loop for (nx ny offset limit push clip) in forms
                collect (let ((p (make-collision-plane)))
                          (setf (collision-plane-plane p) (values nx ny offset)
                                (collision-plane-push-limit p) limit
                                (collision-plane-push p) push
                                (collision-plane-clip-velocity p) clip)
                          p))
          'simple-vector))

(deftest mover-golden
  (let ((solves 0) (clips 0))
    (dolist (form (read-golden "mover"))
      (ecase (first form)
        (:solve
         (destructuring-bind (target planes result pushes) (rest form)
           (let ((p (mover-planes planes)))
             (is-gold result (multiple-value-list
                              (solve-planes (values (first target) (second target)) p (length p))))
             (is-gold pushes (map 'list #'collision-plane-push p))
             (incf solves))))
        (:clip
         (destructuring-bind (v planes result) (rest form)
           (let ((p (mover-planes planes)))
             (is-gold result (multiple-value-list
                              (clip-vector (values (first v) (second v)) p (length p))))
             (incf clips))))))
    (is (> solves 300))
    (is (= solves clips))))

(defun %mover-plane (nx ny limit)
  (let ((p (make-collision-plane)))
    (setf (collision-plane-plane p) (values nx ny 0f0)
          (collision-plane-push-limit p) limit
          (collision-plane-clip-velocity p) t)
    p))

(deftest mover-box2d-tests
  ;; box2d test/test_mover.c
  (let ((eps 1.1920929f-7) (slop (linear-slop)))
    ;; NoPlanesTest
    (is= (values 0.5f0 -0.25f0 0) (solve-planes (values 0.5f0 -0.25f0) (vector) 0))
    ;; SolvePlaneTest
    (let ((plane (%mover-plane 0f0 1f0 most-positive-single-float)))
      (multiple-value-bind (dx dy) (solve-planes (values 0f0 -1f0) (vector plane) 1)
        (is (<= dy 0f0))
        (is (> dy (* -10f0 slop)))
        (is (= dx 0f0))
        (is (> (collision-plane-push plane) 0f0))))
    ;; PushLimitTest
    (let ((plane (%mover-plane 0f0 1f0 0.1f0)))
      (multiple-value-bind (dx dy) (solve-planes (values 0f0 -1f0) (vector plane) 1)
        (declare (ignore dx))
        (is (< (abs (- (collision-plane-push plane) 0.1f0)) eps))
        (is (< (abs (+ dy 0.9f0)) eps))))
    ;; CornerTest, WedgeTest
    (dolist (normals '(((0f0 1f0) (1f0 0f0)) ((0f0 1f0) (0.8f0 0.6f0))))
      (let ((planes (map 'vector (lambda (n) (%mover-plane (first n) (second n) most-positive-single-float))
                         normals)))
        (multiple-value-bind (dx dy) (solve-planes (values -1f0 -1f0) planes 2)
          (loop for p across planes
                do (let ((separation (plane-separation (collision-plane-plane p) (values dx dy))))
                     (is (< (abs (+ separation slop)) slop)))))))
    ;; ClipVectorTest
    (let* ((plane (%mover-plane 0f0 1f0 most-positive-single-float))
           (planes (vector plane)))
      (setf (collision-plane-push plane) 0.5f0)
      (multiple-value-bind (x y) (clip-vector (values 1f0 -1f0) planes 1)
        (is (< (abs (- x 1f0)) eps))
        (is (< (abs y) eps)))
      (multiple-value-bind (x y) (clip-vector (values 1f0 1f0) planes 1)
        (is (< (abs (- x 1f0)) eps))
        (is (< (abs (- y 1f0)) eps)))
      (setf (collision-plane-clip-velocity plane) nil)
      (is (< (abs (+ (nth-value 1 (clip-vector (values 1f0 -1f0) planes 1)) 1f0)) eps))
      (setf (collision-plane-clip-velocity plane) t
            (collision-plane-push plane) 0f0)
      (is (< (abs (+ (nth-value 1 (clip-vector (values 1f0 -1f0) planes 1)) 1f0)) eps)))))

(deftest mover-no-allocation
  (let ((planes (vector (%mover-plane 0f0 1f0 most-positive-single-float)
                        (%mover-plane 0.8f0 0.6f0 most-positive-single-float))))
    (solve-planes (values -1f0 -1f0) planes 2)
    (let ((before (sb-ext:get-bytes-consed)))
      (dotimes (i 100)
        (solve-planes (values -1f0 -1f0) planes 2)
        (clip-vector (values 1f0 -1f0) planes 2))
      (is (= before (sb-ext:get-bytes-consed))))))
