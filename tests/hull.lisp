;;;; tests for src/hull.lisp (helpers in tests/geometry.lisp)

(in-package #:loom-box2d/test)

(deftest hull-golden
  (with-ieee-arithmetic ()
    (let ((hull (make-hull))
          (kinds (make-hash-table)))
      (dolist (form (read-golden "hull"))
        (setf (gethash (first form) kinds) t)
        (ecase (first form)
          (:compute-hull
           (destructuring-bind (count points expected valid) (rest form)
             ;; start from garbage: every field must be written
             (fill (hull-points hull) 5f0)
             (setf (hull-count hull) 5)
             (compute-hull (float-array points) count hull)
             (is-list= expected (hull-list hull))
             (is= valid (validate-hull hull))))
          (:validate-hull
           (destructuring-bind (h valid) (rest form)
             (is= valid (validate-hull (hull-from-list h hull)))))))
      (is (= 2 (hash-table-count kinds))))))

(deftest hull-basics
  (with-ieee-arithmetic ()
    (let ((hull (make-hull)))
      ;; a square with an interior point and an edge midpoint: 4 corners, CCW
      (compute-hull (float-array '(0f0 0f0 1f0 0f0 1f0 1f0 0f0 1f0 0.5f0 0.5f0 0.5f0 0f0)) 6 hull)
      (is= 4 (hull-count hull))
      (is (validate-hull hull))
      ;; too few, too many, collinear, coincident
      (is= 0 (hull-count (compute-hull (float-array '(0f0 0f0 1f0 0f0)) 2 hull)))
      (is= 0 (hull-count (compute-hull (float-array (loop repeat 18 collect 1f0)) 9 hull)))
      (is= 0 (hull-count (compute-hull (float-array '(0f0 0f0 1f0 1f0 2f0 2f0 3f0 3f0)) 4 hull)))
      (is= 0 (hull-count (compute-hull (float-array '(1f0 1f0 1f0 1f0 1f0 1.001f0)) 3 hull)))
      (is (not (validate-hull hull)))
      ;; a clockwise triangle is not a valid hull
      (is (not (validate-hull (hull-from-list '(3 0f0 0f0 0f0 1f0 1f0 0f0)))))
      (is (validate-hull (hull-from-list '(3 0f0 0f0 1f0 0f0 0f0 1f0)))))))
