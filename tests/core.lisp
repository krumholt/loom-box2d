;;;; tests for src/core.lisp and src/collision-types.lisp

(in-package #:loom-box2d/test)

(deftest constants
  (is= 0.005f0 (linear-slop))
  (is= 0.02f0 (speculative-distance))
  (is= 1f8 (huge)))

(deftest struct-composites
  (let ((c (make-circle :radius 2f0)) (p (make-polygon)))
    (setf (circle-center c) (v2 1f0 2f0))
    (is= (values 1f0 2f0) (circle-center c))
    (setf (v2-aref (polygon-vertices p) 3) (v2+ (circle-center c) (v2 1f0 1f0)))
    (is= (values 2f0 3f0) (v2-aref (polygon-vertices p) 3))
    (is (= 16 (length (polygon-normals p))))
    (is (eq :unknown (toi-output-state (make-toi-output))))))
