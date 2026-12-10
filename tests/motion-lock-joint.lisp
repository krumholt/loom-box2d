;;;; tests for src/motion-lock-joint.lisp (golden driver: tests/distance-joint.lisp)

(in-package #:loom-box2d/test)

(%jb-define-member motion-lock motion-lock-joint
  (linear-impulse :v2) (index-a :i) (index-b :i) (frame-a :xf) (frame-b :xf)
  (separation :v2) (lock-linear :bits2) (diagonal :b))

(defparameter *jb-motion-lock-fns*
  (%jb-joint-fns :member #'joint-sim-motion-lock-joint
                 :prepare #'prepare-motion-lock-joint
                 :warm-start #'warm-start-motion-lock-joint
                 :solve #'solve-motion-lock-joint
                 :force #'get-motion-lock-joint-force
                 :load #'%jb-load-motion-lock
                 :dump #'%jb-dump-motion-lock))

(deftest motion-lock-joint-solver-golden
  (is (< 50 (%jb-run-joint-golden "motion-lock-joint" *jb-motion-lock-fns*))))

(deftest motion-lock-joint-solver-no-allocation
  (%jb-no-allocation "motion-lock-joint" *jb-motion-lock-fns* "l0-k3-v0")
  (%jb-no-allocation "motion-lock-joint" *jb-motion-lock-fns* "l2-k1-v2"))

(deftest motion-lock-joint-api-golden
  (%jb-run-api-golden :motion-lock (quote motion-lock-joint-api-golden)))
