;;;; tests for src/mover-joint.lisp (golden driver: tests/distance-joint.lisp)

(in-package #:loom-box2d/test)

(%jb-define-member mover mover-joint
  (linear-velocity :v2) (max-velocity-force :v2) (linear-velocity-impulse :v2)
  (index-a :i) (index-b :i) (frame-a :xf) (frame-b :xf) (linear-mass :f))

(defparameter *jb-mover-fns*
  (%jb-joint-fns :member #'joint-sim-mover-joint
                 :prepare #'prepare-mover-joint
                 :warm-start #'warm-start-mover-joint
                 ;; b2SolveMoverJoint has no useBias
                 :solve (lambda (base context use-bias)
                          (declare (ignore use-bias))
                          (solve-mover-joint base context))
                 :force #'get-mover-joint-force
                 :load #'%jb-load-mover
                 :dump #'%jb-dump-mover))

(deftest mover-joint-solver-golden
  (is (< 50 (%jb-run-joint-golden "mover-joint" *jb-mover-fns*))))

(deftest mover-joint-solver-no-allocation
  (%jb-no-allocation "mover-joint" *jb-mover-fns* "l0-f3-w1"))

(deftest mover-joint-api-golden
  (%jb-run-api-golden :mover (quote mover-joint-api-golden)))
