;;;; tests for src/weld-joint.lisp (golden driver: tests/distance-joint.lisp)

(in-package #:loom-box2d/test)

(%jb-define-member weld weld-joint
  (linear-hertz :f) (linear-damping-ratio :f) (angular-hertz :f) (angular-damping-ratio :f)
  (linear-spring :soft) (angular-spring :soft) (linear-impulse :v2) (angular-impulse :f)
  (index-a :i) (index-b :i) (frame-a :xf) (frame-b :xf) (delta-center :v2) (axial-mass :f))

(defparameter *jb-weld-fns*
  (%jb-joint-fns :member #'joint-sim-weld-joint
                 :prepare #'prepare-weld-joint
                 :warm-start #'warm-start-weld-joint
                 :solve #'solve-weld-joint
                 :force #'get-weld-joint-force
                 :torque #'get-weld-joint-torque
                 :load #'%jb-load-weld
                 :dump #'%jb-dump-weld))

(deftest weld-joint-solver-golden
  (is (< 50 (%jb-run-joint-golden "weld-joint" *jb-weld-fns*))))

(deftest weld-joint-solver-no-allocation
  (%jb-no-allocation "weld-joint" *jb-weld-fns* "l0-f3-w1"))

(deftest weld-joint-api-golden
  (%jb-run-api-golden :weld (quote weld-joint-api-golden)))
