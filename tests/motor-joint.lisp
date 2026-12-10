;;;; tests for src/motor-joint.lisp (golden driver: tests/distance-joint.lisp)

(in-package #:loom-box2d/test)

(%jb-define-member motor motor-joint
  (linear-velocity :v2) (max-velocity-force :f) (angular-velocity :f) (max-velocity-torque :f)
  (linear-hertz :f) (linear-damping-ratio :f) (max-spring-force :f)
  (angular-hertz :f) (angular-damping-ratio :f) (max-spring-torque :f)
  (linear-velocity-impulse :v2) (angular-velocity-impulse :f)
  (linear-spring-impulse :v2) (angular-spring-impulse :f)
  (linear-spring :soft) (angular-spring :soft)
  (index-a :i) (index-b :i) (frame-a :xf) (frame-b :xf) (delta-center :v2)
  (linear-mass :m22) (angular-mass :f))

(defparameter *jb-motor-fns*
  (%jb-joint-fns :member #'joint-sim-motor-joint
                 :prepare #'prepare-motor-joint
                 :warm-start #'warm-start-motor-joint
                 ;; b2SolveMotorJoint has no useBias
                 :solve (lambda (base context use-bias)
                          (declare (ignore use-bias))
                          (solve-motor-joint base context))
                 :force #'get-motor-joint-force
                 :torque #'get-motor-joint-torque
                 :load #'%jb-load-motor
                 :dump #'%jb-dump-motor))

(deftest motor-joint-solver-golden
  (is (< 100 (%jb-run-joint-golden "motor-joint" *jb-motor-fns*))))

(deftest motor-joint-solver-no-allocation
  (%jb-no-allocation "motor-joint" *jb-motor-fns* "f63-l0-w1"))

(deftest motor-joint-api-golden
  (%jb-run-api-golden :motor (quote motor-joint-api-golden)))
