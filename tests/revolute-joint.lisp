;;;; tests for src/revolute-joint.lisp
;;;;
;;;; The golden driver (%RPW-...) is in tests/prismatic-joint.lisp.

(in-package #:loom-box2d/test)

(%rpw-define-member-io %revolute-load-member %revolute-dump-member
  (revolute-joint-linear-impulse 2)
  (revolute-joint-spring-impulse 1)
  (revolute-joint-motor-impulse 1)
  (revolute-joint-lower-impulse 1)
  (revolute-joint-upper-impulse 1)
  (revolute-joint-hertz 1)
  (revolute-joint-damping-ratio 1)
  (revolute-joint-max-spring-torque 1)
  (revolute-joint-target-angle 1)
  (revolute-joint-max-motor-torque 1)
  (revolute-joint-motor-speed 1)
  (revolute-joint-lower-angle 1)
  (revolute-joint-upper-angle 1)
  (revolute-joint-index-a 1)
  (revolute-joint-index-b 1)
  (revolute-joint-frame-a 4)
  (revolute-joint-frame-b 4)
  (revolute-joint-delta-center 2)
  (revolute-joint-axial-mass 1)
  (revolute-joint-spring-softness 3)
  (revolute-joint-enable-spring 1)
  (revolute-joint-enable-motor 1)
  (revolute-joint-enable-limit 1))

(deftest revolute-joint-golden
  (%rpw-run-golden "revolute-joint" :revolute #'joint-sim-revolute-joint
                   #'%revolute-load-member #'%revolute-dump-member
                   #'prepare-revolute-joint #'warm-start-revolute-joint #'solve-revolute-joint
                   #'get-revolute-joint-force #'get-revolute-joint-torque))

(deftest revolute-joint-no-allocation
  (%rpw-no-allocation "revolute-joint" :revolute #'joint-sim-revolute-joint
                      #'%revolute-load-member
                      #'prepare-revolute-joint #'warm-start-revolute-joint #'solve-revolute-joint))

(defun %revolute-api-def (fields)
  (destructuring-bind (target-angle enable-spring hertz damping-ratio max-spring-torque
                       enable-limit lower-angle upper-angle enable-motor max-motor-torque motor-speed)
      fields
    (let ((def (default-revolute-joint-def)))
      (setf (revolute-joint-def-target-angle def) target-angle
            (revolute-joint-def-enable-spring def) enable-spring
            (revolute-joint-def-hertz def) hertz
            (revolute-joint-def-damping-ratio def) damping-ratio
            (revolute-joint-def-max-spring-torque def) max-spring-torque
            (revolute-joint-def-enable-limit def) enable-limit
            (revolute-joint-def-lower-angle def) lower-angle
            (revolute-joint-def-upper-angle def) upper-angle
            (revolute-joint-def-enable-motor def) enable-motor
            (revolute-joint-def-max-motor-torque def) max-motor-torque
            (revolute-joint-def-motor-speed def) motor-speed)
      def)))

(deftest revolute-joint-api-golden
  (%rpw-api-replay 'revolute-joint-api-golden "revolute-joint-api" 'create-revolute-joint
                   #'%revolute-api-def))
