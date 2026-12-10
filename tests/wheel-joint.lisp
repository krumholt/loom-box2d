;;;; tests for src/wheel-joint.lisp
;;;;
;;;; The golden driver (%RPW-...) is in tests/prismatic-joint.lisp.

(in-package #:loom-box2d/test)

(%rpw-define-member-io %wheel-load-member %wheel-dump-member
  (wheel-joint-perp-impulse 1)
  (wheel-joint-motor-impulse 1)
  (wheel-joint-spring-impulse 1)
  (wheel-joint-lower-impulse 1)
  (wheel-joint-upper-impulse 1)
  (wheel-joint-max-motor-torque 1)
  (wheel-joint-motor-speed 1)
  (wheel-joint-lower-translation 1)
  (wheel-joint-upper-translation 1)
  (wheel-joint-hertz 1)
  (wheel-joint-damping-ratio 1)
  (wheel-joint-index-a 1)
  (wheel-joint-index-b 1)
  (wheel-joint-frame-a 4)
  (wheel-joint-frame-b 4)
  (wheel-joint-delta-center 2)
  (wheel-joint-perp-mass 1)
  (wheel-joint-motor-mass 1)
  (wheel-joint-axial-mass 1)
  (wheel-joint-spring-softness 3)
  (wheel-joint-enable-spring 1)
  (wheel-joint-enable-motor 1)
  (wheel-joint-enable-limit 1))

(deftest wheel-joint-golden
  (%rpw-run-golden "wheel-joint" :wheel #'joint-sim-wheel-joint
                   #'%wheel-load-member #'%wheel-dump-member
                   #'prepare-wheel-joint #'warm-start-wheel-joint #'solve-wheel-joint
                   #'get-wheel-joint-force #'get-wheel-joint-torque))

(deftest wheel-joint-no-allocation
  (%rpw-no-allocation "wheel-joint" :wheel #'joint-sim-wheel-joint
                      #'%wheel-load-member
                      #'prepare-wheel-joint #'warm-start-wheel-joint #'solve-wheel-joint))

(defun %wheel-api-def (fields)
  (destructuring-bind (enable-spring hertz damping-ratio enable-limit lower-translation
                       upper-translation enable-motor max-motor-torque motor-speed)
      fields
    (let ((def (default-wheel-joint-def)))
      (setf (wheel-joint-def-enable-spring def) enable-spring
            (wheel-joint-def-hertz def) hertz
            (wheel-joint-def-damping-ratio def) damping-ratio
            (wheel-joint-def-enable-limit def) enable-limit
            (wheel-joint-def-lower-translation def) lower-translation
            (wheel-joint-def-upper-translation def) upper-translation
            (wheel-joint-def-enable-motor def) enable-motor
            (wheel-joint-def-max-motor-torque def) max-motor-torque
            (wheel-joint-def-motor-speed def) motor-speed)
      def)))

(deftest wheel-joint-api-golden
  (%rpw-api-replay 'wheel-joint-api-golden "wheel-joint-api" 'create-wheel-joint
                   #'%wheel-api-def))
