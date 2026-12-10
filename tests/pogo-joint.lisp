;;;; tests for src/pogo-joint.lisp (golden driver: tests/distance-joint.lisp)

(in-package #:loom-box2d/test)

(%jb-define-member pogo pogo-joint
  (normal :v2) (rest-length :f) (hertz :f) (damping-ratio :f)
  (max-tension-force :f) (max-compression-force :f) (impulse :f)
  (index-a :i) (index-b :i) (frame-a :xf) (frame-b :xf) (delta-center :v2)
  (linear-mass :f) (velocity :f))

(defparameter *jb-pogo-fns*
  (%jb-joint-fns :member #'joint-sim-pogo-joint
                 :prepare #'prepare-pogo-joint
                 :warm-start #'warm-start-pogo-joint
                 :solve #'solve-pogo-joint
                 :force #'get-pogo-joint-force
                 :load #'%jb-load-pogo
                 :dump #'%jb-dump-pogo))

(deftest pogo-joint-solver-golden
  (is (< 50 (%jb-run-joint-golden "pogo-joint" *jb-pogo-fns*))))

(deftest pogo-joint-solver-no-allocation
  (%jb-no-allocation "pogo-joint" *jb-pogo-fns* "l0-f3-w1"))

(deftest pogo-joint-api-golden
  (%jb-run-api-golden :pogo (quote pogo-joint-api-golden)))
