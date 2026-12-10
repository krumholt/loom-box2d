;;;; sbcl --non-interactive --load tests/run-debug.lisp
;;;; The suite with box2d's assertions and validators compiled in
;;;; (:LOOM-BOX2D-DEBUG: B2-ASSERT, B2-VALIDATE, the #if B2_ENABLE_VALIDATION
;;;; world validators). Recompiles everything; expects loom-math next to this
;;;; repository, as tests/run.lisp.
(push :loom-box2d-debug *features*)
(load (merge-pathnames "run.lisp" *load-truename*))
