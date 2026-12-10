;;;; sbcl --non-interactive --load tests/run.lisp
;;;; Expects loom-math checked out next to this repository (../loom-math).
(require :asdf)
(let ((here (make-pathname :name nil :type nil :defaults *load-truename*)))
  (push (merge-pathnames "../" here) asdf:*central-registry*)
  (push (merge-pathnames "../../loom-math/" here) asdf:*central-registry*))
(handler-bind ((warning (lambda (w)
                          (unless (typep w 'style-warning)
                            (format t "~&WARNING while building: ~a~%" w)))))
  (asdf:load-system :loom-box2d/test :force '(:loom-box2d :loom-box2d/test)))
(loom-box2d/test:run-and-exit)
