;;;; hello.lisp -- a ball and a box fall onto the ground.
;;;;
;;;;   sbcl --non-interactive --load examples/hello.lisp
;;;;
;;;; Names follow box2d mechanically (b2CreateBody -> b2:create-body), so
;;;; box2d's own documentation applies. Vectors are multiple values, not objects.

(require :asdf)
(let ((here (make-pathname :name nil :type nil :defaults *load-truename*)))
  (push (merge-pathnames "../" here) asdf:*central-registry*)
  (push (merge-pathnames "../../loom-math/" here) asdf:*central-registry*))
(asdf:load-system :loom-box2d)

(let* ((world-def (b2:default-world-def))
       (world (progn (setf (b2:world-def-gravity world-def) (values 0f0 -10f0))
                     (b2:create-world world-def)))
       (shape-def (b2:default-shape-def)))
  ;; Ground: a static body (the default type) with a 100 x 2 m box.
  (let ((def (b2:default-body-def)))
    (setf (b2:body-def-position def) (values 0d0 -1d0))  ; world positions are doubles
    (b2:create-polygon-shape (b2:create-body world def) shape-def
                             (b2:make-box 50f0 1f0 (b2:make-polygon))))
  ;; Two dynamic bodies. MAKE-BOX takes half extents.
  (flet ((dynamic-body (x y)
           (let ((def (b2:default-body-def)))
             (setf (b2:body-def-type def) b2:+dynamic-body+
                   (b2:body-def-position def) (values x y))
             (b2:create-body world def))))
    (let ((box (dynamic-body 0d0 4d0))
          (ball (dynamic-body 0.2d0 8d0))
          (circle (b2:make-circle)))
      (setf (b2:surface-material-restitution (b2:shape-def-material shape-def)) 0.5f0
            (b2:circle-radius circle) 0.5f0)
      (b2:create-polygon-shape box shape-def (b2:make-box 0.5f0 0.5f0 (b2:make-polygon)))
      (b2:create-circle-shape ball shape-def circle)
      ;; Step at 60 Hz with 4 sub-steps; print once per simulated half second.
      (dotimes (step 180)
        (b2:world-step world (/ 1f0 60f0) 4)
        (when (zerop (mod (1+ step) 30))
          (multiple-value-bind (bx by) (b2:body-get-position box)
            (multiple-value-bind (cx cy) (b2:body-get-position ball)
              (format t "t=~,1fs  box (~,2f, ~,2f)  ball (~,2f, ~,2f)~%"
                      (/ (1+ step) 60.0) bx by cx cy)))))))
  (b2:destroy-world world))
