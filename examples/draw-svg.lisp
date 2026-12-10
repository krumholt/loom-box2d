;;;; draw-svg.lisp -- step a small scene and write one SVG picture of it through
;;;; the debug-draw callbacks (b2:world-draw), no renderer needed.
;;;;
;;;;   sbcl --non-interactive --load examples/draw-svg.lisp [out.svg]
;;;;
;;;; Writes loom-box2d.svg in the system temp directory unless a path is given.
;;;; World positions reach the callbacks in the array POS (doubles: x1 y1 x2 y2).

(require :asdf)
(let ((here (make-pathname :name nil :type nil :defaults *load-truename*)))
  (push (merge-pathnames "../" here) asdf:*central-registry*)
  (push (merge-pathnames "../../loom-math/" here) asdf:*central-registry*))
(asdf:load-system :loom-box2d)

(defun svg-scene ()
  "A ground box, a pendulum on a revolute joint and a pile of shapes."
  (let ((world (b2:create-world (b2:default-world-def)))
        (shape-def (b2:default-shape-def)))
    (flet ((body (type x y)
             (let ((def (b2:default-body-def)))
               (setf (b2:body-def-type def) type (b2:body-def-position def) (values x y))
               (b2:create-body world def))))
      (let ((ground (body b2:+static-body+ 0d0 -1d0)))
        (b2:create-polygon-shape ground shape-def (b2:make-box 8f0 1f0 (b2:make-polygon)))
        (dotimes (i 4)
          (let ((circle (b2:make-circle)) (capsule (b2:make-capsule)))
            (setf (b2:circle-radius circle) 0.4f0
                  (b2:capsule-center1 capsule) (values -0.4f0 0f0)
                  (b2:capsule-center2 capsule) (values 0.4f0 0f0)
                  (b2:capsule-radius capsule) 0.2f0)
            (b2:create-polygon-shape (body b2:+dynamic-body+ (- i 2d0) (+ 1d0 i)) shape-def
                                     (b2:make-rounded-box 0.4f0 0.3f0 0.05f0 (b2:make-polygon)))
            (b2:create-circle-shape (body b2:+dynamic-body+ (- i 1.5d0) (+ 5d0 i)) shape-def circle)
            (b2:create-capsule-shape (body b2:+dynamic-body+ (- i 1.8d0) (+ 9d0 i)) shape-def capsule)))
        (let ((bob (body b2:+dynamic-body+ 6d0 6d0))
              (def (b2:default-revolute-joint-def)))
          (b2:create-polygon-shape bob shape-def (b2:make-box 0.5f0 0.5f0 (b2:make-polygon)))
          (setf (b2:joint-def-body-id-a def) ground
                (b2:joint-def-body-id-b def) bob
                (b2:joint-def-local-frame-a def) (values 4f0 7f0 1f0 0f0)
                (b2:joint-def-local-frame-b def) (values -2f0 0f0 1f0 0f0))
          (b2:create-revolute-joint world def))))
    world))

(defun write-svg (world path)
  (let ((out (make-string-output-stream)))
    (flet ((color (c) (format nil "#~6,'0x" c))
           (local (pos c s x y)          ; a point local to the transform POS, C, S
             (values (+ (aref pos 0) (- (* c x) (* s y))) (+ (aref pos 1) (+ (* s x) (* c y))))))
      (let ((draw (b2:default-debug-draw)))
        (setf (b2:debug-draw-draw-joints draw) t
              (b2:debug-draw-draw-solid-polygon-fcn draw)
              (lambda (pos c s vertices count radius color)
                (format out "<polygon points=\"~{~,3f,~,3f ~}\" fill=\"~a\" fill-opacity=\"0.5\" stroke=\"~:*~a\" ~
                             stroke-width=\"~,3f\" stroke-linejoin=\"round\"/>~%"
                        (loop for i below count
                              append (multiple-value-list
                                      (local pos c s (aref vertices (* 2 i)) (aref vertices (1+ (* 2 i))))))
                        (color color) (max 0.02 (* 2 radius))))
              (b2:debug-draw-draw-solid-circle-fcn draw)
              (lambda (pos c s cx cy radius color)
                (multiple-value-bind (x y) (local pos c s cx cy)
                  (format out "<circle cx=\"~,3f\" cy=\"~,3f\" r=\"~,3f\" fill=\"~a\" fill-opacity=\"0.5\" ~
                               stroke=\"~:*~a\" stroke-width=\"0.02\"/>~%" x y radius (color color))))
              (b2:debug-draw-draw-solid-capsule-fcn draw)
              (lambda (pos radius color)
                (format out "<line x1=\"~,3f\" y1=\"~,3f\" x2=\"~,3f\" y2=\"~,3f\" stroke=\"~a\" ~
                             stroke-opacity=\"0.6\" stroke-width=\"~,3f\" stroke-linecap=\"round\"/>~%"
                        (aref pos 0) (aref pos 1) (aref pos 2) (aref pos 3) (color color) (* 2 radius)))
              (b2:debug-draw-draw-line-fcn draw)
              (lambda (pos color)
                (format out "<line x1=\"~,3f\" y1=\"~,3f\" x2=\"~,3f\" y2=\"~,3f\" stroke=\"~a\" ~
                             stroke-width=\"0.03\"/>~%"
                        (aref pos 0) (aref pos 1) (aref pos 2) (aref pos 3) (color color)))
              (b2:debug-draw-draw-circle-fcn draw)
              (lambda (pos radius color)
                (format out "<circle cx=\"~,3f\" cy=\"~,3f\" r=\"~,3f\" fill=\"none\" stroke=\"~a\" ~
                             stroke-width=\"0.03\"/>~%" (aref pos 0) (aref pos 1) radius (color color)))
              (b2:debug-draw-draw-point-fcn draw)
              (lambda (pos size color)
                (format out "<circle cx=\"~,3f\" cy=\"~,3f\" r=\"~,3f\" fill=\"~a\"/>~%"
                        (aref pos 0) (aref pos 1) (* 0.01 size) (color color))))
        (b2:world-draw world draw)))
    ;; y up in the world, y down in SVG: flip the group
    (with-open-file (svg path :direction :output :if-exists :supersede)
      (format svg "<svg xmlns=\"http://www.w3.org/2000/svg\" viewBox=\"-9 -9 18 11\" width=\"900\" ~
                   height=\"550\">~%<rect x=\"-9\" y=\"-9\" width=\"18\" height=\"11\" fill=\"#202020\"/>~%~
                   <g transform=\"scale(1,-1)\">~%~a</g>~%</svg>~%"
              (get-output-stream-string out)))
    path))

(let* ((path (or (second sb-ext:*posix-argv*)   ; SBCL leaves only non-option arguments
                 (merge-pathnames "loom-box2d.svg" (uiop:temporary-directory))))
       (world (svg-scene)))
  (dotimes (i 90) (b2:world-step world (/ 1f0 60f0) 4))
  (format t "wrote ~a~%" (write-svg world path))
  (b2:destroy-world world))
