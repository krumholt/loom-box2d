;;;; tests for src/debug-draw.lisp (golden: tests/golden/debug-draw.c)
;;;;
;;;; debug-draw.c builds three scenes (every shape type and body state; every
;;;; joint type, near the origin and far from it), steps them and draws them
;;;; with 21 b2DebugDraw configurations, printing every callback call with the
;;;; bit patterns of its arguments. This file builds the same scenes line by
;;;; line, records the same calls and compares them, in order, bit for bit.

(in-package #:loom-box2d/test)

;;; ------------------------------------------------------------ recording

(defun dd-f32 (x) (ldb (byte 32 0) (sb-kernel:single-float-bits x)))
(defun dd-f64 (x)
  (logior (ash (ldb (byte 32 0) (sb-kernel:double-float-high-bits x)) 32)
          (sb-kernel:double-float-low-bits x)))

(defun dd-verts (vertices count)
  (loop for i below (* 2 count) collect (dd-f32 (aref vertices i))))

(defun dd-recording-draw (calls)
  "A DEFAULT-DEBUG-DRAW whose callbacks push golden-format call forms onto
the cons CALLS."
  (let ((d (default-debug-draw)))
    (macrolet ((rec (&rest parts) `(push (list ,@parts) (car calls))))
      (setf (debug-draw-draw-polygon-fcn d)
            (lambda (pos c s vertices count color)
              (rec :polygon (dd-f64 (aref pos 0)) (dd-f64 (aref pos 1)) (dd-f32 c) (dd-f32 s)
                   (dd-verts vertices count) count color))
            (debug-draw-draw-solid-polygon-fcn d)
            (lambda (pos c s vertices count radius color)
              (rec :solid-polygon (dd-f64 (aref pos 0)) (dd-f64 (aref pos 1)) (dd-f32 c) (dd-f32 s)
                   (dd-verts vertices count) count (dd-f32 radius) color))
            (debug-draw-draw-circle-fcn d)
            (lambda (pos radius color)
              (rec :circle (dd-f64 (aref pos 0)) (dd-f64 (aref pos 1)) (dd-f32 radius) color))
            (debug-draw-draw-solid-circle-fcn d)
            (lambda (pos c s cx cy radius color)
              (rec :solid-circle (dd-f64 (aref pos 0)) (dd-f64 (aref pos 1)) (dd-f32 c) (dd-f32 s)
                   (dd-f32 cx) (dd-f32 cy) (dd-f32 radius) color))
            (debug-draw-draw-solid-capsule-fcn d)
            (lambda (pos radius color)
              (rec :capsule (dd-f64 (aref pos 0)) (dd-f64 (aref pos 1)) (dd-f64 (aref pos 2))
                   (dd-f64 (aref pos 3)) (dd-f32 radius) color))
            (debug-draw-draw-line-fcn d)
            (lambda (pos color)
              (rec :line (dd-f64 (aref pos 0)) (dd-f64 (aref pos 1)) (dd-f64 (aref pos 2))
                   (dd-f64 (aref pos 3)) color))
            (debug-draw-draw-transform-fcn d)
            (lambda (pos c s)
              (rec :transform (dd-f64 (aref pos 0)) (dd-f64 (aref pos 1)) (dd-f32 c) (dd-f32 s)))
            (debug-draw-draw-point-fcn d)
            (lambda (pos size color)
              (rec :point (dd-f64 (aref pos 0)) (dd-f64 (aref pos 1)) (dd-f32 size) color))
            (debug-draw-draw-string-fcn d)
            (lambda (pos string color)
              (rec :string (dd-f64 (aref pos 0)) (dd-f64 (aref pos 1)) (coerce string 'simple-string) color))
            (debug-draw-draw-bounds-fcn d)
            (lambda (lx ly ux uy color)
              (rec :bounds (dd-f32 lx) (dd-f32 ly) (dd-f32 ux) (dd-f32 uy) color))))
    d))

(defconstant +dd-config-count+ 21)

(defun dd-configure (d config)
  "make_draw of debug-draw.c: set the flags of configuration CONFIG on D."
  (macrolet ((on (&rest flags)
               `(setf ,@(loop for f in flags
                              append `((,(intern (format nil "DEBUG-DRAW-DRAW-~a" f) '#:loom-box2d/internal) d) t)))))
    (case config
      (0)
      (1 (setf (debug-draw-draw-shapes d) nil))
      (2 (on contacts))
      (3 (on contacts anchor-a))
      (4 (on chain-normals))
      (5 (on joints))
      (6 (on joints joint-extras))
      (7 (on bounds))
      (8 (on mass))
      (9 (on body-names))
      (10 (on graph-colors contacts joints))
      (11 (on contacts contact-features))
      (12 (on contacts contact-normals))
      (13 (on contacts contact-forces) (setf (debug-draw-force-scale d) 0.01f0))
      (14 (on contacts friction-forces) (setf (debug-draw-force-scale d) 0.01f0))
      (15 (on contacts contact-normals contact-forces friction-forces))
      (16 (on islands))
      ((17 18)
       (on contacts anchor-a chain-normals joints joint-extras bounds mass body-names graph-colors
           contact-features contact-normals contact-forces friction-forces islands)
       (setf (debug-draw-joint-scale d) 2.0f0 (debug-draw-force-scale d) 0.5f0)
       (when (= config 18)
         (setf (debug-draw-drawing-bounds d) (values -3.0f0 -1.0f0 5.0f0 4.0f0))))
      (19 (setf (debug-draw-drawing-bounds d) (values 100.0f0 100.0f0 101.0f0 101.0f0)))
      (20 (setf (debug-draw-drawing-bounds d) (values 0.25f0 0.25f0 0.25f0 0.25f0))))
    d))

(defun dd-skip-p (scene config)
  "box2d asserts in b2GetJointConstraintTorque for mover and pogo joints, so
the joint-extras configurations of the joint scenes only run without
assertions (the golden comes from an NDEBUG build)."
  (and (debug-build-p) (string/= scene "bodies") (member config '(6 17 18))))

;;; ------------------------------------------------------------ building (mirrors debug-draw.c)

(defun dd-body (w type x y angle &key (vx 0f0) (vy 0f0) (av 0f0) name (awake t) (enabled t) bullet)
  (let ((def (default-body-def)))
    (setf (body-def-type def) type
          (body-def-position def) (values x y)
          (body-def-rotation def) (with-arithmetic (:f32) (make-rot angle))
          (body-def-linear-velocity def) (values vx vy)
          (body-def-angular-velocity def) av
          (body-def-name def) name
          (body-def-is-awake def) awake
          (body-def-is-enabled def) enabled
          (body-def-is-bullet def) bullet)
    (create-body w def)))

(defun dd-box (b hx hy density)
  (let ((sd (default-shape-def)))
    (setf (shape-def-density sd) density)
    (create-polygon-shape b sd (make-box hx hy (make-polygon)))))

(defun dd-circle (b cx cy r density color sensor)
  (let ((sd (default-shape-def)) (c (make-circle)))
    (setf (shape-def-density sd) density
          (surface-material-custom-color (shape-def-material sd)) color
          (shape-def-is-sensor sd) sensor
          (shape-def-enable-sensor-events sd) sensor
          (circle-center c) (values cx cy)
          (circle-radius c) r)
    (create-circle-shape b sd c)))

(defun dd-capsule (b x1 y1 x2 y2 r)
  (let ((c (make-capsule)))
    (setf (capsule-center1 c) (values x1 y1) (capsule-center2 c) (values x2 y2) (capsule-radius c) r)
    (create-capsule-shape b (default-shape-def) c)))

(defun dd-rounded-box (b hx hy r)
  (create-polygon-shape b (default-shape-def) (make-rounded-box hx hy r (make-polygon))))

(defun dd-offset-box (b hx hy cx cy angle)
  (create-polygon-shape b (default-shape-def)
                        (with-arithmetic (:f32)
                          (make-offset-box hx hy (v2 cx cy) (make-rot angle) (make-polygon)))))

(defun dd-segment (b x1 y1 x2 y2)
  (let ((s (make-segment)))
    (setf (segment-point1 s) (values x1 y1) (segment-point2 s) (values x2 y2))
    (create-segment-shape b (default-shape-def) s)))

(defun dd-chain (b xy loop gx1 gy1 gx2 gy2)
  (let ((cd (default-chain-def)))
    (setf (chain-def-points cd) (coerce xy '(simple-array single-float (*)))
          (chain-def-ghost1 cd) (values gx1 gy1)
          (chain-def-ghost2 cd) (values gx2 gy2)
          (chain-def-point-count cd) (/ (length xy) 2)
          (chain-def-is-loop cd) loop)
    (create-chain b cd)))

(defun dd-frames (def a b ax ay aangle bx by)
  (setf (joint-def-body-id-a def) a
        (joint-def-body-id-b def) b
        (joint-def-local-frame-a def) (with-arithmetic (:f32) (make-xf (v2 ax ay) (make-rot aangle)))
        (joint-def-local-frame-b def) (values bx by 1f0 0f0))
  def)

(defun dd-draw-into (scene w step config forms)
  "draw() of debug-draw.c: push (:draw SCENE STEP CONFIG . calls) onto the cons FORMS."
  (unless (dd-skip-p scene config)
    (let ((calls (list nil)))
      (world-draw w (dd-configure (dd-recording-draw calls) config))
      (push (list* :draw scene step config (reverse (car calls))) (car forms)))))

(defun dd-run-steps (scene w steps forms)
  (loop for step from 1 to steps
        do (world-step w (/ 1.0f0 60.0f0) 4)
           (dd-draw-into scene w step 0 forms)
           (when (or (= step 1) (= step steps))
             (loop for k from 1 below +dd-config-count+ do (dd-draw-into scene w step k forms)))))

(defun dd-build-bodies ()
  (let* ((w (create-world (default-world-def)))
         (ground (dd-body w +static-body+ 0d0 -1d0 0f0))
         (chains (dd-body w +static-body+ 0d0 0d0 0f0)))
    (dd-box ground 20f0 1f0 0f0)
    (dd-segment ground -19f0 4f0 -14f0 3f0)
    (dd-chain chains '(-30f0 10f0 -28f0 6f0 -24f0 4f0 -20f0 3.5f0 -16f0 3.4f0) nil -32f0 14f0 -12f0 3.4f0)
    (dd-chain chains '(24f0 0f0 28f0 0f0 28f0 4f0 24f0 4f0) t 0f0 0f0 0f0 0f0)
    (dd-circle (dd-body w +dynamic-body+ -5d0 0.5d0 0f0) 0f0 0f0 0.5f0 1f0 0 nil)
    (dd-capsule (dd-body w +dynamic-body+ -3d0 0.5d0 0f0) -0.5f0 0f0 0.5f0 0f0 0.25f0)
    (dd-box (dd-body w +dynamic-body+ 0d0 0.5d0 0f0 :name "a-long-body-name") 0.5f0 0.5f0 1f0)
    (dd-rounded-box (dd-body w +dynamic-body+ 2d0 1d0 0.3f0) 0.4f0 0.3f0 0.1f0)
    (let ((multi (dd-body w +dynamic-body+ 4d0 1d0 0f0)))
      (dd-offset-box multi 0.5f0 0.25f0 0.2f0 0.1f0 0.3f0)
      (dd-circle multi -0.3f0 0.4f0 0.2f0 2f0 0 nil))
    (dd-circle (dd-body w +dynamic-body+ 6d0 0.5d0 0f0 :name "named") 0f0 0f0 0.5f0 1f0 #x123456 nil)
    (dd-box (dd-body w +kinematic-body+ 0d0 6d0 0f0 :vx 1f0 :av 0.5f0) 1f0 0.25f0 1f0)
    (dd-circle (dd-body w +static-body+ 8d0 1d0 0f0) 0f0 0f0 1f0 1f0 0 t)
    (dd-box (dd-body w +dynamic-body+ 10d0 3d0 0f0 :enabled nil) 0.5f0 0.5f0 1f0)
    (dd-box (dd-body w +dynamic-body+ 12d0 0.5d0 0f0 :awake nil) 0.5f0 0.5f0 1f0)
    (dd-circle (dd-body w +dynamic-body+ 14d0 5d0 0f0) 0f0 0f0 0.5f0 0f0 0 nil)
    (dd-circle (dd-body w +dynamic-body+ -10d0 8d0 0f0 :vy -100f0 :bullet t) 0f0 0f0 0.1f0 1f0 0 nil)
    (dd-box (dd-body w +dynamic-body+ -12d0 10d0 0f0 :vy -150f0) 0.1f0 0.1f0 1f0)
    (dd-circle (dd-body w +dynamic-body+ 0d0 40d0 0f0 :vy 600f0) 0f0 0f0 0.2f0 1f0 0 nil)
    (dd-box (dd-body w +dynamic-body+ 16d0 0.5d0 0f0) 0.5f0 0.5f0 1f0)
    (dd-box (dd-body w +dynamic-body+ 16.2d0 1.5d0 0f0) 0.5f0 0.5f0 1f0)
    w))

(defun dd-joint-body (w x y)
  (let ((b (dd-body w +dynamic-body+ x y 0f0)))
    (dd-box b 0.5f0 0.25f0 1f0)
    b))

(defun dd-build-joints (ox oy)
  (let* ((w (create-world (default-world-def)))
         (ground (dd-body w +static-body+ ox (- oy 1d0) 0f0))
         (x (- ox 54d0))
         (y (+ oy 4d0))
         (gx -54f0))
    (dd-box ground 60f0 1f0 0f0)
    (flet ((next () (incf x 6d0) (incf gx 6f0)))
      (let ((d (dd-frames (default-distance-joint-def) ground (dd-joint-body w x y) gx 7f0 0f0 0.2f0 0.1f0)))
        (setf (distance-joint-def-length d) 2f0
              (distance-joint-def-min-length d) 1f0
              (distance-joint-def-max-length d) 4f0
              (distance-joint-def-enable-limit d) t
              (distance-joint-def-enable-spring d) t
              (distance-joint-def-hertz d) 2f0
              (distance-joint-def-damping-ratio d) 0.5f0)
        (create-distance-joint w d))
      (next)
      (let ((d (dd-frames (default-distance-joint-def) ground (dd-joint-body w x y) gx 7f0 0f0 0f0 0f0)))
        (setf (distance-joint-def-length d) 2.5f0
              (distance-joint-def-enable-limit d) t)
        (create-distance-joint w d))
      (next)
      (create-filter-joint w (dd-frames (default-filter-joint-def) (dd-joint-body w x y)
                                        (dd-joint-body w (+ x 1.5d0) y) 0.1f0 0f0 0f0 -0.1f0 0f0))
      (next)
      (let ((d (dd-frames (default-motor-joint-def) ground (dd-joint-body w x y) gx 5.5f0 0f0 0f0 0f0)))
        (setf (motor-joint-def-linear-hertz d) 2f0
              (motor-joint-def-linear-damping-ratio d) 0.7f0
              (motor-joint-def-max-spring-force d) 50f0
              (motor-joint-def-max-velocity-force d) 10f0)
        (create-motor-joint w d))
      (next)
      (let ((d (dd-frames (default-mover-joint-def) ground (dd-joint-body w x y) gx 5f0 0f0 0f0 0f0)))
        (setf (mover-joint-def-linear-velocity d) (values 0.5f0 0f0)
              (mover-joint-def-max-velocity-force d) (values 100f0 100f0))
        (create-mover-joint w d))
      (next)
      (let ((d (dd-frames (default-pogo-joint-def) ground (dd-joint-body w x y) gx 1f0 0f0 0f0 -0.25f0)))
        (setf (pogo-joint-def-normal d) (values 0f0 1f0)
              (pogo-joint-def-hertz d) 5f0
              (pogo-joint-def-damping-ratio d) 0.7f0
              (pogo-joint-def-rest-length d) 3f0
              (pogo-joint-def-max-tension-force d) 100f0
              (pogo-joint-def-max-compression-force d) 100f0)
        (create-pogo-joint w d))
      (next)
      (let ((d (dd-frames (default-prismatic-joint-def) ground (dd-joint-body w x y) gx 5f0 0.5f0 0f0 0f0)))
        (setf (prismatic-joint-def-enable-limit d) t
              (prismatic-joint-def-lower-translation d) -1f0
              (prismatic-joint-def-upper-translation d) 1f0
              (prismatic-joint-def-enable-spring d) t
              (prismatic-joint-def-hertz d) 1f0
              (prismatic-joint-def-target-translation d) 0.5f0)
        (create-prismatic-joint w d))
      (next)
      (create-prismatic-joint w (dd-frames (default-prismatic-joint-def) ground (dd-joint-body w x y)
                                           gx 5f0 -1.2f0 0f0 0f0))
      (next)
      (let ((d (dd-frames (default-revolute-joint-def) ground (dd-joint-body w x y) gx 5f0 0.2f0 -0.5f0 0f0)))
        (setf (revolute-joint-def-enable-limit d) t
              (revolute-joint-def-lower-angle d) -0.5f0
              (revolute-joint-def-upper-angle d) 0.7f0
              (revolute-joint-def-enable-spring d) t
              (revolute-joint-def-hertz d) 1f0
              (revolute-joint-def-target-angle d) 0.3f0)
        (create-revolute-joint w d))
      (next)
      (let ((d (dd-frames (default-revolute-joint-def) ground (dd-joint-body w x y) gx 5f0 0f0 0.5f0 0f0)))
        (setf (joint-def-draw-scale d) 2f0)
        (create-revolute-joint w d))
      (next)
      (let ((d (dd-frames (default-weld-joint-def) (dd-joint-body w x y) (dd-joint-body w (+ x 1d0) y)
                          0.5f0 0f0 0.1f0 -0.5f0 0f0)))
        (setf (weld-joint-def-linear-hertz d) 5f0
              (weld-joint-def-angular-hertz d) 5f0)
        (create-weld-joint w d))
      (next)
      (let ((d (dd-frames (default-wheel-joint-def) ground (dd-joint-body w x y) gx 5f0 1.2f0 0f0 0f0)))
        (setf (wheel-joint-def-enable-limit d) t
              (wheel-joint-def-lower-translation d) -0.5f0
              (wheel-joint-def-upper-translation d) 0.5f0)
        (create-wheel-joint w d))
      (next)
      (create-wheel-joint w (dd-frames (default-wheel-joint-def) ground (dd-joint-body w x y) gx 5f0 1.57f0 0f0 0f0))
      (next)
      (let ((d (dd-frames (default-motion-lock-joint-def) ground (dd-joint-body w x y) gx 5f0 0.3f0 0f0 0f0)))
        (setf (motion-lock-joint-def-lock-linear-y d) t)
        (create-motion-lock-joint w d))
      (next)
      (let ((d (dd-frames (default-motion-lock-joint-def) ground (dd-joint-body w x y) gx 5f0 0f0 0f0 0f0)))
        (setf (motion-lock-joint-def-lock-linear-x d) t
              (motion-lock-joint-def-lock-linear-y d) t)
        (create-motion-lock-joint w d))
      (next)
      ;; a joint to a disabled body is not drawn
      (let ((off (dd-body w +dynamic-body+ x y 0f0 :enabled nil)))
        (dd-box off 0.5f0 0.25f0 1f0)
        (create-revolute-joint w (dd-frames (default-revolute-joint-def) ground off gx 5f0 0f0 0f0 0f0))))
    w))

(defun dd-generate ()
  "Every (:draw ...) form of debug-draw.c, in order (skipping DD-SKIP-P ones)."
  (let ((forms (list nil)))
    (with-ieee-arithmetic ()
      (let ((w (dd-build-bodies)))
        (dd-run-steps "bodies" w 30 forms)
        (destroy-world w))
      (loop for (ox oy name) in '((0d0 0d0 "joints") (1000000.25d0 -2000000.5d0 "far"))
            do (let ((w (dd-build-joints ox oy)))
                 (dd-run-steps name w 20 forms)
                 (destroy-world w))))
    (reverse (car forms))))

;;; ------------------------------------------------------------ tests

(deftest debug-draw-matches-box2d
  (let ((golden (remove-if (lambda (form) (dd-skip-p (second form) (fourth form)))
                           (read-golden "debug-draw")))
        (got (dd-generate)))
    (is= (length golden) (length got))
    (loop for g in golden
          for o in got
          do (if (equal g o)
                 (is t)
                 (let ((i (mismatch (cddddr g) (cddddr o) :test #'equal)))
                   (is (equal g o))
                   (format t "~&  ~s step ~d config ~d: call ~d~%    C:    ~s~%    Lisp: ~s~%"
                           (second g) (third g) (fourth g) i
                           (nth i (cddddr g)) (nth i (cddddr o))))))))

(deftest debug-draw-defaults
  ;; b2DefaultDebugDraw
  (let ((d (default-debug-draw)))
    (is= (values (- +flt-max+) (- +flt-max+) +flt-max+ +flt-max+) (debug-draw-drawing-bounds d))
    (is= 1f0 (debug-draw-force-scale d))
    (is= 1f0 (debug-draw-joint-scale d))
    (is (debug-draw-draw-shapes d))
    (is (notany (lambda (f) (funcall f d))
                (list #'debug-draw-draw-contacts #'debug-draw-draw-joints #'debug-draw-draw-bounds
                      #'debug-draw-draw-mass #'debug-draw-draw-islands #'debug-draw-draw-body-names)))
    ;; the empty callbacks accept the documented arguments
    (let ((pos (make-array 4 :element-type 'double-float :initial-element 0d0)))
      (funcall (debug-draw-draw-line-fcn d) pos +color-red+)
      (funcall (debug-draw-draw-solid-polygon-fcn d) pos 1f0 0f0 (make-point-array) 3 0f0 +color-red+)
      (funcall (debug-draw-draw-bounds-fcn d) 0f0 0f0 1f0 1f0 +color-gold+))
    (is= #x00FF00 +color-lime+)
    (is= #xDC3132 +color-box2d-red+)
    (is= +color-red+ (get-graph-color 0))))

(deftest debug-draw-snprintf
  ;; The number formatting against hand-checked glibc output
  (flet ((fmt (fn x &rest args)
           (let ((text (make-array 128 :element-type 'character :fill-pointer 0)))
             (apply fn text x args)
             (coerce text 'simple-string))))
    (is (string= "0.12" (fmt 'loom-box2d/internal::%dd-push-fixed 0.125f0 2)))
    (is (string= "0.38" (fmt 'loom-box2d/internal::%dd-push-fixed 0.375f0 2)))
    (is (string= "-0.00" (fmt 'loom-box2d/internal::%dd-push-fixed -0.001f0 2)))
    (is (string= "2.5" (fmt 'loom-box2d/internal::%dd-push-fixed 2.45f0 1)))
    (is (string= "inf" (fmt 'loom-box2d/internal::%dd-push-fixed sb-ext:single-float-positive-infinity 1)))
    (is (string= "0" (fmt 'loom-box2d/internal::%dd-push-g 0f0)))
    (is (string= "-0" (fmt 'loom-box2d/internal::%dd-push-g -0f0)))
    (is (string= "1e+06" (fmt 'loom-box2d/internal::%dd-push-g 999999.5f0)))
    (is (string= "123456" (fmt 'loom-box2d/internal::%dd-push-g 123456.5f0)))
    (is (string= "0.0001" (fmt 'loom-box2d/internal::%dd-push-g 0.0001f0)))
    (is (string= "1e-05" (fmt 'loom-box2d/internal::%dd-push-g 1f-5)))
    (is (string= "2.5" (fmt 'loom-box2d/internal::%dd-push-g 2.5f0)))
    (is (string= "3.40282e+38" (fmt 'loom-box2d/internal::%dd-push-g +flt-max+)))))

(deftest debug-draw-no-allocation
  ;; Every flag on, callbacks that read their arguments: once the draw's bit
  ;; sets have grown, a draw conses nothing. (A callback must not return a
  ;; double-float: the full call would box it. The line callback returns NIL.)
  ;; Joint extras are left out of the joint scene: they call the joint force
  ;; getters, which allocate while GET-BODY-TRANSFORM (body.lisp) is not
  ;; inlined (16 bytes per boxed double).
  (with-ieee-arithmetic ()
    ;; (a closed-over double-float variable would box on every SETF)
    (let ((sum (make-array 1 :element-type 'double-float :initial-element 0d0)) (count 0))
      (declare (type (simple-array double-float (1)) sum) (type fixnum count))
      (let ((d (default-debug-draw)))
        (setf (debug-draw-draw-line-fcn d)
              (lambda (pos color) (declare (ignore color) (type debug-draw-pos pos))
                (incf (aref sum 0) (+ (aref pos 0) (aref pos 3)))
                nil)
              (debug-draw-draw-solid-polygon-fcn d)
              (lambda (pos c s vertices n radius color)
                (declare (ignore c s vertices radius color) (type debug-draw-pos pos) (type fixnum n))
                (incf (aref sum 0) (aref pos 1)) (incf count n))
              (debug-draw-draw-string-fcn d)
              (lambda (pos string color) (declare (ignore pos color)) (incf count (length string))))
        (dd-configure d 17)
        (let ((w (dd-build-bodies)))
          (dotimes (i 5) (world-step w (/ 1f0 60f0) 4))
          (is-non-consing (:iterations 400 :name world-draw-bodies) (world-draw w d))
          (destroy-world w))
        (let ((w (dd-build-joints 1000000.25d0 -2000000.5d0)))
          (setf (debug-draw-draw-joint-extras d) nil)
          (dotimes (i 5) (world-step w (/ 1f0 60f0) 4))
          (is-non-consing (:iterations 400 :name world-draw-joints) (world-draw w d))
          (destroy-world w)))
      (is (> count 0)))))
