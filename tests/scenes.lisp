;;;; scenes.lisp -- whole-world integration scenes, replayed bit-exact against
;;;; box2d (golden: tests/golden/scenes.c -> scenes.sexp).
;;;;
;;;; The C program builds each scene through the public API and prints, per
;;;; scene, the full description (world def, every body / shape / chain / joint
;;;; def with all fields) and, after creation and after every step, a frame:
;;;; contact / awake-contact / island counts, the awake set's body order, and
;;;; per body position (double), rotation, linear and angular velocity and the
;;;; awake flag. This file builds the same world from that printout (so the two
;;;; builders cannot drift), steps it, and compares every frame bit for bit.
;;;;
;;;; On a mismatch it reports the first diverging step, the item (counts,
;;;; awake order, or body N and field) with expected and actual values, plus
;;;; that body's previous-step state, and stops that scene.
;;;;
;;;; Run one scene alone (from the loom-box2d/test package):
;;;;   (run-scene "pyramid")                   ; => T when it matches
;;;;   (run-scene "pyramid" :steps 10 :validate nil)
;;;;   (scene-names)                           ; the available scenes
;;;; :VALIDATE (default T) runs box2d's world validators after every step.
;;;; :WORKERS (default: the golden world def's, i.e. 1) steps on that many
;;;; workers (box2d's built-in scheduler); :SSE2 T forces the 4-wide solver.
;;;; box2d's results do not depend on either, so the same golden applies.

(in-package #:loom-box2d/test)

(defun scene-fn (name)
  "The loom-box2d function NAME (called through the symbol so that this file
compiles without warnings while the function does not exist yet)."
  (intern (symbol-name name) :loom-box2d/internal))

(defun call (name &rest args)
  (apply (scene-fn name) args))

;;; ------------------------------------------------------------ golden data

(defvar *scenes* nil "The forms of scenes.sexp, read once.")

(defun scene-forms ()
  (or *scenes* (setf *scenes* (read-golden "scenes"))))

(defun scene-names ()
  (mapcar #'second (scene-forms)))

(defun scene-plist* (form)
  "(:scene NAME . plist) as a plist with :SCENE-NAME."
  (list* :scene-name (second form) (cddr form)))

(defun find-scene (name)
  (let ((form (find name (scene-forms) :key #'second :test #'string=)))
    (unless form (error "No scene ~s; scenes are ~s" name (scene-names)))
    (scene-plist* form)))

;;; ------------------------------------------------------------ building defs

(defun slot-accessor (prefixes key)
  "The first PREFIX-KEY accessor that exists (box2d field KEY)."
  (dolist (prefix prefixes (error "No slot ~s in ~s" key prefixes))
    (let ((symbol (find-symbol (format nil "~a-~a" prefix (symbol-name key)) :loom-box2d/internal)))
      (when (and symbol (fboundp symbol))
        (return symbol)))))

(defun set-slot (object accessor value)
  "(setf (ACCESSOR OBJECT) VALUE), VALUE a list for a composite slot."
  (if (listp value)
      (eval `(setf (,accessor ',object) (values ,@(mapcar (lambda (v) `',v) value))))
      (eval `(setf (,accessor ',object) ',value))))

(defun apply-plist (object prefixes plist &optional nested)
  "Set OBJECT's fields from PLIST. NESTED maps keys to (prefixes) of owned
sub-objects (filled in place)."
  (loop for (key value) on plist by #'cddr
        for accessor = (slot-accessor prefixes key)
        do (let ((sub (assoc key nested)))
             (if sub
                 (apply-plist (funcall accessor object) (rest sub) value)
                 (set-slot object accessor value))))
  object)

(defun scene-world-def (plist)
  (apply-plist (default-world-def) '("WORLD-DEF") plist '((:capacity "CAPACITY"))))

(defun scene-body-def (plist)
  (apply-plist (default-body-def) '("BODY-DEF") plist))

(defun scene-shape-def (plist)
  (apply-plist (default-shape-def) '("SHAPE-DEF") plist
               '((:material "SURFACE-MATERIAL") (:filter "FILTER"))))

(defun fill-points (array points)
  (loop for (x y) in points for i from 0
        do (setf (aref array (* 2 i)) x (aref array (1+ (* 2 i))) y))
  array)

(defun scene-geometry (kind plist)
  (ecase kind
    (:polygon
     (let ((p (make-polygon)))
       (fill-points (polygon-vertices p) (getf plist :vertices))
       (fill-points (polygon-normals p) (getf plist :normals))
       (set-slot p 'polygon-centroid (getf plist :centroid))
       (setf (polygon-radius p) (getf plist :radius)
             (polygon-count p) (getf plist :count))
       p))
    (:circle (apply-plist (make-circle) '("CIRCLE") plist))
    (:capsule (apply-plist (make-capsule) '("CAPSULE") plist))
    (:segment (apply-plist (make-segment) '("SEGMENT") plist))))

(defun scene-chain-def (plist)
  (let ((def (default-chain-def))
        (points (getf plist :points)))
    (setf (chain-def-points def)
          (fill-points (make-array (* 2 (length points)) :element-type 'single-float
                                                          :initial-element 0f0)
                       points)
          (chain-def-materials def)
          (coerce (loop for (nil m) on (getf plist :materials) by #'cddr
                        collect (apply-plist (make-surface-material) '("SURFACE-MATERIAL") m))
                  'simple-vector))
    (loop for (key value) on plist by #'cddr
          unless (member key '(:points :materials))
            do (if (eq key :filter)
                   (apply-plist (chain-def-filter def) '("FILTER") value)
                   (set-slot def (slot-accessor '("CHAIN-DEF") key) value)))
    def))

(defun create-scene-body (world-id body)
  "Create BODY (a scene body plist) as scenes.c does; returns the body id."
  (let ((body-id (call 'create-body world-id (scene-body-def (getf body :def)))))
    (dolist (shape (getf body :shapes))
      (let ((kind (getf shape :kind))
            (def (scene-shape-def (getf shape :def)))
            (geometry (scene-geometry (getf shape :kind) (getf shape :geometry))))
        (call (ecase kind
                (:polygon 'create-polygon-shape) (:circle 'create-circle-shape)
                (:capsule 'create-capsule-shape) (:segment 'create-segment-shape))
              body-id def geometry)))
    (when (getf body :chain)
      (call 'create-chain body-id (scene-chain-def (getf body :chain))))
    body-id))

(defun create-scene-joint (world-id joint body-ids)
  (let* ((kind (getf joint :kind))
         (def (ecase kind
                (:revolute (default-revolute-joint-def))
                (:distance (default-distance-joint-def))))
         (prefix (ecase kind (:revolute "REVOLUTE-JOINT-DEF") (:distance "DISTANCE-JOINT-DEF"))))
    (apply-plist def (list prefix "JOINT-DEF") (getf joint :def))
    (setf (joint-def-body-id-a def) (aref body-ids (getf joint :body-a))
          (joint-def-body-id-b def) (aref body-ids (getf joint :body-b)))
    (call (ecase kind (:revolute 'create-revolute-joint) (:distance 'create-distance-joint))
          world-id def)))

;;; ------------------------------------------------------------ frames

(defparameter *body-fields* '(px py c s vx vy w awake))

(defun body-frame (body-id)
  (append (multiple-value-list (call 'body-get-position body-id))
          (multiple-value-list (call 'body-get-rotation body-id))
          (multiple-value-list (call 'body-get-linear-velocity body-id))
          (list (call 'body-get-angular-velocity body-id)
                (and (call 'body-is-awake body-id) t))))

(defun world-frame (world-id body-ids created)
  "The current frame in the golden layout (without the step number)."
  (let* ((world (get-world-from-id world-id))
         (counters (world-get-counters world-id))
         (awake (solver-set-body-sims
                 (solver-set-array-ref (world-solver-sets world) loom-box2d/internal::+awake-set+))))
    (list :contacts (counters-contact-count counters)
          :awake-contacts (counters-awake-contact-count counters)
          :islands (counters-island-count counters)
          :awake (loop for i below (body-sim-array-count awake)
                       collect (body-sim-body-id (body-sim-array-ref awake i)))
          :bodies (loop for i below (length body-ids)
                        collect (and (aref created i) (body-frame (aref body-ids i)))))))

(defun frame-difference (expected got)
  "NIL, or a description of the first difference of two frames (plists)."
  (dolist (key '(:contacts :awake-contacts :islands :awake))
    (unless (gold-same (getf expected key) (getf got key))
      (return-from frame-difference
        (format nil "~(~s~): expected ~s, got ~s" key (getf expected key) (getf got key)))))
  (loop for e in (getf expected :bodies)
        for g in (getf got :bodies)
        for index from 0
        do (loop for ef in e for gf in g for field in *body-fields*
                 unless (same (gold ef) gf)
                   do (return-from frame-difference
                        (format nil "body ~d ~(~a~): expected ~s, got ~s~%       body ~d expected ~s~%       body ~d got      ~s"
                                index field (gold ef) gf index e index g))))
  nil)

(defun run-validators (world-id)
  (let ((world (get-world-from-id world-id)))
    (loom-box2d/internal::%validate-solver-sets world)
    (loom-box2d/internal::%validate-contacts world)
    (loom-box2d/internal::%validate-connectivity world)))

;;; ------------------------------------------------------------ replay

(defun run-scene (name &key steps (validate t) (report t) workers sse2 def-hook (stepper #'world-step))
  "Build scene NAME from scenes.sexp, step it and compare every frame with C.
Returns T when all frames match; otherwise reports the first divergence (when
REPORT) and returns NIL and the step. STEPS limits the number of steps.
WORKERS sets the world def's worker count, SSE2 forces the 4-wide solver,
DEF-HOOK is called on the world def before the world is made, STEPPER steps
the world (like WORLD-STEP)."
  (let* ((scene (find-scene name))
         (frames (getf scene :frames))
         (bodies (coerce (getf scene :bodies) 'simple-vector))
         (body-ids (make-array (length bodies) :initial-element 0))
         (created (make-array (length bodies) :initial-element nil))
         (dt (gold (getf scene :dt)))
         (sub-steps (getf scene :substeps))
         (last-step (min (getf scene :steps) (or steps most-positive-fixnum)))
         (previous nil))
    (with-fresh-worlds
      (let ((world-id (create-world (let ((def (scene-world-def (getf scene :world-def))))
                                      (when workers
                                        (setf (world-def-worker-count def) workers))
                                      (when def-hook
                                        (funcall def-hook def))
                                      def))))
        (when sse2
          (world-enable-sse2-fallback world-id t))
        (flet ((create-bodies-at (step)
                 (dotimes (i (length bodies))
                   (when (= step (getf (svref bodies i) :at-step))
                     (setf (aref body-ids i) (create-scene-body world-id (svref bodies i))
                           (aref created i) t))))
               (fail (step message)
                 (when report
                   (format t "~&FAIL scene ~s~@[ (~d workers)~]~:[~; (SSE2)~] step ~d: ~a~%"
                           name workers sse2 step message)
                   (when previous
                     (format t "       (frame ~d matched; rerun with (run-scene ~s :steps ~d))~%"
                             (1- step) name step)))
                 (destroy-world world-id)
                 (return-from run-scene (values nil step))))
          (create-bodies-at 0)
          (dolist (joint (getf scene :joints))
            (create-scene-joint world-id joint body-ids))
          (loop for step from 0 to last-step
                for frame in frames
                do (unless (= step (first frame))
                     (error "scenes.sexp: frame ~d out of order" (first frame)))
                   (when (> step 0)
                     (create-bodies-at step)
                     (handler-case
                         (with-ieee-arithmetic ()
                           (funcall stepper world-id dt sub-steps)
                           (when validate (run-validators world-id)))
                       (error (e) (fail step (format nil "signalled ~a" e)))))
                   (let ((difference (frame-difference (rest frame)
                                                       (world-frame world-id body-ids created))))
                     (when difference
                       (fail step difference)))
                   (setf previous frame))
          (destroy-world world-id)
          t)))))

(defun scene-uses-joints-p (name)
  (getf (find-scene name) :uses-joints))

(defun run-scenes (joints)
  (dolist (name (scene-names))
    (when (eq joints (and (scene-uses-joints-p name) t))
      (incf *checks*)
      (unless (run-scene name)
        (incf *failures*)))))

(deftest scenes
  (run-scenes nil))

(deftest scenes-worker-counts
  ;; box2d's results are identical for any worker count: every scene, on 1, 2,
  ;; 4, 6 and 12 workers (the built-in scheduler's threads), at both SIMD
  ;; widths, matches the same golden bit for bit.
  (dolist (sse2 '(nil t))
    (dolist (workers '(1 2 4 6 12))
      (dolist (name (scene-names))
        (incf *checks*)
        (unless (run-scene name :workers workers :sse2 sse2 :validate (= workers 6))
          (incf *failures*))))))

(deftest scenes-joints
  (run-scenes t))

(deftest scene-descriptions
  ;; Building every def of every scene from the printout works now, without
  ;; the world: catches drift between scenes.c's field names and the Lisp slots.
  (dolist (name (scene-names))
    (let ((scene (find-scene name)))
      (let ((def (scene-world-def (getf scene :world-def))))
        (is (= +secret-cookie+ (world-def-internal-value def)))
        (is-gold (getf (getf scene :world-def) :gravity)
                 (multiple-value-list (world-def-gravity def))))
      (dolist (body (getf scene :bodies))
        (let ((def (scene-body-def (getf body :def))))
          (is (= +secret-cookie+ (body-def-internal-value def)))
          (is-gold (getf (getf body :def) :position)
                   (multiple-value-list (body-def-position def))))
        (dolist (shape (getf body :shapes))
          (let ((def (scene-shape-def (getf shape :def)))
                (geometry (scene-geometry (getf shape :kind) (getf shape :geometry))))
            (is (= +secret-cookie+ (shape-def-internal-value def)))
            (is-gold (getf (getf (getf shape :def) :material) :friction)
                     (surface-material-friction (shape-def-material def)))
            (when (eq (getf shape :kind) :polygon)
              (is (= (polygon-count geometry) (getf (getf shape :geometry) :count))))))
        (when (getf body :chain)
          (let ((def (scene-chain-def (getf body :chain))))
            (is (= (chain-def-point-count def) (/ (length (chain-def-points def)) 2)))
            (is (= (chain-def-material-count def) (length (chain-def-materials def)))))))
      (dolist (joint (getf scene :joints))
        (let* ((kind (getf joint :kind))
               (def (ecase kind
                      (:revolute (default-revolute-joint-def))
                      (:distance (default-distance-joint-def)))))
          (apply-plist def (list (ecase kind
                                   (:revolute "REVOLUTE-JOINT-DEF")
                                   (:distance "DISTANCE-JOINT-DEF"))
                                 "JOINT-DEF")
                       (getf joint :def))
          (is-gold (getf (getf joint :def) :local-frame-b)
                   (multiple-value-list (joint-def-local-frame-b def))))))))

(defun build-scene-world (name &key (enable-sleep t) (workers 1))
  "Create the world of scene NAME with all its bodies and joints (those created
later in the scene too); returns the world id."
  (let* ((scene (find-scene name))
         (bodies (coerce (getf scene :bodies) 'simple-vector))
         (body-ids (make-array (length bodies) :initial-element 0))
         (def (scene-world-def (getf scene :world-def))))
    (setf (world-def-enable-sleep def) enable-sleep
          (world-def-worker-count def) workers)
    (let ((world-id (create-world def)))
      (dotimes (i (length bodies))
        (setf (aref body-ids i) (create-scene-body world-id (svref bodies i))))
      (dolist (joint (getf scene :joints))
        (create-scene-joint world-id joint body-ids))
      world-id)))

(deftest world-step-no-allocation
  ;; Once warmed up, a world step allocates nothing (PORTING.md goal 2). Sleep
  ;; is disabled: putting an island to sleep makes a solver set, which
  ;; allocates in box2d too. 2048 steps per scene, so that 16 bytes per step
  ;; would fill a whole allocation region (32 KB; GET-BYTES-CONSED counts
  ;; closed regions only). Also on 4 workers: no closure, no
  ;; boxed value passes between the threads (GET-BYTES-CONSED counts every
  ;; thread's allocation).
  (dolist (config '(("mixed" 1) ("pyramid" 1) ("chain" 1) ("far" 1) ("joints" 1)
                    ("mixed" 4) ("pyramid" 4) ("joints" 4)))
    (let* ((name (first config))
           (world-id (build-scene-world name :enable-sleep nil :workers (second config))))
      (with-ieee-arithmetic ()
        ;; long enough for the contact and constraint arrays to reach their size
        (dotimes (i 300) (world-step world-id (/ 1f0 60f0) 4))
        ;; Each thread has its own allocation region: with 4 workers, 8192
        ;; steps fill a region even when the allocation is spread over them.
        (let ((bytes (measure-consing (if (= (second config) 1) 2048 8192)
                                      (lambda () (world-step world-id (/ 1f0 60f0) 4)))))
          (incf *checks*)
          (unless (zerop bytes)
            (report-failure 'world-step-no-allocation "scene ~s, ~d workers: ~d bytes"
                            name (second config) bytes))))
      (destroy-world world-id))))

;;; ------------------------------------------------------------ worker-count invariance
;;; A busier scene than the goldens (sleeping islands that split, bullets, fast
;;; bodies, sensors, joints, hit / contact / sensor / joint events), with
;;; enough bodies that every parallel stage has many blocks. Its result with N
;;; workers must equal its result with one worker (which is box2d's: the
;;; goldens check the one-worker path), bit for bit, events included.

(defun chaos-checksum (&key (workers 1) sse2 (size 1) (steps 240))
  "Build and step the chaos scene; returns an FNV-1a checksum of every body's
state after each step and of every event."
  (with-fresh-worlds
    (let* ((def (default-world-def))
           (h #xcbf29ce484222325)
           (bodies '()))
      (setf (world-def-worker-count def) workers)
      (let* ((world-id (create-world def))
             (sd (default-shape-def)))
        (when sse2 (world-enable-sse2-fallback world-id t))
        (setf (shape-def-enable-sensor-events sd) t
              (shape-def-enable-contact-events sd) t
              (shape-def-enable-hit-events sd) t)
        (flet ((body (type x y &key bullet (vx 0f0) (vy 0f0) (w 0f0))
                 (let ((bd (default-body-def)))
                   (setf (body-def-type bd) type
                         (body-def-position bd) (values (float x 1d0) (float y 1d0))
                         (body-def-is-bullet bd) bullet
                         (body-def-linear-velocity bd) (values vx vy)
                         (body-def-angular-velocity bd) w)
                   (let ((id (create-body world-id bd)))
                     (unless (= type +static-body+) (push id bodies))
                     id)))
               (mix (bits)
                 (setf h (ldb (byte 64 0) (* (logxor h (ldb (byte 64 0) bits)) #x100000001b3))))
               (box (hx hy) (make-box hx hy (make-polygon))))
          (let ((ground (body +static-body+ 0 0)))
            (create-polygon-shape ground sd (make-offset-box 60f0 1f0 (values 0f0 -1f0) (values 1f0 0f0)
                                                             (make-polygon)))
            (create-polygon-shape ground sd (make-offset-box 1f0 40f0 (values -60f0 40f0) (values 1f0 0f0)
                                                             (make-polygon)))
            (create-polygon-shape ground sd (make-offset-box 1f0 40f0 (values 60f0 40f0) (values 1f0 0f0)
                                                             (make-polygon))))
          ;; sensors: static strips, and a kinematic sweeper carrying one
          (let ((sensor-def (default-shape-def)))
            (setf (shape-def-is-sensor sensor-def) t
                  (shape-def-enable-sensor-events sensor-def) t)
            (dotimes (i 6)
              (create-polygon-shape (body +static-body+ (- (* i 18) 45) 8) sensor-def (box 3f0 6f0)))
            (let ((sweeper (body +kinematic-body+ -50 3 :vx 4f0 :w 0.5f0)))
              (create-polygon-shape sweeper sd (box 4f0 0.3f0))
              (create-circle-shape sweeper sensor-def
                                   (let ((c (make-circle))) (setf (circle-radius c) 2f0) c))))
          ;; a pile of mixed shapes
          (let ((seed 12345))
            (flet ((rnd () (setf seed (mod (+ (* seed 1664525) 1013904223) (expt 2 32)))
                     (/ (float (ash seed -8) 1f0) 16777216f0)))
              (dotimes (i (* size 400))
                (let ((b (body +dynamic-body+ (- (* 100 (rnd)) 50) (+ 2 (* 0.8 (floor i 40)) (* 0.3 (rnd))))))
                  (case (mod i 3)
                    (0 (create-polygon-shape b sd (box (+ 0.2f0 (* 0.2f0 (rnd))) (+ 0.2f0 (* 0.2f0 (rnd))))))
                    (1 (create-circle-shape b sd (let ((c (make-circle)))
                                                   (setf (circle-radius c) (+ 0.2f0 (* 0.2f0 (rnd)))) c)))
                    (2 (create-capsule-shape b sd (let ((c (make-capsule)))
                                                    (setf (capsule-center1 c) (values -0.25f0 0f0)
                                                          (capsule-center2 c) (values 0.25f0 0f0)
                                                          (capsule-radius c) 0.15f0)
                                                    c))))))
              ;; chains of revolute joints hanging from static anchors
              (dotimes (chain (* size 4))
                (let ((previous (body +static-body+ (- (* chain 6) 20) 30)))
                  (dotimes (link 12)
                    (let ((b (body +dynamic-body+ (+ (- (* chain 6) 20) (* link 0.5) 0.25) 30))
                          (jd (default-revolute-joint-def)))
                      (create-capsule-shape b sd (let ((c (make-capsule)))
                                                   (setf (capsule-center1 c) (values -0.25f0 0f0)
                                                         (capsule-center2 c) (values 0.25f0 0f0)
                                                         (capsule-radius c) 0.1f0)
                                                   c))
                      (setf (joint-def-body-id-a jd) previous
                            (joint-def-body-id-b jd) b
                            (joint-def-local-frame-a jd) (values (if (= link 0) 0f0 0.25f0) 0f0 1f0 0f0)
                            (joint-def-local-frame-b jd) (values -0.25f0 0f0 1f0 0f0)
                            (joint-def-force-threshold jd) 10f0)
                      (create-revolute-joint world-id jd)
                      (setf previous b)))))
              (with-ieee-arithmetic ()
                (dotimes (step steps)
                  ;; bullets fired into the pile now and then
                  (when (= 0 (mod step 20))
                    (dotimes (k (* size 3))
                      (create-circle-shape (body +dynamic-body+ (- (* 80 (rnd)) 40) 25
                                                 :bullet (evenp k) :vx (- (* 60 (rnd)) 30) :vy -120f0)
                                           sd (let ((c (make-circle))) (setf (circle-radius c) 0.1f0) c))))
                  (world-step world-id (/ 1f0 60f0) 4)
                  (dolist (b bodies)
                    (multiple-value-bind (x y) (body-get-position b)
                      (mix (sb-kernel:double-float-bits x)) (mix (sb-kernel:double-float-bits y)))
                    (multiple-value-bind (c s) (body-get-rotation b)
                      (mix (sb-kernel:single-float-bits c)) (mix (sb-kernel:single-float-bits s)))
                    (mix (if (body-is-awake b) 1 0)))
                  (multiple-value-bind (begin end hit) (world-get-contact-events world-id)
                    (dotimes (i (contact-begin-touch-event-array-count begin))
                      (let ((e (contact-begin-touch-event-array-ref begin i)))
                        (mix (contact-begin-touch-event-shape-id-a e))
                        (mix (contact-begin-touch-event-shape-id-b e))))
                    (dotimes (i (contact-end-touch-event-array-count end))
                      (let ((e (contact-end-touch-event-array-ref end i)))
                        (mix (contact-end-touch-event-shape-id-a e))
                        (mix (contact-end-touch-event-shape-id-b e))))
                    (dotimes (i (contact-hit-event-array-count hit))
                      (let ((e (contact-hit-event-array-ref hit i)))
                        (mix (contact-hit-event-shape-id-a e))
                        (mix (sb-kernel:single-float-bits (contact-hit-event-approach-speed e))))))
                  (multiple-value-bind (begin end) (world-get-sensor-events world-id)
                    (dotimes (i (sensor-begin-touch-event-array-count begin))
                      (let ((e (sensor-begin-touch-event-array-ref begin i)))
                        (mix (sensor-begin-touch-event-sensor-shape-id e))
                        (mix (sensor-begin-touch-event-visitor-shape-id e))))
                    (dotimes (i (sensor-end-touch-event-array-count end))
                      (let ((e (sensor-end-touch-event-array-ref end i)))
                        (mix (sensor-end-touch-event-sensor-shape-id e))
                        (mix (sensor-end-touch-event-visitor-shape-id e)))))
                  (let ((events (world-get-joint-events world-id)))
                    (mix (joint-event-array-count events))
                    (dotimes (i (joint-event-array-count events))
                      (mix (joint-event-joint-id (joint-event-array-ref events i)))))
                  (mix (world-get-awake-body-count world-id)))))))
        (destroy-world world-id)
        h))))

(deftest chaos-worker-counts
  ;; The chaos scene gives the same result, events included, on 1, 2, 4, 6
  ;; and 12 workers, at both SIMD widths.
  (dolist (sse2 '(nil t))
    (let ((expected (chaos-checksum :workers 1 :sse2 sse2 :steps 120)))
      (dolist (workers '(2 4 6 12))
        (is= expected (chaos-checksum :workers workers :sse2 sse2 :steps 120))))))

;;; ------------------------------------------------------------ other task systems

(defun thread-per-task-def-hook (&key (finish t))
  "A def hook installing a user task system that runs every task on a new
thread: ENQUEUE-TASK starts it, FINISH-TASK joins it (or, with FINISH NIL,
there is no finish callback and box2d waits on its semaphores)."
  (lambda (def)
    (setf (world-def-enqueue-task def)
          (lambda (task) (sb-thread:make-thread task :name "user task"))
          (world-def-finish-task def)
          (and finish (lambda (thread) (sb-thread:join-thread thread))))))

(defun pull-step (world-id dt sub-steps)
  "Step through the pull API (b2World_BeginStep / ContinueStep), running every
task of a batch on its own thread; a deferred task is joined when a later
batch lists it."
  (let ((batch (world-begin-step world-id dt sub-steps))
        (deferred '()))
    (loop while (and batch (> (task-batch-count batch) 0))
          do (let ((threads '()))
               (dotimes (i (task-batch-count batch))
                 (let* ((task (svref (task-batch-tasks batch) i))
                        (thread (sb-thread:make-thread (task-fcn task) :name "pull task")))
                   (if (task-deferred task)
                       (push thread deferred)
                       (push thread threads))))
               (mapc #'sb-thread:join-thread threads)
               (when (> (task-batch-join-count batch) 0)
                 (mapc #'sb-thread:join-thread deferred)
                 (setf deferred '()))
               (setf batch (world-continue-step world-id))))
    (mapc #'sb-thread:join-thread deferred)))

(deftest scenes-user-task-systems
  ;; box2d's other two ways to run tasks give the same results: a user task
  ;; system (with and without a finish callback) and the pull API.
  (dolist (name '("pyramid" "mixed" "joints"))
    (incf *checks* 3)
    (unless (run-scene name :workers 4 :def-hook (thread-per-task-def-hook) :validate nil)
      (incf *failures*))
    (unless (run-scene name :workers 3 :def-hook (thread-per-task-def-hook :finish nil) :validate nil)
      (incf *failures*))
    (unless (run-scene name :workers 4 :stepper #'pull-step :validate nil)
      (incf *failures*))))

(defun worker-thread-count ()
  (count-if (lambda (thread) (eql 0 (search "box2d_worker" (or (sb-thread:thread-name thread) ""))))
            (sb-thread:list-all-threads)))

(deftest worker-threads-lifecycle
  ;; The scheduler's threads are made on the first step, remade on a worker
  ;; count change and joined by destroy-world.
  (with-fresh-worlds
    (let ((before (worker-thread-count))
          (id (build-scene-world "pyramid")))
      (with-ieee-arithmetic ()
        (world-step id (/ 1f0 60f0) 4)
        (is= before (worker-thread-count))
        (world-set-worker-count id 4)
        (is= 4 (world-get-worker-count id))
        (is= before (worker-thread-count))
        (world-step id (/ 1f0 60f0) 4)
        (is= (+ before 3) (worker-thread-count))
        (world-set-worker-count id 6)
        (is= before (worker-thread-count))
        (world-step id (/ 1f0 60f0) 4)
        (is= (+ before 5) (worker-thread-count))
        (world-set-worker-count id 1)
        (world-step id (/ 1f0 60f0) 4)
        (is= before (worker-thread-count))
        (world-set-worker-count id 2)
        (world-step id (/ 1f0 60f0) 4))
      (is= (+ before 1) (worker-thread-count))
      (destroy-world id)
      (is= before (worker-thread-count)))))
