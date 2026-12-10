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
  (intern (symbol-name name) :loom-box2d))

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
    (let ((symbol (find-symbol (format nil "~a-~a" prefix (symbol-name key)) :loom-box2d)))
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
                 (solver-set-array-ref (world-solver-sets world) loom-box2d::+awake-set+))))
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
    (loom-box2d::%validate-solver-sets world)
    (loom-box2d::%validate-contacts world)
    (loom-box2d::%validate-connectivity world)))

;;; ------------------------------------------------------------ replay

(defun run-scene (name &key steps (validate t) (report t) workers sse2)
  "Build scene NAME from scenes.sexp, step it and compare every frame with C.
Returns T when all frames match; otherwise reports the first divergence (when
REPORT) and returns NIL and the step. STEPS limits the number of steps.
WORKERS sets the world def's worker count, SSE2 forces the 4-wide solver."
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
                           (world-step world-id dt sub-steps)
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

(defun build-scene-world (name &key (enable-sleep t))
  "Create the world of scene NAME with all its bodies and joints (those created
later in the scene too); returns the world id."
  (let* ((scene (find-scene name))
         (bodies (coerce (getf scene :bodies) 'simple-vector))
         (body-ids (make-array (length bodies) :initial-element 0))
         (def (scene-world-def (getf scene :world-def))))
    (setf (world-def-enable-sleep def) enable-sleep)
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
  ;; would fill a whole allocation region.
  (dolist (name '("mixed" "pyramid" "chain" "far" "joints"))
    (let ((world-id (build-scene-world name :enable-sleep nil)))
      (with-ieee-arithmetic ()
        ;; long enough for the contact and constraint arrays to reach their size
        (dotimes (i 300) (world-step world-id (/ 1f0 60f0) 4))
        (let ((bytes (measure-consing 2048 (lambda () (world-step world-id (/ 1f0 60f0) 4)))))
          (incf *checks*)
          (unless (zerop bytes)
            (report-failure 'world-step-no-allocation "scene ~s: ~d bytes in 2048 steps"
                            name bytes))))
      (destroy-world world-id))))
