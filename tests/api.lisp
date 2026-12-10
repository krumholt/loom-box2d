;;;; api.lisp -- the public package LOOM-BOX2D (B2) against box2d's B2_API list
;;;;
;;;; tests/b2-api.sexp lists every B2_API function of box2d's public headers at
;;;; the pinned commit (made by scripts/b2-api.sh; the reference checkout is not
;;;; needed here). Each one is either public in B2 under its Lisp name, or in
;;;; *NOT-PORTED* with a reason. The Lisp name is the mechanical one of
;;;; PORTING.md unless *DEVIATIONS* says otherwise.

(in-package #:loom-box2d/test)

(defparameter *deviations*
  '(;; would clash with a struct accessor (the world's or the def's slot): X-enable-Y is X-SET-Y-ENABLED
    ("b2World_EnableContinuous" . "WORLD-SET-CONTINUOUS-ENABLED")
    ("b2World_EnableRestitutionPropagation" . "WORLD-SET-RESTITUTION-PROPAGATION-ENABLED")
    ("b2World_EnableWarmStarting" . "WORLD-SET-WARM-STARTING-ENABLED")
    ("b2Shape_EnableSensorEvents" . "SHAPE-SET-SENSOR-EVENTS-ENABLED")
    ("b2Shape_EnableContactEvents" . "SHAPE-SET-CONTACT-EVENTS-ENABLED")
    ("b2Shape_EnablePreSolveEvents" . "SHAPE-SET-PRE-SOLVE-EVENTS-ENABLED")
    ("b2Shape_EnableHitEvents" . "SHAPE-SET-HIT-EVENTS-ENABLED")
    ("b2DistanceJoint_EnableSpring" . "DISTANCE-JOINT-SET-SPRING-ENABLED")
    ("b2DistanceJoint_EnableLimit" . "DISTANCE-JOINT-SET-LIMIT-ENABLED")
    ("b2DistanceJoint_EnableMotor" . "DISTANCE-JOINT-SET-MOTOR-ENABLED")
    ("b2PrismaticJoint_EnableSpring" . "PRISMATIC-JOINT-SET-SPRING-ENABLED")
    ("b2PrismaticJoint_EnableLimit" . "PRISMATIC-JOINT-SET-LIMIT-ENABLED")
    ("b2PrismaticJoint_EnableMotor" . "PRISMATIC-JOINT-SET-MOTOR-ENABLED")
    ("b2RevoluteJoint_EnableSpring" . "REVOLUTE-JOINT-SET-SPRING-ENABLED")
    ("b2RevoluteJoint_EnableLimit" . "REVOLUTE-JOINT-SET-LIMIT-ENABLED")
    ("b2RevoluteJoint_EnableMotor" . "REVOLUTE-JOINT-SET-MOTOR-ENABLED")
    ("b2WheelJoint_EnableSpring" . "WHEEL-JOINT-SET-SPRING-ENABLED")
    ("b2WheelJoint_EnableLimit" . "WHEEL-JOINT-SET-LIMIT-ENABLED")
    ("b2WheelJoint_EnableMotor" . "WHEEL-JOINT-SET-MOTOR-ENABLED")
    ;; other names
    ("b2MakePolygon" . "MAKE-POLYGON-FROM-HULL")        ; MAKE-POLYGON is the constructor
    ("b2IsValidRay" . "VALID-RAY-P")
    ("b2ComputeShapeDistance" . "SHAPE-DISTANCE")
    ("b2CastShape" . "SHAPE-CAST")
    ("b2ComputeTimeOfImpact" . "TIME-OF-IMPACT"))
  "B2_API functions whose Lisp name is not the mechanical one.")

(defparameter *not-ported*
  (append
   '(("b2SetAllocator" . "the C allocator: Lisp memory belongs to the GC")
     ("b2GetByteCount" . "the C allocator: Lisp memory belongs to the GC")
     ("b2SetAssertCallback" . "assertions are CL ASSERTs under :loom-box2d-debug")
     ("b2InternalAssert" . "assertions are CL ASSERTs under :loom-box2d-debug")
     ("b2SetLogCallback" . "the port does not log")
     ("b2GetTicks" . "profiling timers (timer.c)")
     ("b2GetMilliseconds" . "profiling timers (timer.c)")
     ("b2GetMillisecondsAndReset" . "profiling timers (timer.c)")
     ("b2World_GetProfile" . "profiling timers (b2Profile)")
     ("b2World_DumpMemoryStats" . "C allocator statistics")
     ("b2World_GetStateHash" . "snapshot.c (hash of the serialized state)"))
   (mapcar (lambda (name) (cons name "recording, replay and snapshots"))
           '("b2CreateRecording" "b2DestroyRecording" "b2Recording_GetData" "b2Recording_GetSize"
             "b2World_StartRecording" "b2World_StopRecording" "b2Recording_SaveToFile"
             "b2CreateRecordingFromFile" "b2World_GetSnapshot" "b2World_RestoreFromSnapshot"
             "b2CreateWorldFromSnapshot" "b2ValidateRecording" "b2CreateReplay" "b2DestroyReplay"
             "b2Replay_StepFrame" "b2Replay_GetWorldId" "b2Replay_Restart" "b2Replay_SeekFrame"
             "b2Replay_GetFrame" "b2Replay_GetInfo" "b2Replay_IsAtEnd" "b2Replay_HasDiverged"
             "b2Replay_GetDivergeFrame" "b2Replay_SetKeyframePolicy" "b2Replay_GetKeyframeBudget"
             "b2Replay_GetKeyframeMinInterval" "b2Replay_GetKeyframeInterval"
             "b2Replay_GetKeyframeBytes" "b2Replay_DrawFrameQueries" "b2Replay_GetFrameQueryCount"
             "b2Replay_GetFrameQuery" "b2Replay_GetFrameQueryHit" "b2Replay_GetBodyCount"
             "b2Replay_GetBodyId"))
   (mapcar (lambda (name) (cons name "math_functions.h: math is loom-math's"))
           '("b2IsValidFloat" "b2IsValidVec2" "b2IsValidRot" "b2IsValidTransform" "b2IsValidAABB"
             "b2IsValidPlane" "b2IsValidPos" "b2IsValidWorldTransform" "b2Atan2" "b2ComputeCosSin"
             "b2ComputeRotationBetweenUnitVectors" "b2SetLengthUnitsPerMeter"
             "b2GetLengthUnitsPerMeter")))
  "B2_API functions the port leaves out on purpose, with the reason.")

(defun api-mechanical-name (c-name)
  "PORTING.md's name of the C function C-NAME: drop b2, kebab-case the camel case
and underscores (b2World_GetAABB -> WORLD-GET-AABB, b2IsAVX2Available -> IS-AVX2-AVAILABLE)."
  (let* ((s (subseq c-name 2)) (n (length s)))
    (string-upcase
     (with-output-to-string (out)
       (loop for i below n
             for ch = (char s i)
             do (cond ((char= ch #\_) (write-char #\- out))
                      ((and (upper-case-p ch) (> i 0)
                            (let ((p (char s (1- i))))
                              (and (char/= p #\_)
                                   (or (lower-case-p p) (digit-char-p p)
                                       (and (upper-case-p p) (< (1+ i) n)
                                            (lower-case-p (char s (1+ i))))))))
                       (write-char #\- out) (write-char ch out))
                      (t (write-char ch out))))))))

(defun api-lisp-name (c-name)
  (or (cdr (assoc c-name *deviations* :test #'string=)) (api-mechanical-name c-name)))

(defun api-public-symbol (name)
  "The symbol NAME exported from LOOM-BOX2D, or NIL."
  (multiple-value-bind (symbol status) (find-symbol name '#:loom-box2d)
    (and (eq status :external) symbol)))

(defun api-b2-functions ()
  "The (C-NAME HEADER) entries of tests/b2-api.sexp."
  (with-open-file (in (asdf:system-relative-pathname :loom-box2d "tests/b2-api.sexp"))
    (loop for entry = (read in nil) while entry collect entry)))

(defun api-defined-p (symbol)
  "SYMBOL names a function, macro, variable, constant or type."
  (or (fboundp symbol) (boundp symbol) (find-class symbol nil)
      (sb-int:info :type :kind symbol)))

(deftest api-b2-functions-covered
  (let ((entries (api-b2-functions)))
    (is (> (length entries) 500))
    (loop for (c-name header) in entries
          for skip = (assoc c-name *not-ported* :test #'string=)
          for symbol = (api-public-symbol (api-lisp-name c-name))
          do (cond (skip
                    ;; skipped on purpose: neither public nor ported under the mechanical name
                    (unless (null (api-public-symbol (api-mechanical-name c-name)))
                      (report-failure c-name "is in *NOT-PORTED* but ~a is public" (api-lisp-name c-name))))
                   ((not (and symbol (fboundp symbol)))
                    (report-failure c-name "(~a) is neither public and fbound nor in *NOT-PORTED*"
                                    (api-lisp-name c-name)))
                   ;; every ported function's docstring starts with its box2d name
                   ((let ((doc (documentation symbol 'function)))
                      (not (and doc (eql 0 (search c-name doc))
                                (or (= (length doc) (length c-name))
                                    (not (or (alphanumericp (char doc (length c-name)))
                                             (char= #\_ (char doc (length c-name)))))))))
                    (report-failure c-name "~a's docstring does not start with ~a" symbol c-name)))
             (incf *checks*))
    ;; the lists name only real B2_API functions
    (dolist (entry (append *deviations* *not-ported*))
      (is (find (car entry) entries :key #'first :test #'string=)))))

(deftest api-exports-defined
  (let ((public (find-package '#:loom-box2d)) (count 0))
    (is (eq public (find-package '#:b2)))
    (is (null (package-use-list public)))
    (do-external-symbols (symbol public)
      (incf count)
      (incf *checks*)
      (unless (eq (symbol-package symbol) (find-package '#:loom-box2d/internal))
        (report-failure symbol "is not a symbol of LOOM-BOX2D/INTERNAL"))
      (unless (api-defined-p symbol)
        (report-failure symbol "is exported from B2 but defines nothing"))
      (when (char= #\% (char (symbol-name symbol) 0))
        (report-failure symbol "a %-symbol is public")))
    (is (< 1000 count 1500))))

(defun api-read-forms (path)
  "Read every form of the Lisp file PATH in a scratch package using only CL, so
that each B2: symbol must be external in LOOM-BOX2D. Returns the B2 symbols read."
  (let ((package (make-package (symbol-name (gensym "API-READ")) :use '(#:cl)))
        (symbols '()))
    (unwind-protect
         (with-open-file (in path)
           (let ((*package* package) (*read-eval* nil))
             (loop for form = (read in nil in) until (eq form in)
                   do (labels ((walk (x)
                                 (cond ((and (symbolp x) (eq (symbol-package x) (find-package '#:loom-box2d/internal)))
                                        (pushnew x symbols))
                                       ((consp x) (walk (car x)) (walk (cdr x))))))
                        (walk form)))))
      (delete-package package))
    symbols))

(defun api-readme-snippet ()
  "The ```lisp block of README.md, written to a temporary file; its pathname."
  (let* ((text (uiop:read-file-string (asdf:system-relative-pathname :loom-box2d "README.md")))
         (start (search "```lisp" text))
         (end (and start (search "```" text :start2 (+ start 7))))
         (path (merge-pathnames (format nil "loom-box2d-readme-~d.lisp" (random 1000000))
                                (uiop:temporary-directory))))
    (when end
      (with-open-file (out path :direction :output :if-exists :supersede)
        (write-string (subseq text (+ start 7) end) out))
      path)))

(deftest api-examples-resolve
  ;; examples/ and the README use only B2:, CL (and loom-math where needed): every
  ;; B2: symbol they read is public (else READ fails) and defined.
  (dolist (file '("examples/hello.lisp" "examples/draw-svg.lisp"))
    (let ((symbols (api-read-forms (asdf:system-relative-pathname :loom-box2d file))))
      (is (> (length symbols) 10))
      (dolist (s symbols)
        (is (api-public-symbol (symbol-name s)))
        (is (api-defined-p s)))))
  (let ((path (api-readme-snippet)))
    (is path)
    (when path
      (unwind-protect
           (let ((symbols (api-read-forms path)))
             (is (> (length symbols) 10))
             (dolist (s symbols) (is (api-defined-p s))))
        (delete-file path)))))

(deftest api-base
  ;; base.h functions ported for the API (b2GetVersion, b2IsDoublePrecision, b2Hash, b2Yield)
  (is= (values 3 3 0) (get-version))
  (is (is-double-precision))
  (is (null (yield)))
  ;; b2Hash values from box2d's function compiled with gcc
  (let ((data (make-array 256 :element-type '(unsigned-byte 8))))
    (dotimes (i 256) (setf (aref data i) (ldb (byte 8 0) (+ (* i 37) 11))))
    (is= 193485963 (hash +hash-init+ (map '(vector (unsigned-byte 8)) #'char-code "abc") 3))
    (is= 4064380037 (hash +hash-init+ data 256))
    (is= 5381 (hash +hash-init+ data 0))
    (is= 3636342069 (hash #xffffffff data 7))))
