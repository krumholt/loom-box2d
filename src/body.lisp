;;;; body.lisp -- rigid bodies (body.c, the inlines of body.h)
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; Every function of body.c, with the same bookkeeping order: solver set and
;;;; id allocation, the remove-swap fix-ups, the order in which joints,
;;;; contacts, shapes and chains are visited. The structs are in
;;;; world-types.lisp (DATA-MODEL.md sections 4.1 - 4.3). b2MakeRelativeSweep
;;;; and the body sim index encodings of body.h are in world-types.lisp.
;;;;
;;;; Deviations in structure (not in arithmetic or bookkeeping):
;;;;
;;;;  - b2GetBodyState returns a pointer or NULL. Body states are flat floats
;;;;    (DATA-MODEL.md 4.3), so GET-BODY-STATE returns the state's index in the
;;;;    awake set, or NIL, and as a second value the awake set's state data
;;;;    vector: (multiple-value-bind (i states) (get-body-state world body) ...)
;;;;    then (body-state-linear-velocity states i) etc.
;;;;  - b2MakeBodyId is MAKE-BODY-ID* (MAKE-BODY-ID is the id constructor of
;;;;    types.lisp).
;;;;  - The float math of a few public functions is in internal functions taking
;;;;    (world body ...), so it can be tested on a hand-built world:
;;;;    %%SET-TARGET-TRANSFORM, %%LOCAL-POINT-VELOCITY, %%WORLD-POINT-VELOCITY,
;;;;    %%APPLY-FORCE, %%APPLY-LINEAR-IMPULSE, %%APPLY-LINEAR-IMPULSE-TO-CENTER,
;;;;    %%APPLY-ANGULAR-IMPULSE, %%SET-MASS-DATA. (%NAME is the function behind
;;;;    a DEFVFUN NAME, hence two %.)
;;;;  - b2UpdateBodyMassData's stack-allocated b2MassData array is a
;;;;    dynamic-extent float array, 4 floats per shape.
;;;;  - b2Body_SetMassData takes a MASS-DATA object; b2Body_GetMassData returns
;;;;    (values mass center-x center-y rotational-inertia).
;;;;  - The arrays filled by b2Body_GetShapes, _GetJoints and _GetContactData are
;;;;    Lisp vectors: of ids, or of CONTACT-DATA objects filled in place (the
;;;;    manifold is copied into each one's own manifold).
;;;;  - B2_REC_* (recording) is not ported. The validators (b2ValidateSolverSets
;;;;    ...) are called only with :LOOM-BOX2D-DEBUG on *FEATURES*, as box2d
;;;;    compiles them only with B2_ENABLE_VALIDATION.

(in-package #:loom-box2d)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(;; body.h internals
            get-body-full-id get-body-transform-quick get-body-transform make-body-id*
            should-bodies-collide refresh-body-contact-indices wake-body
            update-body-mass-data sync-body-flags get-body-sim get-body-state
            ;; body.c API
            create-body destroy-body
            body-get-contact-capacity body-get-contact-data body-compute-bounds
            body-get-position body-get-rotation body-get-transform
            body-get-local-point body-get-world-point body-get-local-vector body-get-world-vector
            body-set-transform body-get-linear-velocity body-get-angular-velocity
            body-set-linear-velocity body-set-angular-velocity body-set-target-transform
            body-get-local-point-velocity body-get-world-point-velocity
            body-apply-force body-apply-force-to-center body-apply-torque body-clear-forces
            body-apply-linear-impulse body-apply-linear-impulse-to-center
            body-apply-angular-impulse
            body-get-type body-set-type body-set-name body-get-name
            body-set-user-data body-get-user-data body-get-mass body-get-rotational-inertia
            body-get-local-center body-get-world-center body-set-mass-data body-get-mass-data
            body-update-mass-from-shapes
            body-set-linear-damping body-get-linear-damping
            body-set-angular-damping body-get-angular-damping
            body-set-gravity-scale body-get-gravity-scale
            body-is-awake body-set-awake body-wake-touching body-is-enabled
            body-is-sleeping-enabled body-set-sleep-threshold body-get-sleep-threshold
            body-set-safety-factor body-get-safety-factor body-enable-sleeping
            body-disable body-enable body-set-fixed-rotation body-is-fixed-rotation
            body-set-bullet body-is-bullet
            body-enable-contact-recycling body-is-contact-recycling-enabled
            body-enable-contact-events body-enable-hit-events body-get-world
            body-get-shape-count body-get-shapes body-get-joint-count body-get-joints
            body-get-min-extent body-get-max-extent body-get-max-extent-from-origin)))

(declaim #.*optimize-default*)

;;; ======================================================================
;;; Local helpers

(defmacro %body-check-input (block condition &optional result)
  "B2_CHECK_INPUT / B2_CHECK_INPUT_RETURN: return RESULT from BLOCK if
CONDITION is false (after a B2_ASSERT, active only in debug builds)."
  ;; COORDINATOR: B2_CHECK_INPUT has no shared port in core.lisp; this is local.
  `(unless ,condition
     (b2-assert ,condition)
     (return-from ,block ,result)))

(defmacro %body-validate (form)
  "A call of a B2_ENABLE_VALIDATION validator (b2ValidateSolverSets ...):
compiled only with :LOOM-BOX2D-DEBUG."
  #+loom-box2d-debug form
  #-loom-box2d-debug (declare (ignore form))
  #-loom-box2d-debug nil)

(defmacro %do-body-edges ((id-var edge-var head item-var item-form next-key-form) &body body)
  "Walk a contact or joint edge list from the key HEAD: bind ID-VAR (key >> 1),
EDGE-VAR (key & 1) and ITEM-VAR (ITEM-FORM), read the next key with
NEXT-KEY-FORM, then run BODY (box2d reads the next key first in the loops that
modify the list)."
  (let ((key (gensym "KEY")))
    `(let ((,key ,head))
       (declare (type i32 ,key))
       (loop while (/= ,key +null-index+)
             do (let* ((,id-var (ash ,key -1))
                       (,edge-var (logand ,key 1))
                       (,item-var ,item-form))
                  (declare (ignorable ,id-var ,edge-var))
                  (setf ,key ,next-key-form)
                  ,@body)))))

(declaim (inline %body-solver-set %body-ref))
(defun %body-solver-set (world set-index)
  (declare (type world world) (type i32 set-index))
  (solver-set-array-ref (world-solver-sets world) set-index))
(defun %body-ref (world body-id)
  (declare (type world world) (type i32 body-id))
  (body-array-ref (world-bodies world) body-id))

(defun %copy-name (name)
  "strncpy(body->name, name, B2_NAME_LENGTH): at most +NAME-LENGTH+ characters,
up to the first NUL; \"\" for NIL."
  (if name
      (let* ((nul (position (code-char 0) name))
             (end (min (length name) +name-length+ (or nul +name-length+))))
        (coerce (subseq name 0 end) 'simple-string))
      ""))

(defmacro %do-body-shapes ((shape world body &key (next-first nil)) &body forms)
  "Walk BODY's shape list. With NEXT-FIRST the next shape id is read before
FORMS run (box2d does so where FORMS may unlink the shape)."
  (let ((id (gensym "SHAPE-ID")) (shapes (gensym "SHAPES")))
    `(let ((,id (body-head-shape-id ,body))
           (,shapes (world-shapes ,world)))
       (declare (type i32 ,id))
       (loop while (/= ,id +null-index+)
             do (let ((,shape (shape-array-ref ,shapes ,id)))
                  ,@(if next-first
                        `((setf ,id (shape-next-shape-id ,shape)) ,@forms)
                        `(,@forms (setf ,id (shape-next-shape-id ,shape)))))))))

;;; ======================================================================
;;; body.h inlines

(declaim (inline get-body-sim))
(defun get-body-sim (world body)
  "b2GetBodySim: the body sim of BODY in its solver set."
  (declare (type world world) (type body body))
  (body-sim-array-ref (solver-set-body-sims (%body-solver-set world (body-set-index body)))
                      (body-local-index body)))

(declaim (inline get-body-state))
(defun get-body-state (world body)
  "b2GetBodyState: for an awake BODY, the index of its state in the awake set's
flat state array, else NIL; second value: that array's data vector (the
STATES argument of BODY-STATE-LINEAR-VELOCITY etc.)."
  (declare (type world world) (type body body))
  (let ((states (body-state-array-data (solver-set-body-states (%body-solver-set world +awake-set+)))))
    (values (if (= (body-set-index body) +awake-set+) (body-local-index body) nil)
            states)))

;;; ======================================================================
;;; body.c

(defun limit-velocity (states index max-linear-speed)
  "b2LimitVelocity (static): clamp the linear speed of body state INDEX of the
flat state data STATES to MAX-LINEAR-SPEED."
  (declare (type f32-array states) (type array-index index)
           (type single-float max-linear-speed))
  (vlet* (((v v2) (body-state-linear-velocity states index))
          (vv (v2-length-squared v)))
    (declare (type single-float v.x v.y vv))
    (when (> vv (* max-linear-speed max-linear-speed))
      (setf (body-state-linear-velocity states index)
            (v2-scale (/ max-linear-speed (fsqrt vv)) v))))
  nil)

(defun refresh-body-contact-indices (world body)
  "b2RefreshBodyContactIndices: store BODY's encoded body sim index in the
contact sims of all its contacts."
  (declare (type world world) (type body body))
  (let ((encoded-index (encode-body-sim-index body))
        (contacts (world-contacts world)))
    (%do-body-edges (contact-id edge-index (body-head-contact-key body)
                    contact (contact-array-ref contacts contact-id)
                    (contact-edge-next-key contact edge-index))
      (let ((contact-sim (get-contact-sim world contact)))
        (if (= edge-index 0)
            (setf (contact-sim-encoded-body-sim-a contact-sim) encoded-index)
            (setf (contact-sim-encoded-body-sim-b contact-sim) encoded-index))))))

(defun get-body-full-id (world body-id)
  "b2GetBodyFullId: the body of the public BODY-ID."
  (declare (type world world) (type body-id body-id))
  (b2-assert (body-is-valid body-id))
  ;; id index starts at one so that zero can represent null
  (%body-ref world (1- (body-id-index1 body-id))))

(defun get-body-transform-quick (world body)
  "b2GetBodyTransformQuick: the world transform of BODY (px py double, c s)."
  (declare (type world world) (type body body))
  (body-sim-transform (get-body-sim world body)))

(defun get-body-transform (world body-id)
  "b2GetBodyTransform: the world transform of internal body BODY-ID (px py c s)."
  (declare (type world world) (type i32 body-id))
  (get-body-transform-quick world (%body-ref world body-id)))

(defun make-body-id* (world body-id)
  "b2MakeBodyId (named with * because MAKE-BODY-ID is the id constructor of
types.lisp): the public id of internal body BODY-ID."
  (declare (type world world) (type i32 body-id))
  (make-body-id (1+ body-id) (world-world-id world) (body-generation (%body-ref world body-id))))

(defun sync-body-flags (world body)
  "b2SyncBodyFlags: copy BODY's flags to its body sim (keeping the sim-only
fast and time-of-impact flags) and to its state."
  (declare (type world world) (type body body))
  (let ((body-sim (get-body-sim world body))
        (flags (logandc2 (body-flags body) +body-transient-flags+)))
    ;; preserve the sim only flags: fast for contact recycling, time of impact for debug draw
    (setf (body-sim-flags body-sim)
          (logior (logand (body-sim-flags body-sim) (logior +is-fast+ +had-time-of-impact+))
                  flags))
    (multiple-value-bind (state states) (get-body-state world body)
      (when state
        (setf (body-state-flags states state) flags))))
  nil)

(defun create-island-for-body (world set-index body)
  "b2CreateIslandForBody (static)"
  (declare (type world world) (type i32 set-index) (type body body))
  (b2-assert (= (body-island-id body) +null-index+))
  (b2-assert (/= set-index +disabled-set+))
  (let ((island (create-island world set-index)))
    (int-array-push (island-bodies island) (body-id body))
    (setf (body-island-id body) (island-island-id island)
          (body-island-index body) 0)
    (%body-validate (validate-island world (island-island-id island))))
  nil)

(defun remove-body-from-island (world body)
  "b2RemoveBodyFromIsland (static)"
  (declare (type world world) (type body body))
  (when (= (body-island-id body) +null-index+)
    (b2-assert (= (body-island-index body) +null-index+))
    (return-from remove-body-from-island nil))
  (let* ((island-id (body-island-id body))
         (island (island-array-ref (world-islands world) island-id))
         (bodies (island-bodies island)))
    (let* ((local-index (body-island-index body))
           (data (int-array-data bodies))
           (count (int-array-count bodies))
           (moved-body-id (aref data (1- count))))
      (setf (aref data local-index) moved-body-id)
      (b2-validate (= (body-island-index (%body-ref world moved-body-id)) (1- count)))
      (setf (body-island-index (%body-ref world moved-body-id)) local-index)
      (setf (int-array-count bodies) (1- count)))
    (cond ((= (int-array-count bodies) 0)
           ;; destroy the empty island
           (b2-assert (= (contact-link-array-count (island-contacts island)) 0))
           (b2-assert (= (joint-link-array-count (island-joints island)) 0))
           (destroy-island world (island-island-id island)))
          (t (%body-validate (validate-island world island-id))))
    (setf (body-island-id body) +null-index+
          (body-island-index body) +null-index+))
  nil)

(defun destroy-body-contacts (world body)
  "b2DestroyBodyContacts (static): destroy every contact of BODY."
  (declare (type world world) (type body body))
  (let ((contacts (world-contacts world)))
    (%do-body-edges (contact-id edge-index (body-head-contact-key body)
                    contact (contact-array-ref contacts contact-id)
                    (contact-edge-next-key contact edge-index))
      (destroy-contact world contact)))
  (%body-validate (validate-solver-sets world))
  nil)

(defun create-body (world-id def)
  "b2CreateBody: a new body from the BODY-DEF DEF; returns its BODY-ID, or
+NULL-BODY-ID+ for invalid input or a locked world."
  (declare (type world-id world-id) (type body-def def))
  (b2-assert (= (body-def-internal-value def) +secret-cookie+))
  (macrolet ((check (condition) `(%body-check-input create-body ,condition +null-body-id+)))
    (check (pos-valid-p (body-def-position def)))
    (check (rot-valid-p (body-def-rotation def)))
    (check (v2-valid-p (body-def-linear-velocity def)))
    (check (valid-float-p (body-def-angular-velocity def)))
    (check (and (valid-float-p (body-def-linear-damping def)) (>= (body-def-linear-damping def) 0f0)))
    (check (and (valid-float-p (body-def-angular-damping def)) (>= (body-def-angular-damping def) 0f0)))
    (check (and (valid-float-p (body-def-sleep-threshold def)) (>= (body-def-sleep-threshold def) 0f0)))
    (check (and (valid-float-p (body-def-safety-factor def)) (>= (body-def-safety-factor def) 0f0)))
    (check (valid-float-p (body-def-gravity-scale def))))
  (let ((world (get-world-from-id world-id)))
    (declare (type world world))
    (b2-assert (not (world-locked world)))
    (when (world-locked world)
      (return-from create-body +null-body-id+))
    (let* ((is-awake (and (or (body-def-is-awake def) (not (body-def-enable-sleep def)))
                          (body-def-is-enabled def)))
           (sets (world-solver-sets world))
           ;; determine the solver set
           (set-id (cond ((not (body-def-is-enabled def))
                          ;; any body type can be disabled
                          +disabled-set+)
                         ((= (body-def-type def) +static-body+) +static-set+)
                         (is-awake +awake-set+)
                         (t
                          ;; new set for a sleeping body in its own island
                          (let ((id (alloc-id (world-solver-set-id-pool world))))
                            (if (= id (solver-set-array-count sets))
                                ;; a zero initialized solver set
                                (reset-solver-set (solver-set-array-emplace sets))
                                (b2-assert (= (solver-set-set-index (solver-set-array-ref sets id))
                                              +null-index+)))
                            (setf (solver-set-set-index (solver-set-array-ref sets id)) id)
                            id)))))
      (declare (type i32 set-id))
      (b2-assert (and (<= 0 set-id) (< set-id (solver-set-array-count sets))))
      (let* ((body-id (alloc-id (world-body-id-pool world)))
             (set (solver-set-array-ref sets set-id))
             (body-sim (reset-body-sim (body-sim-array-emplace (solver-set-body-sims set))))
             (flags 0))
        (declare (type u32 flags))
        (setf (body-sim-transform-p body-sim) (body-def-position def)
              (body-sim-transform-q body-sim) (body-def-rotation def)
              (body-sim-center body-sim) (body-def-position def)
              (body-sim-rotation0 body-sim) (body-sim-transform-q body-sim)
              (body-sim-center0 body-sim) (body-sim-center body-sim)
              (body-sim-min-extent body-sim) (huge)
              (body-sim-max-extent body-sim) 0f0
              (body-sim-linear-damping body-sim) (body-def-linear-damping def)
              (body-sim-angular-damping body-sim) (body-def-angular-damping def)
              (body-sim-gravity-scale body-sim) (body-def-gravity-scale def)
              (body-sim-body-id body-sim) body-id)
        (setf flags (if (body-def-fixed-rotation def) +fixed-rotation+ 0))
        (setf flags (logior flags (if (body-def-is-bullet def) +is-bullet+ 0)))
        (setf flags (logior flags (if (body-def-allow-fast-rotation def) +allow-fast-rotation+ 0)))
        (setf flags (logior flags (if (= (body-def-type def) +dynamic-body+) +dynamic-flag+ 0)))
        (setf flags (logior flags (if (body-def-enable-sleep def) +enable-sleep+ 0)))
        (setf flags (logior flags (if (body-def-enable-contact-recycling def)
                                      +body-enable-contact-recycling+ 0)))
        (setf (body-sim-flags body-sim) flags)

        (when (= set-id +awake-set+)
          (let* ((states (solver-set-body-states set))
                 (i (body-state-array-emplace states))
                 (data (body-state-array-data states)))
            (multiple-value-bind (vx vy) (body-def-linear-velocity def)
              (setf (body-state-values data i)
                    (values vx vy
                            (if (body-def-fixed-rotation def) 0f0 (body-def-angular-velocity def))
                            (f32-from-bits flags)
                            0f0 0f0 1f0 0f0)))))

        (let ((bodies (world-bodies world)))
          (if (= body-id (body-array-count bodies))
              ;; b2Array_Push( world->bodies, (b2Body){ 0 } ): every field is
              ;; set below except the generation, which starts at zero
              (setf (body-generation (body-array-emplace bodies)) 0)
              (b2-assert (= (body-id (body-array-ref bodies body-id)) +null-index+)))
          (let ((body (body-array-ref bodies body-id)))
            (setf (body-name body) (%copy-name (body-def-name def))
                  (body-user-data body) (body-def-user-data def)
                  (body-set-index body) set-id
                  (body-local-index body) (1- (body-sim-array-count (solver-set-body-sims set)))
                  (body-generation body) (ldb (byte 16 0) (1+ (body-generation body)))
                  (body-head-shape-id body) +null-index+
                  (body-shape-count body) 0
                  (body-head-chain-id body) +null-index+
                  (body-head-contact-key body) +null-index+
                  (body-contact-count body) 0
                  (body-head-joint-key body) +null-index+
                  (body-joint-count body) 0
                  (body-island-id body) +null-index+
                  (body-island-index body) +null-index+
                  (body-body-move-index body) +null-index+
                  (body-id body) body-id
                  (body-mass body) 0f0
                  (body-inertia body) 0f0
                  (body-sleep-threshold body) (body-def-sleep-threshold def)
                  (body-sleep-time body) 0f0
                  (body-safety-factor body) (body-def-safety-factor def)
                  (body-type body) (body-def-type def)
                  (body-flags body) (body-sim-flags body-sim))

            ;; dynamic and kinematic bodies that are enabled need a island
            (when (>= set-id +awake-set+)
              (create-island-for-body world set-id body))

            (%body-validate (validate-solver-sets world))

            (make-body-id (1+ body-id) (world-world-id world) (body-generation body))))))))

(defun wake-body (world body)
  "b2WakeBody: wake BODY's sleeping solver set; true if it was asleep. Careful:
this moves body sims, states, joints and contacts."
  (declare (type world world) (type body body))
  (cond ((>= (body-set-index body) +first-sleeping-set+)
         (wake-solver-set world (body-set-index body))
         (%body-validate (validate-solver-sets world))
         t)
        (t nil)))

(defun destroy-body (body-id)
  "b2DestroyBody: destroy a body with its joints, contacts, shapes and chains."
  (declare (type body-id body-id))
  (let ((world (get-world-locked (body-id-world0 body-id))))
    (unless world
      (return-from destroy-body nil))
    (let ((body (get-body-full-id world body-id)))
      ;; destroy the attached joints
      (let ((joints (world-joints world)))
        (%do-body-edges (joint-id edge-index (body-head-joint-key body)
                        joint (joint-array-ref joints joint-id)
                        (joint-edge-next-key joint edge-index))
          ;; careful because this modifies the list being traversed
          (destroy-joint-internal world joint)))

      ;; destroy all contacts attached to this body
      (destroy-body-contacts world body)

      ;; destroy the attached shapes and their broad-phase proxies
      (%do-body-shapes (shape world body)
        (when (/= (shape-sensor-index shape) +null-index+)
          (destroy-sensor world shape))
        (destroy-shape-proxy shape (world-broad-phase world))
        ;; return shape to free list
        (free-id (world-shape-id-pool world) (shape-id shape))
        (setf (shape-id shape) +null-index+))

      ;; destroy the attached chains; their shapes have already been destroyed above
      (let ((chain-id (body-head-chain-id body))
            (chains (world-chain-shapes world)))
        (declare (type i32 chain-id))
        (loop while (/= chain-id +null-index+)
              do (let ((chain (chain-shape-array-ref chains chain-id)))
                   (free-chain-data chain)
                   ;; return chain to free list
                   (free-id (world-chain-id-pool world) chain-id)
                   (setf (chain-shape-id chain) +null-index+)
                   (setf chain-id (chain-shape-next-chain-id chain)))))

      (remove-body-from-island world body)

      ;; remove the body sim from the solver set that owns it
      (let* ((set (%body-solver-set world (body-set-index body)))
             (moved-body (remove-body-sim world set (body-local-index body))))
        (when moved-body
          (refresh-body-contact-indices world moved-body))

        ;; remove the body state from the awake set
        (cond ((= (body-set-index body) +awake-set+)
               (body-state-array-remove-swap (solver-set-body-states set) (body-local-index body)))
              ((and (>= (solver-set-set-index set) +first-sleeping-set+)
                    (= (body-sim-array-count (solver-set-body-sims set)) 0))
               ;; remove the solver set if it is empty
               (destroy-solver-set world (solver-set-set-index set)))))

      ;; free body and id (preserve body generation)
      (free-id (world-body-id-pool world) (body-id body))
      (setf (body-set-index body) +null-index+
            (body-local-index body) +null-index+
            (body-id body) +null-index+)

      (%body-validate (validate-solver-sets world))))
  nil)

(defun body-get-contact-capacity (body-id)
  "b2Body_GetContactCapacity"
  (declare (type body-id body-id))
  (let ((world (get-world-locked (body-id-world0 body-id))))
    (unless world
      (return-from body-get-contact-capacity 0))
    ;; conservative and fast
    (body-contact-count (get-body-full-id world body-id))))

(defun body-get-contact-data (body-id contact-data capacity)
  "b2Body_GetContactData: fill the CONTACT-DATA objects of the vector
CONTACT-DATA with the body's touching contacts, at most CAPACITY; return the count."
  (declare (type body-id body-id) (type vector contact-data) (type i32 capacity))
  (let ((world (get-world-locked (body-id-world0 body-id))))
    (unless world
      (return-from body-get-contact-data 0))
    (let* ((body (get-body-full-id world body-id))
           (world0 (body-id-world0 body-id))
           (contacts (world-contacts world))
           (shapes (world-shapes world))
           (contact-key (body-head-contact-key body))
           (index 0))
      (declare (type i32 contact-key index))
      (loop while (and (/= contact-key +null-index+) (< index capacity))
            do (let* ((contact-id (ash contact-key -1))
                      (edge-index (logand contact-key 1))
                      (contact (contact-array-ref contacts contact-id)))
                 ;; is the contact touching?
                 (when (/= 0 (logand (contact-flags contact) +contact-touching-flag+))
                   (let ((shape-a (shape-array-ref shapes (contact-shape-id-a contact)))
                         (shape-b (shape-array-ref shapes (contact-shape-id-b contact)))
                         (data (aref contact-data index)))
                     (declare (type contact-data data))
                     (setf (contact-data-contact-id data)
                           (make-contact-id (1+ (contact-contact-id contact)) world0
                                            (contact-generation contact))
                           (contact-data-shape-id-a data)
                           (make-shape-id (1+ (shape-id shape-a)) world0 (shape-generation shape-a))
                           (contact-data-shape-id-b data)
                           (make-shape-id (1+ (shape-id shape-b)) world0 (shape-generation shape-b)))
                     (copy-manifold-into (contact-data-manifold data)
                                         (contact-sim-manifold (get-contact-sim world contact)))
                     (incf index)))
                 (setf contact-key (contact-edge-next-key contact edge-index))))
      (b2-assert (<= index capacity))
      index)))

(defun body-compute-bounds (body-id)
  "b2Body_ComputeBounds: the union of the AABBs of the body's shapes, or for a
body without shapes the float box bracketing its origin (4 values)."
  (declare (type body-id body-id))
  (let ((world (get-world-locked (body-id-world0 body-id))))
    (unless world
      (return-from body-compute-bounds (values 0f0 0f0 0f0 0f0)))
    (let ((body (get-body-full-id world body-id)))
      (when (= (body-head-shape-id body) +null-index+)
        ;; no shapes: bracket the body origin so the box still contains the
        ;; true position far away
        (multiple-value-bind (px py) (get-body-transform world (body-id body))
          (return-from body-compute-bounds
            (values (round-down-float px) (round-down-float py)
                    (round-up-float px) (round-up-float py)))))
      (let* ((shapes (world-shapes world))
             (shape (shape-array-ref shapes (body-head-shape-id body))))
        (vlet* (((bounds aabb) (shape-aabb shape)))
          (declare (type single-float bounds.lx bounds.ly bounds.ux bounds.uy))
          (loop while (/= (shape-next-shape-id shape) +null-index+)
                do (setf shape (shape-array-ref shapes (shape-next-shape-id shape)))
                   (setf bounds (aabb-union bounds (shape-aabb shape))))
          bounds)))))

(defun update-inverse-inertia (body body-sim)
  "b2UpdateInverseInertia (static)"
  (declare (type body body) (type body-sim body-sim))
  (setf (body-sim-inv-inertia body-sim)
        (if (and (> (body-inertia body) 0f0)
                 (= 0 (logand (body-flags body) +fixed-rotation+)))
            (/ 1f0 (body-inertia body))
            0f0))
  nil)

(defun %invalidate-contact-transforms (world body)
  "Clear b2_simRelativeTransformValid on the contact sims of BODY's contacts
(the last loop of b2UpdateBodyMassData and b2Body_SetMassData)."
  (declare (type world world) (type body body))
  (let ((contacts (world-contacts world)))
    (%do-body-edges (contact-id edge-index (body-head-contact-key body)
                    contact (contact-array-ref contacts contact-id)
                    (contact-edge-next-key contact edge-index))
      (let ((contact-sim (get-contact-sim world contact)))
        (setf (contact-sim-sim-flags contact-sim)
              (logandc2 (contact-sim-sim-flags contact-sim) +sim-relative-transform-valid+))))))

(defmacro %accumulate-extents (body-sim world body cx cy)
  "The extents loop: min/max of b2ComputeShapeExtent(shape, (CX, CY)) over BODY's shapes."
  (let ((s (gensym "S")) (lo (gensym "MIN")) (hi (gensym "MAX")))
    `(%do-body-shapes (,s ,world ,body)
       (multiple-value-bind (,lo ,hi) (compute-shape-extent ,s (v2 ,cx ,cy))
         (setf (body-sim-min-extent ,body-sim) (fmin (body-sim-min-extent ,body-sim) ,lo)
               (body-sim-max-extent ,body-sim) (fmax (body-sim-max-extent ,body-sim) ,hi))))))

(defun update-body-mass-data (world body)
  "b2UpdateBodyMassData: recompute BODY's mass, center of mass, rotational
inertia and extents from its shapes."
  (declare (type world world) (type body body))
  (let ((body-sim (get-body-sim world body)))
    ;; mass is no longer dirty
    (setf (body-flags body) (logandc2 (body-flags body) +dirty-mass+))

    ;; compute mass data from shapes; each shape has its own density
    (setf (body-mass body) 0f0
          (body-inertia body) 0f0
          (body-sim-inv-mass body-sim) 0f0
          (body-sim-inv-inertia body-sim) 0f0
          (body-sim-local-center body-sim) (v2 0f0 0f0)
          (body-sim-min-extent body-sim) (huge)
          (body-sim-max-extent body-sim) 0f0)

    ;; static and kinematic sims have zero mass
    (when (/= (body-type body) +dynamic-body+)
      (setf (body-sim-center body-sim) (body-sim-transform-p body-sim)
            (body-sim-center0 body-sim) (body-sim-center body-sim))
      ;; need extents for kinematic bodies for sleeping to work correctly
      (when (= (body-type body) +kinematic-body+)
        (%accumulate-extents body-sim world body 0f0 0f0))
      (return-from update-body-mass-data nil))

    (let* ((shape-count (body-shape-count body))
           ;; b2MassData masses[shapeCount] as 4 floats each: mass, center x y,
           ;; rotational inertia
           (masses (make-array (* 4 shape-count) :element-type 'single-float
                                                 :initial-element 0f0))
           (lcx 0f0) (lcy 0f0))
      (declare (dynamic-extent masses) (type single-float lcx lcy))
      ;; accumulate mass over all shapes
      (let ((shape-index 0))
        (declare (type fixnum shape-index))
        (%do-body-shapes (s world body :next-first t)
          (cond ((= (shape-density s) 0f0)
                 (fill masses 0f0 :start (* 4 shape-index) :end (* 4 (1+ shape-index))))
                (t
                 (multiple-value-bind (mass cx cy rotational-inertia) (compute-shape-mass s)
                   (declare (type single-float mass cx cy rotational-inertia))
                   (setf (body-mass body) (+ (body-mass body) mass))
                   (setf (values lcx lcy) (v2-mul-add (v2 lcx lcy) mass (v2 cx cy)))
                   (setf (aref masses (* 4 shape-index)) mass
                         (aref masses (+ (* 4 shape-index) 1)) cx
                         (aref masses (+ (* 4 shape-index) 2)) cy
                         (aref masses (+ (* 4 shape-index) 3)) rotational-inertia))))
          (incf shape-index)))

      ;; compute center of mass
      (when (> (body-mass body) 0f0)
        (setf (body-sim-inv-mass body-sim) (/ 1f0 (body-mass body)))
        (setf (values lcx lcy) (v2-scale (body-sim-inv-mass body-sim) (v2 lcx lcy))))

      ;; second loop to accumulate the rotational inertia about the center of mass
      (dotimes (shape-index shape-count)
        (let ((mass (aref masses (* 4 shape-index))))
          (unless (= mass 0f0)
            ;; shift to center of mass; this is safe because it can only increase
            (vlet* (((offset v2) (v2- (v2 lcx lcy) (v2 (aref masses (+ (* 4 shape-index) 1))
                                                        (aref masses (+ (* 4 shape-index) 2)))))
                    (inertia (+ (aref masses (+ (* 4 shape-index) 3))
                                (* mass (v2-dot offset offset)))))
              (declare (type single-float offset.x offset.y inertia))
              (setf (body-inertia body) (+ (body-inertia body) inertia))))))

      (b2-assert (>= (body-inertia body) 0f0))

      (update-inverse-inertia body body-sim)

      ;; move center of mass
      (multiple-value-bind (old-cx old-cy) (body-sim-center body-sim)
        (setf (body-sim-local-center body-sim) (v2 lcx lcy))
        (setf (body-sim-center body-sim)
              (wxf-point (body-sim-transform body-sim) (body-sim-local-center body-sim)))
        (setf (body-sim-center0 body-sim) (body-sim-center body-sim))

        ;; update center of mass velocity
        (multiple-value-bind (state states) (get-body-state world body)
          (when state
            (vlet* (((delta-linear v2)
                     (v2-cross-sv (body-state-angular-velocity states state)
                                  (pos-sub (body-sim-center body-sim) (v2 old-cx old-cy)))))
              (setf (body-state-linear-velocity states state)
                    (v2+ (body-state-linear-velocity states state) delta-linear))))))

      ;; compute body extents relative to center of mass
      (%accumulate-extents body-sim world body lcx lcy)

      ;; when the center of mass changes, any cached contact manifold becomes invalid
      (%invalidate-contact-transforms world body)))
  nil)

(defmacro %with-body ((world body) body-id &body forms)
  "Bind WORLD (b2GetWorld) and BODY (b2GetBodyFullId) for the public BODY-ID."
  `(let* ((,world (get-world (body-id-world0 ,body-id)))
          (,body (get-body-full-id ,world ,body-id)))
     (declare (type world ,world) (type body ,body) (ignorable ,body))
     ,@forms))

(defmacro %with-body-locked ((world body) body-id block &body forms)
  "Bind WORLD (b2GetWorldLocked: return NIL from BLOCK when locked) and BODY."
  `(let ((,world (get-world-locked (body-id-world0 ,body-id))))
     (unless ,world
       (return-from ,block nil))
     (let ((,body (get-body-full-id ,world ,body-id)))
       (declare (type world ,world) (type body ,body) (ignorable ,body))
       ,@forms)))

(defun body-get-position (body-id)
  "b2Body_GetPosition: the body origin, a b2Pos (2 doubles)."
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (multiple-value-bind (px py) (get-body-transform-quick world body)
      (values px py))))

(defun body-get-rotation (body-id)
  "b2Body_GetRotation: (values c s)."
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (multiple-value-bind (px py c s) (get-body-transform-quick world body)
      (declare (ignore px py))
      (values c s))))

(defun body-get-transform (body-id)
  "b2Body_GetTransform: the world transform (px py double, c s)."
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (get-body-transform-quick world body)))

(defvfun body-get-local-point (body-id (world-point v2 double-float))
  "b2Body_GetLocalPoint: a world position to a (single) point local to the body."
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (vlet* (((transform xf) (get-body-transform-quick world body)))
      (wxf-inv-point transform world-point))))

(defvfun body-get-world-point (body-id (local-point v2 single-float))
  "b2Body_GetWorldPoint: a local point to a world position (doubles)."
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (vlet* (((transform xf) (get-body-transform-quick world body)))
      (wxf-point transform local-point))))

(defvfun body-get-local-vector (body-id (world-vector v2 single-float))
  "b2Body_GetLocalVector"
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (multiple-value-bind (px py c s) (get-body-transform-quick world body)
      (declare (ignore px py))
      (rot-inv-rotate (rot c s) world-vector))))

(defvfun body-get-world-vector (body-id (local-vector v2 single-float))
  "b2Body_GetWorldVector"
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (multiple-value-bind (px py c s) (get-body-transform-quick world body)
      (declare (ignore px py))
      (rot-rotate (rot c s) local-vector))))

(defvfun body-set-transform (body-id (position v2 double-float) (rotation rot single-float))
  "b2Body_SetTransform: teleport the body; updates its shapes' AABBs and moves
their proxies when they leave their fat AABBs."
  (declare (type body-id body-id))
  (%body-check-input %body-set-transform (pos-valid-p position))
  (%body-check-input %body-set-transform (rot-valid-p rotation))
  (b2-assert (body-is-valid body-id))
  (%with-body (world body) body-id
    (b2-assert (not (world-locked world)))
    (let ((body-sim (get-body-sim world body))
          (broad-phase (world-broad-phase world))
          (fat-aabbs (world-fat-aabbs world)))
      (setf (body-sim-transform-p body-sim) position
            (body-sim-transform-q body-sim) rotation)
      (setf (body-sim-center body-sim)
            (wxf-point (body-sim-transform body-sim) (body-sim-local-center body-sim)))
      (setf (body-sim-rotation0 body-sim) (body-sim-transform-q body-sim)
            (body-sim-center0 body-sim) (body-sim-center body-sim))
      (vlet* (((transform xf) (body-sim-transform body-sim))
              (speculative-distance (speculative-distance)))
        (%do-body-shapes (shape world body)
          (let ((shape-id (shape-id shape)))
            (vlet* (((bounds aabb) (compute-fat-shape-aabb shape transform speculative-distance)))
              (declare (type single-float bounds.lx bounds.ly bounds.ux bounds.uy))
              (setf (shape-aabb shape) bounds)
              (unless (aabb-contains-p (aabb-array-ref fat-aabbs shape-id) bounds)
                (let ((margin (shape-aabb-margin shape)))
                  (vlet* (((fat aabb) (aabb (- bounds.lx margin) (- bounds.ly margin)
                                            (+ bounds.ux margin) (+ bounds.uy margin))))
                    (setf (aabb-array-ref fat-aabbs shape-id) fat)
                    ;; the body could be disabled
                    (when (/= (shape-proxy-key shape) +null-index+)
                      (broad-phase-move-proxy broad-phase (shape-proxy-key shape) fat)))))))))))
  nil)

(defun body-get-linear-velocity (body-id)
  "b2Body_GetLinearVelocity: (values vx vy); zero for a body without state."
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (multiple-value-bind (state states) (get-body-state world body)
      (if state
          (body-state-linear-velocity states state)
          (values 0f0 0f0)))))

(defun body-get-angular-velocity (body-id)
  "b2Body_GetAngularVelocity"
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (multiple-value-bind (state states) (get-body-state world body)
      (if state
          (body-state-angular-velocity states state)
          0f0))))

(defvfun body-set-linear-velocity (body-id (linear-velocity v2 single-float))
  "b2Body_SetLinearVelocity"
  (declare (type body-id body-id))
  (%body-check-input %body-set-linear-velocity (v2-valid-p linear-velocity))
  (%with-body (world body) body-id
    (when (= (body-type body) +static-body+)
      (return-from %body-set-linear-velocity nil))
    (when (> (v2-length-squared linear-velocity) 0f0)
      (wake-body world body))
    (multiple-value-bind (state states) (get-body-state world body)
      (when state
        (setf (body-state-linear-velocity states state) linear-velocity))))
  nil)

(defun body-set-angular-velocity (body-id angular-velocity)
  "b2Body_SetAngularVelocity"
  (declare (type body-id body-id) (type single-float angular-velocity))
  (%body-check-input body-set-angular-velocity (valid-float-p angular-velocity))
  (%with-body (world body) body-id
    (when (or (= (body-type body) +static-body+)
              (/= 0 (logand (body-flags body) +fixed-rotation+)))
      (return-from body-set-angular-velocity nil))
    (when (/= angular-velocity 0f0)
      (wake-body world body))
    (multiple-value-bind (state states) (get-body-state world body)
      (when state
        (setf (body-state-angular-velocity states state) angular-velocity))))
  nil)

(defun %%set-target-transform (world body px py c s time-step wake)
  "The work of b2Body_SetTargetTransform on BODY of WORLD, target (px py c s)."
  (declare (type world world) (type body body) (type double-float px py)
           (type single-float c s time-step))
  (when (= (body-set-index body) +disabled-set+)
    (return-from %%set-target-transform nil))
  (when (or (= (body-type body) +static-body+) (<= time-step 0f0))
    (return-from %%set-target-transform nil))
  (when (and (/= (body-set-index body) +awake-set+) (not wake))
    (return-from %%set-target-transform nil))
  (let* ((sim (get-body-sim world body))
         (fixed-rotation (/= 0 (logand (body-flags body) +fixed-rotation+))))
    ;; linear velocity: the center difference is taken in world precision, then demoted
    (vlet* (((target-center-transform xf)
             (if fixed-rotation
                 (multiple-value-bind (qc qs) (body-sim-transform-q sim) (values px py qc qs))
                 (values px py c s)))
            ((delta v2) (pos-sub (wxf-point target-center-transform (body-sim-local-center sim))
                                 (body-sim-center sim)))
            (inv-time-step (/ 1f0 time-step))
            ((linear-velocity v2) (v2-scale inv-time-step delta))
            ;; angular velocity
            ((q1 rot) (body-sim-transform-q sim))
            ((q2 rot) (rot c s))
            (delta-angle (rot-relative-angle q1 q2))
            (angular-velocity (if fixed-rotation 0f0 (* inv-time-step delta-angle))))
      (declare (type single-float delta.x delta.y inv-time-step linear-velocity.x linear-velocity.y
                     delta-angle angular-velocity))
      ;; early out if the body is asleep already and the desired movement is small
      (when (/= (body-set-index body) +awake-set+)
        (let ((max-velocity (+ (v2-length linear-velocity)
                               (* (abs angular-velocity) (body-sim-max-extent sim)))))
          ;; return if velocity would be sleepy
          (when (< max-velocity (body-sleep-threshold body))
            (return-from %%set-target-transform nil))
          ;; must wake for state to exist
          (wake-body world body)))
      (b2-assert (= (body-set-index body) +awake-set+))
      (multiple-value-bind (state states) (get-body-state world body)
        (setf (body-state-linear-velocity states state) linear-velocity
              (body-state-angular-velocity states state) angular-velocity))))
  nil)

(defvfun body-set-target-transform (body-id (target xf) time-step wake)
  "b2Body_SetTargetTransform: set the velocities that move the body to the
world transform TARGET (px py double, c s) in TIME-STEP."
  (declare (type body-id body-id) (type double-float target.px target.py)
           (type single-float target.c target.s time-step))
  (%body-check-input %body-set-target-transform (world-xf-valid-p target))
  (%body-check-input %body-set-target-transform (valid-float-p time-step))
  (%with-body (world body) body-id
    (%%set-target-transform world body target.px target.py target.c target.s time-step wake)))

(defun %%local-point-velocity (world body lx ly)
  "The work of b2Body_GetLocalPointVelocity."
  (declare (type world world) (type body body) (type single-float lx ly))
  (multiple-value-bind (state states) (get-body-state world body)
    (unless state
      (return-from %%local-point-velocity (values 0f0 0f0)))
    (let ((body-sim (get-body-sim world body)))
      (vlet* (((r v2) (rot-rotate (body-sim-transform-q body-sim)
                                  (v2- (v2 lx ly) (body-sim-local-center body-sim)))))
        (declare (type single-float r.x r.y))
        (v2+ (body-state-linear-velocity states state)
             (v2-cross-sv (body-state-angular-velocity states state) r))))))

(defvfun body-get-local-point-velocity (body-id (local-point v2 single-float))
  "b2Body_GetLocalPointVelocity: the velocity of a point given in body coordinates."
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (%%local-point-velocity world body local-point.x local-point.y)))

(defun %%world-point-velocity (world body px py)
  "The work of b2Body_GetWorldPointVelocity."
  (declare (type world world) (type body body) (type double-float px py))
  (multiple-value-bind (state states) (get-body-state world body)
    (unless state
      (return-from %%world-point-velocity (values 0f0 0f0)))
    (let ((body-sim (get-body-sim world body)))
      (vlet* (((r v2) (pos-sub (v2 px py) (body-sim-center body-sim))))
        (declare (type single-float r.x r.y))
        (v2+ (body-state-linear-velocity states state)
             (v2-cross-sv (body-state-angular-velocity states state) r))))))

(defvfun body-get-world-point-velocity (body-id (world-point v2 double-float))
  "b2Body_GetWorldPointVelocity: the velocity of a world position."
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (%%world-point-velocity world body world-point.x world-point.y)))

(defmacro %apply-preamble (block world body wake)
  "The common start of the b2Body_Apply* functions: return unless dynamic and
enabled; wake if asked."
  `(progn
     (when (or (/= (body-type ,body) +dynamic-body+) (= (body-set-index ,body) +disabled-set+))
       (return-from ,block nil))
     (when (and ,wake (>= (body-set-index ,body) +first-sleeping-set+))
       (wake-body ,world ,body))))

(defun %%apply-force (world body fx fy px py wake)
  "The work of b2Body_ApplyForce (PX PY a world position, doubles)."
  (declare (type world world) (type body body) (type single-float fx fy)
           (type double-float px py))
  (%apply-preamble %%apply-force world body wake)
  (when (= (body-set-index body) +awake-set+)
    (let ((body-sim (get-body-sim world body)))
      (setf (body-sim-force body-sim) (v2+ (body-sim-force body-sim) (v2 fx fy)))
      (setf (body-sim-torque body-sim)
            (+ (body-sim-torque body-sim)
               (v2-cross (pos-sub (v2 px py) (body-sim-center body-sim)) (v2 fx fy))))))
  nil)

(defvfun body-apply-force (body-id (force v2 single-float) (point v2 double-float) wake)
  "b2Body_ApplyForce: a force at the world position POINT."
  (declare (type body-id body-id))
  (%body-check-input %body-apply-force (v2-valid-p force))
  (%body-check-input %body-apply-force (pos-valid-p point))
  (%with-body (world body) body-id
    (%%apply-force world body force.x force.y point.x point.y wake)))

(defvfun body-apply-force-to-center (body-id (force v2 single-float) wake)
  "b2Body_ApplyForceToCenter"
  (declare (type body-id body-id))
  (%body-check-input %body-apply-force-to-center (v2-valid-p force))
  (%with-body (world body) body-id
    (%apply-preamble %body-apply-force-to-center world body wake)
    (when (= (body-set-index body) +awake-set+)
      (let ((body-sim (get-body-sim world body)))
        (setf (body-sim-force body-sim) (v2+ (body-sim-force body-sim) force)))))
  nil)

(defun body-apply-torque (body-id torque wake)
  "b2Body_ApplyTorque"
  (declare (type body-id body-id) (type single-float torque))
  (%body-check-input body-apply-torque (valid-float-p torque))
  (%with-body (world body) body-id
    (%apply-preamble body-apply-torque world body wake)
    (when (= (body-set-index body) +awake-set+)
      (let ((body-sim (get-body-sim world body)))
        (setf (body-sim-torque body-sim) (+ (body-sim-torque body-sim) torque)))))
  nil)

(defun body-clear-forces (body-id)
  "b2Body_ClearForces"
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (let ((body-sim (get-body-sim world body)))
      (setf (body-sim-force body-sim) (v2 0f0 0f0)
            (body-sim-torque body-sim) 0f0)))
  nil)

(defun %%apply-linear-impulse (world body ix iy px py wake)
  "The work of b2Body_ApplyLinearImpulse (PX PY a world position, doubles)."
  (declare (type world world) (type body body) (type single-float ix iy)
           (type double-float px py))
  (%apply-preamble %%apply-linear-impulse world body wake)
  (when (= (body-set-index body) +awake-set+)
    (let* ((local-index (body-local-index body))
           (set (%body-solver-set world +awake-set+))
           (states (body-state-array-data (solver-set-body-states set)))
           (body-sim (body-sim-array-ref (solver-set-body-sims set) local-index)))
      (setf (body-state-linear-velocity states local-index)
            (v2-mul-add (body-state-linear-velocity states local-index)
                        (body-sim-inv-mass body-sim) (v2 ix iy)))
      (setf (body-state-angular-velocity states local-index)
            (+ (body-state-angular-velocity states local-index)
               (* (body-sim-inv-inertia body-sim)
                  (v2-cross (pos-sub (v2 px py) (body-sim-center body-sim)) (v2 ix iy)))))
      (limit-velocity states local-index (world-max-linear-speed world))))
  nil)

(defvfun body-apply-linear-impulse (body-id (impulse v2 single-float) (point v2 double-float) wake)
  "b2Body_ApplyLinearImpulse: an impulse at the world position POINT."
  (declare (type body-id body-id))
  (%body-check-input %body-apply-linear-impulse (v2-valid-p impulse))
  (%body-check-input %body-apply-linear-impulse (pos-valid-p point))
  (%with-body (world body) body-id
    (%%apply-linear-impulse world body impulse.x impulse.y point.x point.y wake)))

(defun %%apply-linear-impulse-to-center (world body ix iy wake)
  "The work of b2Body_ApplyLinearImpulseToCenter."
  (declare (type world world) (type body body) (type single-float ix iy))
  (%apply-preamble %%apply-linear-impulse-to-center world body wake)
  (when (= (body-set-index body) +awake-set+)
    (let* ((local-index (body-local-index body))
           (set (%body-solver-set world +awake-set+))
           (states (body-state-array-data (solver-set-body-states set)))
           (body-sim (body-sim-array-ref (solver-set-body-sims set) local-index)))
      (setf (body-state-linear-velocity states local-index)
            (v2-mul-add (body-state-linear-velocity states local-index)
                        (body-sim-inv-mass body-sim) (v2 ix iy)))
      (limit-velocity states local-index (world-max-linear-speed world))))
  nil)

(defvfun body-apply-linear-impulse-to-center (body-id (impulse v2 single-float) wake)
  "b2Body_ApplyLinearImpulseToCenter"
  (declare (type body-id body-id))
  (%body-check-input %body-apply-linear-impulse-to-center (v2-valid-p impulse))
  (%with-body (world body) body-id
    (%%apply-linear-impulse-to-center world body impulse.x impulse.y wake)))

(defun %%apply-angular-impulse (world body impulse wake)
  "The work of b2Body_ApplyAngularImpulse."
  (declare (type world world) (type body body) (type single-float impulse))
  (%apply-preamble %%apply-angular-impulse world body wake)
  (when (= (body-set-index body) +awake-set+)
    (let* ((local-index (body-local-index body))
           (set (%body-solver-set world +awake-set+))
           (states (body-state-array-data (solver-set-body-states set)))
           (body-sim (body-sim-array-ref (solver-set-body-sims set) local-index)))
      (setf (body-state-angular-velocity states local-index)
            (+ (body-state-angular-velocity states local-index)
               (* (body-sim-inv-inertia body-sim) impulse)))))
  nil)

(defun body-apply-angular-impulse (body-id impulse wake)
  "b2Body_ApplyAngularImpulse"
  (declare (type body-id body-id) (type single-float impulse))
  (%body-check-input body-apply-angular-impulse (valid-float-p impulse))
  (b2-assert (body-is-valid body-id))
  (%with-body (world body) body-id
    (%%apply-angular-impulse world body impulse wake)))

(defun body-get-type (body-id)
  "b2Body_GetType: +STATIC-BODY+, +KINEMATIC-BODY+ or +DYNAMIC-BODY+."
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (body-type body)))

(declaim (inline %set-dynamic-flag))
(defun %set-dynamic-flag (body type)
  (declare (type body body) (type body-type type))
  (setf (body-flags body)
        (if (= type +dynamic-body+)
            (logior (body-flags body) +dynamic-flag+)
            (logandc2 (body-flags body) +dynamic-flag+))))

(defun body-set-type (body-id type)
  "b2Body_SetType: change the body type. Destroys the body's contacts, wakes
it, moves it and its joints between solver sets and islands, and recreates its
shape proxies in the tree of the new type."
  (declare (type body-id body-id) (type body-type type))
  (%with-body (world body) body-id
    (let ((original-type (body-type body))
          (bodies (world-bodies world))
          (joints (world-joints world)))
      (when (= original-type type)
        (return-from body-set-type nil))

      ;; stage 1: skip disabled bodies
      (when (= (body-set-index body) +disabled-set+)
        ;; disabled bodies don't change solver sets or islands when they change type
        (setf (body-type body) type)
        (%set-dynamic-flag body type)
        (sync-body-flags world body)
        ;; body type affects the mass properties
        (update-body-mass-data world body)
        (return-from body-set-type nil))

      ;; stage 2: destroy all contacts
      (destroy-body-contacts world body)

      ;; stage 3: wake this body (does nothing if body is static), otherwise it
      ;; will also wake all bodies in the same sleeping solver set
      (wake-body world body)

      ;; stage 4: move joints to temporary storage
      (let ((static-set (%body-solver-set world +static-set+)))
        (%do-body-edges (joint-id edge-index (body-head-joint-key body)
                        joint (joint-array-ref joints joint-id)
                        (joint-edge-next-key joint edge-index))
          ;; joint may be disabled by other body
          (unless (= (joint-set-index joint) +disabled-set+)
            ;; wake attached bodies; the wake-body above does not wake bodies
            ;; attached to a static body, and the body may have no joints
            (let ((body-a (body-array-ref bodies (joint-edge-body-id joint 0)))
                  (body-b (body-array-ref bodies (joint-edge-body-id joint 1))))
              (wake-body world body-a)
              (wake-body world body-b))
            ;; remove joint from island
            (unlink-joint world joint)
            ;; transfer all joints to the static set so they can be added to the
            ;; constraint graph below and acquire consistent colors
            (let ((joint-source-set (%body-solver-set world (joint-set-index joint))))
              (transfer-joint world static-set joint-source-set joint))))

        ;; stage 5: change the body type and transfer the body
        (setf (body-type body) type)
        (%set-dynamic-flag body type)

        (let* ((awake-set (%body-solver-set world +awake-set+))
               (source-set (%body-solver-set world (body-set-index body)))
               (target-set (if (= type +static-body+) static-set awake-set)))
          ;; transfer body
          (transfer-body world target-set source-set body)

          ;; stage 6: update island participation for the body
          (cond ((= original-type +static-body+)
                 ;; create island for body
                 (create-island-for-body world +awake-set+ body))
                ((= type +static-body+)
                 ;; remove body from island
                 (remove-body-from-island world body)))

          ;; stage 7: transfer joints to the target set
          (%do-body-edges (joint-id edge-index (body-head-joint-key body)
                          joint (joint-array-ref joints joint-id)
                          (joint-edge-next-key joint edge-index))
            ;; joint may be disabled by other body
            (unless (= (joint-set-index joint) +disabled-set+)
              ;; all joints were transferred to the static set in an earlier stage
              (b2-assert (= (joint-set-index joint) +static-set+))
              (let ((body-a (body-array-ref bodies (joint-edge-body-id joint 0)))
                    (body-b (body-array-ref bodies (joint-edge-body-id joint 1))))
                (b2-assert (or (= (body-set-index body-a) +static-set+)
                               (= (body-set-index body-a) +awake-set+)))
                (b2-assert (or (= (body-set-index body-b) +static-set+)
                               (= (body-set-index body-b) +awake-set+)))
                (when (or (= (body-type body-a) +dynamic-body+)
                          (= (body-type body-b) +dynamic-body+))
                  (transfer-joint world awake-set static-set joint)))))))

      ;; recreate shape proxies in the broad-phase
      (vlet* (((transform xf) (get-body-transform-quick world body)))
        (%do-body-shapes (shape world body :next-first t)
          (destroy-shape-proxy shape (world-broad-phase world))
          (let ((force-pair-creation t))
            (create-shape-proxy world shape type transform force-pair-creation))))

      ;; relink all joints
      (%do-body-edges (joint-id edge-index (body-head-joint-key body)
                      joint (joint-array-ref joints joint-id)
                      (joint-edge-next-key joint edge-index))
        (let* ((other-edge-index (logxor edge-index 1))
               (other-body (body-array-ref bodies (joint-edge-body-id joint other-edge-index))))
          (unless (or (= (body-set-index other-body) +disabled-set+)
                      (and (/= (body-type body) +dynamic-body+)
                           (/= (body-type other-body) +dynamic-body+)))
            (link-joint world joint))))

      (sync-body-flags world body)

      ;; body type affects the mass
      (update-body-mass-data world body)

      (%body-validate (validate-solver-sets world))
      (%body-validate (validate-island world (body-island-id body)))))
  nil)

(defun body-set-name (body-id name)
  "b2Body_SetName: keep at most +NAME-LENGTH+ characters of NAME (NIL: none)."
  (declare (type body-id body-id) (type (or null string) name))
  (%with-body (world body) body-id
    (setf (body-name body) (%copy-name name)))
  nil)

(defun body-get-name (body-id)
  "b2Body_GetName: the name, \"\" if none."
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (body-name body)))

(defun body-set-user-data (body-id user-data)
  "b2Body_SetUserData"
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (setf (body-user-data body) user-data))
  nil)

(defun body-get-user-data (body-id)
  "b2Body_GetUserData"
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (body-user-data body)))

(defun body-get-mass (body-id)
  "b2Body_GetMass"
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (body-mass body)))

(defun body-get-rotational-inertia (body-id)
  "b2Body_GetRotationalInertia"
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (body-inertia body)))

(defun body-get-local-center (body-id)
  "b2Body_GetLocalCenter: (values x y)."
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (body-sim-local-center (get-body-sim world body))))

(defun body-get-world-center (body-id)
  "b2Body_GetWorldCenter: the center of mass, a b2Pos (2 doubles)."
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (body-sim-center (get-body-sim world body))))

(defun %%set-mass-data (world body mass cx cy rotational-inertia)
  "The work of b2Body_SetMassData."
  (declare (type world world) (type body body)
           (type single-float mass cx cy rotational-inertia))
  (let ((body-sim (get-body-sim world body)))
    (setf (body-mass body) mass
          (body-inertia body) rotational-inertia
          (body-sim-local-center body-sim) (v2 cx cy))
    (multiple-value-bind (old-cx old-cy) (body-sim-center body-sim)
      (vlet* (((center v2) (wxf-point (body-sim-transform body-sim) (v2 cx cy))))
        (setf (body-sim-center body-sim) center
              (body-sim-center0 body-sim) center))
      ;; update center of mass velocity
      (multiple-value-bind (state states) (get-body-state world body)
        (when state
          (vlet* (((delta-linear v2)
                   (v2-cross-sv (body-state-angular-velocity states state)
                                (pos-sub (body-sim-center body-sim) (v2 old-cx old-cy)))))
            (setf (body-state-linear-velocity states state)
                  (v2+ (body-state-linear-velocity states state) delta-linear))))))

    (setf (body-sim-inv-mass body-sim) (if (> (body-mass body) 0f0) (/ 1f0 (body-mass body)) 0f0))
    (update-inverse-inertia body body-sim)

    ;; update extents using the supplied mass center
    (setf (body-sim-min-extent body-sim) (huge)
          (body-sim-max-extent body-sim) 0f0)
    (%accumulate-extents body-sim world body cx cy)

    ;; when the center of mass changes, any cached contact manifold becomes invalid
    (%invalidate-contact-transforms world body)

    (setf (body-flags body) (logandc2 (body-flags body) +dirty-mass+)))
  nil)

(defun body-set-mass-data (body-id mass-data)
  "b2Body_SetMassData: override the mass properties with the MASS-DATA object."
  (declare (type body-id body-id) (type mass-data mass-data))
  (let ((mass (mass-data-mass mass-data))
        (rotational-inertia (mass-data-rotational-inertia mass-data)))
    (%body-check-input body-set-mass-data (and (valid-float-p mass) (>= mass 0f0)))
    (%body-check-input body-set-mass-data (and (valid-float-p rotational-inertia)
                                          (>= rotational-inertia 0f0)))
    (%body-check-input body-set-mass-data (v2-valid-p (mass-data-center mass-data)))
    (%with-body-locked (world body) body-id body-set-mass-data
      (multiple-value-bind (cx cy) (mass-data-center mass-data)
        (%%set-mass-data world body mass cx cy rotational-inertia))))
  nil)

(defun body-get-mass-data (body-id)
  "b2Body_GetMassData: (values mass center-x center-y rotational-inertia)."
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (multiple-value-bind (cx cy) (body-sim-local-center (get-body-sim world body))
      (values (body-mass body) cx cy (body-inertia body)))))

(defun body-update-mass-from-shapes (body-id)
  "b2Body_UpdateMassFromShapes"
  (declare (type body-id body-id))
  (%with-body-locked (world body) body-id body-update-mass-from-shapes
    (update-body-mass-data world body))
  nil)

(defmacro %define-sim-float-property (getter setter slot c-getter c-setter &key extra-checks)
  "A b2Body_Get/Set pair for a float slot of the body sim."
  `(progn
     (defun ,setter (body-id value)
       ,c-setter
       (declare (type body-id body-id) (type single-float value))
       (%body-check-input ,setter (and (valid-float-p value) ,@extra-checks))
       (%with-body-locked (world body) body-id ,setter
         (setf (,slot (get-body-sim world body)) value))
       nil)
     (defun ,getter (body-id)
       ,c-getter
       (declare (type body-id body-id))
       (%with-body (world body) body-id
         (,slot (get-body-sim world body))))))

(%define-sim-float-property body-get-linear-damping body-set-linear-damping body-sim-linear-damping
  "b2Body_GetLinearDamping" "b2Body_SetLinearDamping" :extra-checks ((>= value 0f0)))
(%define-sim-float-property body-get-angular-damping body-set-angular-damping body-sim-angular-damping
  "b2Body_GetAngularDamping" "b2Body_SetAngularDamping" :extra-checks ((>= value 0f0)))
(%define-sim-float-property body-get-gravity-scale body-set-gravity-scale body-sim-gravity-scale
  "b2Body_GetGravityScale" "b2Body_SetGravityScale")

(defun body-is-awake (body-id)
  "b2Body_IsAwake"
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (= (body-set-index body) +awake-set+)))

(defun body-set-awake (body-id awake)
  "b2Body_SetAwake: wake the body's solver set, or try to put its island to sleep."
  (declare (type body-id body-id))
  (%with-body-locked (world body) body-id body-set-awake
    (cond ((and awake (>= (body-set-index body) +first-sleeping-set+))
           (wake-body world body))
          ((and (not awake) (= (body-set-index body) +awake-set+))
           (let ((island (island-array-ref (world-islands world) (body-island-id body))))
             (when (> (island-constraint-remove-count island) 0)
               ;; must split the island before sleeping; this is expensive
               (split-island world (body-island-id body)))
             (try-sleep-island world (body-island-id body))))))
  nil)

(defun body-wake-touching (body-id)
  "b2Body_WakeTouching: wake the bodies this body has contacts with."
  (declare (type body-id body-id))
  (%with-body-locked (world body) body-id body-wake-touching
    (let ((contacts (world-contacts world))
          (shapes (world-shapes world))
          (bodies (world-bodies world)))
      (%do-body-edges (contact-id edge-index (body-head-contact-key body)
                      contact (contact-array-ref contacts contact-id)
                      (contact-edge-next-key contact edge-index))
        (let ((shape-a (shape-array-ref shapes (contact-shape-id-a contact)))
              (shape-b (shape-array-ref shapes (contact-shape-id-b contact))))
          (if (= (shape-body-id shape-a) (1- (body-id-index1 body-id)))
              (wake-body world (body-array-ref bodies (shape-body-id shape-b)))
              (wake-body world (body-array-ref bodies (shape-body-id shape-a))))))))
  nil)

(defun body-is-enabled (body-id)
  "b2Body_IsEnabled"
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (/= (body-set-index body) +disabled-set+)))

(defun body-is-sleeping-enabled (body-id)
  "b2Body_IsSleepingEnabled"
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (= (logand (body-flags body) +enable-sleep+) +enable-sleep+)))

(defun body-set-sleep-threshold (body-id sleep-threshold)
  "b2Body_SetSleepThreshold"
  (declare (type body-id body-id) (type single-float sleep-threshold))
  (%body-check-input body-set-sleep-threshold
                (and (valid-float-p sleep-threshold) (>= sleep-threshold 0f0)))
  (%with-body-locked (world body) body-id body-set-sleep-threshold
    (setf (body-sleep-threshold body) sleep-threshold))
  nil)

(defun body-get-sleep-threshold (body-id)
  "b2Body_GetSleepThreshold"
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (body-sleep-threshold body)))

(defun body-set-safety-factor (body-id safety-factor)
  "b2Body_SetSafetyFactor"
  (declare (type body-id body-id) (type single-float safety-factor))
  (%body-check-input body-set-safety-factor
                (and (valid-float-p safety-factor) (>= safety-factor 0f0)))
  (%with-body-locked (world body) body-id body-set-safety-factor
    (setf (body-safety-factor body) safety-factor))
  nil)

(defun body-get-safety-factor (body-id)
  "b2Body_GetSafetyFactor"
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (body-safety-factor body)))

(defun body-enable-sleeping (body-id enable-sleep)
  "b2Body_EnableSleeping"
  (declare (type body-id body-id))
  (%with-body-locked (world body) body-id body-enable-sleeping
    (let ((flag (= (logand (body-flags body) +enable-sleep+) +enable-sleep+)))
      (when (eq (and enable-sleep t) flag)
        (return-from body-enable-sleeping nil))
      (setf (body-flags body) (if enable-sleep
                                  (logior (body-flags body) +enable-sleep+)
                                  (logandc2 (body-flags body) +enable-sleep+)))
      (sync-body-flags world body)
      (unless enable-sleep
        (wake-body world body))))
  nil)

(defun body-disable (body-id)
  "b2Body_Disable: move the body, its joints and shapes out of the simulation."
  (declare (type body-id body-id))
  (%with-body-locked (world body) body-id body-disable
    (when (= (body-set-index body) +disabled-set+)
      (return-from body-disable nil))

    ;; destroy contacts and wake bodies touching this body; this avoids
    ;; floating bodies, and is necessary even for static bodies
    (destroy-body-contacts world body)

    ;; the current solver set of the body; disabled bodies and connected joints
    ;; are moved to the disabled set
    (let ((set (%body-solver-set world (body-set-index body)))
          (disabled-set (%body-solver-set world +disabled-set+))
          (joints (world-joints world)))
      ;; unlink joints and transfer them to the disabled set
      (%do-body-edges (joint-id edge-index (body-head-joint-key body)
                      joint (joint-array-ref joints joint-id)
                      (joint-edge-next-key joint edge-index))
        ;; joint may already be disabled by other body
        (unless (= (joint-set-index joint) +disabled-set+)
          (b2-assert (or (= (joint-set-index joint) (solver-set-set-index set))
                         (= (solver-set-set-index set) +static-set+)
                         (= (joint-set-index joint) +static-set+)))
          ;; remove joint from island
          (unlink-joint world joint)
          ;; transfer joint to disabled set
          (let ((joint-set (%body-solver-set world (joint-set-index joint))))
            (transfer-joint world disabled-set joint-set joint))))

      ;; remove shapes from the broad-phase
      (%do-body-shapes (shape world body :next-first t)
        (destroy-shape-proxy shape (world-broad-phase world)))

      ;; disabled bodies are not in an island; an empty island is destroyed
      (remove-body-from-island world body)

      ;; transfer body sim
      (transfer-body world disabled-set set body))

    (%body-validate (validate-connectivity world))
    (%body-validate (validate-solver-sets world)))
  nil)

(defun body-enable (body-id)
  "b2Body_Enable: bring a disabled body back into the simulation."
  (declare (type body-id body-id))
  (%with-body-locked (world body) body-id body-enable
    (when (/= (body-set-index body) +disabled-set+)
      (return-from body-enable nil))

    (let* ((disabled-set (%body-solver-set world +disabled-set+))
           (set-id (if (= (body-type body) +static-body+) +static-set+ +awake-set+))
           (target-set (%body-solver-set world set-id))
           (bodies (world-bodies world))
           (joints (world-joints world)))
      (transfer-body world target-set disabled-set body)

      ;; add shapes to the broad-phase
      (vlet* (((transform xf) (get-body-transform-quick world body)))
        (let ((proxy-type (body-type body))
              (force-pair-creation t))
          (%do-body-shapes (shape world body :next-first t)
            (create-shape-proxy world shape proxy-type transform force-pair-creation))))

      (when (/= set-id +static-set+)
        (create-island-for-body world set-id body))

      ;; transfer joints; if the other body is disabled, don't transfer;
      ;; if the other body is sleeping, wake it
      (%do-body-edges (joint-id edge-index (body-head-joint-key body)
                      joint (joint-array-ref joints joint-id)
                      (joint-edge-next-key joint edge-index))
        (b2-assert (= (joint-set-index joint) +disabled-set+))
        (b2-assert (= (joint-island-id joint) +null-index+))
        (let ((body-a (body-array-ref bodies (joint-edge-body-id joint 0)))
              (body-b (body-array-ref bodies (joint-edge-body-id joint 1))))
          (unless (or (= (body-set-index body-a) +disabled-set+)
                      (= (body-set-index body-b) +disabled-set+))
            ;; transfer joint first
            (let ((joint-set-id (cond ((and (/= (body-type body-a) +dynamic-body+)
                                            (/= (body-type body-b) +dynamic-body+))
                                       +static-set+)
                                      ((= (body-set-index body-a) +static-set+)
                                       (body-set-index body-b))
                                      (t (body-set-index body-a)))))
              (transfer-joint world (%body-solver-set world joint-set-id) disabled-set joint)
              ;; now that the joint is in the correct set, link it in the island
              (when (/= joint-set-id +static-set+)
                (link-joint world joint)))))))

    (%body-validate (validate-solver-sets world)))
  nil)

(defun body-set-fixed-rotation (body-id flag)
  "b2Body_SetFixedRotation"
  (declare (type body-id body-id))
  (%with-body-locked (world body) body-id body-set-fixed-rotation
    (let ((fixed-rotation (/= 0 (logand (body-flags body) +fixed-rotation+))))
      (when (eq fixed-rotation (and flag t))
        (return-from body-set-fixed-rotation nil))
      (setf (body-flags body) (if flag
                                  (logior (body-flags body) +fixed-rotation+)
                                  (logandc2 (body-flags body) +fixed-rotation+)))
      (sync-body-flags world body)
      (multiple-value-bind (state states) (get-body-state world body)
        (when (and state flag)
          (setf (body-state-angular-velocity states state) 0f0)))
      (update-inverse-inertia body (get-body-sim world body))))
  nil)

(defun body-is-fixed-rotation (body-id)
  "b2Body_IsFixedRotation"
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (/= 0 (logand (body-flags body) +fixed-rotation+))))

(defmacro %define-flag-setter (name mask c-name)
  "b2Body_SetBullet / b2Body_EnableContactRecycling: set or clear MASK."
  `(defun ,name (body-id flag)
     ,c-name
     (declare (type body-id body-id))
     (%with-body-locked (world body) body-id ,name
       (let ((new-flag (if flag ,mask 0)))
         (when (= (logand (body-flags body) ,mask) new-flag)
           (return-from ,name nil))
         (setf (body-flags body) (logior (logandc2 (body-flags body) ,mask) new-flag))
         (sync-body-flags world body)))
     nil))

(%define-flag-setter body-set-bullet +is-bullet+ "b2Body_SetBullet")

(defun body-is-bullet (body-id)
  "b2Body_IsBullet (reads the body sim's flag)"
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (/= 0 (logand (body-sim-flags (get-body-sim world body)) +is-bullet+))))

(%define-flag-setter body-enable-contact-recycling +body-enable-contact-recycling+
  "b2Body_EnableContactRecycling")

(defun body-is-contact-recycling-enabled (body-id)
  "b2Body_IsContactRecyclingEnabled"
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (/= 0 (logand (body-flags body) +body-enable-contact-recycling+))))

(defun body-enable-contact-events (body-id flag)
  "b2Body_EnableContactEvents: set enableContactEvents on all the body's shapes."
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (%do-body-shapes (shape world body)
      (setf (shape-enable-contact-events shape) (and flag t))))
  nil)

(defun body-enable-hit-events (body-id flag)
  "b2Body_EnableHitEvents: set enableHitEvents on all the body's shapes."
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (%do-body-shapes (shape world body)
      (setf (shape-enable-hit-events shape) (and flag t))))
  nil)

(defun body-get-world (body-id)
  "b2Body_GetWorld: the WORLD-ID of the body's world."
  (declare (type body-id body-id))
  (let ((world (get-world (body-id-world0 body-id))))
    (make-world-id (1+ (body-id-world0 body-id)) (world-generation world))))

(defun body-get-shape-count (body-id)
  "b2Body_GetShapeCount"
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (body-shape-count body)))

(defun body-get-shapes (body-id shape-array capacity)
  "b2Body_GetShapes: store at most CAPACITY shape ids in the vector
SHAPE-ARRAY; return the count."
  (declare (type body-id body-id) (type vector shape-array) (type i32 capacity))
  (%with-body (world body) body-id
    (let ((shape-id (body-head-shape-id body))
          (shape-count 0)
          (world0 (body-id-world0 body-id))
          (shapes (world-shapes world)))
      (declare (type i32 shape-id shape-count))
      (loop while (and (/= shape-id +null-index+) (< shape-count capacity))
            do (let ((shape (shape-array-ref shapes shape-id)))
                 (setf (aref shape-array shape-count)
                       (make-shape-id (1+ (shape-id shape)) world0 (shape-generation shape)))
                 (incf shape-count)
                 (setf shape-id (shape-next-shape-id shape))))
      shape-count)))

(defun body-get-joint-count (body-id)
  "b2Body_GetJointCount"
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (body-joint-count body)))

(defun body-get-joints (body-id joint-array capacity)
  "b2Body_GetJoints: store at most CAPACITY joint ids in the vector
JOINT-ARRAY; return the count."
  (declare (type body-id body-id) (type vector joint-array) (type i32 capacity))
  (%with-body (world body) body-id
    (let ((joint-key (body-head-joint-key body))
          (joint-count 0)
          (world0 (body-id-world0 body-id))
          (joints (world-joints world)))
      (declare (type i32 joint-key joint-count))
      (loop while (and (/= joint-key +null-index+) (< joint-count capacity))
            do (let* ((joint-id (ash joint-key -1))
                      (edge-index (logand joint-key 1))
                      (joint (joint-array-ref joints joint-id)))
                 (setf (aref joint-array joint-count)
                       (make-joint-id (1+ joint-id) world0 (joint-generation joint)))
                 (incf joint-count)
                 (setf joint-key (joint-edge-next-key joint edge-index))))
      joint-count)))

(defun should-bodies-collide (world body-a body-b)
  "b2ShouldBodiesCollide: false if neither body is dynamic or if a joint with
collideConnected false connects them."
  (declare (type world world) (type body body-a body-b))
  (when (and (/= (body-type body-a) +dynamic-body+) (/= (body-type body-b) +dynamic-body+))
    (return-from should-bodies-collide nil))
  (multiple-value-bind (joint-key other-body-id)
      (if (< (body-joint-count body-a) (body-joint-count body-b))
          (values (body-head-joint-key body-a) (body-id body-b))
          (values (body-head-joint-key body-b) (body-id body-a)))
    (declare (type i32 joint-key other-body-id))
    (let ((joints (world-joints world)))
      (loop while (/= joint-key +null-index+)
            do (let* ((joint-id (ash joint-key -1))
                      (edge-index (logand joint-key 1))
                      (other-edge-index (logxor edge-index 1))
                      (joint (joint-array-ref joints joint-id)))
                 (when (and (not (joint-collide-connected joint))
                            (= (joint-edge-body-id joint other-edge-index) other-body-id))
                   (return-from should-bodies-collide nil))
                 (setf joint-key (joint-edge-next-key joint edge-index))))))
  t)

(defun body-get-min-extent (body-id)
  "b2Body_GetMinExtent"
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (body-sim-min-extent (get-body-sim world body))))

(defun body-get-max-extent (body-id)
  "b2Body_GetMaxExtent"
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (body-sim-max-extent (get-body-sim world body))))

(defun body-get-max-extent-from-origin (body-id)
  "b2Body_GetMaxExtentFromOrigin: max extent plus |local center|."
  (declare (type body-id body-id))
  (%with-body (world body) body-id
    (let ((body-sim (get-body-sim world body)))
      (+ (body-sim-max-extent body-sim) (v2-length (body-sim-local-center body-sim))))))
