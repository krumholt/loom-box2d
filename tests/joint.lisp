;;;; tests for src/joint.lisp

(in-package #:loom-box2d/test)

;;; ------------------------------------------------------------ dumps

(defparameter *joint-type-codes*
  '(:distance :filter :motor :mover :pogo :prismatic :revolute :weld :wheel :motion-lock)
  "b2JointType values in enum order.")

(defun %joint-type-code (type) (position type *joint-type-codes*))

(defun %struct-slot-values (object)
  "Every slot of the define-b2-struct OBJECT in definition order (composites
expanded to their raw slots, a bit vector to booleans)."
  (loop for dsd in (sb-kernel:dd-slots (sb-kernel:find-defstruct-description (type-of object)))
        for v = (funcall (sb-kernel:dsd-accessor-name dsd) object)
        append (if (typep v 'bit-vector)
                   (map 'list (lambda (b) (= b 1)) v)
                   (list v))))

(defun %joint-member (sim)
  (ecase (b2::joint-sim-type sim)
    (:distance (b2::joint-sim-distance-joint sim))
    (:filter nil)
    (:motor (b2::joint-sim-motor-joint sim))
    (:mover (b2::joint-sim-mover-joint sim))
    (:pogo (b2::joint-sim-pogo-joint sim))
    (:prismatic (b2::joint-sim-prismatic-joint sim))
    (:revolute (b2::joint-sim-revolute-joint sim))
    (:weld (b2::joint-sim-weld-joint sim))
    (:wheel (b2::joint-sim-wheel-joint sim))
    (:motion-lock (b2::joint-sim-motion-lock-joint sim))))

(defun %dump-joint-sim (s)
  "JOINTSIM as printed by joint.c."
  (append (list (b2::joint-sim-joint-id s) (b2::joint-sim-body-id-a s) (b2::joint-sim-body-id-b s)
                (%joint-type-code (b2::joint-sim-type s)))
          (multiple-value-list (b2::joint-sim-local-frame-a s))
          (multiple-value-list (b2::joint-sim-local-frame-b s))
          (list (b2::joint-sim-inv-mass-a s) (b2::joint-sim-inv-mass-b s)
                (b2::joint-sim-inv-i-a s) (b2::joint-sim-inv-i-b s)
                (b2::joint-sim-constraint-hertz s) (b2::joint-sim-constraint-damping-ratio s))
          (multiple-value-list (b2::joint-sim-constraint-softness s))
          (list (b2::joint-sim-force-threshold s) (b2::joint-sim-torque-threshold s))
          (let ((m (%joint-member s))) (and m (%struct-slot-values m)))))

(defun %dump-joint-sims (array)
  (loop for k below (b2::joint-sim-array-count array)
        collect (%dump-joint-sim (b2::joint-sim-array-ref array k))))

(defun %joint-dump-joints (w)
  (let ((joints (world-joints w)) (pool (world-joint-id-pool w)))
    (list (cons :joints
                (loop for i below (b2::joint-array-count joints)
                      collect (let ((j (b2::joint-array-ref joints i)))
                                (list (b2::joint-joint-id j) (b2::joint-generation j) (b2::joint-set-index j)
                                      (b2::joint-color-index j) (b2::joint-local-index j)
                                      (joint-edge-body-id j 0) (joint-edge-prev-key j 0) (joint-edge-next-key j 0)
                                      (joint-edge-body-id j 1) (joint-edge-prev-key j 1) (joint-edge-next-key j 1)
                                      (b2::joint-island-id j) (b2::joint-island-index j) (b2::joint-draw-scale j)
                                      (%joint-type-code (b2::joint-type j)) (b2::joint-collide-connected j)))))
          (list :jpool (id-pool-next-index pool) (%int-array-list (id-pool-free-array pool))))))

(defun %joint-dump-bodies (w)
  (cons :bodies
        (loop with bodies = (world-bodies w)
              for i below (b2::body-array-count bodies)
              collect (let ((b (b2::body-array-ref bodies i)))
                        (list (body-id b) (body-set-index b) (body-local-index b) (body-head-joint-key b)
                              (body-joint-count b) (body-island-id b) (body-island-index b)
                              (body-head-contact-key b) (body-contact-count b))))))

(defun %joint-dump-sets (w)
  (cons :sets
        (loop with sets = (world-solver-sets w)
              for i below (b2::solver-set-array-count sets)
              collect (let* ((set (b2::solver-set-array-ref sets i))
                             (sims (solver-set-body-sims set)))
                        (list (solver-set-set-index set)
                              (loop for k below (b2::body-sim-array-count sims)
                                    collect (b2::body-sim-body-id (b2::body-sim-array-ref sims k)))
                              (%int-array-list (solver-set-island-sims set))
                              (b2::contact-sim-array-count (solver-set-contact-sims set))
                              (%dump-joint-sims (solver-set-joint-sims set)))))))

(defun %joint-dump-colors (w)
  (cons :colors
        (loop for i below +graph-color-count+
              collect (let* ((color (graph-color (world-constraint-graph w) i))
                             (bits (b2::graph-color-body-set color)))
                        (list i
                              (loop for k below (* 64 (bit-set-block-count bits))
                                    when (get-bit bits k) collect k)
                              (%dump-joint-sims (b2::graph-color-joint-sims color)))))))

(defun %joint-dump-islands (w)
  (cons :islands
        (loop with islands = (world-islands w)
              for i below (b2::island-array-count islands)
              collect (let* ((island (b2::island-array-ref islands i))
                             (links (b2::island-joints island))
                             (data (b2::joint-link-array-data links)))
                        (list (b2::island-island-id island) (b2::island-set-index island)
                              (b2::island-local-index island) (b2::island-constraint-remove-count island)
                              (%int-array-list (b2::island-bodies island))
                              (b2::contact-link-array-count (b2::island-contacts island))
                              (loop for k below (b2::joint-link-array-count links)
                                    collect (multiple-value-list (b2::joint-link-aref data k))))))))

(defun %joint-dump-contacts (w)
  (let ((pool (world-contact-id-pool w)) (contacts (world-contacts w)))
    (list* :contacts (id-pool-next-index pool) (%int-array-list (id-pool-free-array pool))
           (loop for i below (b2::contact-array-count contacts)
                 collect (let ((c (b2::contact-array-ref contacts i)))
                           (list (b2::contact-contact-id c) (b2::contact-set-index c) (b2::contact-color-index c)
                                 (b2::contact-local-index c)
                                 (contact-edge-body-id c 0) (contact-edge-prev-key c 0) (contact-edge-next-key c 0)
                                 (contact-edge-body-id c 1) (contact-edge-prev-key c 1) (contact-edge-next-key c 1)
                                 (b2::contact-island-id c) (b2::contact-island-index c)
                                 (b2::contact-shape-id-a c) (b2::contact-shape-id-b c) (b2::contact-flags c)))))))

(defun %joint-leaf (w proxy-key)
  "The tree and leaf node of PROXY-KEY."
  (let ((tree (b2::broad-phase-tree (world-broad-phase w) (b2::proxy-type proxy-key))))
    (values tree (aref (b2::tree-proxy-nodes tree) (b2::proxy-id proxy-key)))))

(defun %joint-dump-shapes (w)
  (cons :shapes
        (loop with shapes = (world-shapes w)
              for i below (b2::shape-array-count shapes)
              collect (let* ((s (b2::shape-array-ref shapes i))
                             (key (b2::shape-proxy-key s)))
                        (list (b2::shape-id s) key
                              (and (/= (b2::shape-id s) +null-index+) (/= key +null-index+)
                                   (multiple-value-bind (tree node) (%joint-leaf w key)
                                     (b2::moved-flag-p (aref (b2::tree-flags tree) node)))))))))

(defun %strip-world0 (id)
  "A body id without its world index (the golden world is world 0; earlier
tests may have taken that slot here)."
  (make-body-id (body-id-index1 id) 0 (body-id-generation id)))

(defun %normalize-golden-getters (getters)
  "GETTERS of joint.sexp with the body ids stripped of the world and the
world id replaced by :WORLD (see %JOINT-GETTERS)."
  (cons :getters
        (loop for g in (rest getters)
              collect (list* (first g) (second g) (%strip-world0 (third g)) (%strip-world0 (fourth g))
                             :world (nthcdr 5 g)))))

(defun %joint-getters (handle id)
  (append (list handle (%joint-type-code (joint-get-type id))
                (%strip-world0 (joint-get-body-a id)) (%strip-world0 (joint-get-body-b id))
                (let ((wid (joint-get-world id)))
                  (if (and (world-is-valid wid) (= (world-id-index1 wid) (1+ (joint-id-world0 id))))
                      :world
                      wid)))
          (multiple-value-list (joint-get-local-frame-a id))
          (multiple-value-list (joint-get-local-frame-b id))
          (list (joint-get-collide-connected id) (joint-get-linear-separation id)
                (joint-get-angular-separation id))
          (multiple-value-list (joint-get-constraint-tuning id))
          (list (joint-get-force-threshold id) (joint-get-torque-threshold id))))

;;; ------------------------------------------------------------ replay

(defun %joint-def-from-op (type-code args body-ids)
  "A joint def of TYPE-CODE from the (:joint ...) record arguments after the type."
  (let* ((type (nth type-code *joint-type-codes*))
         (def (funcall (find-symbol (format nil "DEFAULT-~a-JOINT-DEF" type) :loom-box2d))))
    (destructuring-bind (ha hb lax lay lac las lbx lby lbc lbs fthr tthr hz dr ds collide &rest fields) args
      (setf (joint-def-body-id-a def) (aref body-ids ha)
            (joint-def-body-id-b def) (aref body-ids hb)
            (joint-def-local-frame-a def) (values lax lay lac las)
            (joint-def-local-frame-b def) (values lbx lby lbc lbs)
            (joint-def-force-threshold def) fthr
            (joint-def-torque-threshold def) tthr
            (joint-def-constraint-hertz def) hz
            (joint-def-constraint-damping-ratio def) dr
            (joint-def-draw-scale def) ds
            (joint-def-collide-connected def) collide)
      ;; the type's own fields, in struct order, after the base slots
      (let* ((base-count (length (sb-kernel:dd-slots (sb-kernel:find-defstruct-description 'joint-def))))
             (dsds (nthcdr base-count (sb-kernel:dd-slots (sb-kernel:find-defstruct-description (type-of def)))))
             (dsds (remove "INTERNAL-VALUE" dsds :key (lambda (d) (string (sb-kernel:dsd-name d)))
                                                 :test #'string=)))
        (assert (= (length dsds) (length fields)))
        (loop for d in dsds for v in fields
              do (funcall (fdefinition (list 'setf (sb-kernel:dsd-accessor-name d))) v def))))
    (values type def)))

(defparameter *joint-golden-needs*
  '(create-world destroy-world get-world-from-id create-body destroy-body
    create-polygon-shape create-circle-shape make-box create-contact destroy-contact
    link-joint unlink-joint create-joint-in-graph remove-joint-from-graph
    wake-solver-set merge-solver-sets destroy-shape-proxy destroy-sensor free-chain-data)
  "Functions of other files the joint golden needs.")

(defun %joint-op (op world-id bodies joints)
  "Replay one record of joint.sexp. BODIES / JOINTS are adjustable vectors of ids."
  (destructuring-bind (kind &rest a) op
    (let ((w (and (/= world-id 0) (get-world-from-id world-id))))
      (ecase kind
        (:world
         (let ((def (default-world-def)))
           (setf (world-def-gravity def) (values (first a) (second a)))
           (setf world-id (create-world def))))
        (:body
         (destructuring-bind (type px py c s awake enabled) a
           (let ((def (default-body-def)))
             (setf (body-def-type def) type
                   (body-def-position def) (values px py)
                   (body-def-rotation def) (values c s)
                   (body-def-is-awake def) awake
                   (body-def-is-enabled def) enabled)
             (vector-push-extend (create-body world-id def) bodies))))
        (:box
         (destructuring-bind (h hx hy) a
           (create-polygon-shape (aref bodies h) (default-shape-def) (make-box hx hy (make-polygon)))))
        (:circle
         (destructuring-bind (h r) a
           (let ((circle (make-circle)))
             (setf (circle-center circle) (values 0f0 0f0) (circle-radius circle) r)
             (create-circle-shape (aref bodies h) (default-shape-def) circle))))
        (:contact
         (let ((shapes (world-shapes w)))
           (create-contact w (b2::shape-array-ref shapes (first a)) (b2::shape-array-ref shapes (second a)))))
        (:clear-moved
         (let ((shapes (world-shapes w)))
           (dotimes (i (b2::shape-array-count shapes))
             (let ((s (b2::shape-array-ref shapes i)))
               (unless (or (= (b2::shape-id s) +null-index+) (= (b2::shape-proxy-key s) +null-index+))
                 (multiple-value-bind (tree node) (%joint-leaf w (b2::shape-proxy-key s))
                   (setf (aref (b2::tree-flags tree) node)
                         (logandc2 (aref (b2::tree-flags tree) node) b2::+moved-node+))))))))
        (:joint
         (multiple-value-bind (type def) (%joint-def-from-op (first a) (rest a) bodies)
           (vector-push-extend
            (funcall (find-symbol (format nil "CREATE-~a-JOINT" type) :loom-box2d) world-id def)
            joints)))
        (:frames
         (destructuring-bind (h ax ay ac as bx by bc bs) a
           (joint-set-local-frame-a (aref joints h) (values ax ay ac as))
           (joint-set-local-frame-b (aref joints h) (values bx by bc bs))))
        (:tuning
         (destructuring-bind (h hz dr force torque) a
           (joint-set-constraint-tuning (aref joints h) hz dr)
           (joint-set-force-threshold (aref joints h) force)
           (joint-set-torque-threshold (aref joints h) torque)))
        (:collide (joint-set-collide-connected (aref joints (first a)) (second a)))
        (:wake (joint-wake-bodies (aref joints (first a))))
        (:destroy-joint
         (destroy-joint (aref joints (first a)))
         (setf (aref joints (first a)) nil))
        (:destroy-body
         (let ((body-index (1- (body-id-index1 (aref bodies (first a))))))
           (loop for h below (length joints)
                 for id = (aref joints h)
                 when (and id (let ((j (b2::joint-array-ref (world-joints w) (1- (joint-id-index1 id)))))
                                (or (= (joint-edge-body-id j 0) body-index)
                                    (= (joint-edge-body-id j 1) body-index))))
                   do (setf (aref joints h) nil)))
         (destroy-body (aref bodies (first a)))))))
  world-id)

(deftest joint-golden
  (let ((missing (apply #'%missing *joint-golden-needs*)))
    (when missing
      (%skip 'joint-golden "needs ~{~(~a~)~^ ~}" missing)
      (return-from joint-golden nil)))
  (let ((records (read-golden "joint"))
        (bodies (make-array 0 :adjustable t :fill-pointer t))
        (joints (make-array 0 :adjustable t :fill-pointer t))
        (world-id 0)
        (step 0))
    (unwind-protect
         (with-ieee-arithmetic ()
           (loop for (op dump) on records by #'cddr
                 do (incf step)
                    (setf world-id (%joint-op op world-id bodies joints))
                    (let ((w (get-world-from-id world-id))
                          (name (format nil "~d ~s" step op)))
                      (destructuring-bind (dump-sym jdump jpool bdump sets colors islands contacts shapes getters)
                          dump
                        (declare (ignore dump-sym))
                        (destructuring-bind (gjoints gpool) (%joint-dump-joints w)
                          (is-named= name jdump gjoints)
                          (is-named= name jpool gpool))
                        (is-named= name bdump (%joint-dump-bodies w))
                        (is-named= name sets (%joint-dump-sets w))
                        (is-named= name colors (%joint-dump-colors w))
                        (is-named= name islands (%joint-dump-islands w))
                        (is-named= name contacts (%joint-dump-contacts w))
                        (is-named= name shapes (%joint-dump-shapes w))
                        (is-named= name (%normalize-golden-getters getters)
                                   (cons :getters
                                         (loop for h below (length joints)
                                               for id = (aref joints h)
                                               when id collect (%joint-getters h id))))))))
      (when (/= world-id 0)
        (destroy-world world-id)))))

;;; ------------------------------------------------------------ plain tests

(defun %filter-sim (joint-id &key (force +flt-max+) (torque +flt-max+) (hertz 60f0) (damping 2f0))
  (let ((s (make-joint-sim)))
    (reset-joint-sim s :filter)
    (setf (b2::joint-sim-joint-id s) joint-id
          (b2::joint-sim-force-threshold s) force
          (b2::joint-sim-torque-threshold s) torque
          (b2::joint-sim-constraint-hertz s) hertz
          (b2::joint-sim-constraint-damping-ratio s) damping)
    s))

(deftest joint-reaction
  ;; b2GetJointReaction from hand-set impulses
  (let ((s (make-joint-sim)))
    (reset-joint-sim s :distance)
    (let ((j (b2::joint-sim-distance-joint s)))
      (setf (b2::distance-joint-impulse j) 1.5f0 (b2::distance-joint-lower-impulse j) 0.25f0
            (b2::distance-joint-upper-impulse j) 4f0 (b2::distance-joint-motor-impulse j) 0.125f0))
    (is= (values (* (abs (+ (- (+ 1.5f0 0.25f0) 4f0) 0.125f0)) 60f0) 0f0) (get-joint-reaction s 60f0))
    (reset-joint-sim s :revolute)
    (let ((j (b2::joint-sim-revolute-joint s)))
      (setf (b2::revolute-joint-linear-impulse j) (values 3f0 4f0)
            (b2::revolute-joint-motor-impulse j) 1f0 (b2::revolute-joint-lower-impulse j) 0.5f0
            (b2::revolute-joint-upper-impulse j) 2f0))
    (is= (values (* 5f0 30f0) (* 0.5f0 30f0)) (get-joint-reaction s 30f0))
    (reset-joint-sim s :wheel)
    (let ((j (b2::joint-sim-wheel-joint s)))
      (setf (b2::wheel-joint-perp-impulse j) 0.3f0 (b2::wheel-joint-spring-impulse j) 0.2f0
            (b2::wheel-joint-lower-impulse j) 0.1f0 (b2::wheel-joint-upper-impulse j) 0.05f0
            (b2::wheel-joint-motor-impulse j) -2f0))
    (let ((axial (- (+ 0.2f0 0.1f0) 0.05f0)))
      (is= (values (* (sqrt (+ (* 0.3f0 0.3f0) (* axial axial))) 10f0) (* 2f0 10f0))
           (get-joint-reaction s 10f0)))
    (reset-joint-sim s :filter)
    (is= (values 0f0 0f0) (get-joint-reaction s 60f0))))

(defun %joint-step-context (world colors)
  "A step context over WORLD's graph with prepare spans over COLORS (a list of
color indices, in order), as b2SolverStage_PrepareJoints lays them out."
  (let ((ctx (b2::make-step-context)))
    (setf (b2::step-context-world ctx) world
          (b2::step-context-graph ctx) (world-constraint-graph world)
          (b2::step-context-h ctx) (/ 1f0 240f0)
          (b2::step-context-inv-h ctx) 240f0)
    (let ((spans (b2::step-context-joint-prepare-spans ctx)) (start 0) (k 0))
      (dolist (c colors)
        (let ((sims (b2::graph-color-joint-sims (graph-color (world-constraint-graph world) c)))
              (span (svref spans k)))
          (setf (b2::joint-span-start span) start
                (b2::joint-span-count span) (b2::joint-sim-array-count sims)
                (b2::joint-span-joints span) sims)
          (incf start (b2::joint-sim-array-count sims))
          (incf k)))
      (setf (b2::joint-span-start (svref spans k)) start))
    ctx))

(deftest joint-solver-dispatch
  ;; filter joints dispatch to no type function, so the generic part of the
  ;; prepare / solve tasks can be checked on a hand-built graph
  (let* ((w (%hand-world))
         (graph (world-constraint-graph w)))
    (b2::task-context-array-emplace (world-task-contexts w))
    (loop for (color . ids) in '((0 0 1 2) (3 3) (5 4 5))
          do (dolist (id ids)
               (b2::copy-joint-sim-into
                (b2::joint-sim-array-emplace (b2::graph-color-joint-sims (graph-color graph color)))
                (%filter-sim id :hertz (float (* 50 (1+ id)) 1f0) :damping 0.5f0
                                :force (if (= id 4) 0f0 +flt-max+)
                                :torque (if (= id 1) 1f0 +flt-max+)))))
    (let ((ctx (%joint-step-context w '(0 3 5)))
          (block (b2::make-solver-block)))
      ;; a block spanning colors 0 (from its second joint), 3 and 5 (first joint)
      (setf (b2::solver-block-start-index block) 1 (b2::solver-block-count block) 4)
      (with-ieee-arithmetic ()
        (prepare-joints-task block ctx))
      (flet ((sim (color i) (b2::joint-sim-array-ref (b2::graph-color-joint-sims (graph-color graph color)) i)))
        (is= (values 0f0 0f0 0f0) (b2::joint-sim-constraint-softness (sim 0 0)))
        (loop for (color i id) in '((0 1 1) (0 2 2) (3 0 3) (5 0 4))
              do (is= (make-soft (min-float (float (* 50 (1+ id)) 1f0) (* 0.25f0 240f0)) 0.5f0 (/ 1f0 240f0))
                      (b2::joint-sim-constraint-softness (sim color i))))
        (is= (values 0f0 0f0 0f0) (b2::joint-sim-constraint-softness (sim 5 1)))
        ;; overflow prepare
        (b2::copy-joint-sim-into
         (b2::joint-sim-array-emplace (b2::graph-color-joint-sims (graph-color graph b2::+overflow-index+)))
         (%filter-sim 9 :hertz 10f0 :damping 1f0))
        (with-ieee-arithmetic () (prepare-joints-overflow ctx))
        (is= (make-soft 10f0 1f0 (/ 1f0 240f0))
             (b2::joint-sim-constraint-softness (sim b2::+overflow-index+ 0)))
        ;; solve: only with use-bias, joints with a finite threshold reached are flagged
        (let ((bits (b2::task-context-joint-state-bit-set (b2::task-context-array-ref (world-task-contexts w) 0))))
          ;; b2SolverStep sizes the bit set to the joint id capacity each step
          (set-bit-count-and-clear bits 64)
          (setf (b2::solver-block-color-index block) 0 (b2::solver-block-start-index block) 0
                (b2::solver-block-count block) 3)
          (solve-joints-task block ctx nil 0)
          (is= nil (get-bit bits 1))
          (solve-joints-task block ctx t 0)
          (is= '(nil nil nil) (list (get-bit bits 0) (get-bit bits 1) (get-bit bits 2)))
          (setf (b2::solver-block-color-index block) 5 (b2::solver-block-count block) 2)
          (solve-joints-task block ctx t 0)
          (is= '(t nil) (list (get-bit bits 4) (get-bit bits 5)))
          (warm-start-joints-task block ctx)
          (warm-start-joints-overflow ctx)
          (solve-joints-overflow ctx t)
          ;; the dispatch does not allocate
          (let ((before (sb-ext:get-bytes-consed)))
            (with-ieee-arithmetic ()
              (dotimes (i 100)
                (setf (b2::solver-block-color-index block) 0 (b2::solver-block-start-index block) 1
                      (b2::solver-block-count block) 4)
                (prepare-joints-task block ctx)
                (setf (b2::solver-block-start-index block) 0 (b2::solver-block-count block) 3)
                (warm-start-joints-task block ctx)
                (solve-joints-task block ctx t 0)
                (prepare-joints-overflow ctx)))
            (is= 0 (- (sb-ext:get-bytes-consed) before))))))))

(deftest joint-user-data-and-locking
  (let ((missing (%missing 'create-world 'create-body 'destroy-world)))
    (when missing
      (%skip 'joint-user-data-and-locking "needs ~{~(~a~)~^ ~}" missing)
      (return-from joint-user-data-and-locking nil)))
  (let* ((world-id (create-world (default-world-def)))
         (a (create-body world-id (let ((d (default-body-def))) (setf (body-def-type d) +dynamic-body+) d)))
         (b (create-body world-id (default-body-def)))
         (def (default-filter-joint-def)))
    (unwind-protect
         (progn
           (setf (joint-def-body-id-a def) a (joint-def-body-id-b def) b
                 (joint-def-user-data def) :hello)
           (let ((j (create-filter-joint world-id def)))
             (is (not (joint-id-null-p j)))
             (is (joint-is-valid j))
             (is (eq :hello (joint-get-user-data j)))
             (joint-set-user-data j '(1 2))
             (is (equal '(1 2) (joint-get-user-data j)))
             (is= world-id (joint-get-world j))
             (is (eq :filter (joint-get-type j)))
             (is= (values 0f0 0f0) (joint-get-constraint-force j))
             (is= 0f0 (joint-get-constraint-torque j))
             (is (eq (get-joint-sim-check-type j :filter)
                     (get-joint-sim (get-world-from-id world-id)
                                    (get-joint-full-id (get-world-from-id world-id) j))))
             ;; invalid input is rejected
             (joint-set-constraint-tuning j -1f0 1f0)
             (is= (values 60f0 2f0) (joint-get-constraint-tuning j))
             (joint-set-force-threshold j -1f0)
             (is= +flt-max+ (joint-get-force-threshold j))
             ;; a locked world refuses creation and lookups
             (let ((w (get-world-from-id world-id)))
               (setf (b2::world-locked w) t)
               (is= +null-joint-id+ (create-filter-joint world-id def))
               (is (null (get-joint-sim-check-type j :filter)))
               (destroy-joint j)
               (is (joint-is-valid j))
               (setf (b2::world-locked w) nil))
             (destroy-joint j)
             (is (not (joint-is-valid j)))
             ;; the slot and id are reused with the next generation
             (let ((j2 (create-filter-joint world-id def)))
               (is= (joint-id-index1 j) (joint-id-index1 j2))
               (is= (1+ (joint-id-generation j)) (joint-id-generation j2)))
             ;; an invalid def is rejected
             (setf (joint-def-constraint-hertz def) -1f0)
             (is= +null-joint-id+ (create-filter-joint world-id def))))
      (destroy-world world-id))))

;;; ------------------------------------------------------------ golden: a stepped scene
;;; tests/golden/joint-scene.c: every joint type in one scene, 60 steps, with
;;; collideConnected toggled at steps 20 and 40. Needs the joint types, the
;;; contact solver and the solver.

(defparameter *joint-scene-needs*
  (append '(begin-solve begin-finalize begin-bullets end-bullets
            create-world destroy-world create-body create-polygon-shape create-circle-shape make-box)
          (loop for type in '(distance motor mover motion-lock pogo prismatic revolute weld wheel)
                append (loop for fmt in '("PREPARE-~a-JOINT" "WARM-START-~a-JOINT" "SOLVE-~a-JOINT"
                                          "GET-~a-JOINT-FORCE")
                             collect (intern (format nil fmt type) :loom-box2d)))
          '(get-motor-joint-torque get-prismatic-joint-torque get-revolute-joint-torque
            get-weld-joint-torque get-wheel-joint-torque))
  "Functions of other files the joint scene golden needs.")

(defun %joint-flatten (tree)
  (if (atom tree) (list tree) (mapcan #'%joint-flatten (copy-list tree))))

(defun %joint-scene-step (w body-ids joint-ids)
  "One (step ...) record's body of the Lisp world, as joint-scene.c prints it."
  (list
   (cons :bodies
         (loop for id across body-ids
               collect (append (multiple-value-list (body-get-transform id))
                               (multiple-value-list (body-get-linear-velocity id))
                               (list (body-get-angular-velocity id) (body-is-awake id)))))
   (cons :joints
         (loop for id across joint-ids for i from 0
               collect (let* ((joint (get-joint-full-id w id))
                              (type (joint-get-type id))
                              (skip (member type '(:mover :pogo))))
                         (append (list i (%dump-joint-sim (get-joint-sim w joint)))
                                 (multiple-value-list (joint-get-constraint-force id))
                                 (list (if skip 0f0 (joint-get-constraint-torque id))
                                       (if skip 0f0 (joint-get-linear-separation id))
                                       (if skip 0f0 (joint-get-angular-separation id)))))))
   (cons :events
         (let ((events (world-get-joint-events (make-world-id (1+ (b2::world-world-id w)) (b2::world-generation w)))))
           (loop for k below (b2::joint-event-array-count events)
                 append (let ((jid (b2::joint-event-joint-id (b2::joint-event-array-ref events k))))
                          (loop for id across joint-ids for i from 0
                                when (id= id jid) collect i)))))
   (let ((contacts (world-contacts w)))
     (list :contacts
           (get-id-count (world-contact-id-pool w))
           (loop for i below (b2::contact-array-count contacts)
                 count (let ((c (b2::contact-array-ref contacts i)))
                         (and (/= (b2::contact-contact-id c) +null-index+)
                              (/= 0 (logand (b2::contact-flags c) b2::+contact-touching-flag+)))))))))

(deftest joint-scene-golden
  (let ((missing (apply #'%missing *joint-scene-needs*)))
    (when missing
      (%skip 'joint-scene-golden "needs ~{~(~a~)~^ ~}" missing)
      (return-from joint-scene-golden nil)))
  (let ((world-id (let ((def (default-world-def)))
                    (setf (world-def-gravity def) (values 0f0 -10f0))
                    (create-world def)))
        (body-ids (make-array 0 :adjustable t :fill-pointer t))
        (joint-ids (make-array 0 :adjustable t :fill-pointer t)))
    (unwind-protect
         (with-ieee-arithmetic ()
           (dolist (record (read-golden "joint-scene"))
             (destructuring-bind (kind &rest a) record
               (ecase kind
                 (:body
                  (destructuring-bind (type px py c s) a
                    (let ((def (default-body-def)))
                      (setf (body-def-type def) type
                            (body-def-position def) (values px py)
                            (body-def-rotation def) (values c s))
                      (vector-push-extend (create-body world-id def) body-ids))))
                 (:box
                  (create-polygon-shape (aref body-ids (first a)) (default-shape-def)
                                        (make-box (second a) (third a) (make-polygon))))
                 (:circle
                  (let ((circle (make-circle)))
                    (setf (circle-center circle) (values 0f0 0f0) (circle-radius circle) (second a))
                    (create-circle-shape (aref body-ids (first a)) (default-shape-def) circle)))
                 (:joint
                  (multiple-value-bind (type def) (%joint-def-from-op (first a) (rest a) body-ids)
                    (vector-push-extend
                     (funcall (find-symbol (format nil "CREATE-~a-JOINT" type) :loom-box2d) world-id def)
                     joint-ids)))
                 (:collide (joint-set-collide-connected (aref joint-ids (first a)) (second a)))
                 (step
                  (destructuring-bind (n &rest expected) a
                    (world-step world-id (/ 1f0 60f0) 4)
                    (let ((got (%joint-scene-step (get-world-from-id world-id) body-ids joint-ids)))
                      (is-named= (format nil "step ~d" n) expected got)
                      ;; stop at the first diverging step: later ones only repeat it
                      (unless (every #'same (%joint-flatten expected) (%joint-flatten got))
                        (return)))))))))
      (destroy-world world-id))))
