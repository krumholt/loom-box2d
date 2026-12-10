;;;; tests for src/body.lisp

(in-package #:loom-box2d/test)

;;; ------------------------------------------------------------ hand-built worlds

(defun %skip (name reason &rest args)
  (format t "~&SKIP ~a: ~?~%" name reason args))

(defun %missing (&rest names)
  "The names (symbols of LOOM-BOX2D) that are not fbound."
  (remove-if (lambda (n) (fboundp (find-symbol (string n) :loom-box2d))) names))

(defun %hand-world (&optional (set-count 4))
  "An empty WORLD with SET-COUNT solver sets (at least the four fixed ones)."
  (let ((w (make-world)))
    (dotimes (i (max 4 set-count) w)
      (setf (solver-set-set-index (reset-solver-set (solver-set-array-emplace (world-solver-sets w))))
            i))))

(defun %hand-body (world id set-index &key (type +dynamic-body+) (flags 0))
  "Emplace body ID (the next one) in WORLD with a reset body sim in SET-INDEX
(and an identity state if awake). Returns the body."
  (let* ((body (loom-box2d::body-array-emplace (world-bodies world)))
         (set (solver-set-array-ref (world-solver-sets world) set-index))
         (sim (reset-body-sim (loom-box2d::body-sim-array-emplace (solver-set-body-sims set)))))
    (assert (= id (body-id-of body world)))
    (setf (loom-box2d::body-sim-body-id sim) id)
    (when (= set-index +awake-set+)
      (let ((i (loom-box2d::body-state-array-emplace (solver-set-body-states set))))
        (setf (body-state-values (loom-box2d::body-state-array-data (solver-set-body-states set)) i)
              (identity-body-state))))
    (setf (body-id body) id
          (body-set-index body) set-index
          (body-local-index body) (1- (loom-box2d::body-sim-array-count (solver-set-body-sims set)))
          (body-type body) type
          (body-flags body) flags
          (body-head-shape-id body) +null-index+
          (body-head-contact-key body) +null-index+
          (body-head-joint-key body) +null-index+
          (body-head-chain-id body) +null-index+
          (body-island-id body) +null-index+
          (body-island-index body) +null-index+
          (body-name body) "")
    body))

(defun body-id-of (body world)
  "The index of BODY in WORLD-BODIES."
  (position body (loom-box2d::body-array-data (world-bodies world))))

(defun %shape-from-list (list)
  "(type density GEOMETRY...) as printed by body-math.c, as a fresh SHAPE."
  (destructuring-bind (type density &rest g) list
    (let ((shape (make-shape)))
      (setf (shape-density shape) density)
      (set-shape-geometry
       shape type
       (ecase type
         (#.+circle-shape+
          (let ((c (make-circle)))
            (setf (circle-center c) (values (first g) (second g)) (circle-radius c) (third g))
            c))
         (#.+capsule-shape+
          (let ((c (make-capsule)))
            (setf (capsule-center1 c) (values (nth 0 g) (nth 1 g))
                  (capsule-center2 c) (values (nth 2 g) (nth 3 g))
                  (capsule-radius c) (nth 4 g))
            c))
         (#.+segment-shape+
          (let ((s (make-segment)))
            (setf (segment-point1 s) (values (nth 0 g) (nth 1 g))
                  (segment-point2 s) (values (nth 2 g) (nth 3 g)))
            s))
         (#.+polygon-shape+ (polygon-from-list g))))
      shape)))

(defun %load-body (world before shapes)
  "Build body 0 of WORLD from the BEFORE list and SHAPES list of body-math.sexp."
  (destructuring-bind (type flags set-index sleep-threshold mass inertia
                       px py qc qs cx cy r0c r0s c0x c0y lcx lcy fx fy torque inv-mass inv-inertia
                       min-extent max-extent linear-damping angular-damping gravity-scale sim-flags
                       state)
      before
    (let* ((body (%hand-body world 0 set-index :type type :flags flags))
           (sim (get-body-sim world body)))
      (setf (body-sleep-threshold body) sleep-threshold
            (body-mass body) mass
            (body-inertia body) inertia)
      (setf (body-sim-transform sim) (values px py qc qs)
            (body-sim-center sim) (values cx cy)
            (body-sim-rotation0 sim) (values r0c r0s)
            (body-sim-center0 sim) (values c0x c0y)
            (body-sim-local-center sim) (values lcx lcy)
            (body-sim-force sim) (values fx fy)
            (body-sim-torque sim) torque
            (body-sim-inv-mass sim) inv-mass
            (body-sim-inv-inertia sim) inv-inertia
            (body-sim-min-extent sim) min-extent
            (body-sim-max-extent sim) max-extent
            (body-sim-linear-damping sim) linear-damping
            (body-sim-angular-damping sim) angular-damping
            (body-sim-gravity-scale sim) gravity-scale
            (body-sim-flags sim) sim-flags)
      (when state
        (multiple-value-bind (i states) (get-body-state world body)
          (destructuring-bind (vx vy w sflags) state
            (setf (body-state-linear-velocity states i) (values vx vy)
                  (body-state-angular-velocity states i) w
                  (body-state-flags states i) sflags))))
      ;; the shape list, in list order
      (let ((shapes-array (world-shapes world)))
        (loop for s in shapes for k from 0
              do (let ((shape (loom-box2d::shape-array-emplace shapes-array)))
                   (loom-box2d::copy-shape-into shape (%shape-from-list s))
                   (setf (shape-id shape) k
                         (shape-body-id shape) 0
                         (shape-next-shape-id shape) (if (< (1+ k) (length shapes)) (1+ k) +null-index+))))
        (setf (body-head-shape-id body) (if shapes 0 +null-index+)
              (body-shape-count body) (length shapes)))
      body)))

(defun %dump-body (world body)
  "BODY as the list printed by body-math.c."
  (let ((sim (get-body-sim world body)))
    (append (list (body-type body) (body-flags body) (body-set-index body)
                  (body-sleep-threshold body) (body-mass body) (body-inertia body))
            (multiple-value-list (body-sim-transform sim))
            (multiple-value-list (body-sim-center sim))
            (multiple-value-list (body-sim-rotation0 sim))
            (multiple-value-list (body-sim-center0 sim))
            (multiple-value-list (body-sim-local-center sim))
            (multiple-value-list (body-sim-force sim))
            (list (body-sim-torque sim) (body-sim-inv-mass sim) (body-sim-inv-inertia sim)
                  (body-sim-min-extent sim) (body-sim-max-extent sim)
                  (body-sim-linear-damping sim) (body-sim-angular-damping sim)
                  (body-sim-gravity-scale sim) (body-sim-flags sim))
            (list (multiple-value-bind (i states) (get-body-state world body)
                    (when i
                      (append (multiple-value-list (body-state-linear-velocity states i))
                              (list (body-state-angular-velocity states i)
                                    (body-state-flags states i)))))))))

(defmacro is-named= (name expected actual)
  "IS= on two lists, with NAME in front so a failure says which case."
  `(is= (values-list (cons ,name ,expected)) (values-list (cons ,name ,actual))))

;;; ------------------------------------------------------------ golden: body math

(deftest body-math-golden
  (let ((skipped '()))
    (dolist (form (read-golden "body-math"))
      (destructuring-bind (case-sym name op speed before shapes after result) form
        (declare (ignore case-sym))
        (let ((needs (when (and shapes (member (first op) '(:set-mass-data :update-mass))
                                (/= (first before) +static-body+))
                       (%missing 'compute-shape-extent 'compute-shape-mass))))
          (if needs
              (push name skipped)
              (let* ((world (%hand-world (1+ (third before))))
                     (body (progn (setf (world-max-linear-speed world) speed)
                                  (%load-body world before shapes)))
                     (got
                       (with-ieee-arithmetic ()
                         (destructuring-bind (kind &rest a) op
                           (ecase kind
                             (:impulse (apply #'loom-box2d::%%apply-linear-impulse world body a) nil)
                             (:impulse-center
                              (apply #'loom-box2d::%%apply-linear-impulse-to-center world body a) nil)
                             (:angular-impulse
                              (apply #'loom-box2d::%%apply-angular-impulse world body a) nil)
                             (:force (apply #'loom-box2d::%%apply-force world body a) nil)
                             (:local-point-velocity
                              (multiple-value-list
                               (apply #'loom-box2d::%%local-point-velocity world body a)))
                             (:world-point-velocity
                              (multiple-value-list
                               (apply #'loom-box2d::%%world-point-velocity world body a)))
                             (:target (apply #'loom-box2d::%%set-target-transform world body a) nil)
                             (:set-mass-data (apply #'loom-box2d::%%set-mass-data world body a) nil)
                             (:update-mass (update-body-mass-data world body) nil))))))
                (is-named= name after (%dump-body world body))
                (is-named= name result got))))))
    (when skipped
      (%skip 'body-math-golden "~d cases need COMPUTE-SHAPE-MASS / -EXTENT (shape.lisp): ~{~a~^ ~}"
             (length skipped) (reverse skipped)))))

;;; ------------------------------------------------------------ plain tests

(deftest body-limit-velocity
  (let ((a (loom-box2d::make-body-state-array)))
    (loom-box2d::body-state-array-push a (values 3f0 4f0 0.5f0 0f0 0f0 0f0 1f0 0f0))
    (loom-box2d::body-state-array-push a (values 0.3f0 0.4f0 0.5f0 0f0 0f0 0f0 1f0 0f0))
    (let ((s (loom-box2d::body-state-array-data a)))
      (loom-box2d::limit-velocity s 0 2.5f0)
      (loom-box2d::limit-velocity s 1 2.5f0)
      ;; C: maxLinearSpeed / sqrtf( v2 ) * v
      (let ((k (/ 2.5f0 (sqrt 25f0))))
        (is= (values (* k 3f0) (* k 4f0)) (body-state-linear-velocity s 0)))
      (is= (values 0.3f0 0.4f0) (body-state-linear-velocity s 1))
      (is= 0.5f0 (body-state-angular-velocity s 0)))))

(deftest body-copy-name
  (is= "" (loom-box2d::%copy-name nil))
  (is= "abc" (loom-box2d::%copy-name "abc"))
  (is= "0123456789" (loom-box2d::%copy-name "0123456789abcdef"))
  (is= "ab" (loom-box2d::%copy-name (format nil "ab~ccd" (code-char 0))))
  (is (typep (loom-box2d::%copy-name "x") 'simple-string)))

(deftest body-sim-and-state-access
  (let* ((w (%hand-world 5))
         (static (%hand-body w 0 +static-set+ :type +static-body+))
         (awake0 (%hand-body w 1 +awake-set+))
         (awake1 (%hand-body w 2 +awake-set+))
         (sleeping (%hand-body w 3 4)))
    (setf (world-world-id w) 3)
    (setf (body-generation awake1) 7)
    (setf (body-sim-transform (get-body-sim w awake1)) (values 1d6 -2d0 0.6f0 0.8f0))
    (is= (values 1d6 -2d0 0.6f0 0.8f0) (get-body-transform-quick w awake1))
    (is= (values 1d6 -2d0 0.6f0 0.8f0) (get-body-transform w 2))
    (is= (make-body-id 3 3 7) (make-body-id* w 2))
    (is (eq (get-body-sim w sleeping)
            (loom-box2d::body-sim-array-ref (solver-set-body-sims (solver-set-array-ref (world-solver-sets w) 4)) 0)))
    (is= nil (nth-value 0 (get-body-state w static)))
    (is= nil (nth-value 0 (get-body-state w sleeping)))
    (is= 0 (nth-value 0 (get-body-state w awake0)))
    (is= 1 (nth-value 0 (get-body-state w awake1)))
    (is (eq (nth-value 1 (get-body-state w awake1))
            (loom-box2d::body-state-array-data
             (solver-set-body-states (solver-set-array-ref (world-solver-sets w) +awake-set+)))))
    ;; b2SyncBodyFlags: sim keeps its fast / time-of-impact bits, transient bits dropped
    (let ((sim (get-body-sim w awake1)))
      (setf (body-sim-flags sim) (logior +is-fast+ +had-time-of-impact+ +is-speed-capped+ +is-bullet+)
            (body-flags awake1) (logior +fixed-rotation+ +is-speed-capped+ +dynamic-flag+))
      (sync-body-flags w awake1)
      (is= (logior +is-fast+ +had-time-of-impact+ +fixed-rotation+ +dynamic-flag+) (body-sim-flags sim))
      (multiple-value-bind (i states) (get-body-state w awake1)
        (is= (logior +fixed-rotation+ +dynamic-flag+) (body-state-flags states i)))
      (setf (body-flags sleeping) +enable-sleep+)
      (sync-body-flags w sleeping)
      (is= +enable-sleep+ (body-sim-flags (get-body-sim w sleeping))))))

(defun %hand-joint (world joint-id body-a body-b &key collide-connected)
  "Emplace joint JOINT-ID between bodies BODY-A and BODY-B, linked at the head
of both bodies' joint lists as b2CreateJointInternal does."
  (let* ((joint (loom-box2d::joint-array-emplace (world-joints world)))
         (bodies (world-bodies world))
         (a (loom-box2d::body-array-ref bodies body-a))
         (b (loom-box2d::body-array-ref bodies body-b)))
    (setf (loom-box2d::joint-joint-id joint) joint-id
          (loom-box2d::joint-collide-connected joint) collide-connected)
    (loop for body in (list a b) for edge from 0 for id in (list body-a body-b)
          do (setf (joint-edge-body-id joint edge) id
                   (joint-edge-prev-key joint edge) +null-index+
                   (joint-edge-next-key joint edge) (body-head-joint-key body))
             (let ((key (logior (ash joint-id 1) edge)))
               (when (/= (body-head-joint-key body) +null-index+)
                 (let* ((head-key (body-head-joint-key body))
                        (head (loom-box2d::joint-array-ref (world-joints world) (ash head-key -1))))
                   (setf (joint-edge-prev-key head (logand head-key 1)) key)))
               (setf (body-head-joint-key body) key)
               (incf (body-joint-count body))))
    joint))

(deftest body-should-collide
  (let* ((w (%hand-world))
         (s (%hand-body w 0 +static-set+ :type +static-body+))
         (k (%hand-body w 1 +awake-set+ :type +kinematic-body+))
         (d1 (%hand-body w 2 +awake-set+))
         (d2 (%hand-body w 3 +awake-set+))
         (d3 (%hand-body w 4 +awake-set+)))
    (is= nil (should-bodies-collide w s k))
    (is= nil (should-bodies-collide w k k))
    (is= t (should-bodies-collide w s d1))
    (is= t (should-bodies-collide w d1 d2))
    ;; d1-d2 joint without collideConnected, d2-d3 with; d1-s without
    (%hand-joint w 0 2 3)
    (%hand-joint w 1 3 4 :collide-connected t)
    (%hand-joint w 2 2 0)
    (%hand-joint w 3 4 1)
    (is= nil (should-bodies-collide w d1 d2))
    (is= nil (should-bodies-collide w d2 d1))
    (is= t (should-bodies-collide w d2 d3))
    (is= nil (should-bodies-collide w d1 s))
    (is= nil (should-bodies-collide w s d1))
    (is= t (should-bodies-collide w d1 d3))
    (is= nil (should-bodies-collide w d3 k))   ; joint 3, not collide-connected
    (is= nil (should-bodies-collide w k s))))

(deftest body-remove-from-island
  ;; the remove-swap of b2RemoveBodyFromIsland on an island that stays alive
  (let* ((w (%hand-world))
         (bodies (loop for i below 4 collect (%hand-body w i +awake-set+)))
         (island (loom-box2d::island-array-emplace (world-islands w))))
    (reset-island island)
    (setf (loom-box2d::island-island-id island) 0
          (loom-box2d::island-set-index island) +awake-set+)
    (loop for b in bodies for i from 0
          do (loom-box2d::int-array-push (loom-box2d::island-bodies island) i)
             (setf (body-island-id b) 0 (body-island-index b) i))
    (loom-box2d::remove-body-from-island w (second bodies))
    (is= '(0 3 2) (coerce (subseq (loom-box2d::int-array-data (loom-box2d::island-bodies island)) 0 3)
                          'list))
    (is= 3 (loom-box2d::int-array-count (loom-box2d::island-bodies island)))
    (is= (values +null-index+ +null-index+)
         (values (body-island-id (second bodies)) (body-island-index (second bodies))))
    (is= 1 (body-island-index (fourth bodies)))
    ;; removing the last element moves it onto itself
    (loom-box2d::remove-body-from-island w (third bodies))
    (is= '(0 3) (coerce (subseq (loom-box2d::int-array-data (loom-box2d::island-bodies island)) 0 2)
                        'list))
    (is= 1 (body-island-index (fourth bodies)))
    ;; a body without island is left alone
    (loom-box2d::remove-body-from-island w (second bodies))
    (is= 2 (loom-box2d::int-array-count (loom-box2d::island-bodies island)))))

(deftest body-update-mass-no-allocation
  ;; b2UpdateBodyMassData on a dynamic body without shapes and the impulse
  ;; functions do not allocate (the mass array is on the stack)
  (let* ((w (%hand-world))
         (b (%hand-body w 0 +awake-set+)))
    (setf (world-max-linear-speed w) 4f0)
    (update-body-mass-data w b)
    (loom-box2d::%%apply-linear-impulse w b 1f0 2f0 3d0 4d0 t)
    (let ((before (sb-ext:get-bytes-consed)))
      (dotimes (i 100)
        (update-body-mass-data w b)
        (loom-box2d::%%apply-linear-impulse w b 1f0 2f0 3d0 4d0 t)
        (loom-box2d::%%apply-angular-impulse w b 0.5f0 t))
      (is= 0 (- (sb-ext:get-bytes-consed) before)))))

;;; ------------------------------------------------------------ golden: the public API
;;; tests/golden/body-api.c: a script of API calls on one world, with a dump of
;;; the body bookkeeping and every getter after each call. Needs the whole world.

(defparameter *body-api-needs*
  '(create-world destroy-world get-world-from-id get-world get-world-locked world-step begin-solve
    create-polygon-shape create-circle-shape create-revolute-joint
    compute-shape-mass compute-shape-extent compute-fat-shape-aabb create-shape-proxy
    destroy-shape-proxy create-island destroy-island link-joint unlink-joint
    transfer-body transfer-joint remove-body-sim wake-solver-set try-sleep-island
    destroy-contact get-contact-sim destroy-joint-internal destroy-solver-set)
  "Functions of other files the body-api golden needs.")

(defun %ext (name &rest args)
  "Call the LOOM-BOX2D function NAME (of another file, maybe not loaded yet)."
  (apply (symbol-function (find-symbol (string name) :loom-box2d)) args))

(defun %api-dump-bodies (world)
  (cons :bodies
        (loop with bodies = (world-bodies world)
              for i below (loom-box2d::body-array-count bodies)
              collect (let ((b (loom-box2d::body-array-ref bodies i)))
                        (list (body-id b) (body-generation b) (body-set-index b) (body-local-index b)
                              (body-head-contact-key b) (body-contact-count b)
                              (body-head-shape-id b) (body-shape-count b) (body-head-chain-id b)
                              (body-head-joint-key b) (body-joint-count b)
                              (body-island-id b) (body-island-index b) (body-body-move-index b)
                              (body-flags b) (body-type b) (body-mass b) (body-inertia b)
                              (body-sleep-threshold b) (body-sleep-time b) (body-safety-factor b)
                              (body-name b))))))

(defun %int-array-list (a)
  (coerce (subseq (loom-box2d::int-array-data a) 0 (loom-box2d::int-array-count a)) 'list))

(defun %api-dump-pool (world)
  (let ((pool (world-body-id-pool world)))
    (list :pool (id-pool-next-index pool) (%int-array-list (id-pool-free-array pool)))))

(defun %api-dump-sets (world)
  (cons :sets
        (loop with sets = (world-solver-sets world)
              for i below (loom-box2d::solver-set-array-count sets)
              collect
              (let* ((set (loom-box2d::solver-set-array-ref sets i))
                     (sims (solver-set-body-sims set))
                     (states (solver-set-body-states set))
                     (data (loom-box2d::body-state-array-data states)))
                (list (solver-set-set-index set)
                      (loop for k below (loom-box2d::body-sim-array-count sims)
                            collect (let ((s (loom-box2d::body-sim-array-ref sims k)))
                                      (append (list (loom-box2d::body-sim-body-id s))
                                              (multiple-value-list (body-sim-transform s))
                                              (multiple-value-list (body-sim-center s))
                                              (multiple-value-list (body-sim-rotation0 s))
                                              (multiple-value-list (body-sim-center0 s))
                                              (multiple-value-list (body-sim-local-center s))
                                              (multiple-value-list (body-sim-force s))
                                              (list (body-sim-torque s) (body-sim-inv-mass s)
                                                    (body-sim-inv-inertia s) (body-sim-min-extent s)
                                                    (body-sim-max-extent s) (body-sim-linear-damping s)
                                                    (body-sim-angular-damping s) (body-sim-gravity-scale s)
                                                    (body-sim-flags s)))))
                      (loop for k below (loom-box2d::body-state-array-count states)
                            collect (append (multiple-value-list (body-state-linear-velocity data k))
                                            (list (body-state-angular-velocity data k)
                                                  (body-state-flags data k))
                                            (multiple-value-list (body-state-delta-position data k))
                                            (multiple-value-list (body-state-delta-rotation data k))))
                      (%int-array-list (solver-set-island-sims set))
                      (loom-box2d::contact-sim-array-count (solver-set-contact-sims set))
                      (loom-box2d::joint-sim-array-count (solver-set-joint-sims set)))))))

(defun %api-dump-islands (world)
  (cons :islands
        (loop with islands = (world-islands world)
              for i below (loom-box2d::island-array-count islands)
              collect (let ((island (loom-box2d::island-array-ref islands i)))
                        (list (loom-box2d::island-island-id island) (loom-box2d::island-set-index island)
                              (loom-box2d::island-local-index island)
                              (loom-box2d::island-constraint-remove-count island)
                              (%int-array-list (loom-box2d::island-bodies island))
                              (loom-box2d::contact-link-array-count (loom-box2d::island-contacts island))
                              (loom-box2d::joint-link-array-count (loom-box2d::island-joints island)))))))

(defun %api-getters (handle id)
  "Every public getter of body.c on body ID, as dumpGetters prints them."
  (multiple-value-bind (px py) (body-get-position id)
    (let ((qx (+ px 1.5d0)) (qy (- py 2.25d0))
          (shapes (make-array 16 :initial-element 0))
          (joints (make-array 16 :initial-element 0))
          (contacts (coerce (loop repeat 16 collect (make-contact-data)) 'vector)))
      (append
       (list handle)
       (multiple-value-list (body-get-position id))
       (multiple-value-list (body-get-rotation id))
       (multiple-value-list (body-get-transform id))
       (multiple-value-list (body-get-local-point id (values qx qy)))
       (multiple-value-list (body-get-world-point id (values 0.3f0 -0.7f0)))
       (multiple-value-list (body-get-local-vector id (values 0.6f0 0.8f0)))
       (multiple-value-list (body-get-world-vector id (values 0.6f0 0.8f0)))
       (multiple-value-list (body-get-linear-velocity id))
       (list (body-get-angular-velocity id))
       (multiple-value-list (body-get-local-point-velocity id (values 0.3f0 -0.7f0)))
       (multiple-value-list (body-get-world-point-velocity id (values qx qy)))
       (list (body-get-type id) (body-get-name id) (body-get-mass id) (body-get-rotational-inertia id))
       (multiple-value-list (body-get-local-center id))
       (multiple-value-list (body-get-world-center id))
       (multiple-value-list (body-get-mass-data id))
       (list (body-get-linear-damping id) (body-get-angular-damping id) (body-get-gravity-scale id)
             (body-is-awake id) (body-is-enabled id) (body-is-sleeping-enabled id)
             (body-get-sleep-threshold id) (body-get-safety-factor id)
             (body-is-fixed-rotation id) (body-is-bullet id) (body-is-contact-recycling-enabled id)
             (body-get-shape-count id) (body-get-joint-count id) (body-get-contact-capacity id))
       (multiple-value-list (body-compute-bounds id))
       (list (body-get-min-extent id) (body-get-max-extent id) (body-get-max-extent-from-origin id))
       (list (coerce (subseq shapes 0 (body-get-shapes id shapes 16)) 'list)
             (coerce (subseq joints 0 (body-get-joints id joints 16)) 'list)
             (loop for k below (body-get-contact-data id contacts 16)
                   collect (let* ((cd (aref contacts k)) (m (contact-data-manifold cd)))
                             (append (list (contact-id-index1 (contact-data-contact-id cd))
                                           (contact-id-generation (contact-data-contact-id cd))
                                           (contact-data-shape-id-a cd) (contact-data-shape-id-b cd)
                                           (manifold-point-count m))
                                     (multiple-value-list (manifold-normal m))))))))))

(defun %api-op (op world-id handles)
  "Replay one operation record of body-api.sexp. HANDLES is an adjustable vector
of body ids (NIL once destroyed). Returns the world id."
  (destructuring-bind (kind &rest a) op
    (flet ((id (h) (aref handles h)))
      (ecase kind
        (:world
         (let ((def (default-world-def)))
           (setf (world-def-gravity def) (values (first a) (second a)))
           (setf world-id (%ext 'create-world def))))
        (:body
         (destructuring-bind (type px py c s awake enabled bullet fixed enable-sleep name vx vy w) a
           (let ((def (default-body-def)))
             (setf (body-def-type def) type
                   (body-def-position def) (values px py)
                   (body-def-rotation def) (values c s)
                   (body-def-is-awake def) awake
                   (body-def-is-enabled def) enabled
                   (body-def-is-bullet def) bullet
                   (body-def-fixed-rotation def) fixed
                   (body-def-enable-sleep def) enable-sleep
                   (body-def-name def) name
                   (body-def-linear-velocity def) (values vx vy)
                   (body-def-angular-velocity def) w)
             (vector-push-extend (create-body world-id def) handles))))
        (:box
         (destructuring-bind (h hx hy cx cy qc qs density) a
           (let ((def (default-shape-def)) (polygon (make-polygon)))
             (setf (shape-def-density def) density)
             (make-offset-box hx hy (values cx cy) (values qc qs) polygon)
             (%ext 'create-polygon-shape (id h) def polygon))))
        (:circle
         (destructuring-bind (h cx cy r density) a
           (let ((def (default-shape-def)) (circle (make-circle)))
             (setf (shape-def-density def) density
                   (circle-center circle) (values cx cy)
                   (circle-radius circle) r)
             (%ext 'create-circle-shape (id h) def circle))))
        (:joint
         (destructuring-bind (ha hb collide) a
           (let ((def (default-revolute-joint-def)))
             (setf (joint-def-body-id-a def) (id ha)
                   (joint-def-body-id-b def) (id hb)
                   (joint-def-collide-connected def) collide)
             (%ext 'create-revolute-joint world-id def))))
        (:step (dotimes (i (first a)) (%ext 'world-step world-id (/ 1f0 60f0) 4)))
        (:set-type (body-set-type (id (first a)) (second a)))
        (:disable (body-disable (id (first a))))
        (:enable (body-enable (id (first a))))
        (:awake (body-set-awake (id (first a)) (second a)))
        (:enable-sleep (body-enable-sleeping (id (first a)) (second a)))
        (:fixed-rotation (body-set-fixed-rotation (id (first a)) (second a)))
        (:bullet (body-set-bullet (id (first a)) (second a)))
        (:recycling (body-enable-contact-recycling (id (first a)) (second a)))
        (:contact-events (body-enable-contact-events (id (first a)) (second a)))
        (:hit-events (body-enable-hit-events (id (first a)) (second a)))
        (:wake-touching (body-wake-touching (id (first a))))
        (:clear-forces (body-clear-forces (id (first a))))
        (:update-mass (body-update-mass-from-shapes (id (first a))))
        (:set-transform
         (destructuring-bind (h px py c s) a
           (body-set-transform (id h) (values px py) (values c s))))
        (:velocity
         (destructuring-bind (h vx vy w) a
           (body-set-linear-velocity (id h) (values vx vy))
           (body-set-angular-velocity (id h) w)))
        (:target
         (destructuring-bind (h px py c s dt wake) a
           (body-set-target-transform (id h) (values px py c s) dt wake)))
        (:impulse
         (destructuring-bind (h ix iy px py wake) a
           (body-apply-linear-impulse (id h) (values ix iy) (values px py) wake)))
        (:force
         (destructuring-bind (h fx fy px py torque wake) a
           (let ((id (id h)))
             (body-apply-force id (values fx fy) (values px py) wake)
             (body-apply-force-to-center id (values fx fy) wake)
             (body-apply-torque id torque wake)
             (body-apply-linear-impulse-to-center id (values fx fy) wake)
             (body-apply-angular-impulse id torque wake))))
        (:mass-data
         (destructuring-bind (h m cx cy inertia) a
           (let ((md (make-mass-data)))
             (setf (mass-data-mass md) m
                   (mass-data-center md) (values cx cy)
                   (mass-data-rotational-inertia md) inertia)
             (body-set-mass-data (id h) md))))
        (:name (body-set-name (id (first a)) (second a)))
        (:properties
         (destructuring-bind (h ld ad gs st sf) a
           (let ((id (id h)))
             (body-set-linear-damping id ld)
             (body-set-angular-damping id ad)
             (body-set-gravity-scale id gs)
             (body-set-sleep-threshold id st)
             (body-set-safety-factor id sf))))
        (:destroy
         (destroy-body (id (first a)))
         (setf (aref handles (first a)) nil)))))
  world-id)

(deftest body-api-golden
  (let ((missing (apply #'%missing *body-api-needs*)))
    (when missing
      (%skip 'body-api-golden "needs ~{~(~a~)~^ ~}" missing)
      (return-from body-api-golden nil)))
  (let ((records (read-golden "body-api"))
        (handles (make-array 0 :adjustable t :fill-pointer t))
        (world-id 0)
        (step 0))
    (with-ieee-arithmetic ()
      (loop for (op dump) on records by #'cddr
            do (incf step)
               (setf world-id (%api-op op world-id handles))
               (let* ((world (%ext 'get-world-from-id world-id))
                      (name (format nil "~d ~s" step op)))
                 (destructuring-bind (dump-sym bodies pool sets islands getters) dump
                   (declare (ignore dump-sym))
                   (is-named= name bodies (%api-dump-bodies world))
                   (is-named= name pool (%api-dump-pool world))
                   (is-named= name sets (%api-dump-sets world))
                   (is-named= name islands (%api-dump-islands world))
                   (is-named= name getters
                              (cons :getters
                                    (loop for h below (length handles)
                                          for id = (aref handles h)
                                          when id collect (%api-getters h id))))))))
    (%ext 'destroy-world world-id)))
