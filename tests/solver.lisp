;;;; tests for src/solver.lisp (golden: tests/golden/solver-bodies.c)
;;;;
;;;; The body stages of the solver on a world without contacts or joints,
;;;; driven by hand exactly as tests/golden/solver-bodies.c drives the C:
;;;; integrate velocities and positions per sub-step, finalize the bodies
;;;; (continuous collision included), refit, bullets, end bullets (bullet
;;;; proxies, sensor hits, island sleep). Every stage's output is compared
;;;; bit for bit with the C.

(in-package #:loom-box2d/test)

;;; ------------------------------------------------------------ scene

(defun %solver-body (world-id type x y &key (q '(1f0 0f0)) (v '(0f0 0f0)) (w 0f0)
                                            linear-damping angular-damping gravity-scale
                                            (enable-sleep t) bullet fast-rotation)
  (let ((def (default-body-def)))
    (setf (body-def-type def) type
          (body-def-position def) (values (float x 0d0) (float y 0d0))
          (body-def-rotation def) (values (first q) (second q))
          (body-def-linear-velocity def) (values (first v) (second v))
          (body-def-angular-velocity def) w
          (body-def-enable-sleep def) enable-sleep
          (body-def-is-bullet def) bullet
          (body-def-allow-fast-rotation def) fast-rotation)
    (when linear-damping (setf (body-def-linear-damping def) linear-damping))
    (when angular-damping (setf (body-def-angular-damping def) angular-damping))
    (when gravity-scale (setf (body-def-gravity-scale def) gravity-scale))
    (create-body world-id def)))

(defun %solver-shape-def (sensor)
  (let ((def (default-shape-def)))
    (setf (shape-def-enable-sensor-events def) t
          (shape-def-is-sensor def) sensor)
    def))

(defun %solver-box (body hx hy &optional sensor)
  (let ((polygon (make-polygon)))
    (make-box hx hy polygon)
    (create-polygon-shape body (%solver-shape-def sensor) polygon)))

(defun %solver-circle (body r)
  (let ((circle (make-circle)))
    (setf (circle-center circle) (values 0f0 0f0)
          (circle-radius circle) r)
    (create-circle-shape body (%solver-shape-def nil) circle)))

(defun %solver-scene ()
  "The world of solver-bodies.c, built in the same order. Returns the world id."
  (let ((def (default-world-def)))
    (setf (world-def-gravity def) (values 0f0 -10f0))
    (let ((wid (create-world def)))
      ;; 0 static ground, 1 static sensor, 2 static chain segment
      (%solver-box (%solver-body wid +static-body+ 0 -5) 20f0 0.5f0)
      (%solver-box (%solver-body wid +static-body+ 25 5) 2f0 2f0 t)
      (let ((cs (make-chain-segment)))
        (setf (chain-segment-ghost1 cs) (values -11f0 0f0)
              (chain-segment-point1 cs) (values -10f0 0f0)
              (chain-segment-point2 cs) (values 10f0 0f0)
              (chain-segment-ghost2 cs) (values 11f0 0.5f0)
              (chain-segment-chain-id cs) -1)
        (create-chain-segment-shape (%solver-body wid +static-body+ -30 -4)
                                    (%solver-shape-def nil) cs))
      ;; 3 dynamic box
      (%solver-box (%solver-body wid +dynamic-body+ 0 5) 0.5f0 0.5f0)
      ;; 4 damping, gravity scale, rotation
      (%solver-box (%solver-body wid +dynamic-body+ 2 5 :q '(0.6f0 0.8f0) :v '(3f0 1f0) :w 2f0
                                 :linear-damping 0.5f0 :angular-damping 0.3f0 :gravity-scale 2f0)
                   0.5f0 0.25f0)
      ;; 5 kinematic
      (%solver-box (%solver-body wid +kinematic-body+ 4 5 :v '(1f0 0f0) :w 0.5f0) 0.5f0 0.5f0)
      ;; 6 force and torque
      (let ((id (%solver-body wid +dynamic-body+ 6 5)))
        (%solver-box id 0.5f0 0.5f0)
        (body-apply-force-to-center id (values 10f0 20f0) t)
        (body-apply-torque id 5f0 t))
      ;; 7 capped speed, through the sensor
      (%solver-circle (%solver-body wid +dynamic-body+ 8 5 :v '(500f0 0f0) :w 100f0) 0.5f0)
      ;; 8 fast rotation allowed
      (%solver-box (%solver-body wid +dynamic-body+ 10 5 :w 100f0 :fast-rotation t) 0.5f0 0.5f0)
      ;; 9 resting, falls asleep; 10 resting, sleep disabled
      (dotimes (k 2)
        (%solver-box (%solver-body wid +dynamic-body+ (+ 12 (* 2 k)) 5 :gravity-scale 0f0
                                   :enable-sleep (= k 0))
                     0.5f0 0.5f0))
      ;; 11 fast circle onto the ground
      (%solver-circle (%solver-body wid +dynamic-body+ -2 -1.5f0 :v '(0f0 -300f0)) 0.25f0)
      ;; 12 bullet onto 13
      (%solver-circle (%solver-body wid +dynamic-body+ -5 3 :v '(0f0 -300f0) :bullet t) 0.25f0)
      (%solver-box (%solver-body wid +dynamic-body+ -5 0 :gravity-scale 0f0) 0.5f0 0.5f0)
      ;; 14 box in the ground, 15 capsule, 16 circle
      (%solver-box (%solver-body wid +dynamic-body+ -8 -4.1f0 :v '(200f0 -50f0)) 0.5f0 0.5f0)
      (let ((c (make-capsule)))
        (setf (capsule-center1 c) (values -0.5f0 0f0)
              (capsule-center2 c) (values 0.5f0 0f0)
              (capsule-radius c) 0.25f0)
        (create-capsule-shape (%solver-body wid +dynamic-body+ -12 -4.3f0 :v '(150f0 -60f0))
                              (%solver-shape-def nil) c))
      (%solver-circle (%solver-body wid +dynamic-body+ -15 -4.3f0 :v '(100f0 -100f0)) 0.3f0)
      ;; 17 fast along the chain, 18 fast from behind the chain
      (%solver-box (%solver-body wid +dynamic-body+ -35 -3.4f0 :v '(300f0 0f0)) 0.5f0 0.5f0)
      (%solver-box (%solver-body wid +dynamic-body+ -25 -4.3f0 :v '(0f0 300f0)) 0.25f0 0.25f0)
      wid)))

;;; ------------------------------------------------------------ printing (as the C)

(defun %solver-states (states count)
  (loop for i below count
        collect (multiple-value-bind (vx vy) (loom-box2d/internal::body-state-linear-velocity states i)
                  (multiple-value-bind (dpx dpy) (loom-box2d/internal::body-state-delta-position states i)
                    (multiple-value-bind (qc qs) (loom-box2d/internal::body-state-delta-rotation states i)
                      (list vx vy (loom-box2d/internal::body-state-angular-velocity states i)
                            (loom-box2d/internal::body-state-flags states i) dpx dpy qc qs))))))

(defun %solver-sims (set)
  (let ((sims (solver-set-body-sims set)))
    (loop for i below (body-sim-array-count sims)
          collect (let ((s (body-sim-array-ref sims i)))
                    (append (list (body-sim-body-id s))
                            (multiple-value-list (body-sim-transform s))
                            (multiple-value-list (body-sim-center s))
                            (multiple-value-list (body-sim-center0 s))
                            (multiple-value-list (body-sim-rotation0 s))
                            (list (body-sim-flags s))
                            (multiple-value-list (body-sim-force s))
                            (list (body-sim-torque s)))))))

(defun %solver-bodies (world)
  (let ((bodies (world-bodies world)))
    (loop for i below (body-array-count bodies)
          collect (let ((b (body-array-ref bodies i)))
                    (list (body-flags b) (body-sleep-time b) (body-body-move-index b)
                          (body-set-index b) (body-local-index b) (body-island-id b))))))

(defun %solver-bits (bit-set)
  (loop for k below (bit-set-block-count bit-set)
        collect (aref (bit-set-bits bit-set) k)))

(defun %solver-check (expected key got)
  (incf *checks*)
  (let ((e (getf expected key)))
    (unless (gold-same e got)
      (report-failure key "step ~a stage ~a~%     expected ~s~%     got      ~s"
                      (getf expected :step) (getf expected :stage) e got))))

(defun %solver-stage (golden step stage &optional sub)
  "Pop the next record of GOLDEN (a cons whose car is the list) and check its header."
  (let ((e (pop (car golden))))
    (incf *checks*)
    (unless (and (eql (getf e :step) step) (eq (getf e :stage) stage)
                 (or (null sub) (eql (getf e :sub) sub)))
      (report-failure stage "out of step: expected step ~a ~a ~a, golden has ~s"
                      step stage sub (list (getf e :step) (getf e :stage) (getf e :sub))))
    e))

;;; ------------------------------------------------------------ the step

(defun %solver-step (world golden step dt sub-step-count)
  "One step of solver-bodies.c's STEP, comparing every printed stage with the
records of (CAR GOLDEN), which are consumed."
  (let* ((ctx (world-step-context world))
         (awake-set (solver-set-array-ref (world-solver-sets world) +awake-set+))
         (awake-body-count (body-sim-array-count (solver-set-body-sims awake-set))))
    ;; b2PrepareStepContext
    (setf (step-context-world ctx) world
          (step-context-dt ctx) dt
          (step-context-sub-step-count ctx) (max 1 sub-step-count)
          (step-context-inv-dt ctx) (/ 1f0 dt)
          (step-context-h ctx) (/ dt (step-context-sub-step-count ctx))
          (step-context-inv-h ctx) (* (step-context-sub-step-count ctx) (step-context-inv-dt ctx))
          (step-context-max-linear-velocity ctx) (world-max-linear-speed world)
          (step-context-enable-warm-starting ctx) (world-enable-warm-starting world))
    ;; b2BeginSolve (the parts the body stages use)
    (setf (step-context-awake-body-count ctx) awake-body-count
          (step-context-bullet-body-count ctx) 0)
    (when (< (length (step-context-bullet-bodies ctx)) awake-body-count)
      (setf (step-context-bullet-bodies ctx)
            (make-array awake-body-count :element-type '(signed-byte 32) :initial-element 0)))
    (setf (step-context-sims ctx) (solver-set-body-sims awake-set)
          (step-context-states ctx) (body-state-array-data (solver-set-body-states awake-set))
          (step-context-worker-count ctx) 1)
    (body-move-event-array-resize (world-body-move-events world) awake-body-count)
    (let ((block (make-solver-block)))
      (setf (solver-block-start-index block) 0
            (solver-block-count block) awake-body-count
            (solver-block-block-type block) +body-block+)
      (dotimes (i (step-context-sub-step-count ctx))
        (loom-box2d/internal::integrate-velocities-task block ctx)
        (%solver-check (%solver-stage golden step :velocities i) :states
                       (%solver-states (step-context-states ctx) awake-body-count))
        (loom-box2d/internal::integrate-positions-task block ctx)
        (%solver-check (%solver-stage golden step :positions i) :states
                       (%solver-states (step-context-states ctx) awake-body-count))))
    ;; b2BeginFinalize
    (setf (world-split-island-id world) +null-index+)
    (let ((tc (task-context-array-ref (world-task-contexts world) 0)))
      (setf (sensor-hit-array-count (task-context-sensor-hits tc)) 0)
      (set-bit-count-and-clear (task-context-enlarged-sim-bit-set tc) awake-body-count)
      (set-bit-count-and-clear (task-context-awake-island-bit-set tc)
                               (int-array-count (solver-set-island-sims awake-set)))
      (setf (task-context-split-island-id tc) +null-index+
            (task-context-split-sleep-time tc) 0f0)
      (loom-box2d/internal::finalize-bodies-task 0 awake-body-count 0 ctx)
      (let ((e (%solver-stage golden step :finalize)))
        (%solver-check e :states (%solver-states (step-context-states ctx) awake-body-count))
        (%solver-check e :sims (%solver-sims awake-set))
        (%solver-check e :bodies (%solver-bodies world))
        (%solver-check e :events
                       (let ((events (world-body-move-events world)))
                         (loop for i below (body-move-event-array-count events)
                               collect (let ((ev (body-move-event-array-ref events i)))
                                         (append (multiple-value-list (body-move-event-transform ev))
                                                 (list (body-id-index1 (body-move-event-body-id ev))
                                                       (body-id-generation (body-move-event-body-id ev))
                                                       (body-move-event-fell-asleep ev)))))))
        (%solver-check e :shapes
                       (let ((shapes (world-shapes world)))
                         (loop for i below (shape-array-count shapes)
                               collect (append (multiple-value-list
                                                (shape-aabb (shape-array-ref shapes i)))
                                               (multiple-value-list
                                                (aabb-array-ref (world-fat-aabbs world) i))))))
        (%solver-check e :enlarged (%solver-bits (task-context-enlarged-sim-bit-set tc)))
        (%solver-check e :awake-islands (%solver-bits (task-context-awake-island-bit-set tc)))
        (%solver-check e :split (list (task-context-split-island-id tc)
                                      (task-context-split-sleep-time tc)))
        (%solver-check e :sensor-hits
                       (let ((hits (task-context-sensor-hits tc)))
                         (loop for i below (sensor-hit-array-count hits)
                               append (multiple-value-list (sensor-hit-array-ref hits i)))))
        (%solver-check e :bullets
                       (loop for i below (step-context-bullet-body-count ctx)
                             collect (aref (step-context-bullet-bodies ctx) i)))))
    ;; b2BeginBullets without joints or hit events
    (let ((bp (world-broad-phase world)))
      (dynamic-tree-refit (broad-phase-tree bp +kinematic-body+))
      (dynamic-tree-refit (broad-phase-tree bp +dynamic-body+)))
    (loom-box2d/internal::bullet-body-task 0 (step-context-bullet-body-count ctx) 0 ctx)
    (end-bullets world ctx)
    (let ((e (%solver-stage golden step :end)))
      (%solver-check e :sims (%solver-sims awake-set))
      (%solver-check e :bodies (%solver-bodies world))
      (%solver-check e :proxies
                     (let ((shapes (world-shapes world)) (bp (world-broad-phase world)))
                       (loop for i below (shape-array-count shapes)
                             collect (let ((key (shape-proxy-key (shape-array-ref shapes i))))
                                       (multiple-value-list
                                        (dynamic-tree-get-proxy-bounds
                                         (broad-phase-tree bp (loom-box2d/internal::proxy-type key))
                                         (loom-box2d/internal::proxy-id key)))))))
      (%solver-check e :sensors
                     (let ((sensors (world-sensors world)))
                       (loop for i below (sensor-array-count sensors)
                             collect (let ((hits (sensor-hits (sensor-array-ref sensors i))))
                                       (loop for j below (visitor-array-count hits)
                                             collect (multiple-value-list
                                                      (visitor-array-ref hits j)))))))
      (%solver-check e :split-island (world-split-island-id world))
      (%solver-check e :awake-islands
                     (let ((ids (solver-set-island-sims awake-set)))
                       (loop for i below (int-array-count ids) collect (int-array-ref ids i)))))))

(deftest solver-body-stages
  (with-fresh-worlds
    (with-ieee-arithmetic ()
      (let* ((golden (list (read-golden "solver-bodies")))
             (wid (%solver-scene))
             (world (get-world-from-id wid)))
        (loop for step from 1 to 40
              do (%solver-step world golden step (/ 1f0 60f0) 4))
        (is (null (car golden)))
        (destroy-world wid)))))

(deftest solver-body-stages-allocate-nothing
  ;; Once warmed up, the body stages (integration, finalize with continuous
  ;; collision and sensor hits, bullets, end bullets) cons nothing.
  (with-fresh-worlds
    (with-ieee-arithmetic ()
      (let* ((wid (%solver-scene))
             (world (get-world-from-id wid))
             (ctx (world-step-context world))
             (block (make-solver-block)))
        (flet ((body-step ()
                 (let* ((awake-set (solver-set-array-ref (world-solver-sets world) +awake-set+))
                        (n (body-sim-array-count (solver-set-body-sims awake-set)))
                        (tc (task-context-array-ref (world-task-contexts world) 0)))
                   (setf (step-context-world ctx) world
                         (step-context-dt ctx) (/ 1f0 60f0)
                         (step-context-sub-step-count ctx) 4
                         (step-context-inv-dt ctx) 60f0
                         (step-context-h ctx) (/ (/ 1f0 60f0) 4)
                         (step-context-inv-h ctx) 240f0
                         (step-context-max-linear-velocity ctx) (world-max-linear-speed world)
                         (step-context-awake-body-count ctx) n
                         (step-context-bullet-body-count ctx) 0
                         (step-context-sims ctx) (solver-set-body-sims awake-set)
                         (step-context-states ctx) (body-state-array-data
                                                    (solver-set-body-states awake-set))
                         (step-context-worker-count ctx) 1
                         (solver-block-count block) n
                         (solver-block-block-type block) +body-block+)
                   (when (< (length (step-context-bullet-bodies ctx)) n)
                     (setf (step-context-bullet-bodies ctx)
                           (make-array n :element-type '(signed-byte 32) :initial-element 0)))
                   (body-move-event-array-resize (world-body-move-events world) n)
                   (dotimes (i 4)
                     (loom-box2d/internal::integrate-velocities-task block ctx)
                     (loom-box2d/internal::integrate-positions-task block ctx))
                   (setf (world-split-island-id world) +null-index+
                         (sensor-hit-array-count (task-context-sensor-hits tc)) 0
                         (task-context-split-island-id tc) +null-index+
                         (task-context-split-sleep-time tc) 0f0)
                   (set-bit-count-and-clear (task-context-enlarged-sim-bit-set tc) n)
                   (set-bit-count-and-clear (task-context-awake-island-bit-set tc)
                                            (int-array-count (solver-set-island-sims awake-set)))
                   (loom-box2d/internal::finalize-bodies-task 0 n 0 ctx)
                   (let ((bp (world-broad-phase world)))
                     (dynamic-tree-refit (broad-phase-tree bp +kinematic-body+))
                     (dynamic-tree-refit (broad-phase-tree bp +dynamic-body+)))
                   (loom-box2d/internal::bullet-body-task 0 (step-context-bullet-body-count ctx) 0 ctx)
                   (end-bullets world ctx))))
          (dotimes (i 3) (body-step))
          (is-non-consing (:iterations 4096 :name body-step) (body-step)))
        (destroy-world wid)))))
