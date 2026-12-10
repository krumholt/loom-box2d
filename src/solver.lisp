;;;; solver.lisp -- the solver step: stages and blocks, body integration,
;;;;   finalization, continuous collision, bullets, step events and island
;;;;   sleep (solver.c, solver.h)
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; The world step (world.lisp) enters this file through BEGIN-SOLVE,
;;;; BEGIN-FINALIZE, BEGIN-BULLETS and END-BULLETS, as physics_world.c enters
;;;; solver.c. BEGIN-SOLVE builds the solver stages and blocks and adds the
;;;; island split task and one solver task per worker to the current batch.
;;;; As in box2d, the first solver task to start claims the orchestrator role
;;;; (a compare-and-swap) and drives every stage in the order of b2SolverTask:
;;;; it publishes each stage through the atomic sync bits, claims blocks itself
;;;; and spins until the stage's completion count reaches its block count. The
;;;; other solver tasks spin on the sync bits and claim blocks of the announced
;;;; stage (b2ExecuteStage: a CAS on the block's sync index from the previous to
;;;; the current value, so each block runs once) until the sentinel. With one
;;;; worker the orchestrator runs every block in index order, exactly what one
;;;; box2d worker does; with more, which worker runs a block varies, but every
;;;; block's result does not depend on it (graph colors share no bodies), so
;;;; the step is identical for any worker count.
;;;;
;;;; box2d's arena allocations (stages, blocks, bullet bodies, the wide and
;;;; overflow constraints) are the step context's persistent arrays
;;;; (DATA-MODEL.md 4.18): they grow and are reused, so a warmed-up step does
;;;; not allocate. The per-world closures (task callbacks) are made once per
;;;; world and kept in its SOLVER-SCRATCH slot, with the orchestrator fields of
;;;; b2StepContext (orchestratorClaimed, orchestratorIndex) that STEP-CONTEXT
;;;; does not have. The scratch of the continuous collision (b2ContinuousContext
;;;; and its TOI inputs, C locals) is per worker: the TASK-CONTEXT's CONTINUOUS.
;;;;
;;;; Not ported: profiling ticks, tracy zones. b2Log of an unstable body prints
;;;; to *ERROR-OUTPUT*.

(in-package #:loom-box2d/internal)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(begin-solve begin-finalize begin-bullets end-bullets)))

(declaim #.*optimize-default*)

(defconstant +solver-iterations+ 1 "ITERATIONS (solver.c)")
(defconstant +solver-relax-iterations+ 1 "RELAX_ITERATIONS (solver.c)")
(defconstant +max-continuous-sensor-hits+ 8 "B2_MAX_CONTINUOUS_SENSOR_HITS")
(defconstant +core-fraction+ 0.25f0 "B2_CORE_FRACTION")

;;; ======================================================================
;;; Per-world scratch: b2ContinuousContext, TOI inputs, task closures

(define-b2-struct %continuous-context
  "struct b2ContinuousContext plus the scratch objects of the TOI queries
(b2TOIInput / b2TOIOutput / the core vertices are C locals). SENSOR-HITS holds
B2_MAX_CONTINUOUS_SENSOR_HITS (sensor-id visitor-id) pairs. CALLBACK is
b2ContinuousQueryCallback closed over this context."
  (world nil :type (or null world))
  (fast-body-sim nil :type (or null body-sim))
  (fast-shape nil :type (or null shape))
  (centroid1 v2)
  (centroid2 v2)
  (sweep (make-sweep) :type sweep)
  (base v2 double-float)
  (fraction 0f0 :type single-float)
  (sensor-hits (make-array (* 2 +max-continuous-sensor-hits+) :element-type 'i32 :initial-element 0)
   :type (simple-array i32 (#.(* 2 +max-continuous-sensor-hits+))))
  (sensor-fractions (make-array +max-continuous-sensor-hits+ :element-type 'single-float
                                                             :initial-element 0f0)
   :type (simple-array single-float (#.+max-continuous-sensor-hits+)))
  (sensor-count 0 :type i32)
  ;; scratch
  (input (make-toi-input) :type toi-input)
  (core-input (make-toi-input) :type toi-input)
  (output (make-toi-output) :type toi-output)
  (core-output (make-toi-output) :type toi-output)
  (points (make-point-array) :type point-array)
  (callback nil :type (or null function)))

(defstruct (%solver-scratch (:constructor %make-solver-scratch) (:copier nil))
  "Per world: the orchestrator state of b2StepContext (orchestratorClaimed /
orchestratorIndex), and the preallocated task closures (C passes a function
pointer plus a context pointer, which costs nothing)."
  (orchestrator-claimed 0 :type sb-ext:word)
  (orchestrator-index +null-index+ :type i32)
  (finalize-callback nil :type (or null function))
  (bullet-callback nil :type (or null function))
  (split-island-fcn nil :type (or null function))
  (solver-fcns (make-array +max-workers+ :initial-element nil) :type simple-vector))

(defun %make-continuous-context-for-worker ()
  "A b2ContinuousContext with its query callback closed over it."
  (let ((cc (make-%continuous-context)))
    (setf (%continuous-context-callback cc)
          (lambda (proxy-id user-data)
            (continuous-query-callback proxy-id user-data cc)))
    cc))

(defun %make-solver-scratch-for (world)
  (declare (type world world))
  (let ((scratch (%make-solver-scratch))
        (context (world-step-context world)))
    (setf (%solver-scratch-finalize-callback scratch)
          (lambda (start-index end-index worker-index)
            (finalize-bodies-task start-index end-index worker-index context))
          (%solver-scratch-bullet-callback scratch)
          (lambda (start-index end-index worker-index)
            (bullet-body-task start-index end-index worker-index context))
          (%solver-scratch-split-island-fcn scratch)
          (lambda () (split-island-task world)))
    (let ((fcns (%solver-scratch-solver-fcns scratch)))
      (dotimes (i +max-workers+)
        (let ((worker-index i))
          (setf (svref fcns i) (lambda () (solver-task context worker-index))))))
    scratch))

(declaim (inline %solver-scratch))
(defun %solver-scratch (world)
  "The solver scratch of WORLD, made on first use (by the stepping thread, in
BEGIN-SOLVE, before any task runs)."
  (declare (type world world))
  (the %solver-scratch
       (or (world-solver-scratch world)
           (setf (world-solver-scratch world) (%make-solver-scratch-for world)))))

;;; ======================================================================
;;; Body integration

(defun integrate-velocities-task (block context)
  "b2IntegrateVelocitiesTask: apply forces, torque, gravity and damping to the
awake bodies of BLOCK."
  (declare (type solver-block block) (type step-context context) #.*optimize-hot*)
  (let* ((states (step-context-states context))
         (sims (the body-sim-array (step-context-sims context)))
         (world (the world (step-context-world context)))
         (h (step-context-h context))
         (start (solver-block-start-index block))
         (end (+ start (solver-block-count block))))
    (declare (type fixnum start end))
    (b2-validate (<= end (body-state-array-count
                          (solver-set-body-states
                           (solver-set-array-ref (world-solver-sets world) +awake-set+)))))
    (with-arithmetic (:f32)
      (vlet* (((gravity v2) (world-gravity world)))
        (loop for i of-type fixnum from start below end do
          (let* ((sim (body-sim-array-ref sims i))
                 ;; Apply damping (Pade approximation of exp(-c * dt)). Skip the
                 ;; divisions for the common case of no damping.
                 (linear-damping (if (/= (body-sim-linear-damping sim) 0f0)
                                     (/ 1f0 (+ 1f0 (* h (body-sim-linear-damping sim))))
                                     1f0))
                 (angular-damping (if (/= (body-sim-angular-damping sim) 0f0)
                                      (/ 1f0 (+ 1f0 (* h (body-sim-angular-damping sim))))
                                      1f0))
                 ;; Gravity scale will be zero for kinematic bodies
                 (gravity-scale (if (> (body-sim-inv-mass sim) 0f0)
                                    (body-sim-gravity-scale sim)
                                    0f0)))
            (declare (type single-float linear-damping angular-damping gravity-scale))
            (vlet* (((v v2) (body-state-linear-velocity states i))
                    (w (body-state-angular-velocity states i))
                    ;; lvd = h * im * f + h * g
                    ((linear-velocity-delta v2)
                     (v2+ (v2-scale (* h (body-sim-inv-mass sim)) (body-sim-force sim))
                          (v2-scale (* h gravity-scale) gravity)))
                    (angular-velocity-delta (* (* h (body-sim-inv-inertia sim)) (body-sim-torque sim))))
              (setf (body-state-linear-velocity states i) (v2-mul-add linear-velocity-delta
                                                                      linear-damping v)
                    (body-state-angular-velocity states i) (+ angular-velocity-delta
                                                              (* angular-damping w)))))))))
  nil)

(defun integrate-positions-task (block context)
  "b2IntegratePositionsTask: clamp speeds and integrate the position and
rotation deltas of the awake bodies of BLOCK."
  (declare (type solver-block block) (type step-context context) #.*optimize-hot*)
  (let* ((states (step-context-states context))
         (h (step-context-h context))
         (start (solver-block-start-index block))
         (end (+ start (solver-block-count block))))
    (declare (type fixnum start end))
    (b2-validate (<= end (body-state-array-count
                          (solver-set-body-states
                           (solver-set-array-ref (world-solver-sets (step-context-world context))
                                                 +awake-set+)))))
    (with-arithmetic (:f32)
      (let* ((max-linear-speed (step-context-max-linear-velocity context))
             (max-angular-speed (* (max-rotation) (step-context-inv-dt context)))
             (max-linear-speed-squared (* max-linear-speed max-linear-speed))
             (max-angular-speed-squared (* max-angular-speed max-angular-speed)))
        (declare (type single-float max-linear-speed max-angular-speed
                       max-linear-speed-squared max-angular-speed-squared))
        (loop for i of-type fixnum from start below end do
          (vlet* (((v v2) (body-state-linear-velocity states i))
                  (w (body-state-angular-velocity states i)))
            (declare (type single-float w))
            ;; Clamp to max linear speed
            (when (> (v2-dot v v) max-linear-speed-squared)
              (let ((ratio (/ max-linear-speed (v2-length v))))
                (setf v (v2-scale ratio v)
                      (body-state-flags states i) (logior (body-state-flags states i)
                                                          +is-speed-capped+))))
            ;; Clamp to max angular speed
            (when (and (> (* w w) max-angular-speed-squared)
                       (= 0 (logand (body-state-flags states i) +allow-fast-rotation+)))
              (let ((ratio (/ max-angular-speed (abs-float w))))
                (setf w (* w ratio)
                      (body-state-flags states i) (logior (body-state-flags states i)
                                                          +is-speed-capped+))))
            (setf (body-state-linear-velocity states i) v
                  (body-state-angular-velocity states i) w
                  (body-state-delta-position states i)
                  (v2-mul-add (body-state-delta-position states i) h v)
                  (body-state-delta-rotation states i)
                  (rot-integrate (body-state-delta-rotation states i) (* h w))))))))
  nil)

;;; ======================================================================
;;; Continuous collision

(defmacro %solver-copy-proxy (dst src)
  "*dst = *src for shape proxies"
  (let ((d (gensym "D")) (s (gensym "S")))
    `(let ((,d ,dst) (,s ,src))
       (replace (shape-proxy-points ,d) (shape-proxy-points ,s))
       (setf (shape-proxy-count ,d) (shape-proxy-count ,s)
             (shape-proxy-radius ,d) (shape-proxy-radius ,s))
       ,d)))

(defmacro %solver-copy-sweep (dst src)
  "*dst = *src for sweeps"
  (let ((d (gensym "D")) (s (gensym "S")))
    `(let ((,d ,dst) (,s ,src))
       (setf (sweep-local-center ,d) (sweep-local-center ,s)
             (sweep-c1 ,d) (sweep-c1 ,s)
             (sweep-c2 ,d) (sweep-c2 ,s)
             (sweep-q1 ,d) (sweep-q1 ,s)
             (sweep-q2 ,d) (sweep-q2 ,s))
       ,d)))

(defun %solver-copy-toi-input (dst src)
  "b2TOIInput coreInput = input"
  (declare (type toi-input dst src))
  (%solver-copy-proxy (toi-input-proxy-a dst) (toi-input-proxy-a src))
  (%solver-copy-proxy (toi-input-proxy-b dst) (toi-input-proxy-b src))
  (%solver-copy-sweep (toi-input-sweep-a dst) (toi-input-sweep-a src))
  (%solver-copy-sweep (toi-input-sweep-b dst) (toi-input-sweep-b src))
  (setf (toi-input-max-fraction dst) (toi-input-max-fraction src))
  dst)

(defun continuous-query-callback (proxy-id user-data context)
  "b2ContinuousQueryCallback: the time of impact of the fast shape of the
%CONTINUOUS-CONTEXT CONTEXT against the shape USER-DATA. Always continues."
  (declare (ignore proxy-id) (type u64 user-data) (type %continuous-context context) #.*optimize-hot*)
  (let* ((shape-id (ldb (byte 31 0) user-data))
         (fast-shape (the shape (%continuous-context-fast-shape context)))
         (fast-body-sim (the body-sim (%continuous-context-fast-body-sim context))))
    (declare (type i32 shape-id))
    (b2-assert (= (shape-sensor-index fast-shape) +null-index+))
    ;; Skip same shape
    (when (= shape-id (shape-id fast-shape))
      (return-from continuous-query-callback t))
    (let* ((world (the world (%continuous-context-world context)))
           (shape (shape-array-ref (world-shapes world) shape-id)))
      ;; Skip same body
      (when (= (shape-body-id shape) (shape-body-id fast-shape))
        (return-from continuous-query-callback t))
      ;; Skip sensors unless the shapes want sensor events
      (let ((is-sensor (/= (shape-sensor-index shape) +null-index+)))
        (when (and is-sensor (or (not (shape-enable-sensor-events shape))
                                 (not (shape-enable-sensor-events fast-shape))))
          (return-from continuous-query-callback t))
        ;; Skip filtered shapes
        (unless (should-filters-collide (shape-filter fast-shape) (shape-filter shape))
          (return-from continuous-query-callback t))
        (let* ((body (body-array-ref (world-bodies world) (shape-body-id shape)))
               (body-sim (get-body-sim world body)))
          (b2-assert (or (= (body-type body) +static-body+)
                         (/= 0 (logand (body-sim-flags fast-body-sim) +is-bullet+))))
          ;; Skip bullets. Only body flags are safe to read here: the continuous
          ;; solver writes body sim flags.
          (when (/= 0 (logand (body-flags body) +is-bullet+))
            (return-from continuous-query-callback t))
          ;; Skip filtered bodies
          (let ((fast-body (body-array-ref (world-bodies world) (body-sim-body-id fast-body-sim))))
            (unless (should-bodies-collide world fast-body body)
              (return-from continuous-query-callback t)))
          ;; Custom user filtering
          (when (or (shape-enable-custom-filtering shape) (shape-enable-custom-filtering fast-shape))
            (let ((custom-filter-fcn (world-custom-filter-fcn world)))
              (when custom-filter-fcn
                (let ((id-a (make-shape-id (1+ (shape-id shape)) (world-world-id world)
                                           (shape-generation shape)))
                      (id-b (make-shape-id (1+ (shape-id fast-shape)) (world-world-id world)
                                           (shape-generation fast-shape))))
                  (unless (funcall (the function custom-filter-fcn) id-a id-b)
                    (return-from continuous-query-callback t))))))
          (vlet* (((base v2) (%continuous-context-base context)))
            (declare (type double-float base.x base.y))
            ;; Early out on fast parallel movement over a chain shape.
            (when (= (shape-type shape) +chain-segment-shape+)
              (with-arithmetic (:f32)
                (let ((cs (shape-chain-segment shape)))
                  (vlet* (((transform xf) (wxf-to-relative (body-sim-transform body-sim) base))
                          ((p1 v2) (xf-point transform (chain-segment-point1 cs)))
                          ((p2 v2) (xf-point transform (chain-segment-point2 cs))))
                    (multiple-value-bind (ex ey length) (v2-length-and-normalize (v2- p2 p1))
                      (declare (type single-float ex ey length))
                      (when (> length (linear-slop))
                        (vlet* (((e v2) (v2 ex ey))
                                ((c1 v2) (%continuous-context-centroid1 context))
                                (separation1 (v2-cross (v2- c1 p1) e))
                                ((c2 v2) (%continuous-context-centroid2 context))
                                (separation2 (v2-cross (v2- c2 p1) e))
                                (core-distance (* +core-fraction+ (body-sim-min-extent fast-body-sim)))
                                ;; Consider if the center is over the chain segment by a convex vertex.
                                (behind (< separation1 0f0)))
                          (declare (type single-float separation1 separation2 core-distance))
                          (when behind
                            (let ((convex-tol 0.01f0))
                              (vlet* (((g1 v2) (xf-point transform (chain-segment-ghost1 cs)))
                                      ((g2 v2) (xf-point transform (chain-segment-ghost2 cs)))
                                      ((e0 v2) (v2-normalize (v2- p1 g1)))
                                      ((e2 v2) (v2-normalize (v2- g2 p2))))
                                (when (and (>= (v2-cross e0 e) convex-tol)
                                           (>= (v2-cross (v2- c1 p1) e0) 0f0))
                                  (setf behind nil))
                                (when (and (>= (v2-cross e e2) convex-tol)
                                           (>= (v2-cross (v2- c1 p2) e2) 0f0))
                                  (setf behind nil)))))
                          (when (or behind
                                    (and (< (- separation1 separation2) core-distance)
                                         (> separation2 core-distance)))
                            ;; Minimal clipping
                            (return-from continuous-query-callback t)))))))))
            (let ((input (%continuous-context-input context))
                  (output (%continuous-context-output context)))
              (make-shape-distance-proxy shape (toi-input-proxy-a input))
              (make-shape-distance-proxy fast-shape (toi-input-proxy-b input))
              (make-relative-sweep body-sim base.x base.y (toi-input-sweep-a input))
              (%solver-copy-sweep (toi-input-sweep-b input) (%continuous-context-sweep context))
              (setf (toi-input-max-fraction input) (%continuous-context-fraction context))
              (time-of-impact input output)
              (if is-sensor
                  ;; Only accept a sensor hit that is sooner than the current solid hit.
                  (when (and (<= (toi-output-fraction output) (%continuous-context-fraction context))
                             (< (%continuous-context-sensor-count context) +max-continuous-sensor-hits+))
                    (let ((index (%continuous-context-sensor-count context)))
                      ;; The hit shape is a sensor
                      (setf (aref (%continuous-context-sensor-hits context) (* 2 index)) (shape-id shape)
                            (aref (%continuous-context-sensor-hits context) (1+ (* 2 index)))
                            (shape-id fast-shape)
                            (aref (%continuous-context-sensor-fractions context) index)
                            (toi-output-fraction output))
                      (incf (%continuous-context-sensor-count context))))
                  (let ((hit-fraction (%continuous-context-fraction context))
                        (did-hit nil))
                    (declare (type single-float hit-fraction))
                    (when (and (< 0f0 (toi-output-fraction output))
                               (< (toi-output-fraction output) (%continuous-context-fraction context)))
                      (setf hit-fraction (toi-output-fraction output)
                            did-hit t))
                    (when (and (not did-hit) (= 0f0 (toi-output-fraction output))
                               (or (= (shape-type fast-shape) +polygon-shape+)
                                   (= (shape-type fast-shape) +capsule-shape+)))
                      ;; Shrink the shape.
                      (with-arithmetic (:f32)
                        (let* ((inset (* 0.5f0 (the single-float
                                                      (compute-shape-extent fast-shape
                                                                            (get-shape-centroid fast-shape)))))
                               (core-input (%continuous-context-core-input context))
                               (core-output (%continuous-context-core-output context))
                               (core-vertices (%continuous-context-points context)))
                          (declare (type single-float inset))
                          (%solver-copy-toi-input core-input input)
                          (if (= (shape-type fast-shape) +capsule-shape+)
                              (let ((capsule (shape-capsule fast-shape)))
                                (setf (v2-aref core-vertices 0) (capsule-center1 capsule)
                                      (v2-aref core-vertices 1) (capsule-center2 capsule))
                                (make-proxy core-vertices 2 (max-float (- (capsule-radius capsule) inset) 0f0)
                                            (toi-input-proxy-b core-input)))
                              (let* ((polygon (shape-polygon fast-shape))
                                     (count (polygon-count polygon)))
                                (if (<= inset (polygon-radius polygon))
                                    (make-proxy (polygon-vertices polygon) count
                                                (- (polygon-radius polygon) inset)
                                                (toi-input-proxy-b core-input))
                                    (let ((offset (- inset (polygon-radius polygon)))
                                          (normals (polygon-normals polygon))
                                          (vertices (polygon-vertices polygon)))
                                      (dotimes (i count)
                                        (vlet* (((n0 v2) (v2-aref normals (if (> i 0) (- i 1) (- count 1))))
                                                ((n1 v2) (v2-aref normals i))
                                                (scale (/ offset (+ 1f0 (v2-dot n0 n1)))))
                                          (setf (v2-aref core-vertices i)
                                                (v2-mul-sub (v2-aref vertices i) scale (v2+ n0 n1)))))
                                      (make-proxy core-vertices count 0f0 (toi-input-proxy-b core-input))))))
                          (time-of-impact core-input core-output)
                          (when (and (< 0f0 (toi-output-fraction core-output))
                                     (< (toi-output-fraction core-output)
                                        (%continuous-context-fraction context)))
                            (setf output core-output
                                  hit-fraction (toi-output-fraction core-output)
                                  did-hit t)))))
                    (when (and (not did-hit) (= 0f0 (toi-output-fraction output)))
                      ;; fallback to TOI of a small circle around the fast shape centroid
                      (with-arithmetic (:f32)
                        (vlet* (((centroid v2) (get-shape-centroid fast-shape))
                                (radius (* +core-fraction+ (the single-float (compute-shape-extent fast-shape centroid))))
                                (points (%continuous-context-points context)))
                          (setf (v2-aref points 0) centroid)
                          (make-proxy points 1 radius (toi-input-proxy-b input))
                          (time-of-impact input output)
                          (when (and (< 0f0 (toi-output-fraction output))
                                     (< (toi-output-fraction output)
                                        (%continuous-context-fraction context)))
                            (setf hit-fraction (toi-output-fraction output)
                                  did-hit t)))))
                    (when (and did-hit
                               (or (shape-enable-pre-solve-events shape)
                                   (shape-enable-pre-solve-events fast-shape))
                               (world-pre-continuous-fcn world))
                      (let ((shape-id-a (make-shape-id (1+ (shape-id shape)) (world-world-id world)
                                                       (shape-generation shape)))
                            (shape-id-b (make-shape-id (1+ (shape-id fast-shape)) (world-world-id world)
                                                       (shape-generation fast-shape))))
                        ;; TOI runs in the base frame, lift the hit point back to world for the callback
                        (vlet* (((world-point v2) (pos-offset base (toi-output-point output)))
                                ((normal v2) (toi-output-normal output)))
                          (setf did-hit
                                (and (funcall (the function (world-pre-continuous-fcn world))
                                              shape-id-a shape-id-b world-point.x world-point.y
                                              normal.x normal.y)
                                     t)))))
                    (when did-hit
                      (setf (%continuous-context-fraction context) hit-fraction))))))))))
  ;; Continue query
  t)

(defmacro %solver-update-fat-aabb ((world shape shape-id box) &body mark-moved)
  "The fat AABB update of b2SolveContinuous / b2FinalizeBodiesTask: when the
shape's fat AABB does not contain BOX (a form of four single values), set the
fat AABB to BOX grown by the shape's margin and run MARK-MOVED with FAT bound
(VLET*) to the new fat AABB."
  (let ((fat-aabbs (gensym "FAT-AABBS")) (margin (gensym "MARGIN")) (b (gensym "BOX")))
    `(let ((,fat-aabbs (aabb-array-data (world-fat-aabbs ,world))))
       (vlet* (((,b aabb) ,box))
         (unless (aabb-contains-p (aabb-aref ,fat-aabbs ,shape-id) ,b)
           (let ((,margin (shape-aabb-margin ,shape)))
             (declare (type single-float ,margin))
             (multiple-value-bind (lx ly ux uy) ,b
               (declare (type single-float lx ly ux uy))
               (vlet* (((fat aabb) (values (- lx ,margin) (- ly ,margin)
                                           (+ ux ,margin) (+ uy ,margin))))
                 (setf (aabb-aref ,fat-aabbs ,shape-id) fat)
                 ,@mark-moved))))))))

(defun solve-continuous (world body-sim-index task-context dt)
  "b2SolveContinuous: continuous collision of the fast awake body
BODY-SIM-INDEX against static shapes (and, for a bullet, kinematic and
dynamic shapes): advance it to the time of impact, update its shape AABBs
and collect its sensor hits in TASK-CONTEXT."
  (declare (type world world) (type fixnum body-sim-index) (type task-context task-context)
           (type single-float dt) #.*optimize-hot*
           ;; a full call would box the doubles of the transforms
           (inline %compute-fat-shape-aabb %compute-shape-aabb))
  (let* ((awake-set (solver-set-array-ref (world-solver-sets world) +awake-set+))
         (fast-body-sim (body-sim-array-ref (solver-set-body-sims awake-set) body-sim-index))
         ;; the worker's b2ContinuousContext, made on its first use
         (context (the %continuous-context
                       (or (task-context-continuous task-context)
                           (setf (task-context-continuous task-context)
                                 (%make-continuous-context-for-worker)))))
         (sweep (%continuous-context-sweep context))
         (shapes (world-shapes world))
         (bp (world-broad-phase world))
         (static-tree (broad-phase-tree bp +static-body+))
         (kinematic-tree (broad-phase-tree bp +kinematic-body+))
         (dynamic-tree (broad-phase-tree bp +dynamic-body+))
         (fast-body (body-array-ref (world-bodies world) (body-sim-body-id fast-body-sim)))
         (callback (the function (%continuous-context-callback context))))
    (b2-validate (/= 0 (logand (body-sim-flags fast-body-sim) +is-fast+)))
    ;; Re-center the sweep on the fast body so the TOI and the swept query stay
    ;; in float precision
    (vlet* (((base v2) (body-sim-center0 fast-body-sim)))
      (declare (type double-float base.x base.y))
      (make-relative-sweep fast-body-sim base.x base.y sweep)
      (setf (%continuous-context-world context) world
            (%continuous-context-base context) base
            (%continuous-context-fast-body-sim context) fast-body-sim
            (%continuous-context-fast-shape context) nil
            (%continuous-context-centroid1 context) (v2 0f0 0f0)
            (%continuous-context-centroid2 context) (v2 0f0 0f0)
            (%continuous-context-fraction context) 1f0
            (%continuous-context-sensor-count context) 0)
      (with-arithmetic (:f32)
        (vlet* (((xf1 xf) (make-xf (v2- (sweep-c1 sweep) (rot-rotate (sweep-q1 sweep)
                                                                     (sweep-local-center sweep)))
                                   (sweep-q1 sweep)))
                ((xf2 xf) (make-xf (v2- (sweep-c2 sweep) (rot-rotate (sweep-q2 sweep)
                                                                     (sweep-local-center sweep)))
                                   (sweep-q2 sweep)))
                (is-bullet (/= 0 (logand (body-sim-flags fast-body-sim) +is-bullet+)))
                (shape-id (body-head-shape-id fast-body)))
          (declare (type i32 shape-id))
          (loop while (/= shape-id +null-index+) do
            (let ((fast-shape (shape-array-ref shapes shape-id)))
              (setf shape-id (shape-next-shape-id fast-shape))
              (setf (%continuous-context-fast-shape context) fast-shape
                    (%continuous-context-centroid1 context) (xf-point xf1 (shape-local-centroid fast-shape))
                    (%continuous-context-centroid2 context) (xf-point xf2 (shape-local-centroid fast-shape)))
              (vlet* (((box1 aabb) (shape-aabb fast-shape))
                      ;; xf2 is in the base frame, compute the tight box near the
                      ;; origin then lift to world
                      ((box2 aabb) (offset-aabb (compute-shape-aabb fast-shape (xf-to-world xf2))
                                                 (values base.x base.y))))
                ;; Store this to avoid double computation in the case there is no impact event
                (setf (shape-aabb fast-shape) box2)
                ;; No continuous collision for sensors (but still need the updated bounds)
                (when (= (shape-sensor-index fast-shape) +null-index+)
                  (vlet* (((swept-box aabb) (aabb-union box1 box2)))
                    (dynamic-tree-overlap-aabb static-tree swept-box +default-mask-bits+ callback)
                    (when is-bullet
                      (dynamic-tree-overlap-aabb kinematic-tree swept-box +default-mask-bits+ callback)
                      (dynamic-tree-overlap-aabb dynamic-tree swept-box +default-mask-bits+ callback)))))))
          (let ((speculative-distance (speculative-distance))
                (fraction (%continuous-context-fraction context)))
            (declare (type single-float fraction))
            (if (< fraction 1f0)
                ;; Handle time of impact event
                (vlet* (((q rot) (rot-nlerp (sweep-q1 sweep) (sweep-q2 sweep) fraction))
                        ((c v2) (v2-lerp (sweep-c1 sweep) (sweep-c2 sweep) fraction))
                        ((origin v2) (v2- c (rot-rotate q (sweep-local-center sweep)))))
                  ;; Advance body, lifting the base frame result back to world
                  (setf (body-sim-transform-q fast-body-sim) q
                        (body-sim-transform-p fast-body-sim) (pos-offset base origin)
                        (body-sim-center fast-body-sim) (pos-offset base c)
                        (body-sim-rotation0 fast-body-sim) q
                        (body-sim-center0 fast-body-sim) (body-sim-center fast-body-sim))
                  ;; Writing to the body sim flags means we should not read from
                  ;; other body sim flags in this function.
                  (setf (body-sim-flags fast-body-sim)
                        (logior (body-sim-flags fast-body-sim) +had-time-of-impact+))
                  ;; Time loss means there is a lost gravity contribution. Other
                  ;; forces and torques are ignored for now.
                  (let* ((states (body-state-array-data (solver-set-body-states awake-set)))
                         (time-loss (* (- 1f0 fraction) dt)))
                    (vlet* (((v v2) (body-state-linear-velocity states body-sim-index))
                            ((dv v2) (v2-scale (* (- time-loss) (body-sim-gravity-scale fast-body-sim))
                                               (world-gravity world))))
                      (setf (body-state-linear-velocity states body-sim-index) (v2+ v dv))))
                  ;; Update body move event
                  (let ((event (body-move-event-array-ref (world-body-move-events world) body-sim-index)))
                    (setf (body-move-event-transform event) (body-sim-transform fast-body-sim)))
                  ;; Prepare AABBs for broad-phase. Even though a body is fast, it
                  ;; may not move much. So the AABB may not need enlargement.
                  (let ((shape-id (body-head-shape-id fast-body)))
                    (declare (type i32 shape-id))
                    (loop while (/= shape-id +null-index+) do
                      (let ((shape (shape-array-ref shapes shape-id)))
                        ;; Must recompute aabb at the interpolated transform
                        (vlet* (((aabb aabb) (compute-fat-shape-aabb shape (body-sim-transform fast-body-sim)
                                                                     speculative-distance)))
                          (setf (shape-aabb shape) aabb)
                          (%solver-update-fat-aabb (world shape shape-id aabb)
                            ;; Regular bodies mark the hierarchy as enlarged. Bullets
                            ;; are handled separately at a later stage.
                            (if (not is-bullet)
                                (broad-phase-mark-proxy-moved bp (shape-proxy-key shape) fat)
                                (setf (body-sim-flags fast-body-sim)
                                      (logior (body-sim-flags fast-body-sim) +enlarge-bullet-bounds+)))))
                        (setf shape-id (shape-next-shape-id shape))))))
                ;; No time of impact event
                (progn
                  ;; Advance body
                  (setf (body-sim-rotation0 fast-body-sim) (body-sim-transform-q fast-body-sim)
                        (body-sim-center0 fast-body-sim) (body-sim-center fast-body-sim))
                  ;; Prepare AABBs for broad-phase
                  (let ((shape-id (body-head-shape-id fast-body)))
                    (declare (type i32 shape-id))
                    (loop while (/= shape-id +null-index+) do
                      (let ((shape (shape-array-ref shapes shape-id)))
                        ;; shape->aabb is still valid from above. Far from the
                        ;; origin the margin can be snapped to the nearest ULP.
                        (%solver-update-fat-aabb (world shape shape-id (shape-aabb shape))
                          (if (not is-bullet)
                              (broad-phase-mark-proxy-moved bp (shape-proxy-key shape) fat)
                              (setf (body-sim-flags fast-body-sim)
                                    (logior (body-sim-flags fast-body-sim) +enlarge-bullet-bounds+))))
                        (setf shape-id (shape-next-shape-id shape)))))))))))
      ;; Push sensor hits on the task context for serial processing.
      (let ((hits (%continuous-context-sensor-hits context))
            (fractions (%continuous-context-sensor-fractions context)))
        (dotimes (i (%continuous-context-sensor-count context))
          ;; Skip any sensor hits that occurred after a solid hit
          (when (< (aref fractions i) (%continuous-context-fraction context))
            (sensor-hit-array-push (task-context-sensor-hits task-context)
                                   (values (aref hits (* 2 i)) (aref hits (1+ (* 2 i))))))))
      (setf (%continuous-context-fast-body-sim context) nil
            (%continuous-context-fast-shape context) nil))
  nil)

;;; ======================================================================
;;; Finalize

(defun log-unstable-body (body)
  "b2Log( \"unstable: %s\\n\", body->name )"
  (format *error-output* "~&unstable: ~a~%" (body-name body)))

(defun finalize-bodies-task (start-index end-index worker-index step-context)
  "b2FinalizeBodiesTask: for the awake bodies [START-INDEX, END-INDEX): apply
the deltas to the transforms, write the move events, accumulate sleep time,
mark sleepy islands, run continuous collision or queue bullets for fast
bodies, and update the shape AABBs (enlarging the broad-phase proxies)."
  (declare (type fixnum start-index end-index) (type i32 worker-index)
           (type step-context step-context) #.*optimize-hot*
           ;; a full call would box the doubles of the transforms
           (inline %compute-fat-shape-aabb))
  (let* ((world (the world (step-context-world step-context)))
         (bodies (world-bodies world))
         (shapes (world-shapes world))
         (islands (world-islands world))
         (bp (world-broad-phase world))
         (states (step-context-states step-context))
         (sims (the body-sim-array (step-context-sims step-context)))
         (enable-sleep (world-enable-sleep world))
         (enable-continuous (world-enable-continuous world))
         (time-step (step-context-dt step-context))
         (inv-time-step (step-context-inv-dt step-context))
         (world-id (world-world-id world))
         ;; The body move event array should already have the correct size
         (move-events (world-body-move-events world))
         (task-context (task-context-array-ref (world-task-contexts world) worker-index))
         (enlarged-sim-bit-set (task-context-enlarged-sim-bit-set task-context))
         (awake-island-bit-set (task-context-awake-island-bit-set task-context))
         (speculative-distance (speculative-distance)))
    (declare (type single-float time-step inv-time-step speculative-distance))
    (b2-assert (<= end-index (body-move-event-array-count move-events)))
    (with-arithmetic (:f32)
      (loop for sim-index of-type fixnum from start-index below end-index do
        (let ((sim (body-sim-array-ref sims sim-index)))
          (vlet* (((v v2) (body-state-linear-velocity states sim-index))
                  (w (body-state-angular-velocity states sim-index)))
            (declare (type single-float w))
            (when (or (not (v2-valid-p v)) (not (valid-float-p w)))
              (log-unstable-body (body-array-ref bodies (body-sim-body-id sim))))
            (b2-assert (v2-valid-p v))
            (b2-assert (valid-float-p w))
            (vlet* (((dp v2) (body-state-delta-position states sim-index))
                    ((dq rot) (body-state-delta-rotation states sim-index)))
              (setf (body-sim-center sim) (pos-offset (body-sim-center sim) dp)
                    (body-sim-transform-q sim) (rot-normalize (rot-mul dq (body-sim-transform-q sim))))
              (let* (;; Use the velocity of the farthest point on the body to account for rotation.
                     (max-velocity (+ (v2-length v) (* (abs-float w) (body-sim-max-extent sim))))
                     ;; Sleep needs to observe position correction as well as true velocity.
                     (max-delta-position (+ (v2-length dp) (* (abs-float dq.s) (body-sim-max-extent sim))))
                     ;; Position correction is not as important for sleep as true velocity.
                     (position-sleep-factor 0.5f0)
                     (sleep-velocity (max-float max-velocity (* (* position-sleep-factor inv-time-step)
                                                                max-delta-position)))
                     (body (body-array-ref bodies (body-sim-body-id sim))))
                (declare (type single-float max-velocity max-delta-position sleep-velocity))
                ;; reset state deltas
                (setf (body-state-delta-position states sim-index) (v2 0f0 0f0)
                      (body-state-delta-rotation states sim-index) (rot 1f0 0f0))
                (setf (body-sim-transform-p sim)
                      (pos-offset (body-sim-center sim)
                                  (v2-neg (rot-rotate (body-sim-transform-q sim) (body-sim-local-center sim)))))
                ;; cache miss here, however I need the shape list below
                (setf (body-body-move-index body) sim-index)
                (let ((event (body-move-event-array-ref move-events sim-index)))
                  (setf (body-move-event-transform event) (body-sim-transform sim)
                        (body-move-event-body-id event) (make-body-id (1+ (body-sim-body-id sim)) world-id
                                                                      (body-generation body))
                        (body-move-event-user-data event) (body-user-data body)
                        (body-move-event-fell-asleep event) nil))
                ;; reset applied force and torque
                (setf (body-sim-force sim) (v2 0f0 0f0)
                      (body-sim-torque sim) 0f0)
                ;; If you hit this then it means you deferred mass computation but
                ;; never called b2Body_UpdateMassFromShapes
                (b2-assert (= 0 (logand (body-flags body) +dirty-mass+)))
                ;; Clear the transient flags (fast, speed capped, had TOI). These
                ;; flags are conditionally set as part of the code below.
                (setf (body-flags body) (logandc2 (body-flags body) +body-transient-flags+)
                      (body-sim-flags sim) (logandc2 (body-sim-flags sim)
                                                     (logior +is-fast+ +body-transient-flags+)))
                ;; The body state flag knows about speed capping (used for debug draw).
                (setf (body-flags body) (logior (body-flags body)
                                                (logand (body-state-flags states sim-index)
                                                        +is-speed-capped+))
                      (body-state-flags states sim-index) (logandc2 (body-state-flags states sim-index)
                                                                    +body-transient-flags+))
                (if (or (not enable-sleep)
                        (= 0 (logand (body-flags body) +enable-sleep+))
                        (> sleep-velocity (body-sleep-threshold body)))
                    ;; Body is not sleepy
                    (let* ((safety-factor (body-safety-factor body))
                           (max-motion (max-float max-delta-position (* max-velocity time-step))))
                      (declare (type single-float safety-factor max-motion))
                      (setf (body-sleep-time body) 0f0)
                      (if (and (= (body-type body) +dynamic-body+)
                               enable-continuous
                               (> max-motion (* safety-factor (body-sim-min-extent sim))))
                          (progn
                            ;; This flag is used for debug draw and contact recycling.
                            (setf (body-sim-flags sim) (logior (body-sim-flags sim) +is-fast+))
                            ;; Store fast bullets for processing later. This is
                            ;; deterministic because the order of TOI sweeps doesn't matter.
                            (if (/= 0 (logand (body-sim-flags sim) +is-bullet+))
                                (let ((bullet-index (sb-ext:atomic-incf
                                                     (step-context-bullet-body-count step-context))))
                                  (setf (aref (step-context-bullet-bodies step-context) bullet-index)
                                        sim-index))
                                (solve-continuous world sim-index task-context (step-context-dt step-context))))
                          ;; Body is safe to advance
                          (setf (body-sim-center0 sim) (body-sim-center sim)
                                (body-sim-rotation0 sim) (body-sim-transform-q sim))))
                    ;; Body is safe to advance and is falling asleep
                    (setf (body-sim-center0 sim) (body-sim-center sim)
                          (body-sim-rotation0 sim) (body-sim-transform-q sim)
                          (body-sleep-time body) (+ (body-sleep-time body) time-step)))
                ;; Any single body in an island can keep it awake
                (let ((island (island-array-ref islands (body-island-id body))))
                  (cond ((< (body-sleep-time body) (time-to-sleep))
                         ;; keep island awake
                         (set-bit awake-island-bit-set (island-local-index island)))
                        ((> (island-constraint-remove-count island) 0)
                         ;; Body wants to sleep but its island needs splitting first.
                         ;; Track the sleepiest candidate. Break sleep time ties using
                         ;; the island id to ensure determinism.
                         (when (or (> (body-sleep-time body) (task-context-split-sleep-time task-context))
                                   (and (= (body-sleep-time body) (task-context-split-sleep-time task-context))
                                        (> (body-island-id body) (task-context-split-island-id task-context))))
                           (setf (task-context-split-island-id task-context) (body-island-id body)
                                 (task-context-split-sleep-time task-context) (body-sleep-time body))))))
                ;; Update shapes AABBs
                (vlet* (((transform xf) (body-sim-transform sim))
                        (is-fast (/= 0 (logand (body-sim-flags sim) +is-fast+)))
                        (shape-id (body-head-shape-id body)))
                  (declare (type double-float transform.px transform.py) (type i32 shape-id))
                  (loop while (/= shape-id +null-index+) do
                    (let ((shape (shape-array-ref shapes shape-id)))
                      (if is-fast
                          ;; For fast non-bullet bodies the AABB has already been
                          ;; updated in b2SolveContinuous. For fast bullet bodies the
                          ;; AABB will be updated at a later stage. Add to enlarged
                          ;; shapes regardless of AABB changes (bit set to keep the
                          ;; move array sorted).
                          (set-bit enlarged-sim-bit-set sim-index)
                          ;; Update bounds for slow bodies, including slow bullets.
                          (vlet* (((aabb aabb) (compute-fat-shape-aabb shape transform speculative-distance)))
                            (setf (shape-aabb shape) aabb)
                            (%solver-update-fat-aabb (world shape shape-id aabb)
                              ;; Mark the hierarchy as enlarged.
                              (broad-phase-mark-proxy-moved bp (shape-proxy-key shape) fat)
                              (set-bit enlarged-sim-bit-set sim-index))))
                      (setf shape-id (shape-next-shape-id shape))))))))))))
  nil)

;;; ======================================================================
;;; Solver blocks and stages

(declaim (inline compute-block-count))
(defun compute-block-count (item-count min-size max-block-count)
  "b2ComputeBlockCount: the b2BlockDim as two values, block size and block count."
  (declare (type fixnum item-count min-size max-block-count))
  (if (= item-count 0)
      (values 0 0)
      (let* ((size (if (<= item-count (* min-size max-block-count))
                       min-size
                       (floor (+ item-count max-block-count -1) max-block-count)))
             (count (floor (+ item-count size -1) size)))
        (b2-assert (>= count 1))
        (b2-assert (>= (* size count) item-count))
        (values size count))))

(defun init-blocks (blocks start dim-size dim-count item-count block-type color-index)
  "b2InitBlocks: initialize DIM-COUNT blocks from index START of the
solver-block-array BLOCKS for ITEM-COUNT items, sync indices zeroed."
  (declare (type solver-block-array blocks) (type fixnum start dim-size dim-count item-count)
           (type u8 block-type color-index))
  (when (= dim-count 0)
    (return-from init-blocks nil))
  (b2-assert (>= item-count dim-count))
  ;; Simulation too big
  (b2-assert (<= dim-size #xffff))
  (dotimes (i dim-count)
    (let ((b (solver-block-array-ref blocks (+ start i))))
      (setf (solver-block-start-index b) (* i dim-size)
            (solver-block-count b) dim-size
            (solver-block-block-type b) block-type
            (solver-block-color-index b) color-index
            (solver-block-sync-index b) 0)))
  ;; The last block may not be full
  (let ((last (solver-block-array-ref blocks (+ start dim-count -1))))
    (setf (solver-block-count last) (- item-count (* (- dim-count 1) dim-size)))
    (b2-validate (<= (solver-block-count last) dim-size)))
  nil)

(defun init-stage (stages stage-index type blocks block-start block-count color-index)
  "b2InitStage: initialize stage STAGE-INDEX of the solver-stage-array STAGES;
returns the next stage index."
  (declare (type solver-stage-array stages) (type fixnum stage-index block-start block-count)
           (type (integer 0 8) type) (type u8 color-index))
  (let ((stage (solver-stage-array-ref stages stage-index)))
    (setf (solver-stage-type stage) type
          (solver-stage-blocks stage) blocks
          (solver-stage-block-start stage) block-start
          (solver-stage-block-count stage) block-count
          (solver-stage-color-index stage) color-index
          (solver-stage-completion-count stage) 0))
  (1+ stage-index))

(defun init-color-stages (stages stage-index type iterations active-color-count blocks
                          color-block-starts color-block-counts active-color-indices)
  "b2InitColorStages: one stage per active color for each iteration, all
iterations of a color sharing its blocks; returns the next stage index."
  (declare (type solver-stage-array stages) (type fixnum stage-index iterations active-color-count)
           (type (simple-array fixnum (*)) color-block-starts color-block-counts active-color-indices))
  (dotimes (j iterations)
    (dotimes (i active-color-count)
      (setf stage-index (init-stage stages stage-index type blocks (aref color-block-starts i)
                                    (aref color-block-counts i) (aref active-color-indices i)))))
  stage-index)

(defun execute-block (stage context block worker-index)
  "b2ExecuteBlock: run BLOCK of STAGE."
  (declare (type solver-stage stage) (type step-context context) (type solver-block block)
           (type fixnum worker-index))
  (let ((block-type (solver-block-block-type block)))
    (case (solver-stage-type stage)
      (#.+stage-prepare-joints+ (prepare-joints-task block context))
      (#.+stage-prepare-contacts+ (prepare-contacts-wide block context))
      (#.+stage-integrate-velocities+ (integrate-velocities-task block context))
      (#.+stage-warm-start+
       (cond ((= block-type +graph-contact-block+) (warm-start-contacts-wide block context))
             ((= block-type +graph-joint-block+) (warm-start-joints-task block context))))
      (#.+stage-solve+
       (cond ((= block-type +graph-contact-block+) (push-contacts-wide block context))
             ((= block-type +graph-joint-block+) (solve-joints-task block context t worker-index))))
      (#.+stage-integrate-positions+ (integrate-positions-task block context))
      (#.+stage-relax+
       (cond ((= block-type +graph-contact-block+) (solve-contacts-wide block context))
             ((= block-type +graph-joint-block+) (solve-joints-task block context nil worker-index))))
      (#.+stage-restitution+
       (when (= block-type +graph-contact-block+)
         (apply-restitution-wide block context)))
      (#.+stage-store-impulses+ (store-impulses-wide block context worker-index))))
  nil)

(declaim (inline get-worker-start-index))
(defun get-worker-start-index (worker-index block-count worker-count)
  "GetWorkerStartIndex: stagger the worker start indices so they avoid
touching the same solver blocks."
  (declare (type fixnum worker-index block-count worker-count))
  (if (<= block-count worker-count)
      (if (< worker-index block-count) worker-index +null-index+)
      (let* ((blocks-per-worker (floor block-count worker-count))
             (remainder (- block-count (* blocks-per-worker worker-count))))
        (+ (* blocks-per-worker worker-index) (min remainder worker-index)))))

(defun execute-stage (stage context previous-sync-index sync-index worker-index orchestrator-index)
  "b2ExecuteStage: claim and run the blocks of STAGE whose sync index is
PREVIOUS-SYNC-INDEX, starting at the worker's home index and sweeping the ring."
  (declare (type solver-stage stage) (type step-context context)
           (type fixnum previous-sync-index sync-index worker-index orchestrator-index))
  (let* ((completed-count 0)
         (blocks (the solver-block-array (solver-stage-blocks stage)))
         (block-start (solver-stage-block-start stage))
         (block-count (solver-stage-block-count stage))
         (start-index (get-worker-start-index worker-index block-count
                                              (step-context-worker-count context))))
    (declare (type fixnum completed-count start-index))
    (when (= start-index +null-index+)
      (when (/= worker-index orchestrator-index)
        (return-from execute-stage nil))
      (setf start-index 0))
    (b2-assert (and (<= 0 start-index) (< start-index block-count)))
    (let ((block-index start-index))
      (declare (type fixnum block-index))
      (dotimes (i block-count)
        (let ((block (solver-block-array-ref blocks (+ block-start block-index))))
          ;; Read before attempting the CAS.
          (when (and (= (solver-block-sync-index block) previous-sync-index)
                     (= previous-sync-index
                        (sb-ext:compare-and-swap (solver-block-sync-index block) previous-sync-index
                                          sync-index)))
            (b2-assert (or (/= (solver-stage-type stage) +stage-prepare-contacts+) (< sync-index 2)))
            (b2-assert (< completed-count block-count))
            (execute-block stage context block worker-index)
            (incf completed-count)))
        (incf block-index)
        (when (>= block-index block-count)
          (setf block-index 0))))
    (sb-ext:atomic-incf (solver-stage-completion-count stage) completed-count))
  nil)

(defun execute-main-stage (stage context sync-bits orchestrator-index)
  "b2ExecuteMainStage: run STAGE on the orchestrator."
  (declare (type solver-stage stage) (type step-context context) (type (unsigned-byte 32) sync-bits)
           (type fixnum orchestrator-index))
  (let ((block-count (solver-stage-block-count stage)))
    (cond ((= block-count 0))
          ((= block-count 1)
           (execute-block stage context
                          (solver-block-array-ref (solver-stage-blocks stage) (solver-stage-block-start stage))
                          orchestrator-index))
          (t
           ;; publish the stage after everything the orchestrator wrote before it
           (sb-thread:barrier (:write))
           (setf (step-context-atomic-sync-bits context) sync-bits)
           (let* ((sync-index (logand (ash sync-bits -16) #xffff))
                  (previous-sync-index (- sync-index 1)))
             (b2-assert (> sync-index 0))
             (execute-stage stage context previous-sync-index sync-index orchestrator-index
                            orchestrator-index)
             ;; Spin waiting for thieves to finish
             (loop until (= (solver-stage-completion-count stage) block-count)
                   do (sb-ext:spin-loop-hint))
             (setf (solver-stage-completion-count stage) 0)))))
  nil)

(defun solver-task (context worker-index)
  "b2SolverTask: the first worker to arrive claims the orchestrator role and
runs every solver stage in order (with one worker it is the only one). Other
workers execute the stages announced through the sync bits until the sentinel."
  (declare (type step-context context) (type fixnum worker-index))
  (let* ((world (the world (step-context-world context)))
         (scratch (%solver-scratch world))
         (active-color-count (step-context-active-color-count context))
         (stages (step-context-stages context)))
    (declare (type fixnum active-color-count))
    (when (= 0 (sb-ext:compare-and-swap (%solver-scratch-orchestrator-claimed scratch) 0 1))
      (setf (%solver-scratch-orchestrator-index scratch) worker-index)
      ;; Stages are re-used by loops. The sync indices grow monotonically for
      ;; the body/graph/constraint groupings because they share solver blocks.
      (let ((orchestrator worker-index)
            (body-sync-index 1)
            (stage-index 0)
            (joint-sync-index 1)
            (contact-sync-index 1)
            (graph-sync-index 1)
            (sub-step-count (step-context-sub-step-count context)))
        (declare (type fixnum body-sync-index stage-index joint-sync-index contact-sync-index
                       graph-sync-index sub-step-count))
        (macrolet ((main-stage (index sync-index type)
                     `(progn
                        (b2-assert (= (solver-stage-type (solver-stage-array-ref stages ,index)) ,type))
                        (execute-main-stage (solver-stage-array-ref stages ,index) context
                                            (logior (ash ,sync-index 16) ,index) orchestrator))))
          ;; Prepare joint constraints
          (main-stage stage-index joint-sync-index +stage-prepare-joints+)
          (incf stage-index)
          (incf joint-sync-index)
          ;; Prepare contact constraints
          (main-stage stage-index contact-sync-index +stage-prepare-contacts+)
          (incf stage-index)
          (incf contact-sync-index)
          ;; Single-threaded overflow work. These constraints don't fit in the graph coloring.
          (prepare-joints-overflow context)
          (prepare-contacts-overflow context)
          (dotimes (sub-step-index sub-step-count)
            ;; stage index restarted each iteration; the sync bits still increase
            ;; monotonically because the upper bits increase each iteration
            (let ((iteration-stage-index stage-index))
              (declare (type fixnum iteration-stage-index))
              ;; Integrate velocities
              (main-stage iteration-stage-index body-sync-index +stage-integrate-velocities+)
              (incf iteration-stage-index)
              (incf body-sync-index)
              ;; Warm start constraints
              (warm-start-joints-overflow context)
              (warm-start-contacts-overflow context)
              (dotimes (color-index active-color-count)
                (main-stage iteration-stage-index graph-sync-index +stage-warm-start+)
                (incf iteration-stage-index))
              (incf graph-sync-index)
              ;; Solve constraints
              (dotimes (j +solver-iterations+)
                ;; Overflow constraints have lower priority. Typically these are dynamic-vs-dynamic.
                (solve-joints-overflow context t)
                (push-contacts-overflow context)
                (dotimes (color-index active-color-count)
                  (main-stage iteration-stage-index graph-sync-index +stage-solve+)
                  (incf iteration-stage-index))
                (incf graph-sync-index))
              ;; Integrate positions
              (main-stage iteration-stage-index body-sync-index +stage-integrate-positions+)
              (incf iteration-stage-index)
              (incf body-sync-index)
              ;; Relax constraints
              (dotimes (j +solver-relax-iterations+)
                (solve-joints-overflow context nil)
                (solve-contacts-overflow context)
                (dotimes (color-index active-color-count)
                  (main-stage iteration-stage-index graph-sync-index +stage-relax+)
                  (incf iteration-stage-index))
                (incf graph-sync-index))))
          ;; Advance the stage according to the sub-stepping tasks just completed:
          ;; integrate velocities / warm start / solve / integrate positions / relax
          (incf stage-index (+ 1 active-color-count (* +solver-iterations+ active-color-count) 1
                               (* +solver-relax-iterations+ active-color-count)))
          (let ((restitution-iterations (world-restitution-iterations world)))
            (when (and (> restitution-iterations 0) (/= 0 (step-context-any-restitution context)))
              (dotimes (j restitution-iterations)
                (apply-restitution-overflow context)
                (let ((iteration-stage-index stage-index))
                  (declare (type fixnum iteration-stage-index))
                  (dotimes (color-index active-color-count)
                    (main-stage iteration-stage-index graph-sync-index +stage-restitution+)
                    (incf iteration-stage-index)))
                (incf graph-sync-index))))
          (incf stage-index active-color-count)
          ;; Store impulses
          (store-impulses-overflow context)
          (main-stage stage-index contact-sync-index +stage-store-impulses+)
          ;; Signal workers to finish
          (sb-thread:barrier (:write))
          (setf (step-context-atomic-sync-bits context) #xffffffff)
          (b2-assert (= (+ stage-index 1) (step-context-stage-count context)))))
      (return-from solver-task nil))
    ;; Worker: spin until the orchestrator changes the sync bits, execute the
    ;; announced stage, until the sentinel. (A worker that starts after the
    ;; orchestrator finished sees the sentinel at once.)
    (let ((last-sync-bits 0))
      (declare (type (unsigned-byte 32) last-sync-bits))
      (loop
        (let ((sync-bits 0) (spin-count 0))
          (declare (type (unsigned-byte 32) sync-bits) (type fixnum spin-count))
          (loop while (= (setf sync-bits (step-context-atomic-sync-bits context)) last-sync-bits)
                do (if (> spin-count 5)
                       (progn (sb-thread:thread-yield)
                              (setf spin-count 0))
                       (progn (sb-ext:spin-loop-hint)
                              (sb-ext:spin-loop-hint)
                              (incf spin-count))))
          (when (= sync-bits #xffffffff)
            ;; sentinel hit
            (return))
          (let* ((stage-index (logand sync-bits #xffff))
                 (sync-index (logand (ash sync-bits -16) #xffff))
                 (previous-sync-index (- sync-index 1)))
            (b2-assert (< stage-index (step-context-stage-count context)))
            (b2-assert (> sync-index 0))
            (execute-stage (solver-stage-array-ref stages stage-index) context previous-sync-index
                           sync-index worker-index (%solver-scratch-orchestrator-index scratch)))
          (setf last-sync-bits sync-bits)))))
  nil)

(defun bullet-body-task (start-index end-index worker-index step-context)
  "b2BulletBodyTask: continuous collision of the bullets [START-INDEX, END-INDEX)."
  (declare (type fixnum start-index end-index) (type i32 worker-index)
           (type step-context step-context) #.*optimize-hot*)
  (let* ((world (the world (step-context-world step-context)))
         (task-context (task-context-array-ref (world-task-contexts world) worker-index))
         (bullet-bodies (step-context-bullet-bodies step-context)))
    (b2-assert (<= start-index end-index))
    (loop for i of-type fixnum from start-index below end-index
          do (solve-continuous world (aref bullet-bodies i) task-context (step-context-dt step-context))))
  nil)

;;; ======================================================================
;;; The step

(defun begin-solve (world step-context)
  "b2BeginSolve: solve with graph coloring. Builds the solver stages and
blocks, slices the wide constraint arrays by color and adds the island split
task and the solver tasks to the current batch. Returns NIL (and does nothing
else) when no body is awake."
  (declare (type world world) (type step-context step-context))
  (let ((simd-shift (if (= (world-simd-width world) 8) 3 2))
        (lanes (world-simd-width world)))
    ;; Only count steps that advance the simulation
    (setf (world-step-index world) (ldb (byte 64 0) (1+ (world-step-index world))))
    ;; Are there any awake bodies?
    (let* ((awake-set (solver-set-array-ref (world-solver-sets world) +awake-set+))
           (awake-body-count (body-sim-array-count (solver-set-body-sims awake-set))))
      (when (= awake-body-count 0)
        (return-from begin-solve nil))
      (setf (step-context-awake-body-count step-context) awake-body-count)
      (let* ((scratch (%solver-scratch world))
             (graph (world-constraint-graph world))
             (worker-count (world-worker-count world))
             ;; Target 4 blocks per worker to allow work stealing
             (max-block-count (* 4 worker-count))
             ;; Body blocks are for parallel iteration over bodies directly
             ;; (integration, update transforms)
             (min-bodies-per-block 32)
             (min-contacts-per-block 4)
             (min-joints-per-block 4)
             (active-color-indices (make-array +graph-color-count+ :element-type 'fixnum
                                                                   :initial-element 0))
             (color-contact-counts (make-array +graph-color-count+ :element-type 'fixnum
                                                                   :initial-element 0))
             (color-joint-counts (make-array +graph-color-count+ :element-type 'fixnum
                                                                 :initial-element 0))
             (graph-contact-sizes (make-array +graph-color-count+ :element-type 'fixnum
                                                                  :initial-element 0))
             (graph-contact-counts (make-array +graph-color-count+ :element-type 'fixnum
                                                                   :initial-element 0))
             (graph-joint-sizes (make-array +graph-color-count+ :element-type 'fixnum
                                                                :initial-element 0))
             (graph-joint-counts (make-array +graph-color-count+ :element-type 'fixnum
                                                                 :initial-element 0))
             (graph-color-block-starts (make-array +graph-color-count+ :element-type 'fixnum
                                                                       :initial-element 0))
             (graph-block-counts (make-array +graph-color-count+ :element-type 'fixnum
                                                                 :initial-element 0))
             (graph-block-count 0)
             (wide-contact-count 0)
             (joint-count 0)
             (active-color-count 0))
        (declare (dynamic-extent active-color-indices color-contact-counts color-joint-counts
                                 graph-contact-sizes graph-contact-counts graph-joint-sizes
                                 graph-joint-counts graph-color-block-starts graph-block-counts)
                 (type fixnum graph-block-count wide-contact-count joint-count active-color-count))
        ;; Prepare buffers for bullets
        (setf (step-context-bullet-body-count step-context) 0)
        (when (< (length (step-context-bullet-bodies step-context)) awake-body-count)
          (setf (step-context-bullet-bodies step-context)
                (make-array (max awake-body-count (* 2 (length (step-context-bullet-bodies step-context))))
                            :element-type 'i32 :initial-element 0)))
        (setf (step-context-sims step-context) (solver-set-body-sims awake-set)
              (step-context-states step-context) (body-state-array-data
                                                  (solver-set-body-states awake-set)))
        ;; prepare for move events
        (body-move-event-array-resize (world-body-move-events world) awake-body-count)
        (multiple-value-bind (body-size body-count)
            (compute-block-count awake-body-count min-bodies-per-block max-block-count)
          ;; Configure blocks for tasks parallel-for each active graph color.
          ;; The blocks are a mix of wide contact blocks and joint blocks.
          (let ((c 0))
            (declare (type fixnum c))
            (dotimes (i (- +graph-color-count+ 1))
              (let* ((color (graph-color graph i))
                     (color-contact-count (contact-sim-array-count (graph-color-contact-sims color)))
                     (color-joint-count (joint-sim-array-count (graph-color-joint-sims color))))
                (unless (= (+ color-contact-count color-joint-count) 0)
                  (setf (aref active-color-indices c) i)
                  ;; Ceiling for wide constraint count
                  (let ((color-contact-count-w (if (> color-contact-count 0)
                                                   (+ (ash (- color-contact-count 1) (- simd-shift)) 1)
                                                   0)))
                    (incf wide-contact-count color-contact-count-w)
                    (setf (aref color-contact-counts c) color-contact-count-w
                          (aref color-joint-counts c) color-joint-count)
                    (incf joint-count color-joint-count)
                    ;; Graph solver block dimensions
                    (multiple-value-bind (size count)
                        (compute-block-count color-contact-count-w min-contacts-per-block max-block-count)
                      (setf (aref graph-contact-sizes c) size (aref graph-contact-counts c) count))
                    (multiple-value-bind (size count)
                        (compute-block-count color-joint-count min-joints-per-block max-block-count)
                      (setf (aref graph-joint-sizes c) size (aref graph-joint-counts c) count))
                    (incf graph-block-count (+ (aref graph-contact-counts c) (aref graph-joint-counts c))))
                  (incf c))))
            (setf active-color-count c))
          ;; Prepare and store run as one flat parallel-for over the entire wide
          ;; constraint range, partitioned into uniformly sized blocks.
          (multiple-value-bind (contact-prepare-size contact-prepare-count)
              (compute-block-count wide-contact-count min-contacts-per-block max-block-count)
            (multiple-value-bind (joint-prepare-size joint-prepare-count)
                (compute-block-count joint-count min-joints-per-block max-block-count)
              (ensure-wide-contact-capacity step-context wide-contact-count lanes)
              (let* ((overflow (graph-color graph +overflow-index+))
                     (overflow-count (contact-sim-array-count (graph-color-contact-sims overflow)))
                     (overflow-contacts (step-context-overflow-contacts step-context))
                     (contact-prepare-spans (step-context-contact-prepare-spans step-context))
                     (joint-prepare-spans (step-context-joint-prepare-spans step-context))
                     (floats (step-context-wide-contact-constraints step-context))
                     (indices (step-context-wide-contact-indices step-context)))
                (contact-constraint-array-resize overflow-contacts overflow-count)
                (setf (graph-color-overflow-constraints overflow) overflow-contacts)
                ;; Distribute transient constraints to each graph color and prepare spans
                (let ((wide-base 0) (joint-base 0))
                  (declare (type fixnum wide-base joint-base))
                  (dotimes (i active-color-count)
                    (let* ((color (graph-color graph (aref active-color-indices i)))
                           (color-contact-count (contact-sim-array-count (graph-color-contact-sims color)))
                           (span (svref contact-prepare-spans i)))
                      (setf (contact-span-start span) wide-base
                            (contact-span-count span) color-contact-count
                            (contact-span-contacts span) (graph-color-contact-sims color))
                      (if (= color-contact-count 0)
                          (setf (graph-color-wide-constraint-start color) +null-index+
                                (graph-color-wide-constraint-count color) 0)
                          (let ((color-contact-count-w (+ (ash (- color-contact-count 1) (- simd-shift)) 1)))
                            (setf (graph-color-wide-constraint-start color) wide-base
                                  (graph-color-wide-constraint-count color) color-contact-count-w)
                            ;; Zero remainder lanes in the tail wide slot so prepare
                            ;; workers don't need to initialize them.
                            (when (/= 0 (logand color-contact-count (- lanes 1)))
                              (clear-wide-contact-block floats indices
                                                        (+ wide-base color-contact-count-w -1) lanes))
                            (incf wide-base color-contact-count-w)))
                      (let ((joint-span (svref joint-prepare-spans i))
                            (joint-sims (graph-color-joint-sims color)))
                        (setf (joint-span-start joint-span) joint-base
                              (joint-span-count joint-span) (joint-sim-array-count joint-sims)
                              (joint-span-joints joint-span) joint-sims)
                        (incf joint-base (joint-sim-array-count joint-sims)))))
                  ;; Sentinel
                  (let ((span (svref contact-prepare-spans active-color-count)))
                    (setf (contact-span-start span) wide-contact-count
                          (contact-span-count span) 0
                          (contact-span-contacts span) nil))
                  (b2-assert (= wide-base wide-contact-count))
                  (let ((span (svref joint-prepare-spans active-color-count)))
                    (setf (joint-span-start span) joint-count
                          (joint-span-count span) 0
                          (joint-span-joints span) nil))
                  (b2-assert (= joint-base joint-count)))
                (let* ((stage-count (+ 1                ; prepare joints
                                       1                ; prepare contacts
                                       1                ; integrate velocities
                                       active-color-count ; warm start
                                       (* +solver-iterations+ active-color-count) ; solve
                                       1                ; integrate positions
                                       (* +solver-relax-iterations+ active-color-count) ; relax
                                       active-color-count ; restitution
                                       1))              ; store impulses
                       (stages (step-context-stages step-context))
                       (body-blocks (step-context-body-blocks step-context))
                       (contact-blocks (step-context-contact-blocks step-context))
                       (joint-blocks (step-context-joint-blocks step-context))
                       (graph-blocks (step-context-graph-blocks step-context)))
                  (solver-stage-array-resize stages stage-count)
                  (solver-block-array-resize body-blocks body-count)
                  (solver-block-array-resize contact-blocks contact-prepare-count)
                  (solver-block-array-resize joint-blocks joint-prepare-count)
                  (solver-block-array-resize graph-blocks graph-block-count)
                  ;; Prepare body blocks
                  (init-blocks body-blocks 0 body-size body-count awake-body-count +body-block+ 255)
                  ;; Prepare blocks as a single flat parallel-for over the whole constraint range.
                  (init-blocks contact-blocks 0 contact-prepare-size contact-prepare-count
                               wide-contact-count +contact-block+ 255)
                  (init-blocks joint-blocks 0 joint-prepare-size joint-prepare-count joint-count
                               +joint-block+ 255)
                  ;; Prepare graph work blocks. Each color gets joint blocks followed by contact blocks.
                  (let ((base-graph-block 0))
                    (declare (type fixnum base-graph-block))
                    (dotimes (i active-color-count)
                      (setf (aref graph-color-block-starts i) base-graph-block)
                      (let ((color-index (aref active-color-indices i)))
                        (init-blocks graph-blocks base-graph-block (aref graph-joint-sizes i)
                                     (aref graph-joint-counts i) (aref color-joint-counts i)
                                     +graph-joint-block+ color-index)
                        (incf base-graph-block (aref graph-joint-counts i))
                        (init-blocks graph-blocks base-graph-block (aref graph-contact-sizes i)
                                     (aref graph-contact-counts i) (aref color-contact-counts i)
                                     +graph-contact-block+ color-index)
                        (incf base-graph-block (aref graph-contact-counts i))
                        (setf (aref graph-block-counts i) (+ (aref graph-joint-counts i)
                                                             (aref graph-contact-counts i)))))
                    (b2-assert (= base-graph-block graph-block-count)))
                  (let ((stage 0))
                    (declare (type fixnum stage))
                    (setf stage (init-stage stages stage +stage-prepare-joints+ joint-blocks 0
                                            joint-prepare-count 255)
                          stage (init-stage stages stage +stage-prepare-contacts+ contact-blocks 0
                                            contact-prepare-count 255)
                          stage (init-stage stages stage +stage-integrate-velocities+ body-blocks 0
                                            body-count 255)
                          stage (init-color-stages stages stage +stage-warm-start+ 1 active-color-count
                                                   graph-blocks graph-color-block-starts graph-block-counts
                                                   active-color-indices)
                          stage (init-color-stages stages stage +stage-solve+ +solver-iterations+
                                                   active-color-count graph-blocks graph-color-block-starts
                                                   graph-block-counts active-color-indices)
                          stage (init-stage stages stage +stage-integrate-positions+ body-blocks 0
                                            body-count 255)
                          stage (init-color-stages stages stage +stage-relax+ +solver-relax-iterations+
                                                   active-color-count graph-blocks graph-color-block-starts
                                                   graph-block-counts active-color-indices)
                          stage (init-color-stages stages stage +stage-restitution+ 1 active-color-count
                                                   graph-blocks graph-color-block-starts graph-block-counts
                                                   active-color-indices)
                          stage (init-stage stages stage +stage-store-impulses+ contact-blocks 0
                                            contact-prepare-count 255))
                    (b2-assert (= stage stage-count)))
                  (b2-assert (<= worker-count +max-workers+))
                  (setf (step-context-graph step-context) graph
                        (step-context-active-color-count step-context) active-color-count
                        (step-context-worker-count step-context) worker-count
                        (step-context-stage-count step-context) stage-count
                        (step-context-wide-contact-count step-context) wide-contact-count
                        (step-context-joint-count step-context) joint-count
                        (%solver-scratch-orchestrator-index scratch) +null-index+
                        (step-context-atomic-sync-bits step-context) 0
                        (%solver-scratch-orchestrator-claimed scratch) 0))))))
        (let ((joint-id-capacity (get-id-capacity (world-joint-id-pool world)))
              (contact-id-capacity (get-id-capacity (world-contact-id-pool world))))
          (dotimes (i worker-count)
            (let ((task-context (task-context-array-ref (world-task-contexts world) i)))
              (set-bit-count-and-clear (task-context-joint-state-bit-set task-context) joint-id-capacity)
              (set-bit-count-and-clear (task-context-hit-event-bit-set task-context) contact-id-capacity)
              (setf (task-context-has-hit-events task-context) nil))))
        ;; Split an awake island. This modifies the world island array and solver
        ;; set and the island indices on bodies, contacts, and joints. It cannot
        ;; run in parallel with FinalizeBodies.
        (when (/= (world-split-island-id world) +null-index+)
          (add-task step-context :island-split (%solver-scratch-split-island-fcn scratch)))
        (dotimes (i worker-count)
          (add-task step-context :solver (svref (%solver-scratch-solver-fcns scratch) i))))))
  t)

(defun begin-finalize (world step-context)
  "b2BeginFinalize: prepare the per-worker bit sets and stage the body
finalization over the awake bodies."
  (declare (type world world) (type step-context step-context))
  (setf (world-split-island-id world) +null-index+)
  (let* ((awake-set (solver-set-array-ref (world-solver-sets world) +awake-set+))
         (awake-body-count (step-context-awake-body-count step-context))
         ;; Prepare contact, enlarged body, and island bit sets used in body finalization.
         (awake-island-count (int-array-count (solver-set-island-sims awake-set))))
    (b2-assert (= awake-body-count (body-sim-array-count (solver-set-body-sims awake-set))))
    (dotimes (i (world-worker-count world))
      (let ((task-context (task-context-array-ref (world-task-contexts world) i)))
        (setf (sensor-hit-array-count (task-context-sensor-hits task-context)) 0)
        (set-bit-count-and-clear (task-context-enlarged-sim-bit-set task-context) awake-body-count)
        (set-bit-count-and-clear (task-context-awake-island-bit-set task-context) awake-island-count)
        (setf (task-context-split-island-id task-context) +null-index+
              (task-context-split-sleep-time task-context) 0f0)))
    (validate-no-enlarged (world-broad-phase world))
    ;; Finalize bodies. Must happen after the constraint solver and after island splitting.
    (stage-parallel-for world :finalize (%solver-scratch-finalize-callback (%solver-scratch world))
                        awake-body-count 64))
  nil)

(defun begin-bullets (world step-context)
  "b2BeginBullets: report joint and hit events, refit the kinematic and
dynamic trees and stage the continuous collision of the fast bullets."
  (declare (type world world) (type step-context step-context))
  ;; The arena allocations of the solve stay in the step context (DATA-MODEL 4.18).
  ;; Report joint events
  (let ((joint-state-bit-set (task-context-joint-state-bit-set
                              (task-context-array-ref (world-task-contexts world) 0))))
    ;; Gather bits for all joints that have force/torque events
    (loop for i from 1 below (world-worker-count world)
          do (in-place-union joint-state-bit-set
                             (task-context-joint-state-bit-set
                              (task-context-array-ref (world-task-contexts world) i))))
    (let ((joints (world-joints world))
          (world-index0 (world-world-id world))
          (events (world-joint-events world)))
      (do-set-bits (joint-id joint-state-bit-set)
        (b2-assert (< joint-id (joint-array-capacity joints)))
        (let ((joint (joint-array-ref joints joint-id)))
          (b2-assert (= (joint-set-index joint) +awake-set+))
          (let ((event (joint-event-array-emplace events)))
            (setf (joint-event-joint-id event) (make-joint-id (1+ joint-id) world-index0
                                                              (joint-generation joint))
                  (joint-event-user-data event) (joint-user-data joint)))))))
  ;; Report hit events
  (b2-assert (= 0 (contact-hit-event-array-count (world-contact-hit-events world))))
  ;; Fast path: skip if no worker flagged any hit-event candidates during impulse storing.
  (let ((any-hit-events nil))
    (dotimes (i (world-worker-count world))
      (when (task-context-has-hit-events (task-context-array-ref (world-task-contexts world) i))
        (setf any-hit-events t)
        (return)))
    (when any-hit-events
      ;; Union per-worker bits into worker 0's bit set.
      (let ((hit-event-bit-set (task-context-hit-event-bit-set
                                (task-context-array-ref (world-task-contexts world) 0))))
        (loop for i from 1 below (world-worker-count world)
              do (let ((tc (task-context-array-ref (world-task-contexts world) i)))
                   (when (task-context-has-hit-events tc)
                     (in-place-union hit-event-bit-set (task-context-hit-event-bit-set tc)))))
        (let ((threshold (world-hit-event-threshold world))
              (graph (world-constraint-graph world))
              (contacts (world-contacts world))
              (shapes (world-shapes world))
              (world-id (world-world-id world))
              (events (world-contact-hit-events world)))
          (declare (type single-float threshold))
          (do-set-bits (contact-id hit-event-bit-set)
            (let ((contact (contact-array-ref contacts contact-id)))
              (b2-assert (and (= (contact-set-index contact) +awake-set+)
                              (/= (contact-color-index contact) +null-index+)))
              (let* ((color (graph-color graph (contact-color-index contact)))
                     (contact-sim (contact-sim-array-ref (graph-color-contact-sims color)
                                                         (contact-local-index contact)))
                     (manifold (contact-sim-manifold contact-sim))
                     (approach-speed-max threshold)
                     (best-point nil))
                (declare (type single-float approach-speed-max))
                (dotimes (p (manifold-point-count manifold))
                  (let* ((mp (if (= p 0) (manifold-point1 manifold) (manifold-point2 manifold)))
                         (approach-speed (- (manifold-point-normal-velocity mp))))
                    ;; Need to check total impulse because the point may be
                    ;; speculative and not colliding
                    (when (and (> approach-speed approach-speed-max)
                               (> (manifold-point-total-normal-impulse mp) 0f0))
                      (setf approach-speed-max approach-speed
                            best-point mp))))
                (b2-validate best-point)
                (when best-point
                  (let* ((shape-a (shape-array-ref shapes (contact-sim-shape-id-a contact-sim)))
                         (shape-b (shape-array-ref shapes (contact-sim-shape-id-b contact-sim)))
                         ;; World contact point reconstructed from a body center of
                         ;; mass and the matching anchor. Prefer a static body: it
                         ;; has not moved.
                         (body-a (body-array-ref (world-bodies world) (shape-body-id shape-a)))
                         (body-b (body-array-ref (world-bodies world) (shape-body-id shape-b)))
                         (event (contact-hit-event-array-emplace events)))
                    (setf (contact-hit-event-approach-speed event) approach-speed-max
                          (contact-hit-event-normal event) (manifold-normal manifold))
                    (if (and (/= (body-type body-a) +static-body+) (= (body-type body-b) +static-body+))
                        (setf (contact-hit-event-point event)
                              (pos-offset (body-sim-center (get-body-sim world body-b))
                                          (manifold-point-anchor-b best-point)))
                        (setf (contact-hit-event-point event)
                              (pos-offset (body-sim-center (get-body-sim world body-a))
                                          (manifold-point-anchor-a best-point))))
                    (setf (contact-hit-event-shape-id-a event)
                          (make-shape-id (1+ (shape-id shape-a)) world-id (shape-generation shape-a))
                          (contact-hit-event-shape-id-b event)
                          (make-shape-id (1+ (shape-id shape-b)) world-id (shape-generation shape-b))
                          (contact-hit-event-contact-id event)
                          (make-contact-id (1+ (contact-contact-id contact)) world-id
                                           (contact-generation contact))))))))))))
  ;; Refit BVH
  (let ((bp (world-broad-phase world)))
    (dynamic-tree-refit (broad-phase-tree bp +kinematic-body+))
    (dynamic-tree-refit (broad-phase-tree bp +dynamic-body+))
    #+loom-box2d-debug (validate-broadphase bp))
  ;; Bullets are processed after the broad-phase refit so they can query the
  ;; final non-bullet world.
  (let ((bullet-body-count (step-context-bullet-body-count step-context)))
    (when (> bullet-body-count 0)
      ;; Fast bullet bodies. Note: a bullet body may be moving slow.
      (stage-parallel-for world :continuous (%solver-scratch-bullet-callback (%solver-scratch world))
                          bullet-body-count 8)))
  nil)

(defun end-bullets (world step-context)
  "b2EndBullets: enlarge the broad-phase proxies of the bullets, report sensor
hits and put islands to sleep."
  (declare (type world world) (type step-context step-context))
  (let ((awake-set (solver-set-array-ref (world-solver-sets world) +awake-set+))
        (bullet-body-count (step-context-bullet-body-count step-context)))
    (when (> bullet-body-count 0)
      (let* ((dynamic-tree (broad-phase-tree (world-broad-phase world) +dynamic-body+))
             (bodies (world-bodies world))
             (body-sims (solver-set-body-sims awake-set))
             (shapes (world-shapes world))
             (fat-aabbs (aabb-array-data (world-fat-aabbs world)))
             (bullet-body-sim-indices (step-context-bullet-bodies step-context)))
        ;; Serially enlarge broad-phase proxies for bullet shapes.
        (dotimes (i bullet-body-count)
          (let ((bullet-body-sim (body-sim-array-ref body-sims (aref bullet-body-sim-indices i))))
            ;; It is worth tracking this flag because bullets may be moving slowly.
            (unless (= 0 (logand (body-sim-flags bullet-body-sim) +enlarge-bullet-bounds+))
              ;; Clear flag
              (setf (body-sim-flags bullet-body-sim)
                    (logandc2 (body-sim-flags bullet-body-sim) +enlarge-bullet-bounds+))
              (let* ((body-id (body-sim-body-id bullet-body-sim))
                     (bullet-body (body-array-ref bodies body-id))
                     (shape-id (body-head-shape-id bullet-body)))
                (declare (type i32 shape-id))
                (b2-assert (and (<= 0 body-id) (< body-id (body-array-count bodies))))
                (loop while (/= shape-id +null-index+) do
                  (let* ((shape (shape-array-ref shapes shape-id))
                         (proxy-key (shape-proxy-key shape))
                         (proxy-id (proxy-id proxy-key)))
                    (b2-validate (= (proxy-type proxy-key) +dynamic-body+))
                    ;; Double check containment because a bullet can have multiple
                    ;; shapes and maybe just one needs an update.
                    (vlet* (((tree-aabb aabb) (dynamic-tree-get-proxy-bounds dynamic-tree proxy-id))
                            ((shape-fat-aabb aabb) (aabb-aref fat-aabbs shape-id)))
                      (unless (aabb-contains-p tree-aabb shape-fat-aabb)
                        (dynamic-tree-enlarge-proxy dynamic-tree proxy-id shape-fat-aabb)))
                    (setf shape-id (shape-next-shape-id shape))))))))))
    ;; The bullet body array is kept (box2d frees it here, even with no bullets).
    (setf (step-context-bullet-body-count step-context) 0)
    ;; Report sensor hits. This may include bullets sensor hits.
    (let ((worker-count (world-worker-count world)))
      (b2-assert (= worker-count (task-context-array-count (world-task-contexts world))))
      (dotimes (i worker-count)
        (let* ((task-context (task-context-array-ref (world-task-contexts world) i))
               (hits (task-context-sensor-hits task-context))
               (data (sensor-hit-array-data hits)))
          (dotimes (j (sensor-hit-array-count hits))
            (multiple-value-bind (sensor-id visitor-id) (sensor-hit-aref data j)
              (let* ((sensor-shape (shape-array-ref (world-shapes world) sensor-id))
                     (visitor (shape-array-ref (world-shapes world) visitor-id))
                     (sensor (sensor-array-ref (world-sensors world) (shape-sensor-index sensor-shape))))
                (visitor-array-push (sensor-hits sensor)
                                    (values visitor-id (shape-generation visitor)))))))))
    ;; Island sleeping. This must be done last because putting islands to sleep
    ;; invalidates the enlarged body bits.
    (when (world-enable-sleep world)
      ;; Collect split island candidate for the next time step. No need to split
      ;; if sleeping is disabled.
      (b2-assert (= (world-split-island-id world) +null-index+))
      (let ((split-sleep-timer 0f0))
        (declare (type single-float split-sleep-timer))
        (dotimes (i (world-worker-count world))
          (let ((task-context (task-context-array-ref (world-task-contexts world) i)))
            (when (and (/= (task-context-split-island-id task-context) +null-index+)
                       (>= (task-context-split-sleep-time task-context) split-sleep-timer))
              (b2-assert (> (task-context-split-sleep-time task-context) 0f0))
              ;; Tie breaking for determinism. Largest island id wins. Needed due to work stealing.
              (unless (and (= (task-context-split-sleep-time task-context) split-sleep-timer)
                           (< (task-context-split-island-id task-context) (world-split-island-id world)))
                (setf (world-split-island-id world) (task-context-split-island-id task-context)
                      split-sleep-timer (task-context-split-sleep-time task-context)))))))
      (let ((awake-island-bit-set (task-context-awake-island-bit-set
                                   (task-context-array-ref (world-task-contexts world) 0))))
        (loop for i from 1 below (world-worker-count world)
              do (in-place-union awake-island-bit-set
                                 (task-context-awake-island-bit-set
                                  (task-context-array-ref (world-task-contexts world) i))))
        ;; Need to process in reverse because this moves islands to sleeping
        ;; solver sets (each removal moves an already visited island into the slot).
        (let* ((islands (solver-set-island-sims awake-set))
               (count (int-array-count islands)))
          (loop for island-index from (- count 1) downto 0
                do (unless (get-bit awake-island-bit-set island-index)
                     (try-sleep-island world (int-array-ref islands island-index))))))
      (validate-solver-sets world)))
  nil)
