;;;; world.lisp -- the world: creation, the step driver, the narrow phase
;;;;   driver, events, settings, id checks and validators (physics_world.c),
;;;;   and box2d's step task staging (task.c).
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; Not ported here: the spatial queries (b2World_OverlapAABB ... CastMover,
;;;; CollideMover, Explode: stage 3, world-query.lisp), debug draw, recording,
;;;; b2World_DumpMemoryStats, b2World_GetProfile.
;;;;
;;;; THE STEP. At this box2d revision b2World_Step is a phase machine
;;;; (b2AdvanceStep): begin -> cross pairs -> self pairs -> collide -> solve ->
;;;; finalize -> bullets -> sensors. Each phase's Begin function stages tasks
;;;; (b2AddTask, b2StageParallelFor, b2StageDeferredTask for the broad-phase
;;;; tree rebuild) into a batch, which the driver runs before the next phase
;;;; (b2RunTaskBatch): all but the last task go to the enqueue callback, the
;;;; last runs on the stepping thread, then the driver waits for the batch (the
;;;; finish callback, or the batch semaphore when there is none) and, when the
;;;; batch joins it, for the deferred tree task, which overlaps the narrow phase
;;;; and the solver. With box2d's serial fallback (worker count 1, no callbacks)
;;;; every enqueued task runs inline, in batch order, the deferred tree task
;;;; first. There is no b2SolverStep at this revision: the solver is entered
;;;; through b2BeginSolve, b2BeginFinalize, b2BeginBullets and b2EndBullets
;;;; (solver.c).
;;;;
;;;; task.c's state (treeStaged, the task arrays, the pending counters and
;;;; semaphores, the parallel-for range) lives here, in the world's STEP-DRIVER
;;;; (WORLD-STEP-DRIVER). Contract names:
;;;;   (reset-task-batch step-context)
;;;;   (add-task step-context type fcn)              fcn: (lambda ())
;;;;   (stage-deferred-task step-context type fcn)   fcn: (lambda ())
;;;;   (stage-parallel-for world type callback item-count min-range)
;;;;                                                 callback: (lambda (start end worker-index))
;;;; (callback + void* context are one closure, PORTING contract rule 2).
;;;;
;;;; Threading, as box2d: a def with a worker count and an ENQUEUE-TASK callback
;;;; uses that task system (FINISH-TASK may be NIL: the driver then waits on
;;;; semaphores); a worker count above 1 without callbacks uses the built-in
;;;; scheduler (scheduler.lisp), made on the first step and stopped by
;;;; DESTROY-WORLD; otherwise the serial fallback. Every task runs inside
;;;; WITH-IEEE-ARITHMETIC on whatever thread runs it (%RUN-STEP-TASK). The
;;;; results are identical for every worker count (box2d's design: per-worker
;;;; data merged in worker order, sorted pair keys, atomically claimed blocks
;;;; whose results do not depend on the worker).
;;;;
;;;; Event getters return the world's event arrays (DATA-MODEL.md section 3):
;;;; the array's count is box2d's count.

(in-package #:loom-box2d/internal)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(;; registry
            get-world-from-id get-world get-world-locked
            ;; creation
            create-world destroy-world
            ;; step
            world-step world-begin-step world-continue-step
            ;; task.c
            reset-task-batch add-task stage-deferred-task stage-parallel-for
            ;; bounds, events
            compute-world-bounds world-get-bounds
            world-get-body-events world-get-sensor-events world-get-contact-events
            world-get-joint-events
            ;; ids
            world-is-valid body-is-valid shape-is-valid chain-is-valid joint-is-valid
            contact-is-valid
            ;; settings
            world-enable-sleeping world-is-sleeping-enabled
            world-set-warm-starting-enabled world-is-warm-starting-enabled
            world-enable-sse2-fallback world-get-awake-body-count
            world-set-continuous-enabled world-is-continuous-enabled
            world-set-restitution-threshold world-get-restitution-threshold
            world-set-restitution-iterations world-get-restitution-iterations
            world-set-restitution-propagation-enabled world-is-restitution-propagation-enabled
            world-set-hit-event-threshold world-get-hit-event-threshold
            world-set-contact-tuning world-get-contact-tuning
            world-set-contact-recycle-distance world-get-contact-recycle-distance
            world-set-max-linear-speed world-get-max-linear-speed
            world-get-counters world-get-max-capacity
            world-set-user-data world-get-user-data
            world-set-friction-callback world-set-restitution-callback
            world-set-worker-count world-get-worker-count
            world-set-custom-filter-callback world-set-pre-solve-callback
            world-set-gravity world-get-gravity world-rebuild-static-tree
            ;; validation
            validate-connectivity validate-solver-sets validate-contacts)))

(declaim #.*optimize-default*)

;;; ======================================================================
;;; Small local helpers

(defmacro %api-block (&body body)
  "The body of an API function that uses (CHECK-INPUT %API ...)."
  `(block %api ,@body))

(defmacro %manifold-point (manifold i)
  "manifold->points + i (i is 0 or 1)"
  (let ((m (gensym "M")))
    `(let ((,m ,manifold))
       (if (= ,i 0) (manifold-point1 ,m) (manifold-point2 ,m)))))

;;; ======================================================================
;;; The world registry (b2_worlds is *WORLDS*, world-types.lisp)

(defun %unlocked-world-from-id (id)
  "b2GetUnlockedWorldFromId: the world, or NIL when it is locked."
  (declare (type world-id id))
  (let ((world (get-world-from-id id)))
    (if (world-locked world) nil world)))

(defun get-world-from-id (id)
  "b2GetWorldFromId: the world of the world id ID."
  (declare (type world-id id))
  (let ((index1 (world-id-index1 id)))
    (b2-assert (<= 1 index1 +max-worlds+))
    (let ((world (svref *worlds* (1- index1))))
      (b2-assert (and world (= index1 (1+ (world-world-id world)))))
      (b2-assert (= (world-id-generation id) (world-generation world)))
      (the world world))))

(defun get-world (index)
  "b2GetWorld: the world at 0-based INDEX."
  (declare (type (integer 0 (#.+max-worlds+)) index))
  (let ((world (svref *worlds* index)))
    (b2-assert (and world (= (world-world-id world) index)))
    (the world world)))

(defun get-world-locked (index)
  "b2GetWorldLocked: the world at 0-based INDEX, or NIL when it is locked."
  (declare (type (integer 0 (#.+max-worlds+)) index))
  (let ((world (get-world index)))
    (if (world-locked world) nil world)))

(declaim (inline %world-slot-id %world-slot-generation))
(defun %world-slot-id (world)
  "world->worldId of a b2_worlds slot (a never used slot is C's zeroed world)."
  (if world (world-world-id world) 0))
(defun %world-slot-generation (world)
  (if world (world-generation world) 0))

;;; ======================================================================
;;; task.c (see the file header)

(defstruct (step-driver (:constructor %make-step-driver) (:copier nil))
  "The task state box2d keeps in b2StepContext (task.h) and in the local
b2StepDriver of b2World_Step. Slot I of the task arrays is stepTasks[I] /
tasks[I]: slot 0 is the deferred tree task, batches start at BATCH-TASK-BASE.
A task is either a plain function (TASK-FCNS, worker -1) or a parallel-for
trampoline for worker TASK-WORKERS[I] over the shared range below. The
TASK-RUNNERS are preallocated closures running slot I (the b2Task fcn handed to
an enqueue callback); TASKS-FROM-0 / -1 hold the matching b2Task objects for
the TASK-BATCH view of b2World_BeginStep / ContinueStep. The atomics
(NEXT-BLOCK, PENDING-COUNT, TREE-PENDING) are words for SB-EXT:ATOMIC-INCF."
  (task-fcns (make-array +step-task-capacity+ :initial-element nil) :type simple-vector)
  (task-workers (make-array +step-task-capacity+ :element-type 'i32 :initial-element -1)
   :type (simple-array i32 (*)))
  (task-types (make-array +step-task-capacity+ :initial-element :pairs) :type simple-vector)
  (task-deferred (make-array +step-task-capacity+ :element-type 'bit :initial-element 0)
   :type simple-bit-vector)
  (task-runners (make-array +step-task-capacity+ :initial-element nil) :type simple-vector)
  (handles (make-array +step-task-capacity+ :initial-element nil) :type simple-vector)
  (tree-staged nil :type boolean)
  (tree-launched nil :type boolean)
  (join-tree nil :type boolean)
  (batch-task-base 0 :type i32)
  (batch-task-count 0 :type i32)
  (task-count 0 :type i32)
  (enqueue-count 0 :type i32)
  ;; pendingCount / treePending, and their semaphores (only when the world has
  ;; no finish callback: a user task system without one)
  (pending-count 0 :type sb-ext:word)
  (tree-pending 0 :type sb-ext:word)
  (signal-semaphores nil :type boolean)
  (batch-semaphore nil :type (or null sb-thread:semaphore))
  (tree-semaphore nil :type (or null sb-thread:semaphore))
  ;; b2StepDriver (b2World_Step's local)
  (tree-task nil :type t)
  (use-finish nil :type boolean)
  (driver-enqueue-count 0 :type i32)
  ;; b2ParallelForShared
  (next-block 0 :type sb-ext:word)
  (block-count 0 :type i32)
  (block-size 0 :type i32)
  (item-count 0 :type i32)
  (callback nil :type (or null function))
  ;; the narrow-phase parallel-for callback, closed over the step context
  (collide-callback nil :type (or null function))
  ;; b2TaskBatch views for the pull API: tasks from slot 0 and from slot 1
  (tasks-from-0 #() :type simple-vector)
  (tasks-from-1 #() :type simple-vector)
  (task-batch (make-task-batch) :type task-batch))

(declaim (inline %driver))
(defun %driver (world)
  (declare (type world world))
  (the step-driver (world-step-driver world)))

(defun %make-driver-for (world)
  (let* ((driver (%make-step-driver))
         (context (world-step-context world))
         (tasks (make-array +step-task-capacity+)))
    (dotimes (i +step-task-capacity+)
      (let ((slot i))
        (setf (svref (step-driver-task-runners driver) i)
              (lambda () (%run-step-task driver slot)))
        (setf (svref tasks i)
              (make-task :fcn (svref (step-driver-task-runners driver) i)))))
    (setf (step-driver-tasks-from-0 driver) tasks
          (step-driver-tasks-from-1 driver) (subseq tasks 1)
          (step-driver-collide-callback driver)
          (lambda (start end worker-index)
            (collide-task start end worker-index context)))
    driver))

(defun %parallel-for-trampoline (driver worker-index)
  "b2ParallelForTrampoline: claim blocks of the shared range (atomically) until
it is drained."
  (declare (type step-driver driver) (type i32 worker-index))
  (let ((callback (step-driver-callback driver))
        (block-count (step-driver-block-count driver))
        (block-size (step-driver-block-size driver))
        (item-count (step-driver-item-count driver)))
    (declare (type function callback))
    (loop
      (let ((block-index (sb-ext:atomic-incf (step-driver-next-block driver))))
        (declare (type sb-ext:word block-index))
        (when (>= block-index block-count)
          (return))
        (let* ((start (* block-index block-size))
               (end (min (+ start block-size) item-count)))
          (funcall callback start end worker-index))))))

(defun %run-step-task (driver index)
  "b2RunStepTask: run task slot INDEX with box2d's float environment (on any
thread, also a user task system's), then count it down: the deferred tree task
in TREE-PENDING, the others in PENDING-COUNT, signalling the semaphore at zero
when the driver waits on semaphores."
  (declare (type step-driver driver) (type fixnum index))
  (with-ieee-arithmetic ()
    (let ((worker (aref (step-driver-task-workers driver) index)))
      (if (>= worker 0)
          (%parallel-for-trampoline driver worker)
          (funcall (the function (svref (step-driver-task-fcns driver) index))))))
  (if (= 1 (sbit (step-driver-task-deferred driver) index))
      (when (and (= 1 (sb-ext:atomic-decf (step-driver-tree-pending driver)))
                 (step-driver-signal-semaphores driver))
        (sb-thread:signal-semaphore (step-driver-tree-semaphore driver)))
      (when (and (= 1 (sb-ext:atomic-decf (step-driver-pending-count driver)))
                 (step-driver-signal-semaphores driver))
        (sb-thread:signal-semaphore (step-driver-batch-semaphore driver))))
  nil)

(defun reset-task-batch (step-context)
  "b2ResetTaskBatch"
  (declare (type step-context step-context))
  (let ((driver (%driver (step-context-world step-context))))
    (setf (step-driver-batch-task-base driver) 1
          (step-driver-batch-task-count driver) 0
          (step-driver-join-tree driver) nil))
  nil)

(defun %set-task (driver index type fcn worker deferred)
  (declare (type step-driver driver) (type fixnum index))
  (setf (svref (step-driver-task-fcns driver) index) fcn
        (aref (step-driver-task-workers driver) index) worker
        (svref (step-driver-task-types driver) index) type
        (sbit (step-driver-task-deferred driver) index) (if deferred 1 0))
  (let ((task (svref (step-driver-tasks-from-0 driver) index)))
    (setf (task-type task) type
          (task-deferred task) deferred)))

(defun %add-task (driver type fcn worker)
  (declare (type step-driver driver))
  (let ((index (+ (step-driver-batch-task-base driver) (step-driver-batch-task-count driver))))
    (b2-assert (and (<= 1 index) (< index +step-task-capacity+)))
    (%set-task driver index type fcn worker nil)
    (incf (step-driver-batch-task-count driver))
    (incf (step-driver-task-count driver))
    nil))

(defun add-task (step-context type fcn)
  "b2AddTask: add the task FCN (lambda ()) to the current batch."
  (declare (type step-context step-context) (type task-type type) (type function fcn))
  (%add-task (%driver (step-context-world step-context)) type fcn -1))

(defun stage-deferred-task (step-context type fcn)
  "b2StageDeferredTask: stage FCN (lambda ()) as the deferred task (slot 0,
the broad-phase tree rebuild). It runs when the driver launches it."
  (declare (type step-context step-context) (type task-type type) (type function fcn))
  (let ((driver (%driver (step-context-world step-context))))
    (b2-assert (not (step-driver-tree-staged driver)))
    (%set-task driver 0 type fcn -1 t)
    (setf (step-driver-tree-staged driver) t)
    (incf (step-driver-task-count driver))
    (setf (step-driver-tree-pending driver) 1)
    nil))

(defun stage-parallel-for (world type callback item-count min-range)
  "b2StageParallelFor: divide [0, ITEM-COUNT) into blocks and add up to
world worker count tasks running CALLBACK (lambda (start end worker-index)) on
the blocks they claim."
  (declare (type world world) (type task-type type) (type function callback)
           (type fixnum item-count min-range))
  (when (<= item-count 0)
    (return-from stage-parallel-for nil))
  (b2-assert (> min-range 0))
  (let* ((worker-count (world-worker-count world))
         ;; Target multiple blocks per worker to reduce thread stalls.
         (blocks-per-worker 8)
         (max-block-count (* blocks-per-worker worker-count))
         (block-size 0) (block-count 0))
    (declare (type fixnum block-size block-count))
    (b2-assert (and (< 0 worker-count) (<= worker-count +max-workers+)))
    (if (<= item-count (* min-range max-block-count))
        (setf block-size min-range
              block-count (floor (+ item-count block-size -1) block-size))
        (setf block-size (floor (+ item-count max-block-count -1) max-block-count)
              block-count (floor (+ item-count block-size -1) block-size)))
    ;; No point enqueueing more tasks than blocks.
    (let ((task-count (if (< worker-count block-count) worker-count block-count))
          (driver (%driver world)))
      (setf (step-driver-block-count driver) block-count
            (step-driver-block-size driver) block-size
            (step-driver-item-count driver) item-count
            (step-driver-callback driver) callback
            (step-driver-next-block driver) 0)
      (dotimes (i task-count)
        (%add-task driver type nil i))))
  nil)

(defun %default-add-task-fcn (task)
  "b2DefaultAddTaskFcn: run the task now."
  (declare (type function task))
  (funcall task)
  nil)

(defun %default-finish-task-fcn (user-task)
  "b2DefaultFinishTaskFcn"
  (declare (ignore user-task))
  nil)

;;; ======================================================================
;;; Worker contexts

(defun create-worker-contexts (world)
  "b2CreateWorkerContexts: WORLD-WORKER-COUNT task and sensor task contexts.
The constructors make box2d's initial bit sets (contact/hit/joint 1024,
enlarged/awake-island 256, sensor events 128) and sensor hit capacity 8."
  (declare (type world world))
  (let ((n (world-worker-count world)))
    (setf (world-task-contexts world) (make-task-context-array))
    (task-context-array-resize-and-set-zero (world-task-contexts world) n)
    (setf (world-sensor-task-contexts world) (make-sensor-task-context-array))
    (sensor-task-context-array-resize-and-set-zero (world-sensor-task-contexts world) n)
    (dotimes (i n)
      (let ((tc (task-context-array-ref (world-task-contexts world) i)))
        (setf (task-context-has-hit-events tc) nil
              (task-context-split-island-id tc) +null-index+))))
  nil)

(defun destroy-worker-contexts (world)
  "b2DestroyWorkerContexts: the arrays are dropped."
  (declare (type world world))
  (task-context-array-clear (world-task-contexts world))
  (sensor-task-context-array-clear (world-sensor-task-contexts world))
  nil)

(defun %destroy-world-scheduler (world)
  "Stop and join the threads of WORLD's built-in scheduler, if it has one."
  (declare (type world world))
  (let ((scheduler (world-scheduler world)))
    (when scheduler
      (destroy-scheduler scheduler)
      (setf (world-scheduler world) nil
            (world-user-task-context world) nil)))
  nil)

;;; ======================================================================
;;; Creation and destruction

(defun create-world (def)
  "b2CreateWorld: a new world from the world-def DEF; returns its world id, or
the null id when DEF is invalid or all B2_MAX_WORLDS worlds are in use."
  (declare (type world-def def))
  (%api-block
    (b2-assert (= (world-def-internal-value def) +secret-cookie+))
    (check-input %api (v2-valid-p (world-def-gravity def)) +null-world-id+)
    (check-input %api (valid-float-p (world-def-restitution-threshold def)) +null-world-id+)
    (check-input %api (>= (world-def-restitution-iterations def) 0) +null-world-id+)
    (check-input %api (valid-float-p (world-def-hit-event-threshold def)) +null-world-id+)
    (check-input %api (valid-float-p (world-def-contact-hertz def)) +null-world-id+)
    (check-input %api (valid-float-p (world-def-contact-damping-ratio def)) +null-world-id+)
    (check-input %api (valid-float-p (world-def-contact-speed def)) +null-world-id+)
    (check-input %api (and (valid-float-p (world-def-maximum-linear-speed def))
                       (> (world-def-maximum-linear-speed def) 0f0))
                  +null-world-id+)
    (let ((world-index +null-index+))
      (dotimes (i +max-worlds+)
        (let ((w (svref *worlds* i)))
          (when (or (null w) (not (world-in-use w)))
            (setf world-index i)
            (return))))
      (when (= world-index +null-index+)
        (return-from %api +null-world-id+))
      (let* ((generation (%world-slot-generation (svref *worlds* world-index)))
             ;; *world = (b2World){ 0 }
             (world (make-world))
             (capacity (world-def-capacity def)))
        (setf (svref *worlds* world-index) world)
        (setf (world-world-id world) world-index
              (world-generation world) generation
              (world-in-use world) t)
        (create-broad-phase (world-broad-phase world) capacity)
        (create-graph (world-constraint-graph world) capacity)

        ;; pools
        (setf (world-body-id-pool world) (create-id-pool))
        (let ((body-capacity (max 16 (+ (capacity-static-body-count capacity)
                                        (capacity-dynamic-body-count capacity)))))
          (setf (world-bodies world) (make-body-array body-capacity)))
        (setf (world-solver-sets world) (make-solver-set-array 8))

        ;; add empty static, active, and disabled body sets
        (setf (world-solver-set-id-pool world) (create-id-pool))
        (flet ((push-set ()
                 (let ((set-index (alloc-id (world-solver-set-id-pool world)))
                       (set (solver-set-array-emplace (world-solver-sets world))))
                   (reset-solver-set set)
                   (setf (solver-set-set-index set) set-index)
                   set)))
          ;; static set
          (let ((set (push-set)))
            (b2-assert (= (solver-set-set-index set) +static-set+))
            (body-sim-array-reserve (solver-set-body-sims set)
                                    (max 16 (capacity-static-body-count capacity))))
          ;; disabled set
          (let ((set (push-set)))
            (declare (ignorable set))
            (b2-assert (= (solver-set-set-index set) +disabled-set+)))
          ;; awake set
          (let ((set (push-set))
                (dynamic-count (max 16 (capacity-dynamic-body-count capacity))))
            (b2-assert (= (solver-set-set-index set) +awake-set+))
            (body-sim-array-reserve (solver-set-body-sims set) dynamic-count)
            (body-state-array-reserve (solver-set-body-states set) dynamic-count)
            (contact-sim-array-reserve (solver-set-contact-sims set)
                                       (max 16 (capacity-contact-count capacity)))))

        (setf (world-shape-id-pool world) (create-id-pool))
        (let ((shape-capacity (max 16 (+ (capacity-static-shape-count capacity)
                                         (capacity-dynamic-shape-count capacity)))))
          (setf (world-shapes world) (make-shape-array shape-capacity)
                (world-fat-aabbs world) (make-aabb-array shape-capacity)))

        (setf (world-chain-id-pool world) (create-id-pool)
              (world-chain-shapes world) (make-chain-shape-array 4))

        (setf (world-contact-id-pool world) (create-id-pool)
              (world-contacts world) (make-contact-array (max 16 (capacity-contact-count capacity))))

        (setf (world-joint-id-pool world) (create-id-pool)
              (world-joints world) (make-joint-array 16))

        (setf (world-island-id-pool world) (create-id-pool)
              (world-islands world) (make-island-array
                                     (max 16 (capacity-dynamic-body-count capacity))))

        (setf (world-sensors world) (make-sensor-array 4))

        (setf (world-body-move-events world) (make-body-move-event-array 4)
              (world-sensor-begin-events world) (make-sensor-begin-touch-event-array 4)
              (svref (world-sensor-end-events world) 0) (make-sensor-end-touch-event-array 4)
              (svref (world-sensor-end-events world) 1) (make-sensor-end-touch-event-array 4)
              (world-contact-begin-events world) (make-contact-begin-touch-event-array 4)
              (svref (world-contact-end-events world) 0) (make-contact-end-touch-event-array 4)
              (svref (world-contact-end-events world) 1) (make-contact-end-touch-event-array 4)
              (world-contact-hit-events world) (make-contact-hit-event-array 4)
              (world-joint-events world) (make-joint-event-array 4)
              (world-end-event-array-index world) 0)

        (setf (world-step-index world) 0
              (world-split-island-id world) +null-index+
              (world-gravity world) (world-def-gravity def)
              (world-hit-event-threshold world)
              (clamp (world-def-hit-event-threshold def) 0f0 most-positive-single-float)
              (world-restitution-threshold world)
              (clamp (world-def-restitution-threshold def) 0f0 most-positive-single-float)
              ;; Clamp this to avoid overflowing the solver sync flags.
              (world-restitution-iterations world)
              (clamp-int (world-def-restitution-iterations def) 0 +max-restitution-iterations+)
              (world-enable-restitution-propagation world)
              (world-def-enable-restitution-propagation def)
              (world-max-linear-speed world) (world-def-maximum-linear-speed def)
              (world-contact-speed world)
              (clamp (world-def-contact-speed def) 0f0 most-positive-single-float)
              (world-contact-hertz world)
              (clamp (world-def-contact-hertz def) 0f0 most-positive-single-float)
              (world-contact-damping-ratio world)
              (clamp (world-def-contact-damping-ratio def) 0f0 most-positive-single-float)
              (world-contact-recycle-distance world) (contact-recycle-distance))

        (when (world-def-friction-callback def)
          (setf (world-friction-callback world) (world-def-friction-callback def)))
        (when (world-def-restitution-callback def)
          (setf (world-restitution-callback world) (world-def-restitution-callback def)))

        (setf (world-enable-sleep world) (world-def-enable-sleep def)
              (world-locked world) nil
              (world-enable-warm-starting world) t
              (world-enable-continuous world) (world-def-enable-continuous def)
              (world-simd-width world) (get-simd-width)
              (world-user-data world) (world-def-user-data def))

        ;; Task system
        (cond ((and (> (world-def-worker-count def) 0) (world-def-enqueue-task def))
               ;; External task system
               (setf (world-worker-count world) (min (world-def-worker-count def) +max-workers+)
                     (world-enqueue-task-fcn world) (world-def-enqueue-task def)
                     (world-finish-task-fcn world) (world-def-finish-task def)
                     (world-user-task-context world) (world-def-user-task-context def)
                     (world-scheduler world) nil))
              ((> (world-def-worker-count def) 1)
               ;; Built-in scheduler, created on the first world-step
               (setf (world-worker-count world) (min (world-def-worker-count def) +max-workers+)
                     (world-use-scheduler world) t
                     (world-scheduler world) nil
                     (world-enqueue-task-fcn world) #'scheduler-enqueue-task
                     (world-finish-task-fcn world) #'scheduler-finish-task
                     (world-user-task-context world) nil))
              (t
               ;; Serial fallback
               (setf (world-worker-count world) 1
                     (world-enqueue-task-fcn world) #'%default-add-task-fcn
                     (world-finish-task-fcn world) #'%default-finish-task-fcn
                     (world-user-task-context world) nil
                     (world-scheduler world) nil)))
        (create-worker-contexts world)
        (let ((driver (%make-driver-for world)))
          (setf (world-step-driver world) driver)
          (unless (world-finish-task-fcn world)
            (setf (step-driver-batch-semaphore driver) (sb-thread:make-semaphore :name "box2d batch")
                  (step-driver-tree-semaphore driver) (sb-thread:make-semaphore :name "box2d tree"))))

        ;; add one to worldId so that 0 represents a null b2WorldId
        (make-world-id (1+ world-index) (world-generation world))))))

(defun destroy-world (world-id)
  "b2DestroyWorld: free the world. Its slot keeps the generation, incremented,
so stale ids stay invalid. (The C frees become dropping the world object.)"
  (declare (type world-id world-id))
  (%api-block
    (let ((world (get-world-from-id world-id)))
      (check-input %api (not (world-locked world)))
      (%destroy-world-scheduler world)
      (let ((generation (world-generation world))
            (index (world-world-id world))
            (fresh (make-world)))
        ;; Wipe world but preserve generation
        (setf (world-world-id fresh) 0
              (world-generation fresh) (ldb (byte 16 0) (1+ generation))
              (world-in-use fresh) nil)
        (setf (svref *worlds* index) fresh))
      nil)))

;;; ======================================================================
;;; Narrow phase

(declaim (inline relative-cos))
(defun relative-cos (ac as bc bs)
  "b2RelativeCos: a.c * b.c + a.s * b.s"
  (declare (type single-float ac as bc bs))
  (+ (* ac bc) (* as bs)))

(declaim (inline resolve-contact-body-sim))
(defun resolve-contact-body-sim (world awake-sims static-sims encoded-index body-id)
  "b2ResolveContactBodySim: the body sim from the contact's encoded index,
loading the body only when it sleeps."
  (declare (type world world) (type body-sim-array awake-sims static-sims)
           (type i32 encoded-index body-id))
  (cond ((>= encoded-index 0) (body-sim-array-ref awake-sims encoded-index))
        ((static-sim-index-p encoded-index)
         (body-sim-array-ref static-sims (- (- encoded-index) 2)))
        (t (get-body-sim world (body-array-ref (world-bodies world) body-id)))))

(defun collide-task (start-index end-index worker-index step-context)
  "b2CollideTask: update the contacts [START-INDEX, END-INDEX) of the flat
collide range (the step context's collide spans)."
  (declare (type fixnum start-index end-index) (type i32 worker-index)
           (type step-context step-context)
           ;; a full call would box the doubles of the transforms
           (inline %update-contact))
  (let* ((world (the world (step-context-world step-context)))
         (task-context (task-context-array-ref (world-task-contexts world) worker-index))
         (spans (step-context-collide-spans step-context))
         (shapes (world-shapes world))
         (fat-aabbs (aabb-array-data (world-fat-aabbs world)))
         (solver-sets (world-solver-sets world))
         (awake-sims (solver-set-body-sims (solver-set-array-ref solver-sets +awake-set+)))
         (static-sims (solver-set-body-sims (solver-set-array-ref solver-sets +static-set+)))
         (span-index 0))
    (declare (type fixnum span-index))
    (b2-assert (< start-index end-index))
    (loop while (<= (contact-span-start (svref spans (1+ span-index))) start-index)
          do (incf span-index))
    (let* ((span-start (contact-span-start (svref spans span-index)))
           (span-end (contact-span-start (svref spans (1+ span-index))))
           (span-base (contact-span-contacts (svref spans span-index)))
           (recycle-distance (world-contact-recycle-distance world))
           (speculative-distance (speculative-distance))
           (recycle-distance-non-touching (fmin recycle-distance speculative-distance)))
      (declare (type fixnum span-start span-end) (type single-float recycle-distance))
      (loop for contact-index of-type fixnum from start-index below end-index do
        (block contact
          (when (= contact-index span-end)
            (incf span-index)
            (setf span-start (contact-span-start (svref spans span-index))
                  span-end (contact-span-start (svref spans (1+ span-index)))
                  span-base (contact-span-contacts (svref spans span-index))))
          (let* ((contact-sim (contact-sim-array-ref (the contact-sim-array span-base)
                                                     (- contact-index span-start)))
                 (contact-id (contact-sim-contact-id contact-sim))
                 (shape-id-a (contact-sim-shape-id-a contact-sim))
                 (shape-id-b (contact-sim-shape-id-b contact-sim)))
            ;; Do proxies still overlap? (b2OverlapV: the SSE compare-less-equal)
            (if (not (multiple-value-bind (alx aly aux auy) (aabb-aref fat-aabbs shape-id-a)
                       (multiple-value-bind (blx bly bux buy) (aabb-aref fat-aabbs shape-id-b)
                         (and (<= alx bux) (<= aly buy) (<= blx aux) (<= bly auy)))))
                (progn
                  (setf (contact-sim-sim-flags contact-sim)
                        (logandc2 (logior (contact-sim-sim-flags contact-sim) +sim-disjoint+)
                                  +sim-touching-flag+))
                  (set-bit (task-context-contact-state-bit-set task-context) contact-id))
                (let* ((shape-a (shape-array-ref shapes shape-id-a))
                       (shape-b (shape-array-ref shapes shape-id-b))
                       (was-touching (/= 0 (logand (contact-sim-sim-flags contact-sim)
                                                   +sim-touching-flag+)))
                       ;; Use these encoded body sim indices to avoid cache misses.
                       (encoded-a (contact-sim-encoded-body-sim-a contact-sim))
                       (encoded-b (contact-sim-encoded-body-sim-b contact-sim))
                       ;; These only load the body id from the shape if the body is sleeping.
                       (body-sim-a (resolve-contact-body-sim world awake-sims static-sims
                                                             encoded-a (shape-body-id shape-a)))
                       (body-sim-b (resolve-contact-body-sim world awake-sims static-sims
                                                             encoded-b (shape-body-id shape-b))))
                  (vlet* (((transform-a xf) (body-sim-transform body-sim-a))
                          ((transform-b xf) (body-sim-transform body-sim-b)))
                    ;; These may not be skipped by relative transform check below
                    (setf (contact-sim-inv-mass-a contact-sim) (body-sim-inv-mass body-sim-a)
                          (contact-sim-inv-i-a contact-sim) (body-sim-inv-inertia body-sim-a)
                          (contact-sim-inv-mass-b contact-sim) (body-sim-inv-mass body-sim-b)
                          (contact-sim-inv-i-b contact-sim) (body-sim-inv-inertia body-sim-b))
                    (let ((had-time-of-impact
                            (/= 0 (logand (logior (body-sim-flags body-sim-a)
                                                  (body-sim-flags body-sim-b))
                                          +had-time-of-impact+))))
                      (setf (contact-sim-sim-flags contact-sim)
                            (if had-time-of-impact
                                (logior (contact-sim-sim-flags contact-sim) +sim-had-time-of-impact+)
                                (logandc2 (contact-sim-sim-flags contact-sim)
                                          +sim-had-time-of-impact+)))
                      ;; Contact recycling. It is risky to recycle non-touching chain
                      ;; segment contacts; a cached flag avoids touching the shape data.
                      (let ((chain-segment (/= 0 (logand (contact-sim-sim-flags contact-sim)
                                                         +sim-chain-segment+))))
                        (when (and (or (not had-time-of-impact) was-touching)
                                   (or (not chain-segment) was-touching)
                                   (> recycle-distance 0f0)
                                   (/= 0 (logand (contact-sim-sim-flags contact-sim)
                                                 +sim-relative-transform-valid+))
                                   (/= 0 (logand (contact-sim-sim-flags contact-sim)
                                                 +contact-recycle-flag+)))
                          (with-arithmetic (:f32)
                            (vlet* (((cached-qa rot) (contact-sim-cached-rotation-a contact-sim))
                                    ((cached-qb rot) (contact-sim-cached-rotation-b contact-sim))
                                    ((xfc xf) (contact-sim-cached-relative-pose contact-sim))
                                    ((rel xf) (wxf-inv-mul transform-a transform-b))
                                    (cos-a (relative-cos transform-a.c transform-a.s
                                                         cached-qa.c cached-qa.s))
                                    (cos-b (relative-cos transform-b.c transform-b.s
                                                         cached-qb.c cached-qb.s))
                                    (min-cos (fmin cos-a cos-b))
                                    (max-extent-a (if (static-sim-index-p encoded-a)
                                                      0f0
                                                      (body-sim-max-extent body-sim-a)))
                                    (max-extent-b (if (static-sim-index-p encoded-b)
                                                      0f0
                                                      (body-sim-max-extent body-sim-b)))
                                    (max-extent (fmax max-extent-a max-extent-b))
                                    (distance (v2-distance (v2 rel.px rel.py) (v2 xfc.px xfc.py)))
                                    ((qr rot) (rot-inv-mul (rot rel.c rel.s) (rot xfc.c xfc.s)))
                                    ;; Tighter tolerance for non-touching shapes.
                                    (tolerance (if was-touching
                                                   recycle-distance
                                                   recycle-distance-non-touching)))
                              (declare (type single-float min-cos max-extent distance tolerance))
                              (when (and (> min-cos (contact-recycle-cos-angle))
                                         (< (+ distance (* max-extent (fabs qr.s))) tolerance))
                                (vlet* (((dqa rot) (rot-mul (rot transform-a.c transform-a.s)
                                                            (rot-invert cached-qa)))
                                        ((dqb rot) (rot-mul (rot transform-b.c transform-b.s)
                                                            (rot-invert cached-qb)))
                                        ((normal v2) (manifold-normal
                                                      (contact-sim-manifold contact-sim)))
                                        ;; Minimize round-off
                                        ((dc v2) (pos-sub (body-sim-center body-sim-b)
                                                          (body-sim-center body-sim-a))))
                                  (let ((manifold (contact-sim-manifold contact-sim)))
                                    (dotimes (i (manifold-point-count manifold))
                                      ;; Keep anchors but update separation, same as sub-stepping.
                                      (let ((mp (%manifold-point manifold i)))
                                        (vlet* (((ra v2) (rot-rotate dqa (manifold-point-anchor-a mp)))
                                                ((rb v2) (rot-rotate dqb (manifold-point-anchor-b mp)))
                                                ((dp v2) (v2+ dc (v2- rb ra))))
                                          (setf (manifold-point-separation mp)
                                                (+ (manifold-point-base-separation mp)
                                                   (v2-dot dp normal))
                                                (manifold-point-normal-velocity mp) 0f0
                                                (manifold-point-persisted mp) t)))))
                                  (incf (task-context-recycled-contact-count task-context))
                                  ;; Recycled: skips the material update etc.
                                  (return-from contact)))))))
                      ;; Caching for contact recycling.
                      (setf (contact-sim-cached-rotation-a contact-sim) (rot transform-a.c transform-a.s)
                            (contact-sim-cached-rotation-b contact-sim) (rot transform-b.c transform-b.s)
                            (contact-sim-cached-relative-pose contact-sim)
                            (with-arithmetic (:f32) (wxf-inv-mul transform-a transform-b))
                            (contact-sim-sim-flags contact-sim)
                            (logior (contact-sim-sim-flags contact-sim) +sim-relative-transform-valid+))
                      (vlet* (((center-offset-a v2)
                               (with-arithmetic (:f32)
                                 (rot-rotate (rot transform-a.c transform-a.s)
                                             (body-sim-local-center body-sim-a))))
                              ((center-offset-b v2)
                               (with-arithmetic (:f32)
                                 (rot-rotate (rot transform-b.c transform-b.s)
                                             (body-sim-local-center body-sim-b)))))
                        ;; This updates solid contacts
                        (let ((touching
                                (%update-contact world contact-sim
                                                 shape-a transform-a.px transform-a.py
                                                 transform-a.c transform-a.s
                                                 center-offset-a.x center-offset-a.y
                                                 shape-b transform-b.px transform-b.py
                                                 transform-b.c transform-b.s
                                                 center-offset-b.x center-offset-b.y)))
                          ;; State changes that affect island connectivity and events.
                          (cond ((and touching (not was-touching))
                                 (setf (contact-sim-sim-flags contact-sim)
                                       (logior (contact-sim-sim-flags contact-sim)
                                               +sim-started-touching+))
                                 (set-bit (task-context-contact-state-bit-set task-context)
                                          contact-id))
                                ((and (not touching) was-touching)
                                 (setf (contact-sim-sim-flags contact-sim)
                                       (logior (contact-sim-sim-flags contact-sim)
                                               +sim-stopped-touching+))
                                 (set-bit (task-context-contact-state-bit-set task-context)
                                          contact-id)))
                          (when touching
                            (let ((manifold (contact-sim-manifold contact-sim)))
                              (dotimes (i (manifold-point-count manifold))
                                ;; Cache separation
                                (let ((mp (%manifold-point manifold i)))
                                  (setf (manifold-point-base-separation mp)
                                        (manifold-point-separation mp)))))))))))))))))
  nil)

(defun add-non-touching-contact (world contact contact-sim)
  "b2AddNonTouchingContact: copy CONTACT-SIM into the awake set's contact sims."
  (declare (type world world) (type contact contact) (type contact-sim contact-sim))
  (b2-assert (= (contact-set-index contact) +awake-set+))
  (let ((set (solver-set-array-ref (world-solver-sets world) +awake-set+)))
    (setf (contact-color-index contact) +null-index+
          (contact-local-index contact) (contact-sim-array-count (solver-set-contact-sims set)))
    (copy-contact-sim-into (contact-sim-array-emplace (solver-set-contact-sims set)) contact-sim))
  nil)

(defun remove-non-touching-contact (world set-index local-index)
  "b2RemoveNonTouchingContact"
  (declare (type world world) (type i32 set-index local-index))
  (let* ((set (solver-set-array-ref (world-solver-sets world) set-index))
         (moved-index (contact-sim-array-remove-swap (solver-set-contact-sims set) local-index)))
    (when (/= moved-index +null-index+)
      (let* ((moved-contact-sim (contact-sim-array-ref (solver-set-contact-sims set) local-index))
             (moved-contact (contact-array-ref (world-contacts world)
                                               (contact-sim-contact-id moved-contact-sim))))
        (b2-assert (= (contact-set-index moved-contact) set-index))
        (b2-assert (= (contact-local-index moved-contact) moved-index))
        (b2-assert (= (contact-color-index moved-contact) +null-index+))
        (setf (contact-local-index moved-contact) local-index))))
  nil)

(defun get-collide-contact-count (world)
  "b2GetCollideContactCount: graph contacts plus awake non-touching contacts."
  (declare (type world world))
  (let ((contact-count 0)
        (graph (world-constraint-graph world)))
    (declare (type fixnum contact-count))
    (dotimes (i +graph-color-count+)
      (incf contact-count (contact-sim-array-count (graph-color-contact-sims (graph-color graph i)))))
    (+ contact-count
       (contact-sim-array-count
        (solver-set-contact-sims (solver-set-array-ref (world-solver-sets world) +awake-set+))))))

(defun begin-collide (context)
  "b2BeginCollide: gather the contact spans and stage the collide tasks."
  (declare (type step-context context))
  (let* ((world (the world (step-context-world context)))
         (contact-count (get-collide-contact-count world)))
    (b2-assert (> (world-worker-count world) 0))
    (setf (step-context-collide-contact-count context) contact-count)
    (when (= contact-count 0)
      (return-from begin-collide nil))
    (let* ((graph (world-constraint-graph world))
           (awake-contacts (solver-set-contact-sims
                            (solver-set-array-ref (world-solver-sets world) +awake-set+)))
           (non-touching-count (contact-sim-array-count awake-contacts))
           (spans (step-context-collide-spans context))
           (span-count 0)
           (contact-index 0))
      (declare (type fixnum span-count contact-index))
      (dotimes (i +graph-color-count+)
        (let* ((sims (graph-color-contact-sims (graph-color graph i)))
               (count (contact-sim-array-count sims)))
          (when (> count 0)
            (let ((span (svref spans span-count)))
              (setf (contact-span-start span) contact-index
                    (contact-span-contacts span) sims))
            (incf span-count)
            (incf contact-index count))))
      (when (> non-touching-count 0)
        (let ((span (svref spans span-count)))
          (setf (contact-span-start span) contact-index
                (contact-span-contacts span) awake-contacts))
        (incf span-count)
        (incf contact-index non-touching-count))
      (b2-assert (= contact-index contact-count))
      (b2-assert (<= span-count (+ +graph-color-count+ 1)))
      (let ((span (svref spans span-count)))
        (setf (contact-span-start span) contact-count
              (contact-span-contacts span) nil))
      ;; Contact bit set on ids because contact sims move between arrays.
      (let ((contact-id-capacity (get-id-capacity (world-contact-id-pool world))))
        (dotimes (i (world-worker-count world))
          (let ((tc (task-context-array-ref (world-task-contexts world) i)))
            (set-bit-count-and-clear (task-context-contact-state-bit-set tc) contact-id-capacity)
            (setf (task-context-recycled-contact-count tc) 0))))
      ;; Task should take at least 40us on a 4GHz CPU (10K cycles)
      (let ((min-range 64))
        (stage-parallel-for world :collide (step-driver-collide-callback (%driver world))
                            contact-count min-range))))
  nil)

(defun %push-contact-event (array contact-id contact shapes world-id)
  "Fill an emplaced begin or end touch event of CONTACT (same slots)."
  (declare (type shape-array shapes) (type contact contact) (type i32 contact-id)
           (type u16 world-id))
  (let* ((shape-a (shape-array-ref shapes (contact-shape-id-a contact)))
         (shape-b (shape-array-ref shapes (contact-shape-id-b contact)))
         (shape-id-a (make-shape-id (1+ (shape-id shape-a)) world-id (shape-generation shape-a)))
         (shape-id-b (make-shape-id (1+ (shape-id shape-b)) world-id (shape-generation shape-b)))
         (contact-full-id (make-contact-id (1+ contact-id) world-id (contact-generation contact))))
    (etypecase array
      (contact-begin-touch-event-array
       (let ((event (contact-begin-touch-event-array-emplace array)))
         (setf (contact-begin-touch-event-shape-id-a event) shape-id-a
               (contact-begin-touch-event-shape-id-b event) shape-id-b
               (contact-begin-touch-event-contact-id event) contact-full-id)))
      (contact-end-touch-event-array
       (let ((event (contact-end-touch-event-array-emplace array)))
         (setf (contact-end-touch-event-shape-id-a event) shape-id-a
               (contact-end-touch-event-shape-id-b event) shape-id-b
               (contact-end-touch-event-contact-id event) contact-full-id)))))
  nil)

(defun end-collide (context)
  "b2EndCollide: process the contact state changes flagged by the narrow
phase, in contact id order: destroy disjoint contacts, link and move started
contacts into the constraint graph, unlink and move stopped contacts out of
it, and emit the begin / end touch events."
  (declare (type step-context context))
  (let ((world (the world (step-context-world context))))
    (when (= (step-context-collide-contact-count context) 0)
      (return-from end-collide nil))
    (let* ((graph (world-constraint-graph world))
           (task-contexts (world-task-contexts world))
           ;; Bitwise OR all contact bits
           (bit-set (task-context-contact-state-bit-set (task-context-array-ref task-contexts 0))))
      (loop for i from 1 below (world-worker-count world)
            do (in-place-union bit-set (task-context-contact-state-bit-set
                                        (task-context-array-ref task-contexts i))))
      (let* ((awake-set (solver-set-array-ref (world-solver-sets world) +awake-set+))
             (end-event-array-index (world-end-event-array-index world))
             (shapes (world-shapes world))
             (world-id (world-world-id world)))
        ;; Process contact state changes. Iterate over set bits
        (do-set-bits (contact-id bit-set)
          (let* ((contact (contact-array-ref (world-contacts world) contact-id))
                 (color-index (contact-color-index contact))
                 (local-index (contact-local-index contact))
                 (contact-sim (if (/= color-index +null-index+)
                                  ;; contact lives in constraint graph
                                  (contact-sim-array-ref
                                   (graph-color-contact-sims (graph-color graph color-index))
                                   local-index)
                                  (contact-sim-array-ref (solver-set-contact-sims awake-set)
                                                         local-index)))
                 (flags (contact-flags contact))
                 (sim-flags (contact-sim-sim-flags contact-sim)))
            (b2-assert (= (contact-set-index contact) +awake-set+))
            (cond
              ((/= 0 (logand sim-flags +sim-disjoint+))
               ;; Bounding boxes no longer overlap
               (destroy-contact world contact))
              ((/= 0 (logand sim-flags +sim-started-touching+))
               (b2-assert (= (contact-island-id contact) +null-index+))
               (when (/= 0 (logand flags +contact-enable-contact-events+))
                 (%push-contact-event (world-contact-begin-events world) contact-id contact
                                      shapes world-id))
               (b2-assert (> (manifold-point-count (contact-sim-manifold contact-sim)) 0))
               ;; Link first because this wakes colliding bodies and ensures the
               ;; body sims are in the correct place.
               (setf (contact-flags contact) (logior (contact-flags contact) +contact-touching-flag+))
               (link-contact world contact)
               (b2-assert (= (contact-color-index contact) +null-index+))
               (b2-assert (= (contact-local-index contact) local-index))
               ;; The awake set may have grown: refresh the sim.
               (let ((contact-sim (contact-sim-array-ref (solver-set-contact-sims awake-set)
                                                         local-index)))
                 (setf (contact-sim-sim-flags contact-sim)
                       (logandc2 (contact-sim-sim-flags contact-sim) +sim-started-touching+))
                 ;; Add first for memcpy
                 (add-contact-to-graph world contact-sim contact)
                 ;; This destroys the contact sim
                 (remove-non-touching-contact world +awake-set+ local-index)))
              ((/= 0 (logand sim-flags +sim-stopped-touching+))
               (setf (contact-sim-sim-flags contact-sim)
                     (logandc2 (contact-sim-sim-flags contact-sim) +sim-stopped-touching+)
                     (contact-flags contact)
                     (logandc2 (contact-flags contact) +contact-touching-flag+))
               (when (/= 0 (logand (contact-flags contact) +contact-enable-contact-events+))
                 (%push-contact-event (svref (world-contact-end-events world) end-event-array-index)
                                      contact-id contact shapes world-id))
               (b2-assert (= (manifold-point-count (contact-sim-manifold contact-sim)) 0))
               (unlink-contact world contact)
               (let ((body-id-a (contact-edge-body-id contact 0))
                     (body-id-b (contact-edge-body-id contact 1)))
                 ;; Add first for memcpy
                 (add-non-touching-contact world contact contact-sim)
                 (remove-contact-from-graph world body-id-a body-id-b color-index local-index)))))))
      (validate-solver-sets world)
      (validate-contacts world)))
  nil)

;;; ======================================================================
;;; The step

(defun prepare-step-context (world context)
  "b2PrepareStepContext: time step values and contact softness of this step."
  (declare (type world world) (type step-context context))
  (with-arithmetic (:f32)
    (let ((time-step (step-context-dt context)))
      (setf (step-context-sub-step-count context) (max 1 (step-context-sub-step-count context)))
      (let ((n (float (step-context-sub-step-count context) 1f0)))
        (if (> time-step 0f0)
            (setf (step-context-inv-dt context) (/ 1f0 time-step)
                  (step-context-h context) (/ time-step n)
                  (step-context-inv-h context) (* n (step-context-inv-dt context)))
            (setf (step-context-inv-dt context) 0f0
                  (step-context-h context) 0f0
                  (step-context-inv-h context) 0f0)))
      (setf (world-inv-h world) (step-context-inv-h context)
            (world-inv-dt world) (step-context-inv-dt context))
      ;; Hertz values get reduced for large time steps
      (let ((contact-hertz (fmin (world-contact-hertz world) (* 0.125f0 (step-context-inv-h context)))))
        (setf (step-context-contact-softness context)
              (make-soft contact-hertz (world-contact-damping-ratio world) (step-context-h context))
              (step-context-static-softness context)
              (make-soft (* 2f0 contact-hertz) (world-contact-damping-ratio world)
                         (step-context-h context))))
      (setf (step-context-restitution-threshold context) (world-restitution-threshold world)
            (step-context-max-linear-velocity context) (world-max-linear-speed world)
            (step-context-enable-warm-starting context) (world-enable-warm-starting world))))
  nil)

(defun make-task-batch* (context)
  "b2MakeTaskBatch (named with * because MAKE-TASK-BATCH is the struct
constructor): set the pending count of the current batch, fill the driver's
TASK-BATCH view of it and return it."
  (declare (type step-context context))
  (let* ((driver (%driver (step-context-world context)))
         (batch (step-driver-task-batch driver))
         (join (step-driver-join-tree driver))
         (deferred-count (if (and (= (step-driver-batch-task-base driver) 0)
                                  (= 1 (sbit (step-driver-task-deferred driver) 0)))
                             1 0)))
    (setf (step-driver-pending-count driver) (- (step-driver-batch-task-count driver) deferred-count))
    (setf (task-batch-tasks batch) (if (= (step-driver-batch-task-base driver) 0)
                                       (step-driver-tasks-from-0 driver)
                                       (step-driver-tasks-from-1 driver))
          (task-batch-count batch) (step-driver-batch-task-count driver)
          (task-batch-join-tasks batch) (if join (step-driver-tasks-from-0 driver) #())
          (task-batch-join-count batch) (if join 1 0))
    batch))

(defun launch-tree-task (context deferred)
  "b2LaunchTreeTask: include the staged tree task (slot 0) in this batch."
  (declare (type step-context context))
  (let ((driver (%driver (step-context-world context))))
    (b2-assert (and (step-driver-tree-staged driver) (not (step-driver-tree-launched driver))))
    (setf (step-driver-batch-task-base driver) 0)
    (incf (step-driver-batch-task-count driver))
    (setf (step-driver-tree-launched driver) t)
    (unless deferred
      (setf (sbit (step-driver-task-deferred driver) 0) 0
            (task-deferred (svref (step-driver-tasks-from-0 driver) 0)) nil
            (step-driver-tree-pending driver) 0)))
  nil)

(defun join-tree-task (context)
  "b2JoinTreeTask"
  (declare (type step-context context))
  (let ((driver (%driver (step-context-world context))))
    (when (step-driver-tree-staged driver)
      (b2-assert (= 0 (step-driver-tree-pending driver)))
      (setf (step-driver-tree-staged driver) nil)
      #+loom-box2d-debug
      (validate-no-enlarged (world-broad-phase (step-context-world context)))))
  nil)

(defun enter-sensors (world context)
  "b2EnterSensors"
  (declare (type world world) (type step-context context))
  (setf (step-context-phase context) :sensors)
  (begin-sensors world)
  nil)

(defun end-step (world)
  "b2EndStep: swap the end event buffers and unlock the world."
  (declare (type world world))
  (let ((context (world-step-context world)))
    (b2-assert (not (step-driver-tree-staged (%driver world))))
    ;; Swap end event array buffers
    (setf (world-end-event-array-index world) (- 1 (world-end-event-array-index world)))
    (sensor-end-touch-event-array-clear
     (svref (world-sensor-end-events world) (world-end-event-array-index world)))
    (contact-end-touch-event-array-clear
     (svref (world-contact-end-events world) (world-end-event-array-index world)))
    (setf (step-context-phase context) :idle
          (world-locked world) nil))
  nil)

(defun advance-step (world)
  "b2AdvanceStep: run phases until one stages tasks; returns true when there is
a batch to run (the driver's TASK-BATCH), NIL when the step is done."
  (declare (type world world))
  (let ((context (world-step-context world))
        (driver (%driver world)))
    (loop
      (reset-task-batch context)
      (ecase (step-context-phase context)
        (:begin
         (setf (step-context-phase context) :cross-pairs
               (step-context-pairs-updated context) (and (begin-pairs world) t)))
        (:cross-pairs
         (setf (step-context-phase context) :self-pairs)
         (when (step-context-pairs-updated context)
           (stage-self-pairs world)))
        (:self-pairs
         (when (step-context-pairs-updated context)
           (end-pairs world))
         (prepare-step-context world context)
         (setf (step-context-phase context) :collide
               (step-context-solve-skipped context)
               (or (not (> (step-context-dt context) 0f0))
                   (= 0 (body-sim-array-count
                         (solver-set-body-sims
                          (solver-set-array-ref (world-solver-sets world) +awake-set+))))))
         (begin-collide context)
         (when (and (step-driver-tree-staged driver)
                    (or (> (step-driver-batch-task-count driver) 0)
                        (step-context-solve-skipped context)))
           (launch-tree-task context (not (step-context-solve-skipped context)))))
        (:collide
         (end-collide context)
         ;; Integrate velocities, solve velocity constraints, and integrate positions.
         (block solve
           (when (> (step-context-dt context) 0f0)
             (setf (step-context-phase context) :solve)
             (when (begin-solve world context)
               (b2-assert (not (step-context-solve-skipped context)))
               (when (step-driver-tree-staged driver)
                 (if (step-driver-tree-launched driver)
                     (setf (step-driver-join-tree driver) t)
                     (launch-tree-task context nil)))
               (return-from solve)))
           (b2-assert (step-context-solve-skipped context))
           (join-tree-task context)
           (enter-sensors world context)))
        (:solve
         (join-tree-task context)
         (setf (step-context-phase context) :finalize)
         (begin-finalize world context))
        (:finalize
         (setf (step-context-phase context) :bullets)
         (begin-bullets world context))
        (:bullets
         (end-bullets world context)
         (enter-sensors world context))
        (:sensors
         (end-sensors world)
         (end-step world)
         (return nil)))
      (when (> (step-driver-batch-task-count driver) 0)
        (make-task-batch* context)
        (return t)))))

(defun %reset-step-context (context)
  "memset(context, 0, sizeof *context) on the scalar state; the persistent
scratch arrays (box2d: arena allocations) are kept."
  (declare (type step-context context))
  (setf (step-context-phase context) :idle
        (step-context-pairs-updated context) nil
        (step-context-solve-skipped context) nil
        (step-context-awake-body-count context) 0
        (step-context-collide-contact-count context) 0
        (step-context-dt context) 0f0
        (step-context-inv-dt context) 0f0
        (step-context-h context) 0f0
        (step-context-inv-h context) 0f0
        (step-context-sub-step-count context) 0
        (step-context-contact-softness context) (softness 0f0 0f0 0f0)
        (step-context-static-softness context) (softness 0f0 0f0 0f0)
        (step-context-restitution-threshold context) 0f0
        (step-context-max-linear-velocity context) 0f0
        (step-context-world context) nil
        (step-context-graph context) nil
        (step-context-sims context) nil
        (step-context-enlarged-shape-count context) 0
        (step-context-bullet-body-count context) 0
        (step-context-any-restitution context) 0
        (step-context-wide-contact-count context) 0
        (step-context-joint-count context) 0
        (step-context-active-color-count context) 0
        (step-context-worker-count context) 0
        (step-context-stage-count context) 0
        (step-context-enable-warm-starting context) nil
        (step-context-atomic-sync-bits context) 0)
  (flet ((clear-spans (spans)
           (declare (type simple-vector spans))
           (dotimes (i (length spans))
             (let ((span (svref spans i)))
               (setf (contact-span-start span) 0
                     (contact-span-count span) 0
                     (contact-span-contacts span) nil)))))
    (clear-spans (step-context-collide-spans context))
    (clear-spans (step-context-contact-prepare-spans context)))
  (let ((spans (step-context-joint-prepare-spans context)))
    (dotimes (i (length spans))
      (let ((span (svref spans i)))
        (setf (joint-span-start span) 0
              (joint-span-count span) 0
              (joint-span-joints span) nil))))
  context)

(defun start-step (world time-step sub-step-count)
  "b2StartStep: clear the step events, lock the world, reset the step context,
record the capacities, and advance to the first batch."
  (declare (type world world) (type single-float time-step) (type fixnum sub-step-count))
  ;; Prepare to capture events. Ensure user does not access stale data if
  ;; there is an early return.
  (body-move-event-array-clear (world-body-move-events world))
  (sensor-begin-touch-event-array-clear (world-sensor-begin-events world))
  (contact-begin-touch-event-array-clear (world-contact-begin-events world))
  (contact-hit-event-array-clear (world-contact-hit-events world))
  (joint-event-array-clear (world-joint-events world))
  (setf (world-locked world) t)
  (let ((context (world-step-context world))
        (driver (%driver world)))
    (%reset-step-context context)
    (setf (step-driver-tree-staged driver) nil
          (step-driver-tree-launched driver) nil
          (step-driver-join-tree driver) nil
          (step-driver-batch-task-base driver) 0
          (step-driver-batch-task-count driver) 0
          (step-driver-task-count driver) 0
          (step-driver-enqueue-count driver) 0
          (step-driver-pending-count driver) 0
          (step-driver-tree-pending driver) 0)
    (setf (step-context-world context) world
          (step-context-dt context) time-step
          (step-context-sub-step-count context) sub-step-count
          (step-context-phase context) :begin))
  (let* ((c (world-max-capacity world))
         (bp (world-broad-phase world))
         (static-body-count (body-sim-array-count
                             (solver-set-body-sims
                              (solver-set-array-ref (world-solver-sets world) +static-set+))))
         (total-body-count (get-id-count (world-body-id-pool world)))
         (total-contact-count (get-id-count (world-contact-id-pool world))))
    (setf (capacity-static-shape-count c)
          (max (capacity-static-shape-count c)
               (dynamic-tree-get-proxy-count (broad-phase-tree bp +static-body+)))
          (capacity-dynamic-shape-count c)
          (max (capacity-dynamic-shape-count c)
               (dynamic-tree-get-proxy-count (broad-phase-tree bp +dynamic-body+)))
          (capacity-static-body-count c) (max (capacity-static-body-count c) static-body-count)
          ;; this includes kinematic bodies
          (capacity-dynamic-body-count c)
          (max (capacity-dynamic-body-count c) (- total-body-count static-body-count))
          (capacity-contact-count c) (max (capacity-contact-count c) total-contact-count)))
  (advance-step world))

(defun continue-step-internal (world)
  "b2ContinueStepInternal"
  (declare (type world world))
  (advance-step world))

(defun run-task-batch (world driver)
  "b2RunTaskBatch: hand all but the last task of the current batch to the
world's enqueue callback (the built-in scheduler's when it has one; the serial
fallback runs each task inline), run the last task directly, then wait for the
batch with the finish callback (or the batch semaphore), and for the deferred
tree task when this batch joins it."
  (declare (type world world) (type step-driver driver))
  (let* ((base (step-driver-batch-task-base driver))
         (count (step-driver-batch-task-count driver))
         (last-index (- count 1))
         (handles (step-driver-handles driver))
         (runners (step-driver-task-runners driver))
         (deferred (step-driver-task-deferred driver))
         (scheduler (and (world-use-scheduler world) (world-scheduler world)))
         (enqueue (world-enqueue-task-fcn world))
         (finish (world-finish-task-fcn world))
         (wait-batch nil))
    (declare (type fixnum base count last-index))
    (b2-assert (and (<= 0 last-index) (< last-index +step-task-capacity+)))
    (flet ((finish (handle)
             (if scheduler
                 (scheduler-finish-task scheduler handle)
                 (funcall (the function finish) handle))))
      (dotimes (i last-index)
        (let ((slot (+ base i))
              (handle nil))
          (if (< (step-driver-driver-enqueue-count driver) +max-tasks+)
              (progn
                (setf handle (if scheduler
                                 (scheduler-enqueue-task scheduler (svref runners slot))
                                 (funcall (the function enqueue) (svref runners slot))))
                (incf (step-driver-driver-enqueue-count driver)))
              (%run-step-task driver slot))
          (if (= 1 (sbit deferred slot))
              (progn
                (b2-assert (null (step-driver-tree-task driver)))
                (setf (step-driver-tree-task driver) handle
                      (svref handles i) nil))
              (setf (svref handles i) handle
                    wait-batch t))))
      (let ((last-slot (+ base last-index)))
        (setf wait-batch (or wait-batch (= 0 (sbit deferred last-slot))))
        (%run-step-task driver last-slot))
      (cond ((step-driver-use-finish driver)
             (dotimes (i last-index)
               (let ((handle (svref handles i)))
                 (when handle
                   (finish handle)
                   (setf (svref handles i) nil)))))
            (wait-batch
             (sb-thread:wait-on-semaphore (step-driver-batch-semaphore driver))))
      (when (step-driver-join-tree driver)
        (if (step-driver-use-finish driver)
            (when (step-driver-tree-task driver)
              (finish (step-driver-tree-task driver)))
            (sb-thread:wait-on-semaphore (step-driver-tree-semaphore driver)))
        (setf (step-driver-tree-task driver) nil))))
  nil)

(defun world-step (world-id time-step sub-step-count)
  "b2World_Step: advance the world by TIME-STEP seconds with SUB-STEP-COUNT
sub-steps: update the broad-phase pairs, collide, solve, continuous collision,
sensors. Runs with IEEE non-trapping arithmetic, as box2d, on the world's
workers (the built-in scheduler is made on the first step)."
  (declare (type world-id world-id) (type single-float time-step) (type fixnum sub-step-count))
  (%api-block
    (check-input %api (valid-float-p time-step))
    (let ((world (get-world-from-id world-id)))
      (b2-assert (not (world-locked world)))
      (when (world-locked world)
        (return-from %api nil))
      (when (world-use-scheduler world)
        (unless (world-scheduler world)
          (let ((scheduler (create-scheduler (world-worker-count world))))
            (setf (world-scheduler world) scheduler
                  (world-user-task-context world) scheduler)))
        (reset-scheduler (world-scheduler world)))
      (let ((driver (%driver world)))
        (setf (step-driver-tree-task driver) nil
              (step-driver-driver-enqueue-count driver) 0
              (step-driver-use-finish driver) (and (world-finish-task-fcn world) t)
              (step-driver-signal-semaphores driver) (not (world-finish-task-fcn world)))
        (with-ieee-arithmetic ()
          (let ((batch (start-step world time-step sub-step-count)))
            (loop while batch
                  do (run-task-batch world driver)
                     (setf batch (continue-step-internal world)))))
        (b2-assert (null (step-driver-tree-task driver)))
        (setf (step-driver-enqueue-count driver) (step-driver-driver-enqueue-count driver))
        nil))))

(defun %batch-or-empty (world batch-p)
  (let ((batch (step-driver-task-batch (%driver world))))
    (unless batch-p
      (setf (task-batch-count batch) 0 (task-batch-join-count batch) 0))
    batch))

(defun world-begin-step (world-id time-step sub-step-count)
  "b2World_BeginStep: start a step whose tasks the caller runs. Returns a
TASK-BATCH (owned by the world, valid until the next call): run its COUNT
tasks (each TASK-FCN is a (lambda ())) and wait for its JOIN-COUNT join tasks,
then call WORLD-CONTINUE-STEP. A count of 0 means the step is done. NIL for
invalid input or a locked world (box2d's empty batch). The tasks may run on
any threads, in any order; each sets up box2d's float environment itself. A
DEFERRED task (the tree rebuild) need only be finished when a later batch
lists it among its join tasks."
  (declare (type world-id world-id) (type single-float time-step) (type fixnum sub-step-count))
  (%api-block
    (check-input %api (valid-float-p time-step) nil)
    (let ((world (get-world-from-id world-id)))
      (when (world-locked world)
        (return-from %api nil))
      (setf (step-driver-use-finish (%driver world)) nil
            (step-driver-signal-semaphores (%driver world)) nil)
      (%batch-or-empty world (start-step world time-step sub-step-count)))))

(defun world-continue-step (world-id)
  "b2World_ContinueStep: after the caller ran the previous batch, advance to
the next one (see WORLD-BEGIN-STEP)."
  (declare (type world-id world-id))
  (let* ((world (get-world-from-id world-id))
         (context (world-step-context world)))
    (b2-assert (and (world-locked world) (not (eq (step-context-phase context) :idle))))
    (if (eq (step-context-phase context) :idle)
        nil
        (%batch-or-empty world (continue-step-internal world)))))

;;; ======================================================================
;;; Bounds and events

(defun compute-world-bounds (world)
  "b2ComputeWorldBounds: the union of the broad-phase root bounds over the body
types, as (values lx ly ux uy have-bounds); HAVE-BOUNDS is NIL (and the box
zero) when no tree holds a proxy."
  (declare (type world world))
  (let ((have-bounds nil)
        (lx 0f0) (ly 0f0) (ux 0f0) (uy 0f0))
    (declare (type single-float lx ly ux uy))
    (dotimes (i +body-type-count+)
      (let ((tree (broad-phase-tree (world-broad-phase world) i)))
        (unless (= 0 (dynamic-tree-get-proxy-count tree))
          (vlet* (((tree-bounds aabb) (dynamic-tree-get-root-bounds tree)))
            (if have-bounds
                (setf (values lx ly ux uy) (aabb-union (aabb lx ly ux uy) tree-bounds))
                (setf (values lx ly ux uy) tree-bounds))
            (setf have-bounds t)))))
    (values lx ly ux uy have-bounds)))

(defun world-get-bounds (world-id)
  "b2World_GetBounds: four values lx ly ux uy (zero for an empty or locked world)."
  (declare (type world-id world-id))
  (let ((world (%unlocked-world-from-id world-id)))
    (if (null world)
        (aabb 0f0 0f0 0f0 0f0)
        (multiple-value-bind (lx ly ux uy) (compute-world-bounds world)
          (aabb lx ly ux uy)))))

(defun world-get-body-events (world-id)
  "b2World_GetBodyEvents: the world's BODY-MOVE-EVENT-ARRAY (NIL if locked)."
  (declare (type world-id world-id))
  (let ((world (get-world-from-id world-id)))
    (b2-assert (not (world-locked world)))
    (if (world-locked world) nil (world-body-move-events world))))

(defun world-get-sensor-events (world-id)
  "b2World_GetSensorEvents: (values begin-events end-events): the
sensor-begin-touch-event-array and the previous step's
sensor-end-touch-event-array (NIL NIL if locked)."
  (declare (type world-id world-id))
  (let ((world (get-world-from-id world-id)))
    (b2-assert (not (world-locked world)))
    (if (world-locked world)
        (values nil nil)
        ;; Careful to use previous buffer
        (let ((end-event-array-index (- 1 (world-end-event-array-index world))))
          (values (world-sensor-begin-events world)
                  (svref (world-sensor-end-events world) end-event-array-index))))))

(defun world-get-contact-events (world-id)
  "b2World_GetContactEvents: (values begin-events end-events hit-events): the
contact-begin-touch-event-array, the previous step's
contact-end-touch-event-array and the contact-hit-event-array (NILs if locked)."
  (declare (type world-id world-id))
  (let ((world (get-world-from-id world-id)))
    (b2-assert (not (world-locked world)))
    (if (world-locked world)
        (values nil nil nil)
        ;; Careful to use previous buffer
        (let ((end-event-array-index (- 1 (world-end-event-array-index world))))
          (values (world-contact-begin-events world)
                  (svref (world-contact-end-events world) end-event-array-index)
                  (world-contact-hit-events world))))))

(defun world-get-joint-events (world-id)
  "b2World_GetJointEvents: the world's JOINT-EVENT-ARRAY (NIL if locked)."
  (declare (type world-id world-id))
  (let ((world (get-world-from-id world-id)))
    (b2-assert (not (world-locked world)))
    (if (world-locked world) nil (world-joint-events world))))

;;; ======================================================================
;;; Id checks

(defun world-is-valid (id)
  "b2World_IsValid"
  (declare (type world-id id))
  (let ((index1 (world-id-index1 id)))
    (if (or (< index1 1) (< +max-worlds+ index1))
        nil
        (let ((world (svref *worlds* (1- index1))))
          (if (/= (%world-slot-id world) (1- index1))
              ;; world is not allocated
              nil
              (= (world-id-generation id) (%world-slot-generation world)))))))

(defmacro %with-id-world ((world world0) &body body)
  "The checks shared by the b2X_IsValid functions: the slot WORLD0 must hold
that world, else NIL."
  `(if (<= +max-worlds+ ,world0)
       nil
       (let ((,world (svref *worlds* ,world0)))
         (if (or (null ,world) (/= (world-world-id ,world) ,world0))
             ;; world is free (a never used slot has no bodies, shapes ...)
             nil
             (progn ,@body)))))

(defun body-is-valid (id)
  "b2Body_IsValid"
  (declare (type body-id id))
  (%with-id-world (world (body-id-world0 id))
    (let ((index1 (body-id-index1 id)))
      (if (or (< index1 1) (< (body-array-count (world-bodies world)) index1))
          ;; invalid index
          nil
          (let ((body (body-array-ref (world-bodies world) (1- index1))))
            (cond ((= (body-set-index body) +null-index+) nil) ; this was freed
                  (t (b2-assert (/= (body-local-index body) +null-index+))
                     ;; an orphaned id has an old generation
                     (= (body-generation body) (body-id-generation id)))))))))

(defun shape-is-valid (id)
  "b2Shape_IsValid"
  (declare (type shape-id id))
  (%with-id-world (world (shape-id-world0 id))
    (let ((shape-id (1- (shape-id-index1 id))))
      (if (or (< shape-id 0) (<= (shape-array-count (world-shapes world)) shape-id))
          nil
          (let ((shape (shape-array-ref (world-shapes world) shape-id)))
            (if (= (shape-id shape) +null-index+)
                nil                     ; shape is free
                (progn (b2-assert (= (shape-id shape) shape-id))
                       (= (shape-id-generation id) (shape-generation shape)))))))))

(defun chain-is-valid (id)
  "b2Chain_IsValid"
  (declare (type chain-id id))
  (%with-id-world (world (chain-id-world0 id))
    (let ((chain-id (1- (chain-id-index1 id))))
      (if (or (< chain-id 0) (<= (chain-shape-array-count (world-chain-shapes world)) chain-id))
          nil
          (let ((chain (chain-shape-array-ref (world-chain-shapes world) chain-id)))
            (if (= (chain-shape-id chain) +null-index+)
                nil                     ; chain is free
                (progn (b2-assert (= (chain-shape-id chain) chain-id))
                       (= (chain-id-generation id) (chain-shape-generation chain)))))))))

(defun joint-is-valid (id)
  "b2Joint_IsValid"
  (declare (type joint-id id))
  (%with-id-world (world (joint-id-world0 id))
    (let ((joint-id (1- (joint-id-index1 id))))
      (if (or (< joint-id 0) (<= (joint-array-count (world-joints world)) joint-id))
          nil
          (let ((joint (joint-array-ref (world-joints world) joint-id)))
            (if (= (joint-joint-id joint) +null-index+)
                nil                     ; joint is free
                (progn (b2-assert (= (joint-joint-id joint) joint-id))
                       (= (joint-id-generation id) (joint-generation joint)))))))))

(defun contact-is-valid (id)
  "b2Contact_IsValid"
  (declare (type contact-id id))
  (%with-id-world (world (contact-id-world0 id))
    (let ((contact-id (1- (contact-id-index1 id))))
      (if (or (< contact-id 0) (<= (contact-array-count (world-contacts world)) contact-id))
          nil
          (let ((contact (contact-array-ref (world-contacts world) contact-id)))
            (if (= (contact-contact-id contact) +null-index+)
                nil                     ; contact is free
                (progn (b2-assert (= (contact-contact-id contact) contact-id))
                       (= (contact-id-generation id) (contact-generation contact)))))))))

;;; ======================================================================
;;; Settings

(defmacro %with-unlocked-world ((world world-id) &body body)
  "b2GetWorldFromId; B2_ASSERT(locked == false); if locked return. Returns NIL."
  `(let ((,world (get-world-from-id ,world-id)))
     (b2-assert (not (world-locked ,world)))
     (unless (world-locked ,world)
       ,@body)
     nil))

(defun world-enable-sleeping (world-id flag)
  "b2World_EnableSleeping: disabling sleep wakes every sleeping set."
  (declare (type world-id world-id))
  (%with-unlocked-world (world world-id)
    (unless (eq (and flag t) (world-enable-sleep world))
      (setf (world-enable-sleep world) (and flag t))
      (unless flag
        (loop for i from +first-sleeping-set+ below (solver-set-array-count (world-solver-sets world))
              do (let ((set (solver-set-array-ref (world-solver-sets world) i)))
                   (when (> (body-sim-array-count (solver-set-body-sims set)) 0)
                     (wake-solver-set world i))))))))

(defun world-is-sleeping-enabled (world-id)
  "b2World_IsSleepingEnabled"
  (world-enable-sleep (get-world-from-id world-id)))

(defun world-set-warm-starting-enabled (world-id flag)
  "b2World_EnableWarmStarting (named with * because WORLD-ENABLE-WARM-STARTING
is the slot accessor)."
  (declare (type world-id world-id))
  (%with-unlocked-world (world world-id)
    (setf (world-enable-warm-starting world) (and flag t))))

(defun world-is-warm-starting-enabled (world-id)
  "b2World_IsWarmStartingEnabled"
  (world-enable-warm-starting (get-world-from-id world-id)))

(defun world-enable-sse2-fallback (world-id flag)
  "b2World_EnableSSE2Fallback: 4-wide contact solving even with AVX2."
  (declare (type world-id world-id))
  (%with-unlocked-world (world world-id)
    (setf (world-simd-width world) (if flag 4 (get-simd-width)))))

(defun world-get-awake-body-count (world-id)
  "b2World_GetAwakeBodyCount"
  (let ((world (get-world-from-id world-id)))
    (body-sim-array-count
     (solver-set-body-sims (solver-set-array-ref (world-solver-sets world) +awake-set+)))))

(defun world-set-continuous-enabled (world-id flag)
  "b2World_EnableContinuous (named with * because WORLD-ENABLE-CONTINUOUS is the
slot accessor)."
  (declare (type world-id world-id))
  (%with-unlocked-world (world world-id)
    (setf (world-enable-continuous world) (and flag t))))

(defun world-is-continuous-enabled (world-id)
  "b2World_IsContinuousEnabled"
  (world-enable-continuous (get-world-from-id world-id)))

(defun world-set-restitution-threshold (world-id value)
  "b2World_SetRestitutionThreshold"
  (declare (type world-id world-id) (type single-float value))
  (%api-block
    (check-input %api (valid-float-p value))
    (%with-unlocked-world (world world-id)
      (setf (world-restitution-threshold world) (clamp value 0f0 most-positive-single-float)))))

(defun world-get-restitution-threshold (world-id)
  "b2World_GetRestitutionThreshold"
  (world-restitution-threshold (get-world-from-id world-id)))

(defun world-set-restitution-iterations (world-id iterations)
  "b2World_SetRestitutionIterations"
  (declare (type world-id world-id) (type fixnum iterations))
  (%api-block
    (check-input %api (>= iterations 0))
    (%with-unlocked-world (world world-id)
      (setf (world-restitution-iterations world)
            (clamp-int iterations 0 +max-restitution-iterations+)))))

(defun world-get-restitution-iterations (world-id)
  "b2World_GetRestitutionIterations"
  (world-restitution-iterations (get-world-from-id world-id)))

(defun world-set-restitution-propagation-enabled (world-id flag)
  "b2World_EnableRestitutionPropagation (named with * because
WORLD-ENABLE-RESTITUTION-PROPAGATION is the slot accessor)."
  (declare (type world-id world-id))
  (%with-unlocked-world (world world-id)
    (setf (world-enable-restitution-propagation world) (and flag t))))

(defun world-is-restitution-propagation-enabled (world-id)
  "b2World_IsRestitutionPropagationEnabled"
  (world-enable-restitution-propagation (get-world-from-id world-id)))

(defun world-set-hit-event-threshold (world-id value)
  "b2World_SetHitEventThreshold"
  (declare (type world-id world-id) (type single-float value))
  (%api-block
    (check-input %api (valid-float-p value))
    (%with-unlocked-world (world world-id)
      (setf (world-hit-event-threshold world) (clamp value 0f0 most-positive-single-float)))))

(defun world-get-hit-event-threshold (world-id)
  "b2World_GetHitEventThreshold"
  (world-hit-event-threshold (get-world-from-id world-id)))

(defun world-set-contact-tuning (world-id hertz damping-ratio push-speed)
  "b2World_SetContactTuning"
  (declare (type world-id world-id) (type single-float hertz damping-ratio push-speed))
  (%api-block
    (check-input %api (valid-float-p hertz))
    (check-input %api (valid-float-p damping-ratio))
    (check-input %api (valid-float-p push-speed))
    (%with-unlocked-world (world world-id)
      (setf (world-contact-hertz world) (clamp hertz 0f0 most-positive-single-float)
            (world-contact-damping-ratio world) (clamp damping-ratio 0f0 most-positive-single-float)
            (world-contact-speed world) (clamp push-speed 0f0 most-positive-single-float)))))

(defun world-get-contact-tuning (world-id)
  "b2World_GetContactTuning: (values hertz damping-ratio push-speed)"
  (let ((world (get-world-from-id world-id)))
    (values (world-contact-hertz world) (world-contact-damping-ratio world)
            (world-contact-speed world))))

(defun world-set-contact-recycle-distance (world-id recycle-distance)
  "b2World_SetContactRecycleDistance"
  (declare (type world-id world-id) (type single-float recycle-distance))
  (%api-block
    (check-input %api (valid-float-p recycle-distance))
    (%with-unlocked-world (world world-id)
      (setf (world-contact-recycle-distance world)
            (clamp recycle-distance 0f0 most-positive-single-float)))))

(defun world-get-contact-recycle-distance (world-id)
  "b2World_GetContactRecycleDistance"
  (world-contact-recycle-distance (get-world-from-id world-id)))

(defun world-set-max-linear-speed (world-id maximum-linear-speed)
  "b2World_SetMaxLinearSpeed"
  (declare (type world-id world-id) (type single-float maximum-linear-speed))
  (%api-block
    (check-input %api (and (valid-float-p maximum-linear-speed) (> maximum-linear-speed 0f0)))
    (%with-unlocked-world (world world-id)
      (setf (world-max-linear-speed world) maximum-linear-speed))))

(defun world-get-max-linear-speed (world-id)
  "b2World_GetMaxLinearSpeed"
  (world-max-linear-speed (get-world-from-id world-id)))

(defun world-get-counters (world-id &optional (counters (make-counters)))
  "b2World_GetCounters: fill COUNTERS (the destination, last argument) and
return it. BYTE-COUNT and STACK-USED are 0 (no C allocator, no arena)."
  (declare (type world-id world-id) (type counters counters))
  (let* ((world (get-world-from-id world-id))
         (bp (world-broad-phase world))
         (driver (%driver world))
         (graph (world-constraint-graph world)))
    (setf (counters-body-count counters) (get-id-count (world-body-id-pool world))
          (counters-shape-count counters) (get-id-count (world-shape-id-pool world))
          (counters-contact-count counters) (get-id-count (world-contact-id-pool world))
          (counters-joint-count counters) (get-id-count (world-joint-id-pool world))
          (counters-island-count counters) (get-id-count (world-island-id-pool world))
          (counters-static-tree-height counters)
          (dynamic-tree-get-height (broad-phase-tree bp +static-body+))
          (counters-tree-height counters)
          (max (dynamic-tree-get-height (broad-phase-tree bp +dynamic-body+))
               (dynamic-tree-get-height (broad-phase-tree bp +kinematic-body+)))
          (counters-stack-used counters) 0
          (counters-byte-count counters) 0
          (counters-task-count counters) (step-driver-task-count driver)
          (counters-enqueue-count counters) (step-driver-enqueue-count driver))
    (setf (counters-recycled-contact-count counters) 0)
    (dotimes (i (world-worker-count world))
      (incf (counters-recycled-contact-count counters)
            (task-context-recycled-contact-count
             (task-context-array-ref (world-task-contexts world) i))))
    (setf (counters-awake-contact-count counters) 0)
    (dotimes (i +graph-color-count+)
      (let ((color (graph-color graph i)))
        (setf (aref (counters-color-counts counters) i)
              (+ (contact-sim-array-count (graph-color-contact-sims color))
                 (joint-sim-array-count (graph-color-joint-sims color))))
        (incf (counters-awake-contact-count counters)
              (contact-sim-array-count (graph-color-contact-sims color)))))
    (incf (counters-awake-contact-count counters)
          (contact-sim-array-count
           (solver-set-contact-sims (solver-set-array-ref (world-solver-sets world) +awake-set+))))
    counters))

(defun world-get-max-capacity (world-id &optional (capacity (make-capacity)))
  "b2World_GetMaxCapacity: copy the high-water capacities into CAPACITY (the
destination) and return it. ARENA-BYTE-COUNT stays 0 (no arena)."
  (declare (type world-id world-id) (type capacity capacity))
  (copy-capacity-into capacity (world-max-capacity (get-world-from-id world-id)))
  capacity)

(defun world-set-user-data (world-id user-data)
  "b2World_SetUserData"
  (setf (world-user-data (get-world-from-id world-id)) user-data)
  nil)

(defun world-get-user-data (world-id)
  "b2World_GetUserData"
  (world-user-data (get-world-from-id world-id)))

(defun world-set-friction-callback (world-id callback)
  "b2World_SetFrictionCallback: CALLBACK is a FRICTION-CALLBACK or NIL."
  (declare (type (or null function) callback))
  (let ((world (get-world-from-id world-id)))
    (unless (world-locked world)
      (setf (world-friction-callback world) callback)))
  nil)

(defun world-set-restitution-callback (world-id callback)
  "b2World_SetRestitutionCallback: CALLBACK is a RESTITUTION-CALLBACK or NIL."
  (declare (type (or null function) callback))
  (let ((world (get-world-from-id world-id)))
    (unless (world-locked world)
      (setf (world-restitution-callback world) callback)))
  nil)

(defun world-set-worker-count (world-id count)
  "b2World_SetWorkerCount: change the worker count (clamped to [1,
B2_MAX_WORKERS]). A serial world with COUNT > 1 switches to the built-in
scheduler; an existing scheduler is stopped (its threads joined) and made
again with the new count on the next step."
  (declare (type world-id world-id) (type fixnum count))
  (let ((world (%unlocked-world-from-id world-id)))
    (when world
      (let ((clamped-count (clamp-int count 1 +max-workers+)))
        (unless (= clamped-count (world-worker-count world))
          (when (and (eq (world-enqueue-task-fcn world) #'%default-add-task-fcn) (> clamped-count 1))
            (setf (world-use-scheduler world) t
                  (world-enqueue-task-fcn world) #'scheduler-enqueue-task
                  (world-finish-task-fcn world) #'scheduler-finish-task))
          (destroy-worker-contexts world)
          (setf (world-worker-count world) clamped-count)
          (create-worker-contexts world)
          ;; The scheduler will be recreated on the next world step.
          (%destroy-world-scheduler world)))))
  nil)

(defun world-get-worker-count (world-id)
  "b2World_GetWorkerCount: the worker count (0 if the world is locked)."
  (declare (type world-id world-id))
  (let ((world (%unlocked-world-from-id world-id)))
    (if world (world-worker-count world) 0)))

(defun world-set-custom-filter-callback (world-id fcn)
  "b2World_SetCustomFilterCallback: FCN is a CUSTOM-FILTER-CALLBACK or NIL
(its context is closed over)."
  (declare (type (or null function) fcn))
  (setf (world-custom-filter-fcn (get-world-from-id world-id)) fcn)
  nil)

(defun world-set-pre-solve-callback (world-id pre-solve-fcn pre-continuous-fcn)
  "b2World_SetPreSolveCallback: a PRE-SOLVE-CALLBACK and a
PRE-CONTINUOUS-CALLBACK, each possibly NIL (the context is closed over)."
  (declare (type (or null function) pre-solve-fcn pre-continuous-fcn))
  (let ((world (get-world-from-id world-id)))
    (setf (world-pre-solve-fcn world) pre-solve-fcn
          (world-pre-continuous-fcn world) pre-continuous-fcn))
  nil)

(defvfun world-set-gravity (world-id (gravity v2 single-float))
  "b2World_SetGravity"
  (%api-block
    (check-input %api (v2-valid-p gravity))
    (setf (world-gravity (get-world-from-id world-id)) gravity)
    nil))

(defun world-get-gravity (world-id)
  "b2World_GetGravity: two values."
  (world-gravity (get-world-from-id world-id)))

(defun world-rebuild-static-tree (world-id)
  "b2World_RebuildStaticTree: full rebuild; moved proxies keep their flag.
For internal testing, not optimised (allocates)."
  (declare (type world-id world-id))
  (%with-unlocked-world (world world-id)
    (let* ((static-tree (broad-phase-tree (world-broad-phase world) +static-body+))
           (moved-count 0)
           (moved-proxies (make-array 0 :element-type 'i32))
           (proxy-count (dynamic-tree-get-proxy-count static-tree)))
      (when (has-tree-moved static-tree)
        (setf moved-proxies (make-array proxy-count :element-type 'i32 :initial-element 0)
              moved-count (dynamic-tree-gather-moved-proxies static-tree moved-proxies)))
      (dynamic-tree-rebuild static-tree t)
      (dotimes (i moved-count)
        (dynamic-tree-mark-proxy-moved-serial static-tree (aref moved-proxies i))))))

;;; ======================================================================
;;; Validation (B2_ENABLE_VALIDATION). VALIDATE-* are no-ops unless
;;; :LOOM-BOX2D-DEBUG is on *FEATURES* at compile time, as in box2d's release
;;; builds; %VALIDATE-* always check (with ASSERT) and are callable from tests.

(defmacro %v (form)
  `(assert ,form))

(defun %validate-connectivity (world)
  "b2ValidateConnectivity: island graph connectivity of every body."
  (declare (type world world))
  (let ((bodies (world-bodies world)))
    (dotimes (body-index (body-array-count bodies))
      (let ((body (body-array-ref bodies body-index)))
        (if (= (body-id body) +null-index+)
            (%v (id-free-p (world-body-id-pool world) body-index))
            (progn
              (%v (not (id-free-p (world-body-id-pool world) body-index)))
              (%v (= body-index (body-id body)))
              ;; Need to get the root island because islands are not merged until the next time step
              (let ((body-island-id (body-island-id body))
                    (body-set-index (body-set-index body))
                    (contact-key (body-head-contact-key body)))
                (loop while (/= contact-key +null-index+) do
                  (let* ((contact-id (ash contact-key -1))
                         (edge-index (logand contact-key 1))
                         (contact (contact-array-ref (world-contacts world) contact-id))
                         (touching (/= 0 (logand (contact-flags contact) +contact-touching-flag+))))
                    (if touching
                        (when (/= body-set-index +static-set+)
                          (%v (= (contact-island-id contact) body-island-id)))
                        (%v (= (contact-island-id contact) +null-index+)))
                    (setf contact-key (contact-edge-next-key contact edge-index))))
                (let ((joint-key (body-head-joint-key body)))
                  (loop while (/= joint-key +null-index+) do
                    (let* ((joint-id (ash joint-key -1))
                           (edge-index (logand joint-key 1))
                           (joint (joint-array-ref (world-joints world) joint-id))
                           (other-edge-index (logxor edge-index 1))
                           (other-body (body-array-ref (world-bodies world)
                                                       (joint-edge-body-id joint other-edge-index))))
                      (cond ((or (= body-set-index +disabled-set+)
                                 (= (body-set-index other-body) +disabled-set+))
                             (%v (= (joint-island-id joint) +null-index+)))
                            ((= body-set-index +static-set+)
                             ;; Intentional nesting
                             (when (= (body-set-index other-body) +static-set+)
                               (%v (= (joint-island-id joint) +null-index+))))
                            ((and (/= (body-type body) +dynamic-body+)
                                  (/= (body-type other-body) +dynamic-body+))
                             (%v (= (joint-island-id joint) +null-index+)))
                            (t (%v (= (joint-island-id joint) body-island-id))))
                      (setf joint-key (joint-edge-next-key joint edge-index)))))))))))
  nil)

(defun %validate-solver-sets (world)
  "b2ValidateSolverSets: solver sets and the constraint graph, not island
connectivity."
  (declare (type world world))
  (%v (= (get-id-capacity (world-body-id-pool world)) (body-array-count (world-bodies world))))
  (%v (= (get-id-capacity (world-contact-id-pool world)) (contact-array-count (world-contacts world))))
  (%v (= (get-id-capacity (world-joint-id-pool world)) (joint-array-count (world-joints world))))
  (%v (= (get-id-capacity (world-island-id-pool world)) (island-array-count (world-islands world))))
  (%v (= (get-id-capacity (world-solver-set-id-pool world))
         (solver-set-array-count (world-solver-sets world))))
  (let ((active-set-count 0) (total-body-count 0) (total-joint-count 0)
        (total-contact-count 0) (total-island-count 0)
        (bodies (world-bodies world)))
    (dotimes (set-index (solver-set-array-count (world-solver-sets world)))
      (let* ((set (solver-set-array-ref (world-solver-sets world) set-index))
             (body-sims (solver-set-body-sims set))
             (contact-sims (solver-set-contact-sims set))
             (joint-sims (solver-set-joint-sims set))
             (island-sims (solver-set-island-sims set))
             (state-count (body-state-array-count (solver-set-body-states set))))
        (if (/= (solver-set-set-index set) +null-index+)
            (progn
              (incf active-set-count)
              (cond ((= set-index +static-set+)
                     (%v (= 0 (contact-sim-array-count contact-sims)))
                     (%v (= 0 (int-array-count island-sims)))
                     (%v (= 0 state-count)))
                    ((= set-index +disabled-set+)
                     (%v (= 0 (int-array-count island-sims)))
                     (%v (= 0 state-count)))
                    ((= set-index +awake-set+)
                     (%v (= (body-sim-array-count body-sims) state-count))
                     (%v (= 0 (joint-sim-array-count joint-sims))))
                    (t (%v (= 0 state-count))))
              ;; Validate bodies
              (incf total-body-count (body-sim-array-count body-sims))
              (dotimes (i (body-sim-array-count body-sims))
                (let* ((body-sim (body-sim-array-ref body-sims i))
                       (body-id (body-sim-body-id body-sim)))
                  (%v (and (<= 0 body-id) (< body-id (body-array-count bodies))))
                  (let* ((body (body-array-ref bodies body-id))
                         (synced-flags (logandc2 (body-flags body)
                                                 (logior +is-fast+ +body-transient-flags+))))
                    (%v (= (body-set-index body) set-index))
                    (%v (= (body-local-index body) i))
                    (%v (= (logand (body-sim-flags body-sim) synced-flags) synced-flags))
                    ;; b2GetBodyState: only awake bodies have a state
                    (when (= (body-set-index body) +awake-set+)
                      (let ((state-flags (body-state-flags
                                          (body-state-array-data
                                           (solver-set-body-states
                                            (solver-set-array-ref (world-solver-sets world)
                                                                  +awake-set+)))
                                          (body-local-index body))))
                        (%v (= (logand state-flags synced-flags) synced-flags))))
                    (when (= (body-type body) +dynamic-body+)
                      (%v (/= 0 (logand (body-flags body) +dynamic-flag+))))
                    (when (= set-index +disabled-set+)
                      (%v (= (body-head-contact-key body) +null-index+)))
                    ;; Validate body shapes
                    (let ((prev-shape-id +null-index+)
                          (shape-id (body-head-shape-id body)))
                      (loop while (/= shape-id +null-index+) do
                        (let ((shape (shape-array-ref (world-shapes world) shape-id)))
                          (%v (= (shape-id shape) shape-id))
                          (%v (= (shape-prev-shape-id shape) prev-shape-id))
                          (cond ((= set-index +disabled-set+)
                                 (%v (= (shape-proxy-key shape) +null-index+)))
                                ((= set-index +static-set+)
                                 (%v (= (proxy-type (shape-proxy-key shape)) +static-body+)))
                                (t (let ((proxy-type (proxy-type (shape-proxy-key shape))))
                                     (%v (or (= proxy-type +kinematic-body+)
                                             (= proxy-type +dynamic-body+))))))
                          (setf prev-shape-id shape-id
                                shape-id (shape-next-shape-id shape)))))
                    ;; Validate body contacts
                    (let ((contact-key (body-head-contact-key body)))
                      (loop while (/= contact-key +null-index+) do
                        (let* ((contact-id (ash contact-key -1))
                               (edge-index (logand contact-key 1))
                               (contact (contact-array-ref (world-contacts world) contact-id)))
                          (%v (/= (contact-set-index contact) +static-set+))
                          (%v (or (= (contact-edge-body-id contact 0) body-id)
                                  (= (contact-edge-body-id contact 1) body-id)))
                          (setf contact-key (contact-edge-next-key contact edge-index)))))
                    ;; Validate body joints
                    (let ((joint-key (body-head-joint-key body)))
                      (loop while (/= joint-key +null-index+) do
                        (let* ((joint-id (ash joint-key -1))
                               (edge-index (logand joint-key 1))
                               (joint (joint-array-ref (world-joints world) joint-id))
                               (other-edge-index (logxor edge-index 1))
                               (other-body (body-array-ref
                                            bodies (joint-edge-body-id joint other-edge-index))))
                          (cond ((or (= set-index +disabled-set+)
                                     (= (body-set-index other-body) +disabled-set+))
                                 (%v (= (joint-set-index joint) +disabled-set+)))
                                ((and (= set-index +static-set+)
                                      (= (body-set-index other-body) +static-set+))
                                 (%v (= (joint-set-index joint) +static-set+)))
                                ((and (/= (body-type body) +dynamic-body+)
                                      (/= (body-type other-body) +dynamic-body+))
                                 (%v (= (joint-set-index joint) +static-set+)))
                                ((= set-index +awake-set+)
                                 (%v (= (joint-set-index joint) +awake-set+)))
                                ((>= set-index +first-sleeping-set+)
                                 (%v (= (joint-set-index joint) set-index))))
                          (let ((joint-sim (get-joint-sim world joint)))
                            (%v (= (joint-sim-joint-id joint-sim) joint-id))
                            (%v (= (joint-sim-body-id-a joint-sim) (joint-edge-body-id joint 0)))
                            (%v (= (joint-sim-body-id-b joint-sim) (joint-edge-body-id joint 1))))
                          (setf joint-key (joint-edge-next-key joint edge-index))))))))
              ;; Validate contacts
              (incf total-contact-count (contact-sim-array-count contact-sims))
              (dotimes (i (contact-sim-array-count contact-sims))
                (let* ((contact-sim (contact-sim-array-ref contact-sims i))
                       (contact (contact-array-ref (world-contacts world)
                                                   (contact-sim-contact-id contact-sim))))
                  (when (= set-index +awake-set+)
                    ;; non-touching if awake, or not transferred yet
                    (%v (or (= 0 (manifold-point-count (contact-sim-manifold contact-sim)))
                            (/= 0 (logand (contact-sim-sim-flags contact-sim)
                                          +sim-started-touching+)))))
                  (%v (= (contact-set-index contact) set-index))
                  (%v (= (contact-color-index contact) +null-index+))
                  (%v (= (contact-local-index contact) i))
                  (let ((edge-body-a (body-array-ref bodies (contact-edge-body-id contact 0)))
                        (edge-body-b (body-array-ref bodies (contact-edge-body-id contact 1))))
                    (%v (= (contact-sim-encoded-body-sim-a contact-sim)
                           (encode-body-sim-index edge-body-a)))
                    (%v (= (contact-sim-encoded-body-sim-b contact-sim)
                           (encode-body-sim-index edge-body-b))))))
              ;; Validate joints
              (incf total-joint-count (joint-sim-array-count joint-sims))
              (dotimes (i (joint-sim-array-count joint-sims))
                (let* ((joint-sim (joint-sim-array-ref joint-sims i))
                       (joint (joint-array-ref (world-joints world) (joint-sim-joint-id joint-sim))))
                  (%v (= (joint-set-index joint) set-index))
                  (%v (= (joint-color-index joint) +null-index+))
                  (%v (= (joint-local-index joint) i))))
              ;; Validate islands
              (incf total-island-count (int-array-count island-sims))
              (dotimes (i (int-array-count island-sims))
                (let ((island (island-array-ref (world-islands world) (int-array-ref island-sims i))))
                  (%v (= (island-set-index island) set-index))
                  (%v (= (island-local-index island) i)))))
            (progn
              (%v (= 0 (body-sim-array-count body-sims)))
              (%v (= 0 (contact-sim-array-count contact-sims)))
              (%v (= 0 (joint-sim-array-count joint-sims)))
              (%v (= 0 (int-array-count island-sims)))
              (%v (= 0 state-count))))))
    (%v (= active-set-count (get-id-count (world-solver-set-id-pool world))))
    (%v (= total-body-count (get-id-count (world-body-id-pool world))))
    (%v (= total-island-count (get-id-count (world-island-id-pool world))))
    ;; Validate constraint graph
    (dotimes (color-index +graph-color-count+)
      (let* ((color (graph-color (world-constraint-graph world) color-index))
             (bit-count 0)
             (contact-sims (graph-color-contact-sims color))
             (joint-sims (graph-color-joint-sims color)))
        (incf total-contact-count (contact-sim-array-count contact-sims))
        (dotimes (i (contact-sim-array-count contact-sims))
          (let* ((contact-sim (contact-sim-array-ref contact-sims i))
                 (contact (contact-array-ref (world-contacts world)
                                             (contact-sim-contact-id contact-sim))))
            ;; touching in the graph, or awaiting transfer to non-touching
            (%v (or (> (manifold-point-count (contact-sim-manifold contact-sim)) 0)
                    (/= 0 (logand (contact-sim-sim-flags contact-sim)
                                  (logior +sim-stopped-touching+ +sim-disjoint+)))))
            (%v (= (contact-set-index contact) +awake-set+))
            (%v (= (contact-color-index contact) color-index))
            (%v (= (contact-local-index contact) i))
            (let* ((body-id-a (contact-edge-body-id contact 0))
                   (body-id-b (contact-edge-body-id contact 1))
                   (edge-body-a (body-array-ref bodies body-id-a))
                   (edge-body-b (body-array-ref bodies body-id-b)))
              (%v (= (contact-sim-encoded-body-sim-a contact-sim) (encode-body-sim-index edge-body-a)))
              (%v (= (contact-sim-encoded-body-sim-b contact-sim) (encode-body-sim-index edge-body-b)))
              (when (< color-index +overflow-index+)
                (%v (eq (get-bit (graph-color-body-set color) body-id-a)
                        (= (body-type edge-body-a) +dynamic-body+)))
                (%v (eq (get-bit (graph-color-body-set color) body-id-b)
                        (= (body-type edge-body-b) +dynamic-body+)))
                (when (= (body-type edge-body-a) +dynamic-body+) (incf bit-count))
                (when (= (body-type edge-body-b) +dynamic-body+) (incf bit-count))))))
        (incf total-joint-count (joint-sim-array-count joint-sims))
        (dotimes (i (joint-sim-array-count joint-sims))
          (let* ((joint-sim (joint-sim-array-ref joint-sims i))
                 (joint (joint-array-ref (world-joints world) (joint-sim-joint-id joint-sim))))
            (%v (= (joint-set-index joint) +awake-set+))
            (%v (= (joint-color-index joint) color-index))
            (%v (= (joint-local-index joint) i))
            (when (< color-index +overflow-index+)
              (let* ((body-id-a (joint-edge-body-id joint 0))
                     (body-id-b (joint-edge-body-id joint 1))
                     (body-a (body-array-ref bodies body-id-a))
                     (body-b (body-array-ref bodies body-id-b)))
                (%v (eq (get-bit (graph-color-body-set color) body-id-a)
                        (= (body-type body-a) +dynamic-body+)))
                (%v (eq (get-bit (graph-color-body-set color) body-id-b)
                        (= (body-type body-b) +dynamic-body+)))
                (when (= (body-type body-a) +dynamic-body+) (incf bit-count))
                (when (= (body-type body-b) +dynamic-body+) (incf bit-count))))))
        ;; Validate the bit population for this graph color
        (%v (= bit-count (count-set-bits (graph-color-body-set color))))))
    (%v (= total-contact-count (get-id-count (world-contact-id-pool world))))
    (%v (= total-contact-count (get-set-count (broad-phase-pair-set (world-broad-phase world)))))
    (%v (= total-joint-count (get-id-count (world-joint-id-pool world)))))
  nil)

(defun %validate-contacts (world)
  "b2ValidateContacts: contact touching status."
  (declare (type world world))
  (let ((contact-count (contact-array-count (world-contacts world)))
        (allocated-contact-count 0))
    (%v (= contact-count (get-id-capacity (world-contact-id-pool world))))
    (dotimes (contact-index contact-count)
      (let ((contact (contact-array-ref (world-contacts world) contact-index)))
        (unless (= (contact-contact-id contact) +null-index+)
          (%v (= (contact-contact-id contact) contact-index))
          (incf allocated-contact-count)
          (let ((touching (/= 0 (logand (contact-flags contact) +contact-touching-flag+)))
                (set-id (contact-set-index contact)))
            (cond ((= set-id +awake-set+)
                   (if touching
                       (%v (and (<= 0 (contact-color-index contact))
                                (< (contact-color-index contact) +graph-color-count+)))
                       (%v (= (contact-color-index contact) +null-index+))))
                  ((>= set-id +first-sleeping-set+)
                   ;; Only touching contacts allowed in a sleeping set
                   (%v touching))
                  (t
                   ;; Sleeping and non-touching contacts belong in the disabled set
                   (%v (and (not touching) (= set-id +disabled-set+)))))
            (let ((contact-sim (get-contact-sim world contact)))
              (%v (= (contact-sim-contact-id contact-sim) contact-index))
              (%v (= (contact-sim-body-id-a contact-sim) (contact-edge-body-id contact 0)))
              (%v (= (contact-sim-body-id-b contact-sim) (contact-edge-body-id contact 1)))
              (%v (eq touching (/= 0 (logand (contact-sim-sim-flags contact-sim)
                                             +sim-touching-flag+))))
              (%v (<= 0 (manifold-point-count (contact-sim-manifold contact-sim)) 2)))))))
    (%v (= allocated-contact-count (get-id-count (world-contact-id-pool world)))))
  nil)

(defun validate-connectivity (world)
  "b2ValidateConnectivity (a no-op without :LOOM-BOX2D-DEBUG)"
  (declare (ignorable world))
  #+loom-box2d-debug (%validate-connectivity world)
  nil)

(defun validate-solver-sets (world)
  "b2ValidateSolverSets (a no-op without :LOOM-BOX2D-DEBUG)"
  (declare (ignorable world))
  #+loom-box2d-debug (%validate-solver-sets world)
  nil)

(defun validate-contacts (world)
  "b2ValidateContacts (a no-op without :LOOM-BOX2D-DEBUG)"
  (declare (ignorable world))
  #+loom-box2d-debug (%validate-contacts world)
  nil)
