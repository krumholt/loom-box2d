;;;; scheduler.lisp -- box2d's built-in task scheduler (scheduler.c, scheduler.h)
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; A world created with a worker count above 1 and no ENQUEUE-TASK callback
;;;; gets one of these on its first step (b2World_Step), as in box2d: WORKER-COUNT
;;;; - 1 persistent sb-thread worker threads plus the stepping thread, which
;;;; helps while it waits in SCHEDULER-FINISH-TASK. Tasks go into a flat array
;;;; of B2_MAX_TASKS slots, reset every step; a worker claims a pending slot with
;;;; a compare-and-swap. An idle worker spins for 50 us (B2_SCHEDULER_SPIN_MILLISECONDS),
;;;; then parks on a semaphore, so no thread spins between steps. The scheduler
;;;; belongs to its world: DESTROY-WORLD and WORLD-SET-WORKER-COUNT stop and join
;;;; its threads (DESTROY-SCHEDULER).
;;;;
;;;; Port notes. box2d's b2EnqueueTaskCallbackFcn passes a void* user context;
;;;; this port's callbacks close over theirs, so the step driver calls
;;;; SCHEDULER-ENQUEUE-TASK / SCHEDULER-FINISH-TASK with the world's scheduler
;;;; directly. A task handle is the slot index (a fixnum, so nothing is boxed).
;;;; Atomics: status words in a (simple-array sb-ext:word) for COMPARE-AND-SWAP,
;;;; counters in sb-ext:word struct slots for ATOMIC-INCF / CAS. box2d's
;;;; sequentially consistent stores become a store plus (BARRIER (:MEMORY)) where
;;;; a later load must not pass it (the sleeper handshake), a plain store
;;;; elsewhere (x86-64 stores are ordered; BARRIER (:WRITE) keeps the compiler
;;;; from moving earlier stores past it).
;;;;
;;;; Each worker thread runs with box2d's float environment: it enters
;;;; WITH-IEEE-ARITHMETIC once, and every step task enters it again (world.lisp),
;;;; so a user task system's threads get it too. The 8-wide solver kernels end
;;;; in VZEROUPPER on whichever thread runs them (loom-math WITH-CLEAN-UPPER).

(in-package #:loom-box2d/internal)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(create-scheduler destroy-scheduler reset-scheduler
            scheduler-enqueue-task scheduler-finish-task)))

(declaim #.*optimize-default*)

(defconstant +scheduler-spin-nanoseconds+ 50000
  "B2_SCHEDULER_SPIN_MILLISECONDS (0.05 ms)")

;; enum b2SchedulerTaskStatus
(defconstant +scheduler-free+ 0)
(defconstant +scheduler-pending+ 1)
(defconstant +scheduler-claimed+ 2)
(defconstant +scheduler-complete+ 3)

(deftype %task-status-array () `(simple-array sb-ext:word (,+max-tasks+)))

(defstruct (scheduler (:constructor %make-scheduler) (:copier nil))
  "b2Scheduler. Slot I of CALLBACKS / STATUS is tasks[I]."
  (threads (make-array +max-workers+ :initial-element nil) :type simple-vector)
  ;; total workers including the stepping thread
  (worker-count 0 :type fixnum)
  ;; threads created = worker-count - 1
  (thread-count 0 :type fixnum)
  (callbacks (make-array +max-tasks+ :initial-element nil) :type simple-vector)
  (status (make-array +max-tasks+ :element-type 'sb-ext:word :initial-element +scheduler-free+)
   :type %task-status-array)
  (next-slot 0 :type sb-ext:word)
  (semaphore (sb-thread:make-semaphore :name "box2d scheduler") :type sb-thread:semaphore)
  (sleeper-count 0 :type sb-ext:word)
  (shutdown 0 :type sb-ext:word))

(declaim (inline %scheduler-now))
(defun %scheduler-now ()
  "Monotonic nanoseconds (b2GetTicks); does not cons."
  (multiple-value-bind (seconds nanoseconds) (sb-unix:clock-gettime sb-unix:clock-monotonic)
    (declare (type (unsigned-byte 40) seconds) (type (unsigned-byte 32) nanoseconds))
    (+ (* seconds 1000000000) nanoseconds)))

(defun %scheduler-has-pending (scheduler)
  "b2SchedulerHasPending"
  (declare (type scheduler scheduler) #.*optimize-hot*)
  (let ((task-count (min (scheduler-next-slot scheduler) +max-tasks+))
        (status (scheduler-status scheduler)))
    (dotimes (i task-count nil)
      (when (= (aref status i) +scheduler-pending+)
        (return t)))))

(defun %scheduler-spin (scheduler)
  "b2SchedulerSpin: spin up to 50 us for work or shutdown; true if there is some."
  (declare (type scheduler scheduler))
  (let ((start (%scheduler-now)))
    (loop
      (when (or (%scheduler-has-pending scheduler) (/= 0 (scheduler-shutdown scheduler)))
        (return t))
      (when (>= (- (%scheduler-now) start) +scheduler-spin-nanoseconds+)
        (return nil))
      (dotimes (i 8)
        (sb-ext:spin-loop-hint)))))

(defun %scheduler-take-sleeper (scheduler)
  "b2SchedulerTakeSleeper: decrement the sleeper count if positive; true if done."
  (declare (type scheduler scheduler))
  (loop
    (let ((sleeper-count (scheduler-sleeper-count scheduler)))
      (when (= sleeper-count 0)
        (return nil))
      (when (= sleeper-count (sb-ext:compare-and-swap (scheduler-sleeper-count scheduler)
                                                      sleeper-count (- sleeper-count 1)))
        (return t)))))

(defun %scheduler-execute-one (scheduler)
  "b2SchedulerExecuteOne: claim and run one pending task; true if one ran."
  (declare (type scheduler scheduler))
  (let ((task-count (min (scheduler-next-slot scheduler) +max-tasks+))
        (status (scheduler-status scheduler)))
    (dotimes (i task-count nil)
      (when (and (= (aref status i) +scheduler-pending+)
                 (= +scheduler-pending+
                    (sb-ext:compare-and-swap (aref status i) +scheduler-pending+ +scheduler-claimed+)))
        (funcall (the function (svref (scheduler-callbacks scheduler) i)))
        (sb-thread:barrier (:write))
        (setf (aref status i) +scheduler-complete+)
        (return t)))))

(defun %scheduler-worker-main (scheduler)
  "b2SchedulerWorkerMain: the loop of a background worker thread."
  (declare (type scheduler scheduler))
  (with-ieee-arithmetic ()
    (loop
      ;; Claim and execute all available work
      (loop while (%scheduler-execute-one scheduler))
      (when (/= 0 (scheduler-shutdown scheduler))
        (return))
      (unless (%scheduler-spin scheduler)
        (sb-ext:atomic-incf (scheduler-sleeper-count scheduler))
        (if (or (%scheduler-has-pending scheduler) (/= 0 (scheduler-shutdown scheduler)))
            (%scheduler-take-sleeper scheduler)
            (sb-thread:wait-on-semaphore (scheduler-semaphore scheduler))))))
  nil)

(defun create-scheduler (worker-count)
  "b2CreateScheduler: a scheduler for WORKER-COUNT workers (the calling thread is
worker 0) with WORKER-COUNT - 1 new threads named box2d_worker_NN."
  (declare (type fixnum worker-count))
  (b2-assert (and (< 0 worker-count) (<= worker-count +max-workers+)))
  (let ((scheduler (%make-scheduler)))
    (setf (scheduler-worker-count scheduler) worker-count
          (scheduler-thread-count scheduler) (- worker-count 1))
    ;; Background threads use indices 1..workerCount-1. Main thread uses index 0.
    (dotimes (i (- worker-count 1))
      (setf (svref (scheduler-threads scheduler) i)
            (sb-thread:make-thread #'%scheduler-worker-main
                                   :name (format nil "box2d_worker_~2,'0d" (+ i 1))
                                   :arguments (list scheduler))))
    scheduler))

(defun destroy-scheduler (scheduler)
  "b2DestroyScheduler: tell the threads to stop, wake them and join them."
  (declare (type scheduler scheduler))
  (setf (scheduler-shutdown scheduler) 1)
  (sb-thread:barrier (:memory))
  ;; Wake all background threads so they see the shutdown flag
  (let ((n (scheduler-thread-count scheduler)))
    (when (> n 0)
      (sb-thread:signal-semaphore (scheduler-semaphore scheduler) n))
    (dotimes (i n)
      (let ((thread (svref (scheduler-threads scheduler) i)))
        (when thread
          (sb-thread:join-thread thread :default nil)
          (setf (svref (scheduler-threads scheduler) i) nil)))))
  nil)

(defun reset-scheduler (scheduler)
  "b2ResetScheduler"
  (declare (type scheduler scheduler))
  (setf (scheduler-next-slot scheduler) 0)
  nil)

(defun scheduler-enqueue-task (scheduler task)
  "b2SchedulerEnqueueTask: queue TASK (a function of no arguments); returns its
handle (the slot index) for SCHEDULER-FINISH-TASK."
  (declare (type scheduler scheduler) (type function task))
  (let ((slot (sb-ext:atomic-incf (scheduler-next-slot scheduler))))
    (b2-assert (< slot +max-tasks+))
    (setf (svref (scheduler-callbacks scheduler) slot) task)
    ;; The status must be published after the callback is written
    (sb-thread:barrier (:write))
    (setf (aref (scheduler-status scheduler) slot) +scheduler-pending+)
    ;; and before the sleeper count is read (a parking worker increments it,
    ;; then looks for pending tasks)
    (sb-thread:barrier (:memory))
    ;; One wake per enqueue is enough: at most one worker picks up each task.
    (when (%scheduler-take-sleeper scheduler)
      (sb-thread:signal-semaphore (scheduler-semaphore scheduler)))
    (the fixnum slot)))

(defun scheduler-finish-task (scheduler handle)
  "b2SchedulerFinishTask: wait for the task HANDLE (NIL: nothing to wait for),
running other pending tasks meanwhile."
  (declare (type scheduler scheduler))
  (when handle
    (let ((status (scheduler-status scheduler))
          (slot handle))
      (declare (type fixnum slot))
      ;; The waiting thread helps execute available work instead of idling.
      (loop until (= (aref status slot) +scheduler-complete+)
            do (unless (%scheduler-execute-one scheduler)
                 (sb-thread:thread-yield)))))
  nil)
