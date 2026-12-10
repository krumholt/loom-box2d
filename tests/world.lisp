;;;; tests for src/world.lisp (golden: tests/golden/world.c)
;;;;
;;;; Every test runs on a fresh world registry, as the C golden program starts
;;;; with an empty b2_worlds. Broad phase and constraint graph creation belong
;;;; to other files; while they are not defined, WITH-WORLD-STUBS supplies no-op
;;;; versions (the default-constructed broad phase and graph are used) and
;;;; removes them afterwards.

(in-package #:loom-box2d/test)

(defmacro with-fresh-worlds (&body body)
  `(let ((*worlds* (make-array +max-worlds+ :initial-element nil)))
     ,@body))

(defun call-with-world-stubs (fn)
  (let ((stubbed '()))
    (dolist (name '(loom-box2d::create-broad-phase loom-box2d::create-graph))
      (unless (fboundp name)
        (setf (fdefinition name) (lambda (object capacity) (declare (ignore object capacity)) nil))
        (push name stubbed)))
    (unwind-protect (funcall fn)
      (mapc #'fmakunbound stubbed))))

(defmacro with-world-stubs (&body body)
  `(call-with-world-stubs (lambda () ,@body)))

(defun world-golden (key)
  (remove-if-not (lambda (form) (eq (first form) key)) (read-golden "world")))

(defun wid (id) (list (world-id-index1 id) (world-id-generation id)))

(defun golden-world-def (which)
  "The world defs of world.c."
  (let ((def (default-world-def)))
    (ecase which
      (:default)
      (:custom
       (setf (world-def-gravity def) (values 1.5f0 -3.25f0)
             (world-def-restitution-threshold def) -2f0
             (world-def-restitution-iterations def) 100
             (world-def-enable-restitution-propagation def) t
             (world-def-hit-event-threshold def) 0.25f0
             (world-def-contact-hertz def) -5f0
             (world-def-contact-damping-ratio def) 3.5f0
             (world-def-contact-speed def) 7f0
             (world-def-maximum-linear-speed def) 123f0
             (world-def-enable-sleep def) nil
             (world-def-enable-continuous def) nil
             (world-def-worker-count def) 4)
       (let ((c (world-def-capacity def)))
         (setf (capacity-static-shape-count c) 40 (capacity-dynamic-shape-count c) 30
               (capacity-static-body-count c) 20 (capacity-dynamic-body-count c) 50
               (capacity-contact-count c) 200)))
      (:workers-100
       (setf (world-def-worker-count def) 100
             (world-def-restitution-iterations def) 5
             (capacity-dynamic-body-count (world-def-capacity def)) 8
             (capacity-contact-count (world-def-capacity def)) 3)))
    def))

(defun world-state (label id)
  "The world in the golden (:create ...) layout."
  (let* ((w (get-world-from-id id))
         (tc (task-context-array-ref (world-task-contexts w) 0))
         (c (world-get-counters id)))
    `(:create ,label :id ,(wid id) :world-id ,(world-world-id w)
      :generation ,(world-generation w) :in-use ,(world-in-use w)
      :capacities (,(body-array-capacity (world-bodies w))
                   ,(solver-set-array-capacity (world-solver-sets w))
                   ,(shape-array-capacity (world-shapes w))
                   ,(aabb-array-capacity (world-fat-aabbs w))
                   ,(chain-shape-array-capacity (world-chain-shapes w))
                   ,(contact-array-capacity (world-contacts w))
                   ,(joint-array-capacity (world-joints w))
                   ,(island-array-capacity (world-islands w))
                   ,(sensor-array-capacity (world-sensors w))
                   ,(body-move-event-array-capacity (world-body-move-events w))
                   ,(sensor-begin-touch-event-array-capacity (world-sensor-begin-events w))
                   ,(sensor-end-touch-event-array-capacity (svref (world-sensor-end-events w) 0))
                   ,(sensor-end-touch-event-array-capacity (svref (world-sensor-end-events w) 1))
                   ,(contact-begin-touch-event-array-capacity (world-contact-begin-events w))
                   ,(contact-end-touch-event-array-capacity (svref (world-contact-end-events w) 0))
                   ,(contact-end-touch-event-array-capacity (svref (world-contact-end-events w) 1))
                   ,(contact-hit-event-array-capacity (world-contact-hit-events w))
                   ,(joint-event-array-capacity (world-joint-events w)))
      :counts (,(body-array-count (world-bodies w))
               ,(solver-set-array-count (world-solver-sets w))
               ,(shape-array-count (world-shapes w))
               ,(contact-array-count (world-contacts w))
               ,(joint-array-count (world-joints w))
               ,(island-array-count (world-islands w))
               ,(sensor-array-count (world-sensors w)))
      :sets ,(loop for i below (solver-set-array-count (world-solver-sets w))
                   collect (let ((s (solver-set-array-ref (world-solver-sets w) i)))
                             (list (solver-set-set-index s)
                                   (body-sim-array-capacity (solver-set-body-sims s))
                                   (body-state-array-capacity (solver-set-body-states s))
                                   (contact-sim-array-capacity (solver-set-contact-sims s))
                                   (joint-sim-array-capacity (solver-set-joint-sims s))
                                   (int-array-capacity (solver-set-island-sims s)))))
      :pools ,(mapcar #'id-pool-next-index
                      (list (world-body-id-pool w) (world-solver-set-id-pool w)
                            (world-shape-id-pool w) (world-chain-id-pool w)
                            (world-contact-id-pool w) (world-joint-id-pool w)
                            (world-island-id-pool w)))
      :values (,@(multiple-value-list (world-gravity w))
               ,(world-hit-event-threshold w) ,(world-restitution-threshold w)
               ,(world-restitution-iterations w) ,(world-enable-restitution-propagation w)
               ,(world-max-linear-speed w) ,(world-contact-speed w) ,(world-contact-hertz w)
               ,(world-contact-damping-ratio w) ,(world-contact-recycle-distance w)
               ,(world-enable-sleep w) ,(world-locked w) ,(world-enable-warm-starting w)
               ,(world-enable-continuous w) ,(world-simd-width w) ,(world-split-island-id w)
               ,(world-end-event-array-index w) ,(world-step-index w))
      :workers ,(world-get-worker-count id)
      :task-contexts (,(sensor-hit-array-capacity (task-context-sensor-hits tc))
                      ,(bit-set-block-capacity (task-context-contact-state-bit-set tc))
                      ,(bit-set-block-capacity (task-context-hit-event-bit-set tc))
                      ,(bit-set-block-capacity (task-context-joint-state-bit-set tc))
                      ,(bit-set-block-capacity (task-context-enlarged-sim-bit-set tc))
                      ,(bit-set-block-capacity (task-context-awake-island-bit-set tc))
                      ,(task-context-has-hit-events tc) ,(task-context-split-island-id tc)
                      ,(bit-set-block-capacity
                        (sensor-task-context-event-bits
                         (sensor-task-context-array-ref (world-sensor-task-contexts w) 0))))
      :counters (,(counters-body-count c) ,(counters-shape-count c) ,(counters-contact-count c)
                 ,(counters-joint-count c) ,(counters-island-count c)
                 ,(counters-static-tree-height c) ,(counters-tree-height c)
                 ,(counters-awake-contact-count c) ,(counters-recycled-contact-count c))
      :awake-body-count ,(world-get-awake-body-count id)
      :bounds ,(multiple-value-list (world-get-bounds id)))))

(defun world-settings (label id)
  "The world's settings in the golden (:settings ...) layout."
  `(:settings ,label :sleeping ,(world-is-sleeping-enabled id)
    :warm-starting ,(world-is-warm-starting-enabled id)
    :continuous ,(world-is-continuous-enabled id)
    :restitution-threshold ,(world-get-restitution-threshold id)
    :restitution-iterations ,(world-get-restitution-iterations id)
    :restitution-propagation ,(world-is-restitution-propagation-enabled id)
    :hit-event-threshold ,(world-get-hit-event-threshold id)
    :contact-tuning ,(multiple-value-list (world-get-contact-tuning id))
    :recycle-distance ,(world-get-contact-recycle-distance id)
    :max-linear-speed ,(world-get-max-linear-speed id)
    :gravity ,(multiple-value-list (world-get-gravity id))
    :workers ,(world-get-worker-count id)
    :simd-width ,(world-simd-width (get-world-from-id id))))

(defmacro check-form (expected got)
  "EXPECTED and GOT are golden-layout plists after a key and a label; report
the first differing key."
  `(let ((e ,expected) (g ,got))
     (incf *checks*)
     (unless (gold-same e g)
       (let ((at (loop for (ek ev) on (cddr e) by #'cddr
                       for (gk gv) on (cddr g) by #'cddr
                       unless (and (eq ek gk) (gold-same ev gv))
                         return (list ek ev gv))))
         (report-failure ',got "~s: ~s differs~%     expected ~s~%     got      ~s"
                         (second e) (first at) (second at) (third at))))))

(deftest world-creation
  (with-fresh-worlds
    (with-world-stubs
      (let* ((creates (world-golden :create))
             (settings (world-golden :settings))
             (id0 (create-world (golden-world-def :default)))
             (id1 (create-world (golden-world-def :custom)))
             (id2 (create-world (golden-world-def :workers-100))))
        (check-form (first creates) (world-state "default" id0))
        (check-form (second creates) (world-state "custom" id1))
        (check-form (third creates) (world-state "workers-100" id2))
        (check-form (first settings) (world-settings "default" id0))
        (check-form (second settings) (world-settings "custom" id1))
        ;; the port always runs one worker
        (is (= 1 (world-worker-count (get-world-from-id id1))))
        (is (= 1 (task-context-array-count (world-task-contexts (get-world-from-id id1)))))
        ;; invalid defs
        (let ((bads (world-golden :bad-def)))
          (flet ((bad (fn)
                   (let ((def (default-world-def)))
                     (funcall fn def)
                     (wid (create-world def)))))
            (is-gold (second (first bads))
                     (bad (lambda (d) (setf (world-def-maximum-linear-speed d) 0f0))))
            (is-gold (second (second bads))
                     (bad (lambda (d) (setf (world-def-restitution-iterations d) -1))))
            (is-gold (second (third bads))
                     (bad (lambda (d) (setf (world-def-contact-hertz d)
                                            (sb-kernel:make-single-float #x7FC00000)))))))
        ;; create-world's initial state passes the validators
        (dolist (id (list id0 id1 id2))
          (let ((w (get-world-from-id id)))
            (loom-box2d::%validate-solver-sets w)
            (loom-box2d::%validate-contacts w)
            (loom-box2d::%validate-connectivity w)))))))

(deftest world-setting-accessors
  (with-fresh-worlds
    (with-world-stubs
      (let* ((golden (world-golden :settings))
             (nan (sb-kernel:make-single-float #x7FC00000))
             (w0 (create-world (golden-world-def :default))))
        (create-world (golden-world-def :custom))
        (create-world (golden-world-def :workers-100))
        (world-enable-sleeping w0 nil)
        (world-enable-warm-starting* w0 nil)
        (world-enable-continuous* w0 nil)
        (world-set-restitution-threshold w0 2.5f0)
        (world-set-restitution-iterations w0 7)
        (world-enable-restitution-propagation* w0 t)
        (world-set-hit-event-threshold w0 0.75f0)
        (world-set-contact-tuning w0 60f0 5f0 2f0)
        (world-set-contact-recycle-distance w0 0.125f0)
        (world-set-max-linear-speed w0 50f0)
        (world-set-gravity w0 (values 0.5f0 -9.8f0))
        (world-set-worker-count w0 6)
        (world-enable-sse2-fallback w0 t)
        (check-form (third golden) (world-settings "set" w0))
        (world-set-restitution-threshold w0 -1f0)
        (world-set-restitution-iterations w0 1000)
        (world-set-hit-event-threshold w0 -3f0)
        (world-set-contact-tuning w0 -1f0 -2f0 -3f0)
        (world-set-contact-recycle-distance w0 -0.5f0)
        (world-set-worker-count w0 0)
        (world-enable-sse2-fallback w0 nil)
        (check-form (fourth golden) (world-settings "clamped" w0))
        (world-set-worker-count w0 1000)
        (world-enable-sleeping w0 t)
        (check-form (fifth golden) (world-settings "workers-1000" w0))
        (world-set-restitution-threshold w0 nan)
        (world-set-restitution-iterations w0 -4)
        (world-set-hit-event-threshold w0 sb-ext:single-float-positive-infinity)
        (world-set-contact-tuning w0 nan 1f0 1f0)
        (world-set-contact-recycle-distance w0 nan)
        (world-set-max-linear-speed w0 0f0)
        (world-set-max-linear-speed w0 -1f0)
        (world-set-gravity w0 (values nan 0f0))
        (check-form (sixth golden) (world-settings "rejected" w0))
        ;; settings without a C golden
        (let ((world (get-world-from-id w0))
              (f1 (lambda (&rest r) (declare (ignore r)) 0.5f0))
              (f2 (lambda (&rest r) (declare (ignore r)) t)))
          (world-set-user-data w0 :hello)
          (is (eq :hello (world-get-user-data w0)))
          (world-set-friction-callback w0 f1)
          (world-set-restitution-callback w0 f1)
          (is (eq f1 (world-friction-callback world)))
          (is (eq f1 (world-restitution-callback world)))
          (world-set-custom-filter-callback w0 f2)
          (world-set-pre-solve-callback w0 f2 nil)
          (is (eq f2 (world-custom-filter-fcn world)))
          (is (eq f2 (world-pre-solve-fcn world)))
          (is (null (world-pre-continuous-fcn world)))
          ;; a locked world ignores setters and reports 0 workers
          (setf (world-locked world) t)
          (world-set-friction-callback w0 nil)
          (is (eq f1 (world-friction-callback world)))
          (is (= 0 (world-get-worker-count w0)))
          (is (null (world-get-body-events w0)))
          (setf (world-locked world) nil)
          ;; event getters on a new world: empty arrays, end events from buffer 1
          (is (= 0 (body-move-event-array-count (world-get-body-events w0))))
          (is (eq (svref (world-contact-end-events world) 1)
                  (nth-value 1 (world-get-contact-events w0))))
          (is (eq (svref (world-sensor-end-events world) 1)
                  (nth-value 1 (world-get-sensor-events w0))))
          (is (eq (world-joint-events world) (world-get-joint-events w0)))
          ;; max capacity of an unstepped world is zero
          (let ((c (world-get-max-capacity w0)))
            (is (= 0 (capacity-contact-count c) (capacity-dynamic-body-count c)))))))))

(deftest world-prepare-step-context
  (with-fresh-worlds
    (with-world-stubs
      (let* ((golden (world-golden :step-context))
             (ws (create-world (default-world-def)))
             (world (get-world-from-id ws))
             (context (world-step-context world)))
        (flet ((check (expected)
                 (destructuring-bind (dt sub-steps &key out) (rest expected)
                   (loom-box2d::%reset-step-context context)
                   (setf (step-context-dt context) (gold dt)
                         (step-context-sub-step-count context) sub-steps)
                   (loom-box2d::prepare-step-context world context)
                   (let ((got (append
                               (list (step-context-sub-step-count context)
                                     (step-context-inv-dt context)
                                     (step-context-h context)
                                     (step-context-inv-h context))
                               (multiple-value-list (step-context-contact-softness context))
                               (multiple-value-list (step-context-static-softness context))
                               (list (step-context-restitution-threshold context)
                                     (step-context-max-linear-velocity context)
                                     (step-context-enable-warm-starting context)
                                     (world-inv-h world) (world-inv-dt world)))))
                     (incf *checks*)
                     (unless (gold-same out got)
                       (report-failure 'prepare-step-context
                                       "dt ~s sub-steps ~s~%     expected ~s~%     got      ~s"
                                       dt sub-steps out got))))))
          (is (= 43 (length golden)))
          (dolist (e (subseq golden 0 35)) (check e))
          (world-set-contact-tuning ws 120f0 2f0 3f0)
          (world-enable-warm-starting* ws nil)
          (world-set-restitution-threshold ws 0.5f0)
          (world-set-max-linear-speed ws 10f0)
          (dolist (e (subseq golden 35 42)) (check e))
          (world-set-contact-tuning ws 0f0 2f0 3f0)
          (check (nth 42 golden)))))))

(deftest world-registry-and-ids
  (with-fresh-worlds
    (with-world-stubs
      (let* ((valid (mapcar #'third (world-golden :valid)))
             (def (default-world-def))
             (w0 (create-world def))
             (w1 (create-world (golden-world-def :custom)))
             (w2 (create-world (golden-world-def :workers-100)))
             (ws (create-world def))
             (results '()))
        (flet ((v (x) (push x results)))
          (is-gold (rest (first (world-golden :ids))) (mapcar #'wid (list w0 w1 w2 ws)))
          (v (world-is-valid w0))
          (v (world-is-valid (make-world-id 0 0)))
          (v (world-is-valid (make-world-id 129 0)))
          (v (world-is-valid (make-world-id (world-id-index1 w0) (1+ (world-id-generation w0)))))
          (v (world-is-valid (make-world-id 50 0)))
          (v (world-is-valid (make-world-id 50 1)))
          (destroy-world w1)
          (v (world-is-valid w1))
          (let ((w1b (create-world def)))
            (is-gold (second (first (world-golden :recreated))) (wid w1b))
            (v (world-is-valid w1b))
            (v (world-is-valid w1))
            (let ((world0 (1- (world-id-index1 w0))))
              (v (body-is-valid (make-body-id 1 world0 0)))
              (v (body-is-valid (make-body-id 0 world0 0)))
              (v (body-is-valid (make-body-id 1 200 0)))
              (v (body-is-valid (make-body-id 1 60 0)))
              (v (shape-is-valid (make-shape-id 1 world0 0)))
              (v (shape-is-valid (make-shape-id 1 60 0)))
              (v (chain-is-valid (make-chain-id 1 world0 0)))
              (v (joint-is-valid (make-joint-id 1 world0 0)))
              (v (contact-is-valid (make-contact-id 1 world0 0))))
            (is-gold valid (reverse results))
            ;; registry accessors
            (is (eq (get-world 0) (get-world-from-id w0)))
            (is (eq (get-world-locked 0) (get-world 0)))
            (setf (world-locked (get-world 0)) t)
            (is (null (get-world-locked 0)))
            (setf (world-locked (get-world 0)) nil)
            ;; fill every slot: the 129th creation returns the null id
            (dolist (id (list w0 w2 ws w1b)) (destroy-world id))
            (let* ((ids (loop repeat +max-worlds+ collect (create-world def)))
                   (extra (create-world def)))
              (is-gold (rest (first (world-golden :full)))
                       (mapcar #'wid (list (nth 0 ids) (nth 1 ids) (nth 2 ids) (nth 3 ids)
                                           (nth 4 ids) (car (last ids)) extra)))
              (mapc #'destroy-world ids))))))))

(deftest world-task-staging
  ;; task.c in its serial form: batches, the deferred tree task, parallel-for blocks
  (with-fresh-worlds
    (with-world-stubs
      (let* ((id (create-world (default-world-def)))
             (world (get-world-from-id id))
             (context (world-step-context world))
             (driver (loom-box2d::%driver world))
             (log '()))
        (setf (step-context-world context) world)
        (loom-box2d::reset-task-batch context)
        (add-task context :pairs (lambda () (push :a log)))
        (stage-parallel-for world :collide
                            (lambda (start end worker) (push (list start end worker) log))
                            200 64)
        (is (= 2 (loom-box2d::step-driver-batch-task-count driver)))
        (loom-box2d::run-task-batch world driver)
        ;; one worker: one parallel-for task drains every block, after the plain task
        (is-gold '((192 200 0) (128 192 0) (64 128 0) (0 64 0) :a) log)
        (setf log '())
        (loom-box2d::reset-task-batch context)
        (stage-deferred-task context :tree-rebuild (lambda () (push :tree log)))
        (add-task context :pairs (lambda () (push :b log)))
        (loom-box2d::launch-tree-task context t)
        (is (= 0 (loom-box2d::step-driver-batch-task-base driver)))
        (let ((batch (loom-box2d::make-task-batch* context)))
          (is (= 2 (task-batch-count batch)))
          (is (task-deferred (svref (task-batch-tasks batch) 0))))
        (loom-box2d::run-task-batch world driver)
        ;; the tree task (slot 0) runs first
        (is-gold '(:b :tree) log)
        (loom-box2d::join-tree-task context)
        (is (not (loom-box2d::step-driver-tree-staged driver)))
        ;; no items: nothing staged
        (loom-box2d::reset-task-batch context)
        (stage-parallel-for world :collide (lambda (s e w) (declare (ignore s e w))) 0 64)
        (is (= 0 (loom-box2d::step-driver-batch-task-count driver)))))))

;;; The integration scenes. tests/scenes.lisp is not a component of the test
;;; system (COORDINATOR: add (:file "scenes") after "world" in loom-box2d.asd
;;; and drop this load).
(eval-when (:load-toplevel :execute)
  (load (asdf:system-relative-pathname :loom-box2d "tests/scenes.lisp")))
