;;;; broad-phase.lisp -- the broad-phase (broad_phase.c, broad_phase.h)
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; One dynamic tree per body type. This box2d revision has no move buffer:
;;;; moved proxies are flagged in the trees (B2_MOVED_NODE, propagated to the
;;;; root) and new pairs are found by colliding the moved parts of the dynamic
;;;; tree with itself (the moved sibling pairs) and with the static and
;;;; kinematic trees (seeded by a breadth-first search over both roots).
;;;;
;;;; Pair finding is split as in box2d's step driver:
;;;;   BEGIN-PAIRS       gather the moved siblings and the cross-tree seeds, run
;;;;                     the cross pairs task (dynamic vs static / kinematic)
;;;;   STAGE-SELF-PAIRS  run the self pairs task (dynamic vs dynamic)
;;;;   END-PAIRS         clear the static moved flags, rebuild the dynamic and
;;;;                     kinematic trees, radix sort the new pair keys, create
;;;;                     the contacts in key order
;;;; The cross and self pair searches are staged parallel-fors (the step driver
;;;; runs them on the world's workers) and END-PAIRS stages the tree rebuild as
;;;; box2d's deferred task, which overlaps the narrow phase and the solver.
;;;; Pair keys arrive in the per-worker PAIR-KEYS arrays in discovery order;
;;;; END-PAIRS concatenates and sorts them, so contact creation order (and
;;;; contact ids) depend only on the set of keys, not on the worker count.
;;;;
;;;; Node references. box2d's cross seeds and its seed queue hold copies of
;;;; b2TreeNode; here they are node indices. That is exact: between
;;;; b2BeginPairs (which gathers the seeds) and the end of the cross pairs task
;;;; nothing writes to any tree (the step driver only returns the task batch;
;;;; the deferred tree rebuild is staged in b2EndPairs, after the self pairs),
;;;; and box2d's traversal reads every child node through the live arrays
;;;; anyway, so a copy and an index read the same values.
;;;;
;;;; The 4-wide AABB tests are loom-math's WAABB-OVERLAP-PAIR-MASK and
;;;; WAABB-OVERLAP-NODE-PAIR-MASK on TREE-AABBS (the SSE2 code gcc compiles);
;;;; b2TestPair's b2AABB_Overlaps is the scalar test written out.

(in-package #:loom-box2d/internal)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(create-broad-phase destroy-broad-phase
            broad-phase-create-proxy broad-phase-destroy-proxy broad-phase-move-proxy
            broad-phase-mark-proxy-moved-serial broad-phase-mark-proxy-moved
            begin-pairs stage-self-pairs end-pairs radix-sort-keys
            validate-broadphase validate-no-enlarged)))

(declaim #.*optimize-default*)

;;; ------------------------------------------------------------ create / destroy

(defun create-broad-phase (bp capacity)
  "b2CreateBroadPhase: (re)initialise the broad-phase BP from the CAPACITY hints.
Returns BP."
  (declare (type broad-phase bp) (type capacity capacity))
  (setf (broad-phase-pair-set bp) (create-set (max 32 (* 2 (capacity-contact-count capacity)))))
  (let ((trees (broad-phase-trees bp)))
    (setf (svref trees +static-body+) (create-dynamic-tree (max 16 (capacity-static-shape-count capacity)))
          (svref trees +kinematic-body+) (create-dynamic-tree 16)
          (svref trees +dynamic-body+) (create-dynamic-tree (max 16 (capacity-dynamic-shape-count capacity)))))
  (let ((cc (broad-phase-cross-context bp)))
    (setf (cross-context-static-seed-count cc) 0
          (cross-context-cross-move-count cc) 0
          (cross-context-dynamic-move-count cc) 0))
  bp)

(defun destroy-broad-phase (bp)
  "b2DestroyBroadPhase: release the trees and the pair set (box2d then zeroes
the struct; here the trees are left destroyed and the pair set empty)."
  (declare (type broad-phase bp))
  (dotimes (i +body-type-count+)
    (destroy-dynamic-tree (broad-phase-tree bp i)))
  (setf (broad-phase-pair-set bp) (create-set 0)
        (broad-phase-moved-siblings bp) (make-array 0 :element-type 'i32))
  nil)

;;; ------------------------------------------------------------ proxies

(defvfun broad-phase-create-proxy (bp proxy-type (box aabb single-float) category-bits shape-index
                                      force-pair-creation)
  "b2BroadPhase_CreateProxy: a proxy for BOX in the tree of PROXY-TYPE (a body
type), with user data SHAPE-INDEX. Static proxies are only marked moved when
FORCE-PAIR-CREATION. Returns the proxy key."
  (declare (type broad-phase bp) (type body-type proxy-type) (type u64 category-bits)
           (type i32 shape-index))
  (b2-assert (and (<= 0 proxy-type) (< proxy-type +body-type-count+)))
  (let* ((mark (or (/= proxy-type +static-body+) force-pair-creation))
         (proxy-id (create-tree-proxy-internal (broad-phase-tree bp proxy-type) box category-bits
                                               (ldb (byte 64 0) shape-index) (and mark t))))
    (make-proxy-key proxy-id proxy-type)))

(defun broad-phase-destroy-proxy (bp proxy-key)
  "b2BroadPhase_DestroyProxy"
  (declare (type broad-phase bp) (type i32 proxy-key))
  (let ((proxy-type (proxy-type proxy-key)) (proxy-id (proxy-id proxy-key)))
    (b2-assert (and (<= 0 proxy-type) (< proxy-type +body-type-count+)))
    (destroy-tree-proxy (broad-phase-tree bp proxy-type) proxy-id)))

(defvfun broad-phase-move-proxy (bp proxy-key (box aabb single-float))
  "b2BroadPhase_MoveProxy: reinsert the proxy with BOX, marked as moved."
  (declare (type broad-phase bp) (type i32 proxy-key))
  (dynamic-tree-move-proxy-internal (broad-phase-tree bp (proxy-type proxy-key)) (proxy-id proxy-key)
                                    box t))

(defun broad-phase-mark-proxy-moved-serial (bp proxy-key)
  "b2BroadPhase_MarkProxyMovedSerial (broad_phase.h inline)"
  (declare (type broad-phase bp) (type i32 proxy-key))
  (dynamic-tree-mark-proxy-moved-serial (broad-phase-tree bp (proxy-type proxy-key)) (proxy-id proxy-key)))

(defvfun broad-phase-mark-proxy-moved (bp proxy-key (box aabb single-float))
  "b2BroadPhase_MarkProxyMoved (broad_phase.h inline): enlarge the proxy's leaf
to BOX and mark it moved."
  (declare (type broad-phase bp) (type i32 proxy-key))
  (dynamic-tree-mark-proxy-moved (broad-phase-tree bp (proxy-type proxy-key)) (proxy-id proxy-key) box))

;;; ------------------------------------------------------------ candidate pairs

(defconstant +candidate-batch+ 32 "B2_CANDIDATE_BATCH")

(defvar *candidate-filter* nil
  "Test hook, NIL in normal use. When a function (shape-id-a shape-id-b) ->
generalized boolean, it replaces the shape and body filtering of
b2FlushCandidatePairs (the pair set is still consulted), so the pair finding can
be tested on a bare broad-phase without shapes and bodies. BEGIN-PAIRS copies
it into the broad-phase (worker threads do not see dynamic bindings).")

(declaim (inline %make-pair-context))
(defstruct (%pair-context (:constructor %make-pair-context (world pair-keys batch)) (:conc-name pair-context-)
                         (:copier nil) (:predicate nil))
  "b2PairContext: the world, the worker's pair key array and a batch of
B2_CANDIDATE_BATCH candidates (shape id a, shape id b) flat in BATCH."
  (world nil :type world)
  (pair-keys nil :type u64-array)
  (batch nil :type (simple-array i32 (#.(* 2 +candidate-batch+))))
  (batch-count 0 :type (integer 0 #.+candidate-batch+)))

(defmacro %with-pair-context ((context world worker-index) &body body)
  "Bind CONTEXT to a stack-allocated pair context for the worker's pair keys."
  (let ((batch (gensym "BATCH")))
    `(let* ((,batch (make-array ,(* 2 +candidate-batch+) :element-type 'i32))
            (,context (%make-pair-context ,world
                                          (task-context-pair-keys
                                           (task-context-array-ref (world-task-contexts ,world)
                                                                   ,worker-index))
                                          ,batch)))
       (declare (dynamic-extent ,batch ,context))
       ,@body)))

(defun %should-create-pair (world shape-id-a shape-id-b)
  "The filter gauntlet of b2FlushCandidatePairs: may shapes A and B (A < B) get a contact?"
  (declare (type world world) (type i32 shape-id-a shape-id-b))
  (let* ((shapes (world-shapes world))
         (shape-a (shape-array-ref shapes shape-id-a))
         (shape-b (shape-array-ref shapes shape-id-b))
         (body-id-a (shape-body-id shape-a))
         (body-id-b (shape-body-id shape-b)))
    (cond
      ;; Are the shapes on the same body?
      ((= body-id-a body-id-b) nil)
      ;; Sensors are handled elsewhere
      ((or (/= (shape-sensor-index shape-a) +null-index+) (/= (shape-sensor-index shape-b) +null-index+))
       nil)
      ((not (should-filters-collide (shape-filter shape-a) (shape-filter shape-b))) nil)
      ;; For example, no segment vs segment collision
      ((not (can-collide (shape-type shape-a) (shape-type shape-b))) nil)
      ;; Does a joint override collision?
      ((not (let ((bodies (world-bodies world)))
              (should-bodies-collide world (body-array-ref bodies body-id-a)
                                     (body-array-ref bodies body-id-b))))
       nil)
      ;; Custom user filter
      ((and (or (shape-enable-custom-filtering shape-a) (shape-enable-custom-filtering shape-b))
            (world-custom-filter-fcn world))
       (let ((world0 (world-world-id world)))
         (and (funcall (the function (world-custom-filter-fcn world))
                       (make-shape-id (+ shape-id-a 1) world0 (shape-generation shape-a))
                       (make-shape-id (+ shape-id-b 1) world0 (shape-generation shape-b)))
              t)))
      ;; The pair passed the gauntlet. A new contact will be created.
      (t t))))

(defun %flush-candidate-pairs (context)
  "b2FlushCandidatePairs: drop candidates that already have a pair in the pair
set, filter the rest and push the keys of the survivors on the worker's pair
keys. box2d culls the whole batch first and then filters; the cull has no side
effects, so doing both per candidate calls the custom filter in the same order
and pushes the same keys."
  (declare (type %pair-context context))
  (let* ((world (pair-context-world context))
         (pair-set (broad-phase-pair-set (world-broad-phase world)))
         (batch (pair-context-batch context))
         (pair-keys (pair-context-pair-keys context))
         (filter (broad-phase-candidate-filter (world-broad-phase world)))
         (count (pair-context-batch-count context)))
    (setf (pair-context-batch-count context) 0)
    (dotimes (i count)
      (let* ((shape-id-a (aref batch (* 2 i)))
             (shape-id-b (aref batch (+ (* 2 i) 1)))
             (key (shape-pair-key shape-id-a shape-id-b)))
        (unless (contains-key pair-set key)
          (when (if filter
                    (funcall (the function filter) shape-id-a shape-id-b)
                    (%should-create-pair world shape-id-a shape-id-b))
            (u64-array-push pair-keys key)))))
    nil))

(declaim (inline %add-candidate-pair))
(defun %add-candidate-pair (shape-id-a shape-id-b context)
  "b2AddCandidatePair: queue the pair in shape index order, flushing a full batch."
  (declare (type i32 shape-id-a shape-id-b) (type %pair-context context))
  (let ((n (pair-context-batch-count context))
        (batch (pair-context-batch context)))
    (setf (aref batch (* 2 n)) (min shape-id-a shape-id-b)
          (aref batch (+ (* 2 n) 1)) (max shape-id-a shape-id-b))
    (setf n (+ n 1)
          (pair-context-batch-count context) n)
    (when (= n +candidate-batch+)
      (%flush-candidate-pairs context))))

;;; ------------------------------------------------------------ tree traversals

(defmacro %node-moved-p (flags node)
  `(moved-flag-p (aref ,flags ,node)))

(defmacro %test-pair (flags-a aabbs-a a flags-b aabbs-b b)
  "b2TestPair: did node A or node B move and if so do their AABBs overlap
(b2AABB_Overlaps, scalar)?"
  (let ((ka (gensym "KA")) (kb (gensym "KB")))
    `(and (/= 0 (logand (logior (aref ,flags-a ,a) (aref ,flags-b ,b)) +moved-node+))
          (let ((,ka (* 4 ,a)) (,kb (* 4 ,b)))
            (not (or (> (aref ,aabbs-b ,kb) (aref ,aabbs-a (+ ,ka 2)))
                     (> (aref ,aabbs-b (+ ,kb 1)) (aref ,aabbs-a (+ ,ka 3)))
                     (> (aref ,aabbs-a ,ka) (aref ,aabbs-b (+ ,kb 2)))
                     (> (aref ,aabbs-a (+ ,ka 1)) (aref ,aabbs-b (+ ,kb 3)))))))))

(defun %collide-proxy-and-subtree (proxy-tree proxy nodes-tree pair context)
  "b2CollideProxyAndSubtree: the leaf PROXY of PROXY-TREE against the subtree of
NODES-TREE whose top sibling pair is PAIR."
  (declare (type dynamic-tree proxy-tree nodes-tree) (type node-index proxy pair)
           (type %pair-context context) #.*optimize-hot*)
  (let* ((proxy-mark (logand (aref (tree-flags proxy-tree) proxy) +moved-node+))
         (shape-id (aref (tree-heights proxy-tree) proxy))
         (boxv (waabb-aref (tree-aabbs proxy-tree) proxy))
         (aabbs (tree-aabbs nodes-tree))
         (flags (tree-flags nodes-tree))
         (heights (tree-heights nodes-tree)))
    (%with-tree-stack (stack count)
      (setf (aref stack 0) pair count 1)
      (loop while (> count 0)
            do (decf count)
               (let* ((pair (aref stack count))
                      (moved-mask (if (= proxy-mark 0)
                                      (logior (if (%node-moved-p flags pair) 1 0)
                                              (if (%node-moved-p flags (+ pair 1)) 2 0))
                                      3))
                      (mask (logand (waabb-overlap-node-pair-mask boxv aabbs pair) moved-mask)))
                 (declare (type node-index pair) (type (unsigned-byte 2) moved-mask mask))
                 (loop while (/= mask 0)
                       do (let ((node (+ pair (ctz32 mask))))
                            (declare (type node-index node))
                            (setf mask (logand mask (- mask 1)))
                            (let ((f (aref flags node)))
                              (if (leaf-flag-p f)
                                  (%add-candidate-pair shape-id (aref heights node) context)
                                  (if (< count +tree-stack-size+)
                                      (progn (setf (aref stack count) (flag-index f))
                                             (incf count))
                                      (b2-assert (< count +tree-stack-size+))))))))))
    nil))

(defun %collide-cross-pairs (tree-a tree-b subtree-a subtree-b context)
  "b2CollideCrossPairs: collide the subtree under node SUBTREE-A of TREE-A with
the subtree under node SUBTREE-B of TREE-B (the trees may be the same, see
box2d's comment: no duplicate pairs even for self collision)."
  (declare (type dynamic-tree tree-a tree-b) (type node-index subtree-a subtree-b)
           (type %pair-context context) #.*optimize-hot*)
  (let ((aabbs-a (tree-aabbs tree-a)) (flags-a (tree-flags tree-a)) (heights-a (tree-heights tree-a))
        (aabbs-b (tree-aabbs tree-b)) (flags-b (tree-flags tree-b)) (heights-b (tree-heights tree-b)))
    ;; b2IndexPair stack[B2_TREE_STACK_SIZE]: pair k is at 2k, 2k+1
    (%with-tree-stack (stack count (* 2 +tree-stack-size+))
      (flet ((expand-pair (node-a node-b)
               ;; b2ExpandPair
               (declare (type node-index node-a node-b))
               (let* ((fa (aref flags-a node-a)) (fb (aref flags-b node-b))
                      (leaf-a (leaf-flag-p fa)) (leaf-b (leaf-flag-p fb)))
                 (cond ((and leaf-a leaf-b)
                        (%add-candidate-pair (aref heights-a node-a) (aref heights-b node-b) context))
                       (leaf-a
                        (%collide-proxy-and-subtree tree-a node-a tree-b (flag-index fb) context))
                       (leaf-b
                        (%collide-proxy-and-subtree tree-b node-b tree-a (flag-index fa) context))
                       ((< count +tree-stack-size+)
                        (setf (aref stack (* 2 count)) (flag-index fa)
                              (aref stack (+ (* 2 count) 1)) (flag-index fb))
                        (incf count))
                       (t (b2-assert (< count +tree-stack-size+)))))))
        (declare (inline expand-pair))
        ;; Seed the stack.
        (when (%test-pair flags-a aabbs-a subtree-a flags-b aabbs-b subtree-b)
          (expand-pair subtree-a subtree-b))
        (loop while (> count 0)
              do (decf count)
                 (let* ((pair-a (aref stack (* 2 count)))
                        (pair-b (aref stack (+ (* 2 count) 1)))
                        (moved-a (logior (if (%node-moved-p flags-a pair-a) #x3 0)
                                         (if (%node-moved-p flags-a (+ pair-a 1)) #xC 0)))
                        (moved-b (logior (if (%node-moved-p flags-b pair-b) #x5 0)
                                         (if (%node-moved-p flags-b (+ pair-b 1)) #xA 0)))
                        (mask (logand (waabb-overlap-pair-mask aabbs-a pair-a aabbs-b pair-b)
                                      (logior moved-a moved-b))))
                   (declare (type node-index pair-a pair-b) (type (unsigned-byte 4) mask))
                   (loop while (/= mask 0)
                         do (let ((lane (ctz32 mask)))
                              (setf mask (logand mask (- mask 1)))
                              (expand-pair (+ pair-a (ash lane -1)) (+ pair-b (logand lane 1)))))))))
    nil))

(defun %gather-moved-siblings (tree pair-indices)
  "b2GatherMovedSiblings: write the sibling pairs (below the root) with a
moved node into PAIR-INDICES; returns their count."
  (declare (type dynamic-tree tree) (type s32-array pair-indices))
  (let ((flags (tree-flags tree)) (node-end (tree-node-end tree)) (count 0))
    (declare (type array-index count))
    ;; Skip the root.
    (loop for pair of-type array-index from 2 below node-end by 2
          ;; Push when either sibling moved.
          do (when (/= 0 (logand (logior (aref flags pair) (aref flags (+ pair 1))) +moved-node+))
               (setf (aref pair-indices count) pair)
               (incf count)))
    count))

(defun %gather-cross-seeds (tree-a tree-b seeds seed-start)
  "b2GatherCrossSeeds: a breadth-first search from the two roots as one pair
until the queue is full; the queued pairs are written to SEEDS (node of TREE-A,
node of TREE-B) from seed SEED-START. Returns the seed count."
  (declare (type dynamic-tree tree-a tree-b) (type (simple-array i32 (*)) seeds)
           (type array-index seed-start))
  (let ((aabbs-a (tree-aabbs tree-a)) (flags-a (tree-flags tree-a))
        (aabbs-b (tree-aabbs tree-b)) (flags-b (tree-flags tree-b))
        (queue (make-array (* 2 2 +cross-seed-count+) :element-type 'i32))
        (mask (- (* 2 +cross-seed-count+) 1))
        (head 0) (tail 0) (seed-count 0))
    (declare (dynamic-extent queue) (type array-index head tail seed-count))
    (macrolet ((enqueue (a b)
                 `(let ((q (logand tail mask)))
                    (setf (aref queue (* 2 q)) ,a (aref queue (+ (* 2 q) 1)) ,b)
                    (incf tail)))
               (seed (a b)
                 `(let ((s (+ seed-start seed-count)))
                    (setf (aref seeds (* 2 s)) ,a (aref seeds (+ (* 2 s) 1)) ,b)
                    (incf seed-count))))
      ;; An empty tree has a sentinel root that survives nothing.
      (when (%test-pair flags-a aabbs-a +root-node+ flags-b aabbs-b +root-node+)
        (enqueue +root-node+ +root-node+))
      (loop while (and (< head tail) (< (+ seed-count (- tail head) 3) +cross-seed-count+))
            do (let* ((q (logand head mask))
                      (pa (aref queue (* 2 q)))
                      (pb (aref queue (+ (* 2 q) 1))))
                 (incf head)
                 (if (or (leaf-flag-p (aref flags-a pa)) (leaf-flag-p (aref flags-b pb)))
                     (seed pa pb)
                     (let ((a (flag-index (aref flags-a pa)))
                           (b (flag-index (aref flags-b pb))))
                       ;; Nodes have two children each, so four combinations.
                       (dotimes (i 2)
                         (dotimes (j 2)
                           (when (%test-pair flags-a aabbs-a (+ a i) flags-b aabbs-b (+ b j))
                             (enqueue (+ a i) (+ b j)))))))))
      (loop while (< head tail)
            do (let ((q (logand head mask)))
                 (seed (aref queue (* 2 q)) (aref queue (+ (* 2 q) 1)))
                 (incf head))))
    seed-count))

;;; ------------------------------------------------------------ tasks

(defun %self-pairs-task (start-index end-index worker-index world)
  "b2SelfPairsTask: collide the subtrees of the moved sibling pairs
[START-INDEX, END-INDEX) of the dynamic tree against each other."
  (declare (type array-index start-index end-index worker-index) (type world world))
  (let* ((bp (world-broad-phase world))
         (tree (broad-phase-tree bp +dynamic-body+))
         (sibling-indices (broad-phase-moved-siblings bp)))
    (%with-pair-context (context world worker-index)
      (loop for i from start-index below end-index
            do (let ((node-index (aref sibling-indices i)))
                 (%collide-cross-pairs tree tree node-index (+ node-index 1) context)))
      (%flush-candidate-pairs context))))

(defun %cross-pairs-task (start-index end-index worker-index world)
  "b2CrossPairsTask: collide the cross seeds [START-INDEX, END-INDEX) (dynamic
tree node, static or kinematic tree node)."
  (declare (type array-index start-index end-index worker-index) (type world world))
  (let* ((bp (world-broad-phase world))
         (cc (broad-phase-cross-context bp))
         (seeds (cross-context-seeds cc))
         (static-seed-count (cross-context-static-seed-count cc))
         (static-tree (broad-phase-tree bp +static-body+))
         (kinematic-tree (broad-phase-tree bp +kinematic-body+))
         (dynamic-tree (broad-phase-tree bp +dynamic-body+)))
    (%with-pair-context (context world worker-index)
      (loop for i from start-index below end-index
            do (%collide-cross-pairs dynamic-tree
                                     (if (< i static-seed-count) static-tree kinematic-tree)
                                     (aref seeds (* 2 i)) (aref seeds (+ (* 2 i) 1))
                                     context))
      (%flush-candidate-pairs context))))

(defun %update-trees-task (world)
  "b2UpdateTreesTask: rebuild the dynamic and kinematic trees (partially)."
  (declare (type world world))
  (let ((bp (world-broad-phase world)))
    (dynamic-tree-rebuild (broad-phase-tree bp +dynamic-body+) nil)
    (dynamic-tree-rebuild (broad-phase-tree bp +kinematic-body+) nil)
    nil))

(defun %broad-phase-task-closures (world)
  "Make WORLD's pair and tree task closures once (C: function pointer + context)."
  (declare (type world world))
  (let ((bp (world-broad-phase world)))
    (unless (broad-phase-update-trees-fcn bp)
      (setf (broad-phase-cross-pairs-callback bp)
            (lambda (start end worker-index) (%cross-pairs-task start end worker-index world))
            (broad-phase-self-pairs-callback bp)
            (lambda (start end worker-index) (%self-pairs-task start end worker-index world))
            (broad-phase-update-trees-fcn bp)
            (lambda () (%update-trees-task world))))
    bp))

;;; ------------------------------------------------------------ radix sort

(defun %radix-sort-keys (keys key-start temp temp-start count)
  "b2RadixSortKeys on KEYS[KEY-START, KEY-START + COUNT) with the scratch
TEMP[TEMP-START, TEMP-START + COUNT) (the two ranges may share one array)."
  (declare (type (simple-array u64 (*)) keys temp)
           (type array-index key-start temp-start count) #.*optimize-hot*)
  (when (= count 0)
    (return-from %radix-sort-keys nil))
  (let ((digit-counts (make-array (* 8 256) :element-type 'i32 :initial-element 0)))
    (declare (dynamic-extent digit-counts))
    (loop for i of-type array-index from key-start below (+ key-start count)
          do (let ((key (aref keys i)))
               (dotimes (digit 8)
                 (incf (aref digit-counts (+ (* 256 digit) (ldb (byte 8 (* 8 digit)) key)))))))
    (let ((source keys) (source-start key-start)
          (target temp) (target-start temp-start))
      (declare (type (simple-array u64 (*)) source target) (type array-index source-start target-start))
      (dotimes (digit 8)
        (let ((shift (* 8 digit))
              (offsets (* 256 digit)))
          ;; All keys have the same value for this digit. Common for shape pair keys.
          (unless (= (aref digit-counts (+ offsets (ldb (byte 8 shift) (aref source source-start)))) count)
            (let ((sum 0))
              (declare (type array-index sum))
              (dotimes (i 256)
                (let ((digit-count (aref digit-counts (+ offsets i))))
                  (setf (aref digit-counts (+ offsets i)) sum)
                  (incf sum digit-count))))
            (loop for i of-type array-index from 0 below count
                  do (let* ((key (aref source (+ source-start i)))
                            (o (+ offsets (ldb (byte 8 shift) key))))
                       (setf (aref target (+ target-start (aref digit-counts o))) key)
                       (incf (aref digit-counts o))))
            ;; Swap for the next pass
            (rotatef source target)
            (rotatef source-start target-start))))
      (unless (and (eq source keys) (= source-start key-start))
        (replace keys source :start1 key-start :start2 source-start :end2 (+ source-start count)))))
  nil)

(defun radix-sort-keys (keys temp-keys count)
  "b2RadixSortKeys: LSD radix sort of the first COUNT u64 KEYS, using TEMP-KEYS
(at least COUNT long) as scratch."
  (declare (type (simple-array u64 (*)) keys temp-keys) (type array-index count))
  (%radix-sort-keys keys 0 temp-keys 0 count))

;;; ------------------------------------------------------------ pair update

(defun begin-pairs (world)
  "b2BeginPairs: if any tree moved, gather the moved sibling pairs and the cross
seeds and stage the cross pairs tasks (a parallel-for in the current task
batch). Returns true if pairs are being updated (then STAGE-SELF-PAIRS and
END-PAIRS follow, each after the batch ran)."
  (declare (type world world))
  (let* ((bp (world-broad-phase world))
         (need-update (or (has-tree-moved (broad-phase-tree bp +static-body+))
                          (needs-rebuild (broad-phase-tree bp +kinematic-body+))
                          (needs-rebuild (broad-phase-tree bp +dynamic-body+)))))
    (unless need-update
      (return-from begin-pairs nil))
    (%broad-phase-task-closures world)
    (setf (broad-phase-candidate-filter bp) *candidate-filter*)
    (dotimes (i (world-worker-count world))
      (u64-array-clear (task-context-pair-keys (task-context-array-ref (world-task-contexts world) i))))
    ;; Generate pairs by querying the dynamic body tree against itself and
    ;; against the kinematic and static trees.
    ;; Get the sibling pairs of the dynamic body tree that have moved.
    (let* ((dynamic-tree (broad-phase-tree bp +dynamic-body+))
           (pair-capacity (floor (tree-node-end dynamic-tree) 2)))
      (when (< (length (broad-phase-moved-siblings bp)) pair-capacity)
        ;; box2d: b2StackAlloc; grown here, never shrunk
        (setf (broad-phase-moved-siblings bp)
              (make-array (max pair-capacity (* 2 (length (broad-phase-moved-siblings bp))))
                          :element-type 'i32 :initial-element 0)))
      (let* ((dynamic-move-count (%gather-moved-siblings dynamic-tree (broad-phase-moved-siblings bp)))
             (cc (broad-phase-cross-context bp))
             (seeds (cross-context-seeds cc))
             ;; Get seeds for colliding against the static and kinematic trees.
             (static-seed-count (%gather-cross-seeds dynamic-tree (broad-phase-tree bp +static-body+) seeds 0))
             (kinematic-seed-count (%gather-cross-seeds dynamic-tree (broad-phase-tree bp +kinematic-body+)
                                                        seeds static-seed-count)))
        (b2-assert (<= static-seed-count +cross-seed-count+))
        (b2-assert (<= kinematic-seed-count +cross-seed-count+))
        (setf (cross-context-static-seed-count cc) static-seed-count
              (cross-context-cross-move-count cc) (+ static-seed-count kinematic-seed-count)
              (cross-context-dynamic-move-count cc) dynamic-move-count)
        ;; Collide the dynamic body tree against the static and kinematic trees.
        (stage-parallel-for world :pairs (broad-phase-cross-pairs-callback bp)
                            (cross-context-cross-move-count cc) 1)))
    t))

(defun stage-self-pairs (world)
  "b2StageSelfPairs: stage the collision of the dynamic body tree with itself."
  (declare (type world world))
  (let ((bp (world-broad-phase world)))
    (stage-parallel-for world :pairs (broad-phase-self-pairs-callback bp)
                        (cross-context-dynamic-move-count (broad-phase-cross-context bp)) 64))
  nil)

(defun %end-pairs-sort (world)
  "The first half of b2EndPairs without the tree rebuild: clear the static
moved flags, gather all workers' pair keys in worker 0's array and sort them.
Returns that u64-array."
  (declare (type world world))
  (let* ((bp (world-broad-phase world))
         (contexts (world-task-contexts world))
         (keys (task-context-pair-keys (task-context-array-ref contexts 0))))
    (dynamic-tree-clear-moved (broad-phase-tree bp +static-body+))
    ;; Pairs arrive in deterministic order but scrambled relative to body and
    ;; shape order; sorting them here improves solver performance. The keys of
    ;; all workers are concatenated in worker order (box2d: into a stack copy).
    (loop for i from 1 below (world-worker-count world)
          do (let ((worker-keys (task-context-pair-keys (task-context-array-ref contexts i))))
               (dotimes (k (u64-array-count worker-keys))
                 (u64-array-push keys (aref (u64-array-data worker-keys) k)))))
    (let ((pair-count (u64-array-count keys)))
      (when (> pair-count 1)
        ;; The radix sort scratch is the tail of the same array.
        (u64-array-grow keys (* 2 pair-count))
        (%radix-sort-keys (u64-array-data keys) 0 (u64-array-data keys) pair-count pair-count)))
    keys))

(defun end-pairs (world)
  "b2EndPairs: clear the static tree's moved flags, stage the rebuild of the
dynamic and kinematic trees as the deferred task (it runs alongside the
narrow phase and the solver), sort the new pair keys and create their
contacts in key order."
  (declare (type world world))
  ;; Update stale trees.
  (stage-deferred-task (world-step-context world) :tree-rebuild
                       (broad-phase-update-trees-fcn (world-broad-phase world)))
  (let* ((keys (%end-pairs-sort world))
         (data (u64-array-data keys))
         (shapes (world-shapes world)))
    (dotimes (i (u64-array-count keys))
      (let* ((key (aref data i))
             (shape-id-a (ldb (byte 32 32) key))
             (shape-id-b (ldb (byte 32 0) key)))
        (create-contact world (shape-array-ref shapes shape-id-a) (shape-array-ref shapes shape-id-b)))))
  (validate-solver-sets world)
  nil)

;;; ------------------------------------------------------------ validation

(defun validate-broadphase (bp)
  "b2ValidateBroadphase"
  (declare (type broad-phase bp))
  (dynamic-tree-validate (broad-phase-tree bp +dynamic-body+))
  (dynamic-tree-validate (broad-phase-tree bp +kinematic-body+))
  nil)

(defun validate-no-enlarged (bp)
  "b2ValidateNoEnlarged: no tree has moved nodes (only with :loom-box2d-debug,
as box2d's B2_ENABLE_VALIDATION)."
  (declare (type broad-phase bp) (ignorable bp))
  #+loom-box2d-debug
  (dotimes (j +body-type-count+)
    (dynamic-tree-validate-no-moved (broad-phase-tree bp j)))
  nil)
