;;;; dynamic-tree.lisp -- the dynamic AABB tree (dynamic_tree.c, dynamic_tree.h,
;;;; the tree part of collision.h)
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; box2d's tree in this revision keeps sibling nodes side by side: the root is
;;;; node 0, node 1 is always empty, and every other node lives in a pair at an
;;;; even index, so an internal node stores only the index of its first child
;;;; ("flagIndex": bit 31 leaf, bit 30 moved, bits 0-29 the child pair or, for
;;;; a leaf, the proxy id). Proxies (user data, category bits, leaf node, free
;;;; list link) are kept apart from the nodes. The port keeps every index,
;;;; free list and rotation of the C code, so the same operations give the same
;;;; node array, which feeds pair order and so simulation determinism.
;;;;
;;;; Storage: struct of arrays instead of box2d's 32-byte b2TreeNode records.
;;;;   AABBS    f32-array, 4 floats per node [lx ly ux uy] (loom-math AABB-AREF
;;;;            order). This is exactly the layout of loom-math's wide-aabb.lisp
;;;;            (AABB k at floats 4k..4k+3, a pair at k, k+1), so the broad-phase
;;;;            can run WAABB-OVERLAP-PAIR-MASK etc. on TREE-AABBS directly, and
;;;;            a query reads 16 bytes per node instead of 32.
;;;;   FLAGS    (unsigned-byte 32) per node: b2TreeNode.flagIndex.
;;;;   HEIGHTS  (signed-byte 32) per node: b2TreeNode.height, or for a leaf the
;;;;            shape index (low 32 bits of the user data), as in the C union.
;;;;   PARENTS  (signed-byte 32) per node, as in C (the free pair list is
;;;;            threaded through it).
;;;;   proxies  four arrays: user data and category bits (unsigned-byte 64),
;;;;            leaf node and free-list link (signed-byte 32).
;;;; The C node's 8 bytes of padding are not stored. Specialised vectors hold
;;;; raw values (no boxing, nothing for the GC to trace); each is grown by
;;;; allocating a larger vector and copying, as box2d's B2_GROW_ZERO does (the
;;;; new tail is zero). The rebuild scratch (box2d's swapNodes, leafNodes,
;;;; leafCenters, leafIndices) is split the same way.
;;;;
;;;; Traversals (queries, casts, rebuild) use a fixed stack in a DYNAMIC-EXTENT
;;;; array, as box2d uses a local array: nothing is allocated and concurrent
;;;; queries on one tree are safe. Where box2d skips a push on a full stack
;;;; (queries, casts, clear, gather, refit) the port does the same. Where box2d
;;;; only asserts and would write past its stack in a release build (rebuild
;;;; gather, build, subtree copy), the port signals an error.
;;;;
;;;; Callbacks are function objects; closures replace the void* context.
;;;; Precision: tree AABBs are single-float b2AABB in every build (also with
;;;; BOX2D_DOUBLE_PRECISION), so this file is single precision throughout.

(in-package #:loom-box2d/internal)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(;; dynamic_tree.h
            +tree-stack-size+ +moved-node+ +leaf-node+ +node-index-mask+ +empty-node+ +root-node+
            leaf-flag-p moved-flag-p empty-flag-p flag-index node-flags proxy-bits
            dynamic-tree dynamic-tree-p
            tree-aabbs tree-flags tree-heights tree-parents
            tree-proxy-user-data tree-proxy-category-bits tree-proxy-nodes tree-proxy-next
            tree-node-end tree-node-capacity tree-pair-free-list
            tree-proxy-count tree-proxy-capacity tree-proxy-free-list
            tree-rebuild-capacity tree-dfs-ordered tree-swap-aabbs
            tree-root-pair has-tree-moved needs-rebuild
            ;; collision.h
            create-dynamic-tree destroy-dynamic-tree
            create-tree-proxy create-tree-proxy-internal destroy-tree-proxy
            dynamic-tree-move-proxy dynamic-tree-move-proxy-internal dynamic-tree-enlarge-proxy
            dynamic-tree-set-category-bits dynamic-tree-get-category-bits
            dynamic-tree-get-user-data dynamic-tree-get-proxy-bounds
            dynamic-tree-overlap-aabb dynamic-tree-overlap-aabb-all
            dynamic-tree-cast-ray dynamic-tree-cast-box
            dynamic-tree-get-height dynamic-tree-get-area-ratio dynamic-tree-get-root-bounds
            dynamic-tree-get-proxy-count dynamic-tree-get-byte-count
            dynamic-tree-validate dynamic-tree-validate-no-moved
            dynamic-tree-rebuild dynamic-tree-refit
            dynamic-tree-mark-proxy-moved dynamic-tree-mark-proxy-moved-serial
            dynamic-tree-clear-moved dynamic-tree-gather-moved-proxies)))

(declaim #.*optimize-default*)

;;; ------------------------------------------------------------ dynamic_tree.h

(defconstant +tree-stack-size+ 512 "B2_TREE_STACK_SIZE")
(defconstant +moved-node+ (ash 1 30) "B2_MOVED_NODE")
(defconstant +leaf-node+ (ash 1 31) "B2_LEAF_NODE")
(defconstant +node-index-mask+ (logand #xFFFFFFFF (lognot (logior +moved-node+ +leaf-node+)))
  "B2_NODE_INDEX_MASK")
(defconstant +empty-node+ (logior +node-index-mask+ +leaf-node+) "B2_EMPTY_NODE")
(defconstant +root-node+ 0 "B2_ROOT_NODE")

(deftype node-flags () "flagIndex per node" '(simple-array (unsigned-byte 32) (*)))
(deftype proxy-bits () "uint64_t per proxy" '(simple-array (unsigned-byte 64) (*)))
(deftype node-index () '(integer -1 #x3FFFFFFF))

(declaim (inline leaf-flag-p moved-flag-p empty-flag-p flag-index))
(defun leaf-flag-p (flags)
  "b2IsLeaf, on a node's flagIndex."
  (declare (type u32 flags))
  (= (logand flags +leaf-node+) +leaf-node+))
(defun moved-flag-p (flags)
  "b2IsNodeMoved, on a node's flagIndex."
  (declare (type u32 flags))
  (= (logand flags +moved-node+) +moved-node+))
(defun empty-flag-p (flags)
  "b2IsEmptyNode, on a node's flagIndex."
  (declare (type u32 flags))
  (= flags +empty-node+))
(defun flag-index (flags)
  "b2GetLeftChild / b2GetProxyId, on a node's flagIndex."
  (declare (type u32 flags))
  (logand flags +node-index-mask+))

(defmacro %empty-array (type)
  `(make-array 0 :element-type ',type))

(defstruct (dynamic-tree (:constructor %make-dynamic-tree) (:copier nil) (:conc-name tree-))
  "b2DynamicTree, nodes and proxies stored as parallel arrays (see the file header)."
  (aabbs (%empty-array single-float) :type f32-array)
  (flags (%empty-array (unsigned-byte 32)) :type node-flags)
  (heights (%empty-array (signed-byte 32)) :type s32-array)
  (parents (%empty-array (signed-byte 32)) :type s32-array)
  (proxy-user-data (%empty-array (unsigned-byte 64)) :type proxy-bits)
  (proxy-category-bits (%empty-array (unsigned-byte 64)) :type proxy-bits)
  (proxy-nodes (%empty-array (signed-byte 32)) :type s32-array)
  (proxy-next (%empty-array (signed-byte 32)) :type s32-array)
  (node-end 0 :type i32)
  (node-capacity 0 :type i32)
  (pair-free-list +null-index+ :type i32)
  (proxy-count 0 :type i32)
  (proxy-capacity 0 :type i32)
  (proxy-free-list +null-index+ :type i32)
  ;; swapNodes, NIL when not allocated
  (swap-aabbs nil :type (or null f32-array))
  (swap-flags nil :type (or null node-flags))
  (swap-heights nil :type (or null s32-array))
  ;; rebuild scratch: leafIndices, leafNodes (split in three), leafCenters
  (leaf-indices (%empty-array (signed-byte 32)) :type s32-array)
  (leaf-aabbs (%empty-array single-float) :type f32-array)
  (leaf-flags (%empty-array (unsigned-byte 32)) :type node-flags)
  (leaf-heights (%empty-array (signed-byte 32)) :type s32-array)
  (leaf-centers (%empty-array single-float) :type f32-array)
  (rebuild-capacity 0 :type i32)
  (dfs-ordered t :type boolean))

(define-b2-struct box-cast-input
  "b2BoxCastInput"
  (box aabb)
  (translation v2)
  (max-fraction 0f0 :type single-float))

(declaim (inline tree-root-pair has-tree-moved needs-rebuild))
(defun tree-root-pair (tree)
  "b2GetRootPair: the pair a traversal starts from (0 when the root is a leaf)."
  (declare (type dynamic-tree tree))
  (let ((root (aref (tree-flags tree) +root-node+)))
    (if (leaf-flag-p root) +root-node+ (flag-index root))))

(defun has-tree-moved (tree)
  "b2HasTreeMoved"
  (declare (type dynamic-tree tree))
  (moved-flag-p (aref (tree-flags tree) +root-node+)))

(defun needs-rebuild (tree)
  "b2NeedsRebuild"
  (declare (type dynamic-tree tree))
  (or (moved-flag-p (aref (tree-flags tree) +root-node+)) (not (tree-dfs-ordered tree))))

;;; ------------------------------------------------------------ node helpers

(defop %perimeter ((a aabb))
  "b2Perimeter"
  (f* (fconst 2) (f+ (f- a.ux a.lx) (f- a.uy a.ly))))

(defmacro %set-empty-node (aabbs flags heights index)
  "nodes[INDEX] = b2MakeEmptyNode()"
  (let ((i (gensym "I")))
    `(let ((,i ,index))
       (setf (aabb-aref ,aabbs ,i) (aabb sb-ext:single-float-positive-infinity
                                         sb-ext:single-float-positive-infinity
                                         sb-ext:single-float-negative-infinity
                                         sb-ext:single-float-negative-infinity)
             (aref ,flags ,i) +empty-node+
             (aref ,heights ,i) 0))))

(defmacro %copy-node ((to-aabbs to-flags to-heights) to (from-aabbs from-flags from-heights) from)
  "to[TO] = from[FROM], the whole node."
  (let ((j (gensym "J")) (i (gensym "I")))
    `(let ((,j ,to) (,i ,from))
       (setf (aabb-aref ,to-aabbs ,j) (aabb-aref ,from-aabbs ,i)
             (aref ,to-flags ,j) (aref ,from-flags ,i)
             (aref ,to-heights ,j) (aref ,from-heights ,i)))))

(declaim (inline %shape-index %node-height %make-internal-node %node-ordered-p %link-children))
(defun %shape-index (user-data)
  "(int32_t)(uint32_t)userData"
  (declare (type u64 user-data))
  (let ((u (ldb (byte 32 0) user-data)))
    (if (logbitp 31 u) (- u #x100000000) u)))

(defun %node-height (flags heights index)
  "b2GetNodeHeight"
  (declare (type node-flags flags) (type s32-array heights) (type node-index index))
  (if (leaf-flag-p (aref flags index)) 0 (aref heights index)))

(defun %make-internal-node (aabbs flags heights index pair)
  "nodes[INDEX] = b2MakeInternalNode(nodes, PAIR)"
  (declare (type f32-array aabbs) (type node-flags flags) (type s32-array heights)
           (type node-index index pair))
  (let ((f1 (aref flags pair)) (f2 (aref flags (+ pair 1)))
        (h (+ 1 (max (%node-height flags heights pair) (%node-height flags heights (+ pair 1))))))
    (setf (aabb-aref aabbs index) (aabb-union (aabb-aref aabbs pair) (aabb-aref aabbs (+ pair 1)))
          (aref flags index) (logior pair (logand (logior f1 f2) +moved-node+))
          (aref heights index) h)
    nil))

(defun %node-ordered-p (flags index)
  "b2IsNodeOrdered"
  (declare (type node-flags flags) (type node-index index))
  (let ((f (aref flags index)))
    (or (leaf-flag-p f) (< index (flag-index f)))))

(defun %link-children (tree index)
  "b2LinkChildren"
  (declare (type dynamic-tree tree) (type node-index index))
  (let ((f (aref (tree-flags tree) index)))
    (if (leaf-flag-p f)
        (setf (aref (tree-proxy-nodes tree) (flag-index f)) index)
        (let ((pair (flag-index f)) (parents (tree-parents tree)))
          (setf (aref parents pair) index
                (aref parents (+ pair 1)) index))))
  nil)

;;; ------------------------------------------------------------ allocation

(defun %grow (array new-length)
  "B2_GROW_ZERO: a copy of ARRAY of length NEW-LENGTH, zero-filled past the old end."
  (let ((new (make-array new-length :element-type (array-element-type array)
                                    :initial-element (coerce 0 (array-element-type array)))))
    (replace new array)
    new))

(defun %allocate-sibling-pair (tree)
  "b2AllocateSiblingPair"
  (declare (type dynamic-tree tree))
  (let ((pair (tree-pair-free-list tree)))
    (when (/= pair +null-index+)
      (setf (tree-pair-free-list tree) (aref (tree-parents tree) pair))
      (return-from %allocate-sibling-pair pair)))
  (when (> (+ (tree-node-end tree) 2) (tree-node-capacity tree))
    (let* ((old (tree-node-capacity tree))
           (new (+ old (ash old -1))))
      (incf new (logand new 1))
      (setf (tree-aabbs tree) (%grow (tree-aabbs tree) (* 4 new))
            (tree-flags tree) (%grow (tree-flags tree) new)
            (tree-heights tree) (%grow (tree-heights tree) new)
            (tree-parents tree) (%grow (tree-parents tree) new)
            (tree-node-capacity tree) new
            ;; The spare has to match, the rebuild allocates it again.
            (tree-swap-aabbs tree) nil
            (tree-swap-flags tree) nil
            (tree-swap-heights tree) nil)))
  (let ((pair (tree-node-end tree)))
    (incf (tree-node-end tree) 2)
    pair))

(defun %free-pair (tree pair)
  "b2FreePair"
  (declare (type dynamic-tree tree) (type node-index pair))
  (b2-assert (and (evenp pair) (<= 2 pair) (< pair (tree-node-end tree))))
  (let ((a (tree-aabbs tree)) (f (tree-flags tree)) (h (tree-heights tree))
        (parents (tree-parents tree)))
    (%set-empty-node a f h pair)
    (%set-empty-node a f h (+ pair 1))
    (setf (aref parents pair) (tree-pair-free-list tree)
          (aref parents (+ pair 1)) +null-index+
          (tree-pair-free-list tree) pair))
  nil)

(defun %init-proxy-free-list (tree from)
  "Link proxies FROM .. capacity-1 into the free list."
  (let ((nodes (tree-proxy-nodes tree)) (next (tree-proxy-next tree))
        (capacity (tree-proxy-capacity tree)))
    (loop for i from from below (- capacity 1)
          do (setf (aref nodes i) +null-index+ (aref next i) (+ i 1)))
    (setf (aref nodes (- capacity 1)) +null-index+
          (aref next (- capacity 1)) +null-index+
          (tree-proxy-free-list tree) from)))

(defun create-dynamic-tree (proxy-capacity)
  "b2CreateDynamicTree (and b2CreateDynamicTreeInternal): a new, empty tree
with room for max(PROXY-CAPACITY, 16) proxies."
  (declare (type i32 proxy-capacity))
  (let* ((capacity (max proxy-capacity 16))
         ;; A tree of n proxies has 2n - 1 nodes plus the empty node beside the root
         (node-capacity (* 2 capacity))
         (tree (%make-dynamic-tree
                :aabbs (make-array (* 4 node-capacity) :element-type 'single-float :initial-element 0f0)
                :flags (make-array node-capacity :element-type '(unsigned-byte 32) :initial-element 0)
                :heights (make-array node-capacity :element-type '(signed-byte 32) :initial-element 0)
                :parents (make-array node-capacity :element-type '(signed-byte 32) :initial-element 0)
                :proxy-user-data (make-array capacity :element-type '(unsigned-byte 64) :initial-element 0)
                :proxy-category-bits (make-array capacity :element-type '(unsigned-byte 64)
                                                          :initial-element 0)
                :proxy-nodes (make-array capacity :element-type '(signed-byte 32) :initial-element 0)
                :proxy-next (make-array capacity :element-type '(signed-byte 32) :initial-element 0)
                :node-capacity node-capacity
                :pair-free-list +null-index+
                :node-end 2
                :dfs-ordered t
                :proxy-capacity capacity
                :proxy-count 0)))
    ;; The root and the empty node always exist
    (%set-empty-node (tree-aabbs tree) (tree-flags tree) (tree-heights tree) +root-node+)
    (%set-empty-node (tree-aabbs tree) (tree-flags tree) (tree-heights tree) (+ +root-node+ 1))
    (setf (aref (tree-parents tree) +root-node+) +null-index+
          (aref (tree-parents tree) (+ +root-node+ 1)) +null-index+)
    (%init-proxy-free-list tree 0)
    tree))

(defun destroy-dynamic-tree (tree)
  "b2DestroyDynamicTree: release the storage. The tree is left with zero
capacity and all fields zero (box2d's memset) and must not be used again."
  (declare (type dynamic-tree tree))
  (let ((fresh (%make-dynamic-tree :pair-free-list 0 :proxy-free-list 0 :dfs-ordered nil)))
    (loop for slot in '(aabbs flags heights parents proxy-user-data proxy-category-bits
                        proxy-nodes proxy-next node-end node-capacity pair-free-list
                        proxy-count proxy-capacity proxy-free-list swap-aabbs swap-flags
                        swap-heights leaf-indices leaf-aabbs leaf-flags leaf-heights
                        leaf-centers rebuild-capacity dfs-ordered)
          do (setf (slot-value tree slot) (slot-value fresh slot))))
  nil)

(defun %allocate-proxy (tree)
  "b2AllocateProxy"
  (declare (type dynamic-tree tree))
  (when (= (tree-proxy-free-list tree) +null-index+)
    (b2-assert (= (tree-proxy-count tree) (tree-proxy-capacity tree)))
    (let* ((old (tree-proxy-capacity tree))
           (new (+ old (max (ash old -1) 1))))
      (setf (tree-proxy-capacity tree) new
            (tree-proxy-user-data tree) (%grow (tree-proxy-user-data tree) new)
            (tree-proxy-category-bits tree) (%grow (tree-proxy-category-bits tree) new)
            (tree-proxy-nodes tree) (%grow (tree-proxy-nodes tree) new)
            (tree-proxy-next tree) (%grow (tree-proxy-next tree) new))
      (%init-proxy-free-list tree old)))
  (let ((index (tree-proxy-free-list tree)))
    (setf (tree-proxy-free-list tree) (aref (tree-proxy-next tree) index)
          (aref (tree-proxy-user-data tree) index) 0
          (aref (tree-proxy-category-bits tree) index) 0
          (aref (tree-proxy-nodes tree) index) +null-index+
          (aref (tree-proxy-next tree) index) +null-index+)
    (incf (tree-proxy-count tree))
    index))

(defun %free-proxy (tree proxy-id)
  "b2FreeProxy"
  (declare (type dynamic-tree tree) (type i32 proxy-id))
  (b2-assert (and (<= 0 proxy-id) (< proxy-id (tree-proxy-capacity tree))))
  (b2-assert (< 0 (tree-proxy-count tree)))
  (setf (aref (tree-proxy-nodes tree) proxy-id) +null-index+
        (aref (tree-proxy-next tree) proxy-id) (tree-proxy-free-list tree)
        (tree-proxy-free-list tree) proxy-id)
  (decf (tree-proxy-count tree))
  nil)

;;; ------------------------------------------------------------ insertion

(defvfun %find-best-sibling (tree (box-d aabb single-float))
  "b2FindBestSibling: greedy SAH descent for the sibling of a new leaf."
  (declare (type dynamic-tree tree) #.*optimize-hot*)
  (block body
    (with-arithmetic (:f32)
      (let ((a (tree-aabbs tree)) (f (tree-flags tree)) (node-index +root-node+))
        (declare (type node-index node-index))
        (when (leaf-flag-p (aref f node-index))
          (return-from body node-index))
        (vlet* (((center-d v2) (aabb-center box-d))
                (area-d (%perimeter box-d))
                ((root-box aabb) (aabb-aref a node-index))
                ;; Area of current node
                (area-base (%perimeter root-box))
                ;; Area of inflated node
                (direct-cost (%perimeter (aabb-union root-box box-d)))
                (inherited-cost 0f0)
                (best-sibling node-index)
                (best-cost direct-cost))
          (declare (type single-float area-d area-base direct-cost inherited-cost best-cost)
                   (type node-index best-sibling))
          ;; Descend the tree, following a single greedy path.
          (loop
            (let* ((child1 (flag-index (aref f node-index)))
                   (child2 (+ child1 1))
                   ;; Cost of creating a new parent for this node and the new leaf
                   (cost (+ direct-cost inherited-cost)))
              (declare (type node-index child1 child2))
              (when (< cost best-cost)
                (setf best-sibling node-index best-cost cost))
              ;; Inheritance cost seen by children
              (setf inherited-cost (+ inherited-cost (- direct-cost area-base)))
              (let ((leaf1 (leaf-flag-p (aref f child1)))
                    (leaf2 (leaf-flag-p (aref f child2)))
                    (lower-cost1 most-positive-single-float)
                    (lower-cost2 most-positive-single-float)
                    (area1 0f0) (area2 0f0))
                (declare (type single-float lower-cost1 lower-cost2 area1 area2))
                (vlet* (((box1 aabb) (aabb-aref a child1))
                        (direct-cost1 (%perimeter (aabb-union box1 box-d)))
                        ((box2 aabb) (aabb-aref a child2))
                        (direct-cost2 (%perimeter (aabb-union box2 box-d))))
                  ;; Cost of descending into child 1
                  (if leaf1
                      (let ((cost1 (+ direct-cost1 inherited-cost)))
                        (when (< cost1 best-cost)
                          (setf best-sibling child1 best-cost cost1)))
                      ;; Lower bound cost of inserting under child 1.
                      (setf area1 (%perimeter box1)
                            lower-cost1 (+ (+ inherited-cost direct-cost1)
                                           (min-float (- area-d area1) 0f0))))
                  ;; Cost of descending into child 2
                  (if leaf2
                      (let ((cost2 (+ direct-cost2 inherited-cost)))
                        (when (< cost2 best-cost)
                          (setf best-sibling child2 best-cost cost2)))
                      (setf area2 (%perimeter box2)
                            lower-cost2 (+ (+ inherited-cost direct-cost2)
                                           (min-float (- area-d area2) 0f0))))
                  (when (and leaf1 leaf2)
                    (return))
                  ;; Can the cost possibly be decreased?
                  (when (and (<= best-cost lower-cost1) (<= best-cost lower-cost2))
                    (return))
                  (when (and (= lower-cost1 lower-cost2) (not leaf1))
                    ;; No clear choice based on lower bound surface area: fall
                    ;; back to node distance.
                    (setf lower-cost1 (v2-length-squared (v2- (aabb-center box1) center-d))
                          lower-cost2 (v2-length-squared (v2- (aabb-center box2) center-d))))
                  ;; Descend
                  (if (and (< lower-cost1 lower-cost2) (not leaf1))
                      (setf node-index child1 area-base area1 direct-cost direct-cost1)
                      (setf node-index child2 area-base area2 direct-cost direct-cost2))))))
          best-sibling)))))

(defun %swap-nodes (tree i-down i-up)
  "b2SwapNodes: swap a child of A with a grandchild under the other child."
  (declare (type dynamic-tree tree) (type node-index i-down i-up) #.*optimize-hot*)
  (let ((a (tree-aabbs tree)) (f (tree-flags tree)) (h (tree-heights tree)))
    (multiple-value-bind (lx ly ux uy) (aabb-aref a i-down)
      (let ((fd (aref f i-down)) (hd (aref h i-down)))
        (%copy-node (a f h) i-down (a f h) i-up)
        (setf (aabb-aref a i-up) (aabb lx ly ux uy)
              (aref f i-up) fd
              (aref h i-up) hd)))
    (%link-children tree i-down)
    (%link-children tree i-up)
    (unless (and (%node-ordered-p f i-down) (%node-ordered-p f i-up))
      (setf (tree-dfs-ordered tree) nil))
    ;; The sibling of the node that went down holds a different subtree now
    (let ((i-c (logxor i-down 1)))
      (%make-internal-node a f h i-c (flag-index (aref f i-c)))))
  nil)

(defun %rotate-nodes (tree i-a)
  "b2RotateNodes: a left or right rotation if node A is imbalanced."
  (declare (type dynamic-tree tree) (type node-index i-a) #.*optimize-hot*)
  (with-arithmetic (:f32)
    (let* ((a (tree-aabbs tree)) (f (tree-flags tree))
           (i-b (flag-index (aref f i-a)))
           (i-c (+ i-b 1))
           (leaf-b (leaf-flag-p (aref f i-b)))
           (leaf-c (leaf-flag-p (aref f i-c)))
           (best-down +null-index+) (best-up +null-index+) (best-delta 0f0))
      (declare (type node-index i-b i-c best-down best-up) (type single-float best-delta))
      (when (and leaf-b leaf-c)
        (return-from %rotate-nodes nil))
      (unless leaf-c
        ;; Swap B with F or G
        (let* ((i-f (flag-index (aref f i-c)))
               (i-g (+ i-f 1))
               (area-c (%perimeter (aabb-aref a i-c))))
          ;; B <-> F then C (B G)
          (let ((delta-bf (- (%perimeter (aabb-union (aabb-aref a i-b) (aabb-aref a i-g))) area-c)))
            (when (< delta-bf best-delta)
              (setf best-down i-b best-up i-f best-delta delta-bf)))
          ;; B <-> G then C (F B)
          (let ((delta-bg (- (%perimeter (aabb-union (aabb-aref a i-b) (aabb-aref a i-f))) area-c)))
            (when (< delta-bg best-delta)
              (setf best-down i-b best-up i-g best-delta delta-bg)))))
      (unless leaf-b
        ;; Swap C with D or E
        (let* ((i-d (flag-index (aref f i-b)))
               (i-e (+ i-d 1))
               (area-b (%perimeter (aabb-aref a i-b))))
          ;; C <-> D then B (C E)
          (let ((delta-cd (- (%perimeter (aabb-union (aabb-aref a i-c) (aabb-aref a i-e))) area-b)))
            (when (< delta-cd best-delta)
              (setf best-down i-c best-up i-d best-delta delta-cd)))
          ;; C <-> E then B (D C)
          (let ((delta-ce (- (%perimeter (aabb-union (aabb-aref a i-c) (aabb-aref a i-d))) area-b)))
            (when (< delta-ce best-delta)
              (setf best-down i-c best-up i-e best-delta delta-ce)))))
      (when (/= best-down +null-index+)
        (%swap-nodes tree best-down best-up))
      nil)))

(defvfun %insert-leaf (tree (box aabb single-float) proxy-id moved should-rotate)
  "b2InsertLeaf"
  (declare (type dynamic-tree tree) (type node-index proxy-id) #.*optimize-hot*)
  (block body
    (let ((leaf-flags (logior proxy-id +leaf-node+ (if moved +moved-node+ 0)))
          (leaf-height (%shape-index (aref (tree-proxy-user-data tree) proxy-id))))
      (when (empty-flag-p (aref (tree-flags tree) +root-node+))
        (setf (aabb-aref (tree-aabbs tree) +root-node+) box
              (aref (tree-flags tree) +root-node+) leaf-flags
              (aref (tree-heights tree) +root-node+) leaf-height
              (aref (tree-proxy-nodes tree) proxy-id) +root-node+)
        (return-from body nil))
      (let* ((sibling (%find-best-sibling tree box))
             ;; The sibling's position becomes the new parent. The sibling moves
             ;; down into a new pair beside the leaf.
             (pair (%allocate-sibling-pair tree))
             (a (tree-aabbs tree)) (f (tree-flags tree)) (h (tree-heights tree))
             (parents (tree-parents tree)))
        (declare (type node-index sibling pair))
        (%copy-node (a f h) pair (a f h) sibling)
        (setf (aabb-aref a (+ pair 1)) box
              (aref f (+ pair 1)) leaf-flags
              (aref h (+ pair 1)) leaf-height
              (aref parents pair) sibling
              (aref parents (+ pair 1)) sibling)
        (%link-children tree pair)
        (setf (aref (tree-proxy-nodes tree) proxy-id) (+ pair 1))
        (%make-internal-node a f h sibling pair)
        (unless (and (%node-ordered-p f sibling) (%node-ordered-p f pair))
          (setf (tree-dfs-ordered tree) nil))
        ;; Walk back up the tree refitting ancestors, the root included.
        (let ((index sibling))
          (declare (type node-index index))
          (loop until (= index +null-index+)
                do (when should-rotate
                     (%rotate-nodes tree index))
                   (%make-internal-node a f h index (flag-index (aref f index)))
                   (setf index (aref parents index))))
        nil))))

(defun %remove-leaf (tree proxy-id)
  "b2RemoveLeaf"
  (declare (type dynamic-tree tree) (type node-index proxy-id) #.*optimize-hot*)
  (let ((a (tree-aabbs tree)) (f (tree-flags tree)) (h (tree-heights tree))
        (parents (tree-parents tree))
        (leaf (aref (tree-proxy-nodes tree) proxy-id)))
    (declare (type node-index leaf))
    (b2-assert (and (<= 0 leaf) (< leaf (tree-node-end tree))))
    (b2-assert (and (leaf-flag-p (aref f leaf)) (= (flag-index (aref f leaf)) proxy-id)))
    (when (= leaf +root-node+)
      (%set-empty-node a f h +root-node+)
      (return-from %remove-leaf nil))
    ;; The sibling takes the parent's position and the pair is freed. This
    ;; keeps the order, the sibling only moves down.
    (let ((parent (aref parents leaf)))
      (%copy-node (a f h) parent (a f h) (logxor leaf 1))
      (%link-children tree parent)
      (%free-pair tree (logandc2 leaf 1))
      ;; Update ancestors.
      (let ((index (aref parents parent)))
        (declare (type node-index index))
        (loop until (= index +null-index+)
              do (%make-internal-node a f h index (flag-index (aref f index)))
                 (setf index (aref parents index)))))
    nil))

(defvfun create-tree-proxy-internal (tree (box aabb single-float) category-bits user-data mark-moved)
  "b2CreateTreeProxyInternal: create a proxy for BOX (an aabb value), its leaf
marked as moved if MARK-MOVED. Returns the proxy id."
  (declare (type dynamic-tree tree) (type u64 category-bits user-data))
  (b2-validate (aabb-valid-p box))
  (let ((proxy-id (%allocate-proxy tree)))
    (setf (aref (tree-proxy-category-bits tree) proxy-id) category-bits
          (aref (tree-proxy-user-data tree) proxy-id) user-data)
    (%insert-leaf tree box proxy-id mark-moved t)
    proxy-id))

(defvfun create-tree-proxy (tree (box aabb single-float) category-bits user-data)
  "b2CreateTreeProxy: create a proxy for BOX (an aabb value) with CATEGORY-BITS
and USER-DATA (both (unsigned-byte 64)). Returns the proxy id."
  (create-tree-proxy-internal tree box category-bits user-data nil))

(defun destroy-tree-proxy (tree proxy-id)
  "b2DestroyTreeProxy"
  (declare (type dynamic-tree tree) (type i32 proxy-id))
  (b2-assert (and (<= 0 proxy-id) (< proxy-id (tree-proxy-capacity tree))))
  (%remove-leaf tree proxy-id)
  (%free-proxy tree proxy-id))

(defun dynamic-tree-get-proxy-count (tree)
  "b2DynamicTree_GetProxyCount"
  (declare (type dynamic-tree tree))
  (tree-proxy-count tree))

(defvfun dynamic-tree-move-proxy-internal (tree proxy-id (box aabb single-float) mark-moved)
  "b2DynamicTree_MoveProxyInternal: remove and reinsert (without rotations)."
  (declare (type dynamic-tree tree) (type i32 proxy-id))
  (b2-validate (aabb-valid-p box))
  (b2-validate (< (- box.ux box.lx) (huge)))
  (b2-validate (< (- box.uy box.ly) (huge)))
  (b2-assert (and (<= 0 proxy-id) (< proxy-id (tree-proxy-capacity tree))))
  (%remove-leaf tree proxy-id)
  (%insert-leaf tree box proxy-id mark-moved nil))

(defvfun dynamic-tree-move-proxy (tree proxy-id (box aabb single-float))
  "b2DynamicTree_MoveProxy: move a proxy to BOX by removing and reinserting it."
  (dynamic-tree-move-proxy-internal tree proxy-id box nil))

(defvfun dynamic-tree-enlarge-proxy (tree proxy-id (box aabb single-float))
  "b2DynamicTree_EnlargeProxy: set the leaf box to BOX, which must not be
contained in the old one, grow the ancestors and mark the path as moved."
  (declare (type dynamic-tree tree) (type i32 proxy-id))
  (b2-validate (aabb-valid-p box))
  (b2-assert (and (<= 0 proxy-id) (< proxy-id (tree-proxy-capacity tree))))
  (let ((a (tree-aabbs tree)) (f (tree-flags tree)) (parents (tree-parents tree))
        (index (aref (tree-proxy-nodes tree) proxy-id)))
    (declare (type node-index index))
    (b2-assert (leaf-flag-p (aref f index)))
    (b2-validate (not (aabb-contains-p (aabb-aref a index) box)))
    (setf (aabb-aref a index) box
          (aref f index) (logior (aref f index) +moved-node+))
    (setf index (aref parents index))
    (loop until (= index +null-index+)
          do (let ((k (* 4 index)) (changed nil))
               ;; b2EnlargeAABB
               (when (< box.lx (aref a k)) (setf (aref a k) box.lx changed t))
               (when (< box.ly (aref a (+ k 1))) (setf (aref a (+ k 1)) box.ly changed t))
               (when (< (aref a (+ k 2)) box.ux) (setf (aref a (+ k 2)) box.ux changed t))
               (when (< (aref a (+ k 3)) box.uy) (setf (aref a (+ k 3)) box.uy changed t))
               ;; Marked so the root is marked in this loop or the one below.
               (setf (aref f index) (logior (aref f index) +moved-node+))
               (setf index (aref parents index))
               (unless changed (return))))
    ;; Mark all the way up to the root.
    (loop until (= index +null-index+)
          do (when (moved-flag-p (aref f index))
               ;; This ancestor was previously ascended and marked as moved.
               (return))
             (setf (aref f index) (logior (aref f index) +moved-node+))
             (setf index (aref parents index)))
    nil))

(defun dynamic-tree-set-category-bits (tree proxy-id category-bits)
  "b2DynamicTree_SetCategoryBits"
  (declare (type dynamic-tree tree) (type i32 proxy-id) (type u64 category-bits))
  (setf (aref (tree-proxy-category-bits tree) proxy-id) category-bits))

(defun dynamic-tree-get-category-bits (tree proxy-id)
  "b2DynamicTree_GetCategoryBits"
  (declare (type dynamic-tree tree) (type i32 proxy-id))
  (aref (tree-proxy-category-bits tree) proxy-id))

(defun dynamic-tree-get-user-data (tree proxy-id)
  "b2DynamicTree_GetUserData"
  (declare (type dynamic-tree tree) (type i32 proxy-id))
  (aref (tree-proxy-user-data tree) proxy-id))

(defun dynamic-tree-get-proxy-bounds (tree proxy-id)
  "b2DynamicTree_GetProxyBounds: the leaf AABB as four values lx ly ux uy."
  (declare (type dynamic-tree tree) (type i32 proxy-id))
  (aabb-aref (tree-aabbs tree) (aref (tree-proxy-nodes tree) proxy-id)))

;;; ------------------------------------------------------------ statistics

(defun dynamic-tree-get-height (tree)
  "b2DynamicTree_GetHeight"
  (declare (type dynamic-tree tree))
  (%node-height (tree-flags tree) (tree-heights tree) +root-node+))

(defun dynamic-tree-get-area-ratio (tree)
  "b2DynamicTree_GetAreaRatio: sum of the internal node perimeters (root
excluded) over the root perimeter."
  (declare (type dynamic-tree tree))
  (with-arithmetic (:f32)
    (when (zerop (tree-proxy-count tree))
      (return-from dynamic-tree-get-area-ratio 0f0))
    (let* ((a (tree-aabbs tree)) (f (tree-flags tree))
           (root-area (%perimeter (aabb-aref a +root-node+)))
           (internal-area 0f0))
      (declare (type single-float root-area internal-area))
      (when (<= root-area 0f0)
        (return-from dynamic-tree-get-area-ratio 0f0))
      ;; Free nodes and the empty node are leaf tagged.
      (loop for i from 2 below (tree-node-end tree)
            unless (leaf-flag-p (aref f i))
              do (setf internal-area (+ internal-area (%perimeter (aabb-aref a i)))))
      (/ internal-area root-area))))

(defun dynamic-tree-get-root-bounds (tree)
  "b2DynamicTree_GetRootBounds: four values lx ly ux uy (zero for an empty tree)."
  (declare (type dynamic-tree tree))
  (if (zerop (tree-proxy-count tree))
      (aabb 0f0 0f0 0f0 0f0)
      (aabb-aref (tree-aabbs tree) +root-node+)))

(defun dynamic-tree-get-byte-count (tree)
  "b2DynamicTree_GetByteCount: the bytes this tree occupies. Deviation: counts
the Lisp object and its vectors as allocated (SB-EXT:PRIMITIVE-OBJECT-SIZE),
not box2d's C sizes, so the number differs from C."
  (declare (type dynamic-tree tree))
  (+ (sb-ext:primitive-object-size tree)
     (loop for slot in '(aabbs flags heights parents proxy-user-data proxy-category-bits
                         proxy-nodes proxy-next swap-aabbs swap-flags swap-heights
                         leaf-indices leaf-aabbs leaf-flags leaf-heights leaf-centers)
           for v = (slot-value tree slot)
           sum (if v (sb-ext:primitive-object-size v) 0))))

;;; ------------------------------------------------------------ validation

(defmacro %check (form)
  `(unless ,form (error "dynamic tree validation failed: ~s" ',form)))

(defun %validate-subtree (tree index leaf-count)
  "b2ValidateSubtree: returns the height and the updated leaf count."
  (%check (and (<= 0 index) (< index (tree-node-end tree))))
  (let ((f (aref (tree-flags tree) index)) (a (tree-aabbs tree)) (flags (tree-flags tree)))
    (%check (not (empty-flag-p f)))
    (when (leaf-flag-p f)
      (let ((proxy-id (flag-index f)))
        (%check (and (<= 0 proxy-id) (< proxy-id (tree-proxy-capacity tree))))
        (%check (= (aref (tree-proxy-nodes tree) proxy-id) index))
        (%check (= (%shape-index (aref (tree-proxy-user-data tree) proxy-id))
                   (aref (tree-heights tree) index)))
        (return-from %validate-subtree (values 0 (+ leaf-count 1)))))
    (let ((pair (flag-index f)))
      (%check (and (evenp pair) (<= 2 pair) (< pair (tree-node-end tree))))
      (%check (= (aref (tree-parents tree) pair) index))
      (%check (= (aref (tree-parents tree) (+ pair 1)) index))
      (%check (or (not (tree-dfs-ordered tree)) (< index pair)))
      (%check (aabb-contains-p (aabb-aref a index) (aabb-aref a pair)))
      (%check (aabb-contains-p (aabb-aref a index) (aabb-aref a (+ pair 1))))
      (%check (eq (moved-flag-p f) (or (moved-flag-p (aref flags pair))
                                       (moved-flag-p (aref flags (+ pair 1))))))
      ;; A bad tree can exhaust the stack, but that is validation on its own.
      (multiple-value-bind (height1 count1) (%validate-subtree tree pair leaf-count)
        (multiple-value-bind (height2 count2) (%validate-subtree tree (+ pair 1) count1)
          (let ((height (+ 1 (max height1 height2))))
            (%check (= (aref (tree-heights tree) index) height))
            (values height count2)))))))

(defun dynamic-tree-validate (tree)
  "b2DynamicTree_Validate: check the structure, signalling an error on the
first violation. Deviation: box2d compiles the checks out unless
B2_ENABLE_VALIDATION; this function always checks. It is called only
explicitly, and from the rebuild under :LOOM-BOX2D-DEBUG."
  (declare (type dynamic-tree tree))
  (let ((node-end (tree-node-end tree)) (parents (tree-parents tree)) (f (tree-flags tree)))
    (%check (and (<= 2 node-end) (<= node-end (tree-node-capacity tree))))
    (%check (evenp node-end))
    (%check (= (aref parents +root-node+) +null-index+))
    (%check (empty-flag-p (aref f (+ +root-node+ 1))))
    (let ((free-pair-count 0) (pair (tree-pair-free-list tree)))
      (loop until (= pair +null-index+)
            do (%check (and (evenp pair) (<= 2 pair) (< pair node-end)))
               (%check (empty-flag-p (aref f pair)))
               (%check (empty-flag-p (aref f (+ pair 1))))
               (setf pair (aref parents pair))
               (incf free-pair-count)
               (%check (< (* 2 free-pair-count) node-end)))
      (let ((free-proxy-count 0) (free (tree-proxy-free-list tree)))
        (loop until (= free +null-index+)
              do (%check (and (<= 0 free) (< free (tree-proxy-capacity tree))))
                 (%check (= (aref (tree-proxy-nodes tree) free) +null-index+))
                 (setf free (aref (tree-proxy-next tree) free))
                 (incf free-proxy-count))
        (%check (= (+ (tree-proxy-count tree) free-proxy-count) (tree-proxy-capacity tree))))
      (%check (= node-end (+ (* 2 (max (tree-proxy-count tree) 1)) (* 2 free-pair-count)))))
    (when (zerop (tree-proxy-count tree))
      (%check (empty-flag-p (aref f +root-node+)))
      (return-from dynamic-tree-validate nil))
    (multiple-value-bind (height leaf-count) (%validate-subtree tree +root-node+ 0)
      (declare (ignore height))
      (%check (= leaf-count (tree-proxy-count tree))))
    nil))

(defun dynamic-tree-validate-no-moved (tree)
  "b2DynamicTree_ValidateNoMoved (always checks, see DYNAMIC-TREE-VALIDATE)."
  (declare (type dynamic-tree tree))
  (loop for i below (tree-node-end tree)
        do (%check (not (moved-flag-p (aref (tree-flags tree) i)))))
  nil)

;;; ------------------------------------------------------------ queries

(defmacro %overlap-node-p (aabbs node lx ly ux uy)
  "b2OverlapNode: [alx aly blx bly] <= [bux buy aux auy] in all lanes. The
scalar form gives the same answer as the SSE one (all compares are <=, so a
NaN anywhere is no overlap)."
  (let ((k (gensym "K")))
    `(let ((,k (* 4 ,node)))
       (and (<= ,lx (aref ,aabbs (+ ,k 2))) (<= ,ly (aref ,aabbs (+ ,k 3)))
            (<= (aref ,aabbs ,k) ,ux) (<= (aref ,aabbs (+ ,k 1)) ,uy)))))

(defmacro %with-tree-stack ((stack count &optional (size '+tree-stack-size+)) &body body)
  "Bind STACK to a SIZE int32 array on the control stack and COUNT to 0."
  `(let ((,stack (make-array ,size :element-type '(signed-byte 32)))
         (,count 0))
     (declare (dynamic-extent ,stack) (type (integer 0 #.(* 6 +tree-stack-size+)) ,count))
     ,@body))

;;; Mask bits. A u64 mask with its high bit set (box2d's default mask is all
;;; ones) is a bignum in Lisp, so passing it through a full call would allocate
;;; on every query when the caller read it from a raw u64 slot (a query filter, a
;;; shape filter). The filtered queries are therefore compiled as %NAME-SPLIT
;;; functions that take the mask as two 32-bit halves (fixnums); NAME stays a
;;; function (or DEFVFUN) with box2d's parameters, and a compiler macro turns
;;; each compiled call of it into a call of the split function, with the
;;; arguments still evaluated left to right.

(eval-when (:compile-toplevel :load-toplevel :execute)
  (defun %split-mask-name (name)
    (intern (format nil "%~a-SPLIT" name) (symbol-package name)))

  (defun %mask-splitting-form (split-name before mask after)
    "(SPLIT-NAME BEFORE... mask-low mask-high AFTER), all argument forms
evaluated once, left to right, MASK as a u64."
    (let ((vars (loop repeat (length before) collect (gensym "ARG")))
          (m (gensym "MASK")) (a (gensym "ARG")))
      `(let (,@(mapcar #'list vars before) (,m ,mask) (,a ,after))
         (declare (type u64 ,m))
         (,split-name ,@vars (ldb (byte 32 0) ,m) (ldb (byte 32 32) ,m) ,a)))))

(defmacro %define-mask-splitting-call (name split-name (&rest before) after)
  "A compiler macro on NAME, a function of (BEFORE... mask-bits AFTER), that
calls SPLIT-NAME with the mask as low and high 32 bits."
  `(define-compiler-macro ,name (,@before mask-bits ,after)
     (%mask-splitting-form ',split-name (list ,@before) mask-bits ,after)))

(defmacro %define-overlap (name doc filter)
  (let ((function-name (if filter (%split-mask-name name) name)))
    `(progn
       (defvfun ,function-name (tree (box aabb single-float) ,@(when filter '(mask-lo mask-hi)) callback)
         ,doc
         (declare (type dynamic-tree tree)
                  ,@(when filter '((type (unsigned-byte 32) mask-lo mask-hi)))
                  #.*optimize-hot*)
         (let (,@(when filter '((mask-bits (logior mask-lo (ash mask-hi 32))))))
           ,@(when filter '((declare (type u64 mask-bits))))
           (%overlap-body ,filter)))
       ,@(when filter
           (let ((split (intern (format nil "%~a" function-name) (symbol-package name)))
                 (plain (intern (format nil "%~a" name) (symbol-package name))))
             `((defvfun ,name (tree (box aabb single-float) mask-bits callback)
                 ,doc
                 (declare (type u64 mask-bits))
                 (,function-name tree box (ldb (byte 32 0) mask-bits) (ldb (byte 32 32) mask-bits)
                                 callback))
               (%define-mask-splitting-call ,plain ,split (tree lx ly ux uy) callback)))))))

(defmacro %overlap-body (filter)
  `(let ((callback (locally (declare (optimize (safety 1))) (the function callback)))
           (node-visits 0) (leaf-visits 0))
       (declare (type (integer 0 #.(ash 1 31)) node-visits leaf-visits))
       (block query
         (when (zerop (tree-proxy-count tree))
           (return-from query))
         (let ((a (tree-aabbs tree)) (f (tree-flags tree))
               (user-data (tree-proxy-user-data tree))
               ,@(when filter '((category-bits (tree-proxy-category-bits tree)))))
           (%with-tree-stack (stack count)
             (setf (aref stack 0) (tree-root-pair tree) count 1)
             (loop while (> count 0)
                   do (decf count)
                      (let ((pair (aref stack count)))
                        (incf node-visits)
                        (loop for node of-type node-index from pair to (+ pair 1)
                              do (when (%overlap-node-p a node box.lx box.ly box.ux box.uy)
                                   (let ((flags (aref f node)))
                                     (if (leaf-flag-p flags)
                                         ;; callback to user code with proxy id
                                         (let ((proxy-id (flag-index flags)))
                                           (when ,(if filter
                                                      '(/= 0 (logand (aref category-bits proxy-id) mask-bits))
                                                      t)
                                             (let ((proceed (funcall callback proxy-id
                                                                     (aref user-data proxy-id))))
                                               (incf leaf-visits)
                                               (unless proceed
                                                 (return-from query)))))
                                         (when (< count (- +tree-stack-size+ 1))
                                           (setf (aref stack count) (flag-index flags))
                                           (incf count)))))))))))
       (values node-visits leaf-visits)))

(%define-overlap dynamic-tree-overlap-aabb
  "b2DynamicTree_OverlapAABB: call CALLBACK with (proxy-id user-data) for every
proxy whose AABB overlaps BOX (an aabb value) and whose category bits share a
bit with MASK-BITS. CALLBACK returns true to continue, NIL to stop. Returns
b2TreeStats as two values: node (pair) visits and leaf visits."
  t)

(%define-overlap dynamic-tree-overlap-aabb-all
  "b2DynamicTree_OverlapAABBAll: as DYNAMIC-TREE-OVERLAP-AABB without category
filtering: (dynamic-tree-overlap-aabb-all tree box callback)."
  nil)

(defmacro %define-cast (name doc kind)
  "The ray cast (KIND :ray) and the box cast (KIND :box) share their
structure, as in box2d."
  (let* ((ray (eq kind :ray))
         (max-fraction-accessor (if ray 'ray-cast-input-max-fraction 'box-cast-input-max-fraction))
         (update-box (if ray
                         '(setf p2 (v2-mul-add p1 max-fraction d)
                                box (aabb-from-bounds (v2-min p1 p2) (v2-max p1 p2)))
                         '(setf tv (v2-scale max-fraction (box-cast-input-translation input))
                                box (aabb-from-bounds
                                     (v2-min (aabb-lower origin-box) (v2+ (aabb-lower origin-box) tv))
                                     (v2-max (aabb-upper origin-box) (v2+ (aabb-upper origin-box) tv)))))))
    `(progn
       (defun ,(%split-mask-name name) (tree input mask-lo mask-hi callback)
       ,doc
       (declare (type dynamic-tree tree) (type ,(if ray 'ray-cast-input 'box-cast-input) input)
                (type (unsigned-byte 32) mask-lo mask-hi) #.*optimize-hot*)
       (let ((callback (locally (declare (optimize (safety 1))) (the function callback)))
             (node-visits 0) (leaf-visits 0))
         (declare (type (integer 0 #.(ash 1 31)) node-visits leaf-visits))
         (block cast
           (when (zerop (tree-proxy-count tree))
             (return-from cast))
           (with-arithmetic (:f32)
             (vlet* (,@(if ray
                           `(((p1 v2) (ray-cast-input-origin input))
                             ((d v2) (ray-cast-input-translation input))
                             ((r v2) (v2-normalize d)))
                           `(((origin-box aabb) (box-cast-input-box input))
                             ((p1 v2) (aabb-center origin-box))
                             ((extension v2) (aabb-extents origin-box))
                             ((r v2) (box-cast-input-translation input))))
                     ;; v is perpendicular to the segment.
                     ((v v2) (v2-cross-sv 1f0 r))
                     ((abs-v v2) (v2-abs v))
                     (max-fraction (,max-fraction-accessor input))
                     ,@(if ray
                           `(((p2 v2) (v2-mul-add p1 max-fraction d))
                             ;; Build a bounding box for the segment.
                             ((box aabb) (aabb-from-bounds (v2-min p1 p2) (v2-max p1 p2))))
                           `(((tv v2) (v2-scale max-fraction (box-cast-input-translation input)))
                             ;; Build total box for the cast
                             ((box aabb) (aabb-from-bounds
                                          (v2-min (aabb-lower origin-box)
                                                  (v2+ (aabb-lower origin-box) tv))
                                          (v2-max (aabb-upper origin-box)
                                                  (v2+ (aabb-upper origin-box) tv)))))))
               (declare (type single-float max-fraction))
               (let ((a (tree-aabbs tree)) (f (tree-flags tree))
                     (user-data (tree-proxy-user-data tree))
                     (category-bits (tree-proxy-category-bits tree))
                     (mask-bits (logior mask-lo (ash mask-hi 32)))
                     (sub-input ,(if ray '(make-ray-cast-input) '(make-box-cast-input))))
                 (declare (dynamic-extent sub-input) (type u64 mask-bits))
                 ,@(if ray
                       '((setf (ray-cast-input-origin sub-input) (ray-cast-input-origin input)
                               (ray-cast-input-translation sub-input) (ray-cast-input-translation input)
                               (ray-cast-input-max-fraction sub-input) (ray-cast-input-max-fraction input)))
                       '((setf (box-cast-input-box sub-input) (box-cast-input-box input)
                               (box-cast-input-translation sub-input) (box-cast-input-translation input)
                               (box-cast-input-max-fraction sub-input) (box-cast-input-max-fraction input))))
                 (%with-tree-stack (stack count)
                   (setf (aref stack 0) (tree-root-pair tree) count 1)
                   (loop while (> count 0)
                         do (decf count)
                            (let ((pair (aref stack count))
                                  (hit0 0) (hit1 0) (leaf0 nil) (leaf1 nil) (hit-count 0))
                              (declare (type node-index hit0 hit1) (type (integer 0 2) hit-count))
                              (incf node-visits)
                              (loop for node of-type node-index from pair to (+ pair 1)
                                    do (when (%overlap-node-p a node box.lx box.ly box.ux box.uy)
                                         ;; Separating axis for segment (Gino, p80).
                                         ;; |dot(v, p1 - c)| > dot(|v|, h)
                                         (vlet* (((node-box aabb) (aabb-aref a node))
                                                 ((c v2) (aabb-center node-box))
                                                 ((h v2) ,(if ray
                                                              '(aabb-extents node-box)
                                                              ;; extension added to the node
                                                              '(v2+ (aabb-extents node-box) extension)))
                                                 (term1 (abs-float (v2-dot v (v2- p1 c))))
                                                 (term2 (v2-dot abs-v h)))
                                           (unless (< term2 term1)
                                             (let ((leaf (leaf-flag-p (aref f node))))
                                               (if (= hit-count 0)
                                                   (setf hit0 node leaf0 leaf)
                                                   (setf hit1 node leaf1 leaf))
                                               (incf hit-count))))))
                              (when (and (= hit-count 2) (not leaf0) (not leaf1))
                                (let ((d1 (v2-distance-squared (aabb-center (aabb-aref a hit0)) p1))
                                      (d2 (v2-distance-squared (aabb-center (aabb-aref a hit1)) p1)))
                                  ;; Want to push the closest one last.
                                  (when (< d1 d2)
                                    (rotatef hit0 hit1))))
                              (loop for i of-type fixnum below hit-count
                                    do (let ((node (if (= i 0) hit0 hit1))
                                             (leaf (if (= i 0) leaf0 leaf1)))
                                         (if leaf
                                             (let ((proxy-id (flag-index (aref f node))))
                                               (unless (= 0 (logand (aref category-bits proxy-id) mask-bits))
                                                 (setf (,max-fraction-accessor sub-input) max-fraction)
                                                 (let ((value (locally (declare (optimize (safety 1)))
                                                                (the single-float
                                                                     (funcall callback sub-input proxy-id
                                                                              (aref user-data proxy-id))))))
                                                   (incf leaf-visits)
                                                   ;; The user may return -1 to skip this proxy
                                                   (when (= value 0f0)
                                                     ;; The client has terminated the cast.
                                                     (return-from cast))
                                                   (when (and (< 0f0 value)
                                                              ,(if ray
                                                                   '(<= value max-fraction)
                                                                   '(< value max-fraction)))
                                                     (setf max-fraction value)
                                                     ,update-box))))
                                             (when (< count (- +tree-stack-size+ 1))
                                               (setf (aref stack count) (flag-index (aref f node)))
                                               (incf count))))))))))))
         (values node-visits leaf-visits)))
       (defun ,name (tree input mask-bits callback)
         ,doc
         (declare (type u64 mask-bits))
         (,(%split-mask-name name) tree input (ldb (byte 32 0) mask-bits) (ldb (byte 32 32) mask-bits)
          callback))
       (%define-mask-splitting-call ,name ,(%split-mask-name name) (tree input) callback))))

(%define-cast dynamic-tree-cast-ray
  "b2DynamicTree_CastRay: cast the ray INPUT (a RAY-CAST-INPUT) through the
tree. For each proxy whose box the ray may hit and whose category bits share a
bit with MASK-BITS, CALLBACK is called with (sub-input proxy-id user-data),
where SUB-INPUT is a copy of INPUT whose max-fraction is the current clipped
fraction. SUB-INPUT is stack-allocated: it is only valid during the call.
CALLBACK returns a single-float:
  0                          terminate the cast;
  0 < value <= max-fraction  clip the ray to VALUE (returning max-fraction
                             continues without clipping);
  -1, or anything else       ignore this proxy and continue unclipped.
Returns b2TreeStats as two values: node (pair) visits and leaf visits."
  :ray)

(%define-cast dynamic-tree-cast-box
  "b2DynamicTree_CastBox: sweep the box of INPUT (a BOX-CAST-INPUT) along its
translation through the tree. CALLBACK is called as for DYNAMIC-TREE-CAST-RAY
with a stack-allocated BOX-CAST-INPUT copy and returns 0 to terminate,
0 < value < max-fraction to clip (strictly less, unlike the ray cast), and
anything else (-1, max-fraction) to continue unchanged. Returns node and leaf
visits."
  :box)

;;; ------------------------------------------------------------ rebuild

(defun %partition-mid (indices centers start count)
  "b2PartitionMid on INDICES / CENTERS (flat v2 array) from START, COUNT
elements: Hoare partition at the middle of the longest axis of the centroid
bounds. Returns the left count."
  (declare (type s32-array indices) (type f32-array centers) (type node-index start)
           (type (integer 0 #x3FFFFFFF) count) #.*optimize-hot*)
  (with-arithmetic (:f32)
    ;; Handle trivial case
    (when (<= count 2)
      (return-from %partition-mid (ash count -1)))
    (vlet* (((lower v2) (v2-aref centers start))
            ((upper v2) lower))
      (loop for i of-type fixnum from (+ start 1) below (+ start count)
            do (vlet* (((c v2) (v2-aref centers i)))
                 (setf lower (v2-min lower c)
                       upper (v2-max upper c))))
      (vlet* (((d v2) (v2- upper lower))
              (cx (* 0.5f0 (+ lower.x upper.x)))
              (cy (* 0.5f0 (+ lower.y upper.y))))
        ;; Partition longest axis using the Hoare partition scheme
        (let* ((axis (if (> d.x d.y) 0 1))
               (pivot (if (= axis 0) cx cy))
               (i1 0) (i2 count))
          (declare (type (integer 0 #x3FFFFFFF) i1 i2) (type single-float pivot))
          (macrolet ((key (i) `(aref centers (+ (* 2 (+ start ,i)) axis))))
            (loop while (< i1 i2)
                  do (loop while (and (< i1 i2) (< (key i1) pivot))
                           do (incf i1))
                     (loop while (and (< i1 i2) (>= (key (- i2 1)) pivot))
                           do (decf i2))
                     (when (< i1 i2)
                       (let ((j1 (+ start i1)) (j2 (+ start i2 -1)))
                         ;; Swap indices
                         (rotatef (aref indices j1) (aref indices j2))
                         ;; Swap centers
                         (rotatef (aref centers (* 2 j1)) (aref centers (* 2 j2)))
                         (rotatef (aref centers (+ (* 2 j1) 1)) (aref centers (+ (* 2 j2) 1))))
                       (incf i1)
                       (decf i2))))
          (b2-assert (= i1 i2))
          (if (and (> i1 0) (< i1 count))
              i1
              (ash count -1)))))))

(declaim (inline %bump-pair))
(defun %bump-pair (tree parent)
  "b2BumpPair: bump allocate a pair of sibling nodes below PARENT."
  (declare (type dynamic-tree tree) (type node-index parent))
  (let ((pair (tree-node-end tree)) (parents (tree-parents tree)))
    (b2-assert (<= (+ pair 2) (tree-node-capacity tree)))
    (incf (tree-node-end tree) 2)
    (setf (aref parents pair) parent
          (aref parents (+ pair 1)) parent)
    pair))

(defmacro %set-left-child (flags index pair)
  "b2SetLeftChild"
  (let ((i (gensym "I")))
    `(let ((,i ,index))
       (setf (aref ,flags ,i) (logior (logandc2 (aref ,flags ,i) +node-index-mask+) ,pair)))))

(defun %copy-subtree (tree leaf new-index)
  "b2CopySubtree and b2PlaceLeaf: copy build leaf LEAF, a proxy leaf or a
retained subtree, from the old arrays into the swap arrays at NEW-INDEX in
depth first order, bump allocating pairs."
  (declare (type dynamic-tree tree) (type node-index leaf new-index) #.*optimize-hot*)
  (let ((old-a (tree-aabbs tree)) (old-f (tree-flags tree)) (old-h (tree-heights tree))
        (new-a (tree-swap-aabbs tree)) (new-f (tree-swap-flags tree)) (new-h (tree-swap-heights tree))
        (leaf-a (tree-leaf-aabbs tree)) (leaf-f (tree-leaf-flags tree)) (leaf-h (tree-leaf-heights tree))
        (proxy-nodes (tree-proxy-nodes tree)))
    (declare (type f32-array new-a) (type node-flags new-f) (type s32-array new-h))
    (let ((node-flags (aref leaf-f leaf)))
      (when (leaf-flag-p node-flags)
        (%copy-node (new-a new-f new-h) new-index (leaf-a leaf-f leaf-h) leaf)
        (setf (aref proxy-nodes (flag-index node-flags)) new-index)
        (return-from %copy-subtree nil))
      ;; Stack items: old pair, new index
      (%with-tree-stack (stack count (* 2 +tree-stack-size+))
        (let ((old-pair (flag-index node-flags))
              (new-pair (%bump-pair tree new-index)))
          (declare (type node-index old-pair new-pair))
          ;; Copy the subtree root. This can be a left or right sibling.
          (%copy-node (new-a new-f new-h) new-index (leaf-a leaf-f leaf-h) leaf)
          (%set-left-child new-f new-index new-pair)
          (loop
            ;; Copy the siblings.
            (%copy-node (new-a new-f new-h) new-pair (old-a old-f old-h) old-pair)
            (%copy-node (new-a new-f new-h) (+ new-pair 1) (old-a old-f old-h) (+ old-pair 1))
            (let ((f1 (aref new-f (+ new-pair 1))))
              (if (leaf-flag-p f1)
                  ;; Hook up proxy on right sibling.
                  (setf (aref proxy-nodes (flag-index f1)) (+ new-pair 1))
                  ;; Push the left child of the right sibling.
                  (progn
                    (when (>= count (* 2 +tree-stack-size+))
                      (error "dynamic tree rebuild: retained subtree too deep for the copy stack"))
                    (setf (aref stack count) (flag-index f1)
                          (aref stack (+ count 1)) (+ new-pair 1))
                    (incf count 2))))
            (let ((f0 (aref new-f new-pair)))
              (if (not (leaf-flag-p f0))
                  ;; Descend into left subtree.
                  (let ((left-index new-pair))
                    (setf old-pair (flag-index f0)
                          new-pair (%bump-pair tree left-index))
                    (%set-left-child new-f left-index new-pair))
                  (progn
                    ;; Hook up proxy on left sibling.
                    (setf (aref proxy-nodes (flag-index f0)) new-pair)
                    (when (= count 0)
                      (return))
                    ;; Descend a right subtree that was previously pushed.
                    (decf count 2)
                    (let ((item-new-index (aref stack (+ count 1))))
                      (setf old-pair (aref stack count)
                            new-pair (%bump-pair tree item-new-index))
                      (%set-left-child new-f item-new-index new-pair)))))))))
    nil))

(defun %build-tree (tree leaf-count)
  "b2BuildTree: top-down median split build of the build leaves into the swap arrays."
  (declare (type dynamic-tree tree) (type (integer 1 #x3FFFFFFF) leaf-count) #.*optimize-hot*)
  (let ((a (tree-swap-aabbs tree)) (f (tree-swap-flags tree)) (h (tree-swap-heights tree))
        (leaf-indices (tree-leaf-indices tree))
        (leaf-centers (tree-leaf-centers tree))
        (leaf-a (tree-leaf-aabbs tree)) (leaf-f (tree-leaf-flags tree)) (leaf-h (tree-leaf-heights tree))
        (proxy-nodes (tree-proxy-nodes tree))
        (parents (tree-parents tree)))
    (declare (type f32-array a) (type node-flags f) (type s32-array h))
    (macrolet ((place-leaf (leaf new-index)
                 ;; b2PlaceLeaf: a proxy leaf is copied here, a retained subtree
                 ;; by %COPY-SUBTREE.
                 `(let ((leaf ,leaf) (new-index ,new-index))
                    (if (leaf-flag-p (aref leaf-f leaf))
                        (progn
                          (%copy-node (a f h) new-index (leaf-a leaf-f leaf-h) leaf)
                          (setf (aref proxy-nodes (flag-index (aref leaf-f leaf))) new-index))
                        (%copy-subtree tree leaf new-index)))))
    ;; Bump allocation into the swap nodes.
    (setf (tree-node-end tree) 2)
    (%set-empty-node a f h (+ +root-node+ 1))
    (setf (aref parents +root-node+) +null-index+
          (aref parents (+ +root-node+ 1)) +null-index+)
    (when (= leaf-count 1)
      (place-leaf (aref leaf-indices 0) +root-node+)
      (return-from %build-tree nil))
    ;; b2RebuildItem, 6 ints each: nodeIndex pair childCount startIndex splitIndex endIndex
    (let ((stack (make-array (* 6 +tree-stack-size+) :element-type '(signed-byte 32))))
      (declare (dynamic-extent stack))
      (let ((top 0))
        (declare (type (integer 0 #.+tree-stack-size+) top))
        (macrolet ((item (field)
                     `(aref stack (+ (* 6 top) ,(position field '(:node-index :pair :child-count
                                                                   :start :split :end))))))
          (setf (item :node-index) +root-node+
                (item :pair) (%bump-pair tree +root-node+)
                (item :child-count) -1
                (item :start) 0
                (item :end) leaf-count
                (item :split) (%partition-mid leaf-indices leaf-centers 0 leaf-count))
          (loop
            (incf (item :child-count))
            (if (= (item :child-count) 2)
                ;; Both children written, so the parent node can be finalized.
                (progn
                  (%make-internal-node a f h (item :node-index) (item :pair))
                  (when (= top 0)
                    (return))
                  (decf top))
                (let* ((slot (item :child-count))
                       (start (if (= slot 0) (item :start) (item :split)))
                       (end (if (= slot 0) (item :split) (item :end)))
                       (count (- end start))
                       (node-index (+ (item :pair) slot)))
                  (declare (type node-index start end count node-index))
                  (b2-assert (> count 0))
                  (if (= count 1)
                      (place-leaf (aref leaf-indices start) node-index)
                      (progn
                        (when (>= top (- +tree-stack-size+ 1))
                          (error "dynamic tree rebuild: build stack overflow"))
                        (incf top)
                        (setf (item :node-index) node-index
                              (item :pair) (%bump-pair tree node-index)
                              (item :child-count) -1
                              (item :start) start
                              (item :end) end
                              (item :split) (+ start (%partition-mid leaf-indices leaf-centers
                                                                     start count)))))))))))))
  nil)

(defun dynamic-tree-rebuild (tree full-build)
  "b2DynamicTree_Rebuild: rebuild the moved parts of the tree (all of it if
FULL-BUILD) with the median split, keeping unmoved subtrees, and put the node
array in depth-first order. Returns the number of build leaves sorted."
  (declare (type dynamic-tree tree) #.*optimize-hot*)
  (let ((proxy-count (tree-proxy-count tree))
        (root-flags (aref (tree-flags tree) +root-node+)))
    (when (= proxy-count 0)
      (return-from dynamic-tree-rebuild 0))
    ;; An unordered tree is rebuilt even when nothing moved, the sweep refit needs the order
    (when (and (not full-build) (not (moved-flag-p root-flags)) (tree-dfs-ordered tree))
      (return-from dynamic-tree-rebuild 0))
    (unless (tree-swap-aabbs tree)
      (let ((n (tree-node-capacity tree)))
        (setf (tree-swap-aabbs tree) (make-array (* 4 n) :element-type 'single-float :initial-element 0f0)
              (tree-swap-flags tree) (make-array n :element-type '(unsigned-byte 32) :initial-element 0)
              (tree-swap-heights tree) (make-array n :element-type '(signed-byte 32) :initial-element 0))))
    (when (> proxy-count (tree-rebuild-capacity tree))
      (let ((n (+ proxy-count (floor proxy-count 2))))
        (setf (tree-leaf-indices tree) (make-array n :element-type '(signed-byte 32) :initial-element 0)
              (tree-leaf-aabbs tree) (make-array (* 4 n) :element-type 'single-float :initial-element 0f0)
              (tree-leaf-flags tree) (make-array n :element-type '(unsigned-byte 32) :initial-element 0)
              (tree-leaf-heights tree) (make-array n :element-type '(signed-byte 32) :initial-element 0)
              (tree-leaf-centers tree) (make-array (* 2 n) :element-type 'single-float :initial-element 0f0)
              (tree-rebuild-capacity tree) n)))
    (let ((a (tree-aabbs tree)) (f (tree-flags tree)) (h (tree-heights tree))
          (leaf-indices (tree-leaf-indices tree))
          (leaf-a (tree-leaf-aabbs tree)) (leaf-f (tree-leaf-flags tree)) (leaf-h (tree-leaf-heights tree))
          (leaf-centers (tree-leaf-centers tree))
          (leaf-count 0))
      (declare (type (integer 0 #x3FFFFFFF) leaf-count))
      (macrolet ((add-leaf (node)
                   `(let ((node ,node))
                      (%copy-node (leaf-a leaf-f leaf-h) leaf-count (a f h) node)
                      (setf (aref leaf-f leaf-count) (logandc2 (aref leaf-f leaf-count) +moved-node+)
                            (aref leaf-indices leaf-count) leaf-count
                            (v2-aref leaf-centers leaf-count) (with-arithmetic (:f32)
                                                                (aabb-center (aabb-aref a node))))
                      (incf leaf-count))))
        ;; Gather build leaves. A marked internal node is descended and abandoned
        ;; in the old array. Everything else is a build leaf, kept subtrees
        ;; included. A leaf root, or an unmarked root on an unordered array, is
        ;; the one build leaf.
        (%with-tree-stack (stack count)
          (if (and (not (leaf-flag-p root-flags)) (or full-build (moved-flag-p root-flags)))
              (setf (aref stack 0) (flag-index root-flags) count 1)
              (add-leaf +root-node+))
          (loop while (> count 0)
                do (decf count)
                   (let ((pair (aref stack count)))
                     (loop for node of-type node-index from pair to (+ pair 1)
                           do (let ((flags (aref f node)))
                                (if (and (not (leaf-flag-p flags)) (or full-build (moved-flag-p flags)))
                                    (progn
                                      (when (>= count +tree-stack-size+)
                                        (error "dynamic tree rebuild: gather stack overflow"))
                                      (setf (aref stack count) (flag-index flags))
                                      (incf count))
                                    (add-leaf node))))))))
      (b2-assert (and (< 0 leaf-count) (<= leaf-count proxy-count)))
      (%build-tree tree leaf-count)
      ;; The spare is now the tree and the old array is the spare. The build is
      ;; dense, so the stale tail of the old array sits above the end.
      (rotatef (tree-aabbs tree) (tree-swap-aabbs tree))
      (rotatef (tree-flags tree) (tree-swap-flags tree))
      (rotatef (tree-heights tree) (tree-swap-heights tree))
      (setf (tree-pair-free-list tree) +null-index+
            (tree-dfs-ordered tree) t)
      #+loom-box2d-debug (dynamic-tree-validate tree)
      #+loom-box2d-debug (dynamic-tree-validate-no-moved tree)
      leaf-count)))

;;; ------------------------------------------------------------ moved marks and refit

(defun dynamic-tree-mark-proxy-moved-serial (tree proxy-id)
  "b2DynamicTree_MarkProxyMovedSerial: set the moved flag on the proxy's leaf
and all its ancestors."
  (declare (type dynamic-tree tree) (type i32 proxy-id))
  (let ((f (tree-flags tree)) (parents (tree-parents tree))
        (index (aref (tree-proxy-nodes tree) proxy-id)))
    (declare (type node-index index))
    (b2-validate (leaf-flag-p (aref f index)))
    (loop until (= index +null-index+)
          do (setf (aref f index) (logior (aref f index) +moved-node+)
                   index (aref parents index))))
  nil)

(declaim (inline %atomic-fetch-or-flags))
(defun %atomic-fetch-or-flags (flags index bits)
  "b2AtomicFetchOrU32 on FLAGS[INDEX]: OR BITS in atomically (a compare-and-swap
loop on the element's 32 bits); returns the previous value."
  (declare (type node-flags flags) (type node-index index) (type (unsigned-byte 32) bits))
  (sb-sys:with-pinned-objects (flags)
    (let ((sap (sb-sys:vector-sap flags))
          (offset (* 4 index)))
      (loop
        (let* ((old (sb-sys:sap-ref-32 sap offset))
               (previous (sb-ext:compare-and-swap (sb-sys:sap-ref-32 sap offset) old (logior old bits))))
          (when (= previous old)
            (return previous)))))))

(defvfun dynamic-tree-mark-proxy-moved (tree proxy-id (box aabb single-float))
  "b2DynamicTree_MarkProxyMoved: set the leaf box to BOX and flag the leaf and
its ancestors as moved, stopping at the first ancestor already flagged. Body
finalization calls this from several workers at once: the leaf is the
caller's own, the ancestors are flagged with an atomic fetch-or, and a worker
that finds an ancestor already flagged stops (the other worker continues up)."
  (declare (type dynamic-tree tree) (type i32 proxy-id))
  (let ((a (tree-aabbs tree)) (f (tree-flags tree)) (parents (tree-parents tree))
        (index (aref (tree-proxy-nodes tree) proxy-id)))
    (declare (type node-index index))
    (b2-validate (leaf-flag-p (aref f index)))
    (b2-validate (not (aabb-contains-p (aabb-aref a index) box)))
    ;; This is not raced since it is the leaf.
    (setf (aabb-aref a index) box
          (aref f index) (logior (aref f index) +moved-node+))
    (setf index (aref parents index))
    (loop until (= index +null-index+)
          do ;; Read first to avoid the fetch-or if possible.
             (when (moved-flag-p (aref f index))
               (return))
             (when (moved-flag-p (%atomic-fetch-or-flags f index +moved-node+))
               ;; Ancestor already visited.
               (return))
             (setf index (aref parents index))))
  nil)

(defun dynamic-tree-clear-moved (tree)
  "b2DynamicTree_ClearMoved: clear the moved flags from the entire tree."
  (declare (type dynamic-tree tree))
  (let* ((f (tree-flags tree)) (root (aref f +root-node+)))
    (unless (moved-flag-p root)
      (return-from dynamic-tree-clear-moved nil))
    (setf (aref f +root-node+) (logandc2 root +moved-node+))
    (when (leaf-flag-p root)
      (return-from dynamic-tree-clear-moved nil))
    (%with-tree-stack (stack count)
      (setf (aref stack 0) (flag-index root) count 1)
      (loop while (> count 0)
            do (decf count)
               (let ((pair (aref stack count)))
                 (loop for node from pair to (+ pair 1)
                       do (let ((flags (aref f node)))
                            (when (moved-flag-p flags)
                              (setf (aref f node) (logandc2 flags +moved-node+))
                              (when (and (not (leaf-flag-p flags)) (< count +tree-stack-size+))
                                (setf (aref stack count) (flag-index flags))
                                (incf count))))))))
    nil))

(defun dynamic-tree-gather-moved-proxies (tree proxy-ids)
  "b2DynamicTree_GatherMovedProxies: write the ids of the moved proxies into
the int32 array PROXY-IDS (room for every proxy) in traversal order; return
their count."
  (declare (type dynamic-tree tree) (type s32-array proxy-ids))
  (let* ((f (tree-flags tree)) (root (aref f +root-node+)) (n 0))
    (unless (moved-flag-p root)
      (return-from dynamic-tree-gather-moved-proxies 0))
    (when (leaf-flag-p root)
      (setf (aref proxy-ids 0) (flag-index root))
      (return-from dynamic-tree-gather-moved-proxies 1))
    (%with-tree-stack (stack count)
      (setf (aref stack 0) (flag-index root) count 1)
      (loop while (> count 0)
            do (decf count)
               (let ((pair (aref stack count)))
                 (loop for node from pair to (+ pair 1)
                       do (let ((flags (aref f node)))
                            (when (moved-flag-p flags)
                              (if (leaf-flag-p flags)
                                  (setf (aref proxy-ids n) (flag-index flags)
                                        n (+ n 1))
                                  (when (< count +tree-stack-size+)
                                    (setf (aref stack count) (flag-index flags))
                                    (incf count)))))))))
    n))

(defun %refit-subtree (tree root-index)
  "b2RefitSubtree: refit the moved internal nodes under ROOT-INDEX by descent
(the fallback for a tree that is not in depth-first order)."
  (declare (type dynamic-tree tree) (type node-index root-index))
  (let* ((a (tree-aabbs tree)) (f (tree-flags tree)) (root (aref f root-index)))
    (when (or (leaf-flag-p root) (not (moved-flag-p root)))
      (return-from %refit-subtree nil))
    ;; Negative entries are deferred unions. A parent is pushed before its
    ;; children so both are finished when the union runs.
    (%with-tree-stack (stack count)
      (setf (aref stack 0) (lognot root-index)
            (aref stack 1) (flag-index root)
            (aref stack 2) (+ (flag-index root) 1)
            count 3)
      (loop while (> count 0)
            do (decf count)
               (let ((item (aref stack count)))
                 (if (< item 0)
                     (let* ((node (lognot item)) (pair (flag-index (aref f node))))
                       (setf (aabb-aref a node)
                             (aabb-union (aabb-aref a pair) (aabb-aref a (+ pair 1)))))
                     (let ((flags (aref f item)))
                       (unless (or (leaf-flag-p flags) (not (moved-flag-p flags))
                                   (> (+ count 3) +tree-stack-size+))
                         (let ((pair (flag-index flags)))
                           (setf (aref stack count) (lognot item)
                                 (aref stack (+ count 1)) pair
                                 (aref stack (+ count 2)) (+ pair 1))
                           (incf count 3))))))))
    nil))

(defun dynamic-tree-refit (tree)
  "b2DynamicTree_Refit: recompute the boxes of the moved internal nodes. On a
depth-first ordered tree one sweep over the pairs from high to low indices,
otherwise a descent."
  (declare (type dynamic-tree tree) #.*optimize-hot*)
  (unless (has-tree-moved tree)
    (return-from dynamic-tree-refit nil))
  (unless (tree-dfs-ordered tree)
    ;; This only happens in unit tests.
    (%refit-subtree tree +root-node+)
    (return-from dynamic-tree-refit nil))
  (let ((a (tree-aabbs tree)) (f (tree-flags tree)))
    (loop for pair of-type fixnum from (- (tree-node-end tree) 2) downto 0 by 2
          do (let ((flags1 (aref f pair)) (flags2 (aref f (+ pair 1))))
               ;; Did either move? Then refit those that are internal and moved.
               ;; box2d stores branch-free through a blend (b2StoreAABBV); a
               ;; conditional store gives the same array.
               (unless (= 0 (logand (logior flags1 flags2) +moved-node+))
                 (when (= (logand flags1 (logior +leaf-node+ +moved-node+)) +moved-node+)
                   (let ((children (flag-index flags1)))
                     (setf (aabb-aref a pair)
                           (aabb-union (aabb-aref a children) (aabb-aref a (+ children 1))))))
                 (when (= (logand flags2 (logior +leaf-node+ +moved-node+)) +moved-node+)
                   (let ((children (flag-index flags2)))
                     (setf (aabb-aref a (+ pair 1))
                           (aabb-union (aabb-aref a children) (aabb-aref a (+ children 1))))))))))
  nil)
