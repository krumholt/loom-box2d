;;;; island.lisp -- persistent islands for sleep: link/unlink, merge, split
;;;;   (island.c, island.h)
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; An island is a connected component of awake (or sleeping) bodies joined by
;;;; touching contacts and joints. Contacts and joints may connect to static
;;;; bodies, but static bodies are never in an island. Islands merge eagerly
;;;; when a contact starts touching or a joint is created (LINK-CONTACT,
;;;; LINK-JOINT) and split lazily: unlinking only counts removed constraints
;;;; (CONSTRAINT-REMOVE-COUNT), and the solver splits one candidate island per
;;;; step with union-find (SPLIT-ISLAND).
;;;;
;;;; The ISLAND struct (world-types.lisp) owns three arrays: BODIES (body ids),
;;;; CONTACTS and JOINTS (flat links: id, body-id-a, body-id-b), so the
;;;; union-find never touches the contact and joint objects. b2IslandSim is an
;;;; int: a solver set's ISLAND-SIMS holds island ids. Destroying an island
;;;; clears its arrays and keeps their storage.
;;;;
;;;; The union-find scratch (box2d's arena allocations in b2SplitIsland) is kept
;;;; in **SPLIT-SCRATCH**, grown as needed and reused, so splitting does not
;;;; allocate once warm.
;;;; COORDINATOR: this scratch would belong in the world (or step context) for
;;;; several worlds stepping in parallel threads; it is one global for now.

(in-package #:loom-box2d/internal)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(create-island destroy-island link-contact unlink-contact link-joint unlink-joint
            split-island split-island-task validate-island)))

(declaim #.*optimize-default*)

;;; ------------------------------------------------------------------------
;;; create / destroy

(defun create-island (world set-index)
  "b2CreateIsland: allocate an empty island in solver set SET-INDEX (awake or
sleeping) and return it."
  (declare (type world world) (type i32 set-index))
  (b2-assert (or (= set-index +awake-set+) (>= set-index +first-sleeping-set+)))
  (let* ((islands (world-islands world))
         (island-id (alloc-id (world-island-id-pool world))))
    (if (= island-id (island-array-count islands))
        (reset-island (island-array-emplace islands))
        (b2-assert (= (island-set-index (island-array-ref islands island-id)) +null-index+)))
    (let ((set (solver-set-array-ref (world-solver-sets world) set-index))
          (island (island-array-ref islands island-id)))
      (setf (island-set-index island) set-index
            (island-local-index island) (int-array-count (solver-set-island-sims set))
            (island-island-id island) island-id)
      ;; b2Array_Create of the three arrays
      (int-array-clear (island-bodies island))
      (contact-link-array-clear (island-contacts island))
      (joint-link-array-clear (island-joints island))
      (setf (island-constraint-remove-count island) 0)
      (int-array-push (solver-set-island-sims set) island-id)
      island)))

(defun destroy-island (world island-id)
  "b2DestroyIsland: remove island ISLAND-ID (assumed empty) from its solver
set, clear it and free its id."
  (declare (type world world) (type i32 island-id))
  (when (= (world-split-island-id world) island-id)
    (setf (world-split-island-id world) +null-index+))
  (let* ((islands (world-islands world))
         (island (island-array-ref islands island-id))
         (set (solver-set-array-ref (world-solver-sets world) (island-set-index island)))
         (island-sims (solver-set-island-sims set)))
    (let* ((local-index (island-local-index island))
           (last-index (- (int-array-count island-sims) 1))
           (move-island-id (int-array-ref island-sims last-index)))
      (b2-assert (and (<= 0 local-index) (<= local-index last-index)))
      (setf (int-array-ref island-sims local-index) move-island-id
            (island-local-index (island-array-ref islands move-island-id)) local-index
            (int-array-count island-sims) last-index))
    ;; Free island and id (preserve island revision)
    (reset-island island)
    (setf (island-local-index island) +null-index+
          (island-island-id island) +null-index+
          (island-set-index island) +null-index+)
    (b2-validate (= (island-local-index island) +null-index+))
    (free-id (world-island-id-pool world) island-id))
  nil)

;;; ------------------------------------------------------------------------
;;; merging

(defun merge-islands (world island-id-a island-id-b)
  "b2MergeIslands (static): merge the smaller island into the bigger one (by
body count, A on ties) and return the id of the survivor. Either id may be -1."
  (declare (type world world) (type i32 island-id-a island-id-b))
  (cond
    ((= island-id-a island-id-b) island-id-a)
    ((= island-id-a +null-index+)
     (b2-assert (/= island-id-b +null-index+))
     island-id-b)
    ((= island-id-b +null-index+)
     (b2-assert (/= island-id-a +null-index+))
     island-id-a)
    (t
     (let* ((islands (world-islands world))
            (island-a (island-array-ref islands island-id-a))
            (island-b (island-array-ref islands island-id-b))
            (big-island island-a)
            (small-island island-b))
       ;; Keep the biggest island to reduce cache misses
       (unless (>= (int-array-count (island-bodies island-a))
                   (int-array-count (island-bodies island-b)))
         (setf big-island island-b small-island island-a))
       (let ((big-island-id (island-island-id big-island))
             (big-bodies (island-bodies big-island))
             (small-bodies (island-bodies small-island)))
         (int-array-grow big-bodies (+ (int-array-count big-bodies) (int-array-count small-bodies)))
         ;; Move bodies from smaller island to larger island
         (dotimes (i (int-array-count small-bodies))
           (let* ((body-id (int-array-ref small-bodies i))
                  (body (body-array-ref (world-bodies world) body-id)))
             (b2-validate (= (body-island-id body) (island-island-id small-island)))
             (setf (body-island-id body) big-island-id
                   (body-island-index body) (int-array-count big-bodies))
             (int-array-push big-bodies body-id)))

         ;; Migrate contacts from smaller island to larger island
         (let ((big (island-contacts big-island)) (small (island-contacts small-island)))
           (when (> (contact-link-array-count small) 0)
             (contact-link-array-grow big (+ (contact-link-array-count big)
                                             (contact-link-array-count small)))
             (dotimes (i (contact-link-array-count small))
               (let ((contact (contact-array-ref
                               (world-contacts world)
                               (contact-link-contact-id (contact-link-array-data small) i))))
                 (setf (contact-island-id contact) big-island-id
                       (contact-island-index contact) (contact-link-array-count big))
                 (contact-link-array-push big (contact-link-array-ref small i))))))

         ;; Migrate joints from smaller island to larger island
         (let ((big (island-joints big-island)) (small (island-joints small-island)))
           (when (> (joint-link-array-count small) 0)
             (joint-link-array-grow big (+ (joint-link-array-count big)
                                           (joint-link-array-count small)))
             (dotimes (i (joint-link-array-count small))
               (let ((joint (joint-array-ref
                             (world-joints world)
                             (joint-link-joint-id (joint-link-array-data small) i))))
                 (setf (joint-island-id joint) big-island-id
                       (joint-island-index joint) (joint-link-array-count big))
                 (joint-link-array-push big (joint-link-array-ref small i))))))

         ;; Track removed constraints
         (incf (island-constraint-remove-count big-island)
               (island-constraint-remove-count small-island))

         (destroy-island world (island-island-id small-island))

         #+loom-box2d-debug (validate-island world big-island-id)

         big-island-id)))))

(defun add-contact-to-island (world island-id contact)
  "b2AddContactToIsland (static): append CONTACT's link to island ISLAND-ID."
  (declare (type world world) (type i32 island-id) (type contact contact))
  (b2-assert (= (contact-island-id contact) +null-index+))
  (b2-assert (= (contact-island-index contact) +null-index+))
  (let ((island (island-array-ref (world-islands world) island-id)))
    (setf (contact-island-id contact) island-id
          (contact-island-index contact) (contact-link-array-count (island-contacts island)))
    (contact-link-array-push (island-contacts island)
                             (values (contact-contact-id contact)
                                     (contact-edge-body-id contact 0)
                                     (contact-edge-body-id contact 1))))
  #+loom-box2d-debug (validate-island world island-id)
  nil)

(defun link-contact (world contact)
  "b2LinkContact: link a contact that started touching into the island graph:
wake a sleeping body touched by an awake one, merge the bodies' islands and
add the contact to the survivor."
  (declare (type world world) (type contact contact))
  (b2-assert (/= 0 (logand (contact-flags contact) +contact-touching-flag+)))
  (let* ((bodies (world-bodies world))
         (body-a (body-array-ref bodies (contact-edge-body-id contact 0)))
         (body-b (body-array-ref bodies (contact-edge-body-id contact 1))))
    (b2-assert (and (/= (body-set-index body-a) +disabled-set+)
                    (/= (body-set-index body-b) +disabled-set+)))
    (b2-assert (or (/= (body-set-index body-a) +static-set+)
                   (/= (body-set-index body-b) +static-set+)))
    ;; Wake bodyB if bodyA is awake and bodyB is sleeping
    (when (and (= (body-set-index body-a) +awake-set+)
               (>= (body-set-index body-b) +first-sleeping-set+))
      (wake-solver-set world (body-set-index body-b)))
    ;; Wake bodyA if bodyB is awake and bodyA is sleeping
    (when (and (= (body-set-index body-b) +awake-set+)
               (>= (body-set-index body-a) +first-sleeping-set+))
      (wake-solver-set world (body-set-index body-a)))
    (let ((island-id-a (body-island-id body-a))
          (island-id-b (body-island-id body-b)))
      ;; Static bodies have null island indices.
      (b2-assert (or (/= (body-set-index body-a) +static-set+) (= island-id-a +null-index+)))
      (b2-assert (or (/= (body-set-index body-b) +static-set+) (= island-id-b +null-index+)))
      (b2-assert (or (/= island-id-a +null-index+) (/= island-id-b +null-index+)))
      ;; Merge islands. This will destroy one of the islands.
      (let ((final-island-id (merge-islands world island-id-a island-id-b)))
        ;; Add contact to the island that survived
        (add-contact-to-island world final-island-id contact))))
  nil)

(defun unlink-contact (world contact)
  "b2UnlinkContact: remove CONTACT from its island (it stopped touching or is
destroyed) and count the removal for a later split."
  (declare (type world world) (type contact contact))
  (b2-assert (/= (contact-island-id contact) +null-index+))
  (let* ((island-id (contact-island-id contact))
         (island (island-array-ref (world-islands world) island-id))
         (links (island-contacts island))
         (remove-index (contact-island-index contact)))
    (b2-assert (and (<= 0 remove-index) (< remove-index (contact-link-array-count links))))
    (b2-assert (= (contact-link-contact-id (contact-link-array-data links) remove-index)
                  (contact-contact-id contact)))
    (let ((moved-index (contact-link-array-remove-swap links remove-index)))
      (when (/= moved-index +null-index+)
        ;; Fix islandIndex on the contact that was swapped into removeIndex
        (let ((moved-contact (contact-array-ref
                              (world-contacts world)
                              (contact-link-contact-id (contact-link-array-data links) remove-index))))
          (b2-assert (= (contact-island-index moved-contact) moved-index))
          (setf (contact-island-index moved-contact) remove-index))))
    (setf (contact-island-id contact) +null-index+
          (contact-island-index contact) +null-index+)
    (incf (island-constraint-remove-count island))
    #+loom-box2d-debug (validate-island world island-id))
  nil)

(defun add-joint-to-island (world island-id joint)
  "b2AddJointToIsland (static): append JOINT's link to island ISLAND-ID."
  (declare (type world world) (type i32 island-id) (type joint joint))
  (b2-assert (= (joint-island-id joint) +null-index+))
  (b2-assert (= (joint-island-index joint) +null-index+))
  (let ((island (island-array-ref (world-islands world) island-id)))
    (setf (joint-island-id joint) island-id
          (joint-island-index joint) (joint-link-array-count (island-joints island)))
    (joint-link-array-push (island-joints island)
                           (values (joint-joint-id joint)
                                   (joint-edge-body-id joint 0)
                                   (joint-edge-body-id joint 1))))
  #+loom-box2d-debug (validate-island world island-id)
  nil)

(defun link-joint (world joint)
  "b2LinkJoint: link a new joint into the island graph: wake a sleeping body
jointed to an awake one, merge the bodies' islands and add the joint."
  (declare (type world world) (type joint joint))
  (let* ((bodies (world-bodies world))
         (body-a (body-array-ref bodies (joint-edge-body-id joint 0)))
         (body-b (body-array-ref bodies (joint-edge-body-id joint 1))))
    (b2-assert (or (= (body-type body-a) +dynamic-body+) (= (body-type body-b) +dynamic-body+)))
    (cond ((and (= (body-set-index body-a) +awake-set+)
                (>= (body-set-index body-b) +first-sleeping-set+))
           (wake-solver-set world (body-set-index body-b)))
          ((and (= (body-set-index body-b) +awake-set+)
                (>= (body-set-index body-a) +first-sleeping-set+))
           (wake-solver-set world (body-set-index body-a))))
    (let ((island-id-a (body-island-id body-a))
          (island-id-b (body-island-id body-b)))
      (b2-assert (or (/= island-id-a +null-index+) (/= island-id-b +null-index+)))
      ;; Merge islands. This will destroy one of the islands.
      (let ((final-island-id (merge-islands world island-id-a island-id-b)))
        ;; Add joint the island that survived
        (add-joint-to-island world final-island-id joint))))
  nil)

(defun unlink-joint (world joint)
  "b2UnlinkJoint: remove JOINT from its island, if any (it is being destroyed
or disabled), and count the removal for a later split."
  (declare (type world world) (type joint joint))
  (when (= (joint-island-id joint) +null-index+)
    (return-from unlink-joint nil))
  (let* ((island-id (joint-island-id joint))
         (island (island-array-ref (world-islands world) island-id))
         (links (island-joints island))
         (remove-index (joint-island-index joint)))
    (b2-assert (and (<= 0 remove-index) (< remove-index (joint-link-array-count links))))
    (b2-assert (= (joint-link-joint-id (joint-link-array-data links) remove-index)
                  (joint-joint-id joint)))
    (let ((moved-index (joint-link-array-remove-swap links remove-index)))
      (when (/= moved-index +null-index+)
        ;; Fix islandIndex on the joint that was swapped into removeIndex
        (let ((moved-joint (joint-array-ref
                            (world-joints world)
                            (joint-link-joint-id (joint-link-array-data links) remove-index))))
          (b2-assert (= (joint-island-index moved-joint) moved-index))
          (setf (joint-island-index moved-joint) remove-index))))
    (setf (joint-island-id joint) +null-index+
          (joint-island-index joint) +null-index+)
    (incf (island-constraint-remove-count island))
    #+loom-box2d-debug (validate-island world island-id))
  nil)

;;; ------------------------------------------------------------------------
;;; splitting (union-find)

(deftype %i32-vector () '(simple-array i32 (*)))

(defstruct (%split-scratch (:copier nil) (:predicate nil))
  "Persistent replacement for b2SplitIsland's arena allocations."
  (parents (make-array 0 :element-type 'i32) :type %i32-vector)
  (contact-counts (make-array 0 :element-type 'i32) :type %i32-vector)
  (joint-counts (make-array 0 :element-type 'i32) :type %i32-vector)
  (ranks (make-array 0 :element-type 'i32) :type %i32-vector)
  (root-map (make-array 0 :element-type 'i32) :type %i32-vector)
  (component-body-counts (make-array 0 :element-type 'i32) :type %i32-vector)
  (component-contact-counts (make-array 0 :element-type 'i32) :type %i32-vector)
  (component-joint-counts (make-array 0 :element-type 'i32) :type %i32-vector)
  (island-ids (make-array 0 :element-type 'i32) :type %i32-vector))

(declaim (inline %split-scratch))
(defun %split-scratch (world)
  "WORLD's split scratch (its SPLIT-SCRATCH slot), made on first use. Per
world, so that worlds stepping on different threads do not share it; within a
step only the island split task uses it."
  (declare (type world world))
  (the %split-scratch
       (or (world-split-scratch world)
           (setf (world-split-scratch world) (make-%split-scratch)))))

(defmacro %scratch (accessor n)
  "The scratch vector ACCESSOR of the split scratch SCRATCH (a variable bound
in the caller), grown to at least N elements (contents unspecified, like
b2StackAlloc)."
  `(let ((v (,accessor scratch)) (n ,n))
     (if (>= (length v) n)
         v
         (setf (,accessor scratch)
               (make-array (max n (* 2 (length v))) :element-type 'i32)))))

(declaim (inline island-find-parent))
(defun island-find-parent (parents node)
  "b2IslandFindParent (static): the root of NODE, halving the path on the way."
  (declare (type %i32-vector parents) (type i32 node))
  ;; Walk the chain of parents to find the node that is its own parent (the root)
  (loop until (= (aref parents node) node)
        do (let ((grand-parent (aref parents (aref parents node))))
             (setf (aref parents node) grand-parent
                   node grand-parent)))
  node)

(declaim (inline island-union))
(defun island-union (parents ranks node1 node2 contact-counts joint-counts)
  "b2IslandUnion (static): connect the components of NODE1 and NODE2 by rank,
accumulating the per-component contact and joint counts in the new root."
  (declare (type %i32-vector parents ranks contact-counts joint-counts) (type i32 node1 node2))
  (let ((root1 (island-find-parent parents node1))
        (root2 (island-find-parent parents node2)))
    (when (/= root1 root2)
      (cond ((< (aref ranks root1) (aref ranks root2))
             (setf (aref parents root1) root2)
             (incf (aref contact-counts root2) (aref contact-counts root1))
             (incf (aref joint-counts root2) (aref joint-counts root1)))
            ((> (aref ranks root1) (aref ranks root2))
             (setf (aref parents root2) root1)
             (incf (aref contact-counts root1) (aref contact-counts root2))
             (incf (aref joint-counts root1) (aref joint-counts root2)))
            (t
             (setf (aref parents root2) root1)
             (incf (aref ranks root1))
             (incf (aref contact-counts root1) (aref contact-counts root2))
             (incf (aref joint-counts root1) (aref joint-counts root2))))))
  nil)

(defun split-island (world base-id)
  "b2SplitIsland: split awake island BASE-ID, which has had constraints
removed, into its connected components (union-find over its contact and joint
links). If it is still connected only its remove count is reset; otherwise
one new awake island is made per component, in order of first body, and the
base island is destroyed."
  (declare (type world world) (type i32 base-id))
  (let ((base-island (island-array-ref (world-islands world) base-id)))
    (b2-assert (> (island-constraint-remove-count base-island) 0))
    (b2-assert (= (island-set-index base-island) +awake-set+))
    #+loom-box2d-debug (validate-island world base-id)
    ;; Keep the base island's arrays (box2d detaches them: b2CreateIsland may
    ;; reallocate the island array). The new islands have their own arrays;
    ;; the base island's are cleared when it is destroyed at the end.
    (let* ((scratch (%split-scratch world))
           (base-bodies (island-bodies base-island))
           (base-contacts (island-contacts base-island))
           (base-joints (island-joints base-island))
           (base-body-count (int-array-count base-bodies))
           (base-body-ids (int-array-data base-bodies))
           (base-contact-count (contact-link-array-count base-contacts))
           (contact-links (contact-link-array-data base-contacts))
           (base-joint-count (joint-link-array-count base-joints))
           (joint-links (joint-link-array-data base-joints))
           (parents (%scratch %split-scratch-parents base-body-count))
           (contact-counts (%scratch %split-scratch-contact-counts base-body-count))
           (joint-counts (%scratch %split-scratch-joint-counts base-body-count))
           (ranks (%scratch %split-scratch-ranks base-body-count))
           (bodies (world-bodies world)))
      (declare (type %i32-vector parents contact-counts joint-counts ranks))
      (dotimes (i base-body-count)
        (setf (aref parents i) i
              (aref ranks i) 0
              (aref contact-counts i) 0
              (aref joint-counts i) 0))

      ;; Union over contacts, then joints, tracking per-component counts
      (macrolet ((union-over (count links id-a id-b counts)
                   `(dotimes (i ,count)
                      (let* ((body-id-a (,id-a ,links i))
                             (body-id-b (,id-b ,links i))
                             (island-index-a (progn
                                               (b2-validate (and (<= 0 body-id-a)
                                                                 (< body-id-a (body-array-count bodies))))
                                               (body-island-index (body-array-ref bodies body-id-a))))
                             (island-index-b (progn
                                               (b2-validate (and (<= 0 body-id-b)
                                                                 (< body-id-b (body-array-count bodies))))
                                               (body-island-index (body-array-ref bodies body-id-b)))))
                        ;; Only connect non-static bodies
                        (if (and (/= island-index-a +null-index+) (/= island-index-b +null-index+))
                            (progn
                              (b2-validate (and (<= 0 island-index-a) (< island-index-a base-body-count)))
                              (b2-validate (and (<= 0 island-index-b) (< island-index-b base-body-count)))
                              (island-union parents ranks island-index-a island-index-b
                                            contact-counts joint-counts)
                              (incf (aref ,counts (island-find-parent parents island-index-a))))
                            (let ((island-index (if (/= island-index-a +null-index+)
                                                    island-index-a
                                                    island-index-b)))
                              (incf (aref ,counts (island-find-parent parents island-index)))))))))
        (union-over base-contact-count contact-links
                    contact-link-body-id-a contact-link-body-id-b contact-counts)
        (union-over base-joint-count joint-links
                    joint-link-body-id-a joint-link-body-id-b joint-counts))

      ;; Flatten all parent indices and count connected components.
      (let ((component-count 0))
        (dotimes (i base-body-count)
          (setf (aref parents i) (island-find-parent parents i))
          (when (= (aref parents i) i)
            (incf component-count)))

        ;; The island is still fully connected, no split needed.
        (when (= component-count 1)
          (setf (island-constraint-remove-count base-island) 0)
          (return-from split-island nil))

        ;; Map from body index to new island index. Only set for root bodies.
        (let ((root-map (%scratch %split-scratch-root-map base-body-count))
              (component-body-counts (%scratch %split-scratch-component-body-counts component-count))
              (component-contact-counts (%scratch %split-scratch-component-contact-counts
                                                  component-count))
              (component-joint-counts (%scratch %split-scratch-component-joint-counts
                                                component-count))
              (island-count 0))
          (declare (type %i32-vector root-map component-body-counts component-contact-counts
                         component-joint-counts)
                   (type i32 island-count))
          (fill root-map +null-index+ :end base-body-count)

          ;; Find the root body for each body and create islands as needed.
          ;; Extract per-component counts from the root nodes' accumulated counts.
          (dotimes (i base-body-count)
            (let ((root-index (aref parents i)))
              (when (= (aref root-map root-index) +null-index+)
                (setf (aref root-map root-index) island-count
                      (aref component-body-counts island-count) 0
                      (aref component-contact-counts island-count) (aref contact-counts root-index)
                      (aref component-joint-counts island-count) (aref joint-counts root-index))
                (incf island-count))
              (incf (aref component-body-counts (aref root-map root-index)))))

          (b2-assert (= island-count component-count))

          ;; Map from new island index to island id
          (let ((island-ids (%scratch %split-scratch-island-ids island-count)))
            (declare (type %i32-vector island-ids))
            ;; Create new islands and reserve body/contact/joint arrays
            (dotimes (i island-count)
              (let ((new-island (create-island world +awake-set+)))
                (setf (aref island-ids i) (island-island-id new-island))
                ;; Reserve arrays to avoid wasteful growth and copies.
                (int-array-reserve (island-bodies new-island) (aref component-body-counts i))
                (contact-link-array-reserve (island-contacts new-island)
                                            (aref component-contact-counts i))
                (joint-link-array-reserve (island-joints new-island)
                                          (aref component-joint-counts i))))

            ;; Assign bodies to new islands
            (dotimes (i base-body-count)
              (let* ((body-id (aref base-body-ids i))
                     (root (island-find-parent parents i))
                     (new-island-id (aref island-ids (aref root-map root)))
                     (body (body-array-ref bodies body-id))
                     (new-island (island-array-ref (world-islands world) new-island-id)))
                (setf (body-island-id body) new-island-id
                      (body-island-index body) (int-array-count (island-bodies new-island)))
                ;; Ensure the array has the correct capacity
                (b2-validate (< (int-array-count (island-bodies new-island))
                                (int-array-capacity (island-bodies new-island))))
                (int-array-push (island-bodies new-island) body-id)))

            ;; Assign contacts, then joints, to the island of their bodies.
            ;; Static bodies don't have an island id.
            (macrolet ((assign (count links link-ref id-ref id-a id-b objects object-ref
                                 island-id-accessor island-index-accessor island-links
                                 links-count links-capacity links-push)
                         `(dotimes (i ,count)
                            (let* ((object (,object-ref (,objects world) (,id-ref ,links i)))
                                   (body-a (body-array-ref bodies (,id-a ,links i)))
                                   (body-b (body-array-ref bodies (,id-b ,links i)))
                                   (target-island-id (if (/= (body-island-id body-a) +null-index+)
                                                         (body-island-id body-a)
                                                         (body-island-id body-b)))
                                   (target-island (island-array-ref (world-islands world)
                                                                    target-island-id))
                                   (target-links (,island-links target-island)))
                              (setf (,island-id-accessor object) target-island-id
                                    (,island-index-accessor object) (,links-count target-links))
                              ;; Ensure the array has the correct capacity
                              (b2-validate (< (,links-count target-links)
                                              (,links-capacity target-links)))
                              (,links-push target-links (,link-ref ,links i))))))
              (assign base-contact-count contact-links contact-link-aref contact-link-contact-id
                      contact-link-body-id-a contact-link-body-id-b world-contacts contact-array-ref
                      contact-island-id contact-island-index island-contacts
                      contact-link-array-count contact-link-array-capacity contact-link-array-push)
              (assign base-joint-count joint-links joint-link-aref joint-link-joint-id
                      joint-link-body-id-a joint-link-body-id-b world-joints joint-array-ref
                      joint-island-id joint-island-index island-joints
                      joint-link-array-count joint-link-array-capacity joint-link-array-push))

            ;; Destroy the base island (this clears the base arrays read above)
            (destroy-island world base-id))))))
  nil)

(defun split-island-task (world)
  "b2SplitIslandTask: split the world's split candidate island
(WORLD-SPLIT-ISLAND-ID) and clear the candidate. Called during the constraint
solve while islands are not being touched (C's task context is the world)."
  (declare (type world world))
  (b2-assert (/= (world-split-island-id world) +null-index+))
  (split-island world (world-split-island-id world))
  (setf (world-split-island-id world) +null-index+)
  nil)

;;; ------------------------------------------------------------------------
;;; validation

(defmacro %island-check (form)
  `(unless ,form (error "island validation failed: ~s" ',form)))

(defun validate-island (world island-id)
  "b2ValidateIsland: check island ISLAND-ID's bodies, contacts and joints point
back at it with the right indices and set, signalling an error on the first
violation. Deviation: box2d compiles the checks out unless
B2_ENABLE_VALIDATION; this function always checks, and the port calls it
only under :LOOM-BOX2D-DEBUG (and from tests)."
  (declare (type world world) (type i32 island-id))
  (when (= island-id +null-index+)
    (return-from validate-island nil))
  (let ((island (island-array-ref (world-islands world) island-id)))
    (%island-check (= (island-island-id island) island-id))
    (%island-check (/= (island-set-index island) +null-index+))
    (let ((bodies (island-bodies island)))
      (%island-check (> (int-array-count bodies) 0))
      (%island-check (<= (int-array-count bodies) (get-id-count (world-body-id-pool world))))
      (dotimes (i (int-array-count bodies))
        (let ((body (body-array-ref (world-bodies world) (int-array-ref bodies i))))
          (%island-check (= (body-island-id body) island-id))
          (%island-check (= (body-island-index body) i))
          (%island-check (= (body-set-index body) (island-set-index island))))))
    (let ((links (island-contacts island)))
      (when (> (contact-link-array-count links) 0)
        (%island-check (<= (contact-link-array-count links) (get-id-count (world-contact-id-pool world))))
        (dotimes (i (contact-link-array-count links))
          (let ((contact (contact-array-ref (world-contacts world)
                                            (contact-link-contact-id
                                             (contact-link-array-data links) i))))
            (%island-check (= (contact-set-index contact) (island-set-index island)))
            (%island-check (= (contact-island-id contact) island-id))
            (%island-check (= (contact-island-index contact) i))))))
    (let ((links (island-joints island)))
      (when (> (joint-link-array-count links) 0)
        (%island-check (<= (joint-link-array-count links) (get-id-count (world-joint-id-pool world))))
        (dotimes (i (joint-link-array-count links))
          (let ((joint (joint-array-ref (world-joints world)
                                        (joint-link-joint-id (joint-link-array-data links) i))))
            (%island-check (= (joint-set-index joint) (island-set-index island)))
            (%island-check (= (joint-island-id joint) island-id))
            (%island-check (= (joint-island-index joint) i)))))))
  nil)
