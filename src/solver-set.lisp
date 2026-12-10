;;;; solver-set.lisp -- moving bodies, contacts, joints and islands between
;;;;   solver sets: wake, sleep, merge, transfer (solver_set.c, solver_set.h)
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; The SOLVER-SET struct and the set constants (+static-set+ +disabled-set+
;;;; +awake-set+ +first-sleeping-set+) are in world-types.lisp. Sets used:
;;;;   - static set: static bodies and joints between static bodies
;;;;   - disabled set: disabled bodies and their joints, plus the non-touching
;;;;     contacts between sleeping bodies (which have no clear owner)
;;;;   - awake set: awake bodies with their body states, awake non-touching
;;;;     contacts, awake islands. Touching contacts and joints of awake bodies
;;;;     live in the constraint graph instead.
;;;;   - one sleeping set per sleeping island (sets merge when joints are made
;;;;     between sleeping islands): its bodies, contacts, joints, islands.
;;;;
;;;; Element moves follow DATA-MODEL.md section 2 (emplace + copy, remove-swap +
;;;; fix the moved element's local index) in exactly box2d's order, which feeds
;;;; the solve order. b2DestroySolverSet clears the set's arrays and keeps their
;;;; storage (RESET-SOLVER-SET), so sleeping and waking do not allocate once warm.

(in-package #:loom-box2d/internal)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(destroy-solver-set wake-solver-set try-sleep-island merge-solver-sets
            remove-body-sim transfer-body transfer-joint)))

(declaim #.*optimize-default*)

(defun destroy-solver-set (world set-index)
  "b2DestroySolverSet: empty solver set SET-INDEX (its arrays are cleared, their
storage kept), free its id and mark it unused (set index -1)."
  (declare (type world world) (type i32 set-index))
  (let ((set (solver-set-array-ref (world-solver-sets world) set-index)))
    (reset-solver-set set)
    (free-id (world-solver-set-id-pool world) set-index)
    (setf (solver-set-set-index set) +null-index+))
  nil)

(defun %move-contact-sim (world from to local-index set-index)
  "Move the contact sim at LOCAL-INDEX of the contact sim array FROM to the end
of TO; its contact gets SET-INDEX and the new local index, and the contact
swapped into LOCAL-INDEX of FROM gets its local index fixed. Returns the new
sim in TO. (The non-touching contact moves of b2WakeSolverSet and
b2TrySleepIsland, which are identical.)"
  (declare (type world world) (type contact-sim-array from to) (type i32 local-index set-index))
  (let* ((contact-sim (contact-sim-array-ref from local-index))
         (contact (contact-array-ref (world-contacts world) (contact-sim-contact-id contact-sim))))
    (setf (contact-set-index contact) set-index
          (contact-local-index contact) (contact-sim-array-count to))
    (let ((new-sim (copy-contact-sim-into (contact-sim-array-emplace to) contact-sim))
          (moved-local-index (contact-sim-array-remove-swap from local-index)))
      (when (/= moved-local-index +null-index+)
        ;; fix moved element
        (let* ((moved-sim (contact-sim-array-ref from local-index))
               (moved-contact (contact-array-ref (world-contacts world)
                                                 (contact-sim-contact-id moved-sim))))
          (b2-assert (= (contact-local-index moved-contact) moved-local-index))
          (setf (contact-local-index moved-contact) local-index)))
      new-sim)))

(defun wake-solver-set (world set-index)
  "b2WakeSolverSet: move every body, contact, joint and island of sleeping set
SET-INDEX to the awake set (touching contacts and joints into the constraint
graph), wake the non-touching contacts of its bodies that are in the disabled
set, and destroy the set. Does not merge islands."
  (declare (type world world) (type i32 set-index))
  (b2-assert (>= set-index +first-sleeping-set+))
  (let* ((sets (world-solver-sets world))
         (set (solver-set-array-ref sets set-index))
         (awake-set (solver-set-array-ref sets +awake-set+))
         (disabled-set (solver-set-array-ref sets +disabled-set+))
         (bodies (world-bodies world))
         (contacts (world-contacts world))
         (awake-sims (solver-set-body-sims awake-set))
         (awake-states (solver-set-body-states awake-set))
         (awake-contact-sims (solver-set-contact-sims awake-set)))
    ;; Contacts can be in several places:
    ;; 1. non-touching contacts in the disabled set
    ;; 2. non-touching contacts already in the awake set
    ;; 3. touching contacts in the sleeping set
    ;; This handles contact types 1 and 3. Type 2 doesn't need any action
    ;; beyond fixing the body sim index.
    (dotimes (i (body-sim-array-count (solver-set-body-sims set)))
      (let* ((sim-src (body-sim-array-ref (solver-set-body-sims set) i))
             (body (body-array-ref bodies (body-sim-body-id sim-src))))
        (b2-assert (= (body-set-index body) set-index))
        (setf (body-set-index body) +awake-set+
              (body-local-index body) (body-sim-array-count awake-sims)
              ;; Reset sleep timer
              (body-sleep-time body) 0f0)
        (copy-body-sim-into (body-sim-array-emplace awake-sims) sim-src)
        (let* ((state (body-state-array-emplace awake-states))
               (data (body-state-array-data awake-states)))
          (setf (body-state-values data state) (identity-body-state))
          (setf (body-state-flags data state) (body-flags body)))
        ;; Move non-touching contacts from disabled set to awake set.
        (let ((encoded-body-sim-index (body-local-index body))
              (contact-key (body-head-contact-key body)))
          (loop until (= contact-key +null-index+)
                do (let* ((edge-index (logand contact-key 1))
                          (contact-id (ash contact-key -1))
                          (contact (contact-array-ref contacts contact-id)))
                     (setf contact-key (contact-edge-next-key contact edge-index))
                     (cond
                       ((/= (contact-set-index contact) +disabled-set+)
                        (b2-assert (or (= (contact-set-index contact) +awake-set+)
                                       (= (contact-set-index contact) set-index)))
                        ;; If this contact is awake but not touching, fix up
                        ;; the body sim index here.
                        (when (= (contact-set-index contact) +awake-set+)
                          (b2-assert (= (contact-color-index contact) +null-index+))
                          (let ((awake-contact-sim (contact-sim-array-ref
                                                    awake-contact-sims
                                                    (contact-local-index contact))))
                            (if (= edge-index 0)
                                (setf (contact-sim-encoded-body-sim-a awake-contact-sim)
                                      encoded-body-sim-index)
                                (setf (contact-sim-encoded-body-sim-b awake-contact-sim)
                                      encoded-body-sim-index)))))
                       (t
                        (let ((local-index (contact-local-index contact)))
                          (b2-assert (and (= 0 (logand (contact-flags contact)
                                                       +contact-touching-flag+))
                                          (= 0 (manifold-point-count
                                                (contact-sim-manifold
                                                 (contact-sim-array-ref
                                                  (solver-set-contact-sims disabled-set)
                                                  local-index))))))
                          (let ((awake-contact-sim
                                  (%move-contact-sim world (solver-set-contact-sims disabled-set)
                                                     awake-contact-sims local-index +awake-set+)))
                            (if (= edge-index 0)
                                (setf (contact-sim-encoded-body-sim-a awake-contact-sim)
                                      encoded-body-sim-index)
                                (setf (contact-sim-encoded-body-sim-b awake-contact-sim)
                                      encoded-body-sim-index)))))))))))

    ;; transfer touching contacts from sleeping set to contact graph
    (let ((contact-sims (solver-set-contact-sims set)))
      (dotimes (i (contact-sim-array-count contact-sims))
        (let* ((contact-sim (contact-sim-array-ref contact-sims i))
               (contact (contact-array-ref contacts (contact-sim-contact-id contact-sim))))
          (b2-assert (/= 0 (logand (contact-flags contact) +contact-touching-flag+)))
          (b2-assert (/= 0 (logand (contact-sim-sim-flags contact-sim) +sim-touching-flag+)))
          (b2-assert (> (manifold-point-count (contact-sim-manifold contact-sim)) 0))
          (b2-assert (= (contact-set-index contact) set-index))
          (add-contact-to-graph world contact-sim contact)
          (setf (contact-set-index contact) +awake-set+))))

    ;; transfer joints from sleeping set to awake set
    (let ((joint-sims (solver-set-joint-sims set)))
      (dotimes (i (joint-sim-array-count joint-sims))
        (let* ((joint-sim (joint-sim-array-ref joint-sims i))
               (joint (joint-array-ref (world-joints world) (joint-sim-joint-id joint-sim))))
          (b2-assert (= (joint-set-index joint) set-index))
          (add-joint-to-graph world joint-sim joint)
          (setf (joint-set-index joint) +awake-set+))))

    ;; transfer islands from sleeping set to awake set. Usually a sleeping set
    ;; has only one island, but joints created between sleeping islands move
    ;; them to the same sleeping set.
    (let ((island-sims (solver-set-island-sims set))
          (awake-island-sims (solver-set-island-sims awake-set)))
      (dotimes (i (int-array-count island-sims))
        (let* ((island-id (int-array-ref island-sims i))
               (island (island-array-ref (world-islands world) island-id)))
          (setf (island-set-index island) +awake-set+
                (island-local-index island) (int-array-count awake-island-sims))
          (int-array-push awake-island-sims island-id)))))

  ;; destroy the sleeping set
  (destroy-solver-set world set-index)
  nil)

(defun try-sleep-island (world island-id)
  "b2TrySleepIsland: put awake island ISLAND-ID to sleep in a new sleeping
solver set, unless it has a pending split and more than one body. Moves its
bodies, touching contacts and joints there, and moves the non-touching
contacts of its bodies whose other body is not awake to the disabled set.
Islands must be visited in a deterministic order: data moves in island order."
  (declare (type world world) (type i32 island-id))
  (let ((island (island-array-ref (world-islands world) island-id)))
    (b2-assert (= (island-set-index island) +awake-set+))
    ;; Cannot put an island to sleep while it has a pending split and more than one body.
    (when (and (> (island-constraint-remove-count island) 0)
               (> (int-array-count (island-bodies island)) 1))
      (return-from try-sleep-island nil))

    ;; island is sleeping
    ;; - create new sleeping solver set
    ;; - move island to sleeping solver set
    ;; - identify non-touching contacts that should move to sleeping solver set or disabled set
    ;; - remove old island
    ;; - fix island
    (let* ((sets (world-solver-sets world))
           (sleep-set-id (alloc-id (world-solver-set-id-pool world))))
      (when (= sleep-set-id (solver-set-array-count sets))
        (let ((set (solver-set-array-emplace sets)))
          (reset-solver-set set)
          (setf (solver-set-set-index set) +null-index+)))
      (let ((sleep-set (solver-set-array-ref sets sleep-set-id))
            ;; grab the awake set after creating the sleep set (C: the array may resize)
            (awake-set (solver-set-array-ref sets +awake-set+))
            (bodies (world-bodies world))
            (contacts (world-contacts world))
            (graph (world-constraint-graph world)))
        (reset-solver-set sleep-set)
        (b2-assert (and (<= 0 (island-local-index island))
                        (< (island-local-index island)
                           (int-array-count (solver-set-island-sims awake-set)))))
        (setf (solver-set-set-index sleep-set) sleep-set-id)
        (body-sim-array-reserve (solver-set-body-sims sleep-set)
                                (int-array-count (island-bodies island)))
        (contact-sim-array-reserve (solver-set-contact-sims sleep-set)
                                   (contact-link-array-count (island-contacts island)))
        (joint-sim-array-reserve (solver-set-joint-sims sleep-set)
                                 (joint-link-array-count (island-joints island)))

        ;; move awake bodies to sleeping set
        ;; this shuffles around bodies in the awake set
        (let ((disabled-set (solver-set-array-ref sets +disabled-set+))
              (island-bodies (island-bodies island))
              (awake-sims (solver-set-body-sims awake-set))
              (awake-contact-sims (solver-set-contact-sims awake-set))
              (sleep-sims (solver-set-body-sims sleep-set))
              (move-events (world-body-move-events world)))
          (dotimes (i (int-array-count island-bodies))
            (let* ((body-id (int-array-ref island-bodies i))
                   (body (body-array-ref bodies body-id)))
              (b2-assert (= (body-set-index body) +awake-set+))
              (b2-assert (= (body-island-id body) island-id))
              (b2-assert (= (body-island-index body) i))
              (setf (body-flags body) (logandc2 (body-flags body) +body-transient-flags+))

              ;; Update the body move event to indicate this body fell asleep.
              ;; It could happen the body is forced asleep before it ever moves.
              (when (/= (body-body-move-index body) +null-index+)
                ;; todo the move index can be stale after disable/enable or a snapshot restore
                (when (< (body-body-move-index body) (body-move-event-array-count move-events))
                  (let* ((move-event (body-move-event-array-ref move-events
                                                                (body-body-move-index body)))
                         (event-body-id (body-move-event-body-id move-event)))
                    (when (and (= (- (body-id-index1 event-body-id) 1) body-id)
                               (= (body-id-generation event-body-id) (body-generation body)))
                      (setf (body-move-event-fell-asleep move-event) t))))
                (setf (body-body-move-index body) +null-index+))

              (let* ((awake-body-index (body-local-index body))
                     (awake-sim (body-sim-array-ref awake-sims awake-body-index))
                     (sleep-body-index (body-sim-array-count sleep-sims)))
                (setf (body-sim-flags awake-sim)
                      (logandc2 (body-sim-flags awake-sim) +body-transient-flags+))
                ;; move body sim to sleep set
                (copy-body-sim-into (body-sim-array-emplace sleep-sims) awake-sim)
                (let ((moved-body (remove-body-sim world awake-set awake-body-index)))
                  (when (and moved-body (/= (body-island-id moved-body) island-id))
                    ;; Update the contact sims for the moved body.
                    (refresh-body-contact-indices world moved-body)))
                ;; Destroy state, no need to clone.
                (body-state-array-remove-swap (solver-set-body-states awake-set) awake-body-index)
                (setf (body-set-index body) sleep-set-id
                      (body-local-index body) sleep-body-index))

              ;; Move non-touching contacts to the disabled set. Non-touching
              ;; contacts may exist between sleeping islands and there is no
              ;; clear ownership.
              (let ((contact-key (body-head-contact-key body)))
                (loop until (= contact-key +null-index+)
                      do (let* ((contact-id (ash contact-key -1))
                                (edge-index (logand contact-key 1))
                                (contact (contact-array-ref contacts contact-id)))
                           (b2-assert (= (contact-set-index contact) +awake-set+))
                           (setf contact-key (contact-edge-next-key contact edge-index))
                           (block continue
                             (when (/= (contact-color-index contact) +null-index+)
                               ;; contact is touching and will be moved separately
                               (b2-assert (/= 0 (logand (contact-flags contact)
                                                        +contact-touching-flag+)))
                               (return-from continue))
                             (let* ((local-index (contact-local-index contact))
                                    (contact-sim (contact-sim-array-ref awake-contact-sims
                                                                        local-index)))
                               (if (= edge-index 0)
                                   (setf (contact-sim-encoded-body-sim-a contact-sim) +null-index+)
                                   (setf (contact-sim-encoded-body-sim-b contact-sim) +null-index+))
                               ;; The other body may still be awake; it may still
                               ;; go to sleep and then it will be responsible for
                               ;; moving this contact to the disabled set.
                               (let* ((other-body-id (contact-edge-body-id contact
                                                                           (logxor edge-index 1)))
                                      (other-body (body-array-ref bodies other-body-id)))
                                 (when (= (body-set-index other-body) +awake-set+)
                                   (return-from continue)))
                               (b2-assert (= 0 (manifold-point-count
                                                (contact-sim-manifold contact-sim))))
                               (b2-assert (= 0 (logand (contact-flags contact)
                                                       +contact-touching-flag+)))
                               ;; move the non-touching contact to the disabled set
                               (%move-contact-sim world awake-contact-sims
                                                  (solver-set-contact-sims disabled-set)
                                                  local-index +disabled-set+)))))))))

        ;; move touching contacts
        ;; this shuffles contacts in the awake set
        (let* ((links (island-contacts island))
               (link-data (contact-link-array-data links))
               (sleep-contact-sims (solver-set-contact-sims sleep-set)))
          (dotimes (i (contact-link-array-count links))
            (let* ((contact (contact-array-ref contacts (contact-link-contact-id link-data i)))
                   (color-index (contact-color-index contact)))
              (b2-assert (= (contact-set-index contact) +awake-set+))
              (b2-assert (= (contact-island-id contact) island-id))
              (b2-assert (and (<= 0 color-index) (< color-index +graph-color-count+)))
              (let* ((color (graph-color graph color-index))
                     (color-sims (graph-color-contact-sims color)))
                ;; Remove bodies from graph coloring associated with this constraint
                (when (/= color-index +overflow-index+)
                  ;; might clear a bit for a static body, but this has no effect
                  (clear-bit (graph-color-body-set color) (contact-edge-body-id contact 0))
                  (clear-bit (graph-color-body-set color) (contact-edge-body-id contact 1)))
                (let* ((local-index (contact-local-index contact))
                       (awake-contact-sim (contact-sim-array-ref color-sims local-index))
                       (sleep-contact-index (contact-sim-array-count sleep-contact-sims))
                       (sleep-contact-sim (copy-contact-sim-into
                                           (contact-sim-array-emplace sleep-contact-sims)
                                           awake-contact-sim)))
                  (setf (contact-sim-encoded-body-sim-a sleep-contact-sim)
                        (sleep-body-sim-index (contact-sim-encoded-body-sim-a sleep-contact-sim))
                        (contact-sim-encoded-body-sim-b sleep-contact-sim)
                        (sleep-body-sim-index (contact-sim-encoded-body-sim-b sleep-contact-sim)))
                  (let ((moved-local-index (contact-sim-array-remove-swap color-sims local-index)))
                    (when (/= moved-local-index +null-index+)
                      ;; fix moved element
                      (let* ((moved-sim (contact-sim-array-ref color-sims local-index))
                             (moved-contact (contact-array-ref contacts
                                                               (contact-sim-contact-id moved-sim))))
                        (b2-assert (= (contact-local-index moved-contact) moved-local-index))
                        (setf (contact-local-index moved-contact) local-index))))
                  (setf (contact-set-index contact) sleep-set-id
                        (contact-color-index contact) +null-index+
                        (contact-local-index contact) sleep-contact-index))))))

        ;; move joints
        ;; this shuffles joints in the awake set
        (let* ((links (island-joints island))
               (link-data (joint-link-array-data links))
               (sleep-joint-sims (solver-set-joint-sims sleep-set)))
          (dotimes (i (joint-link-array-count links))
            (let* ((joint (joint-array-ref (world-joints world) (joint-link-joint-id link-data i)))
                   (color-index (joint-color-index joint))
                   (local-index (joint-local-index joint)))
              (b2-assert (= (joint-set-index joint) +awake-set+))
              (b2-assert (= (joint-island-id joint) island-id))
              (b2-assert (and (<= 0 color-index) (< color-index +graph-color-count+)))
              (let* ((color (graph-color graph color-index))
                     (color-sims (graph-color-joint-sims color))
                     (awake-joint-sim (joint-sim-array-ref color-sims local-index)))
                (when (/= color-index +overflow-index+)
                  ;; might clear a bit for a static body, but this has no effect
                  (clear-bit (graph-color-body-set color) (joint-edge-body-id joint 0))
                  (clear-bit (graph-color-body-set color) (joint-edge-body-id joint 1)))
                (let ((sleep-joint-index (joint-sim-array-count sleep-joint-sims)))
                  (copy-joint-sim-into (joint-sim-array-emplace sleep-joint-sims) awake-joint-sim)
                  (let ((moved-index (joint-sim-array-remove-swap color-sims local-index)))
                    (when (/= moved-index +null-index+)
                      ;; fix moved element
                      (let* ((moved-sim (joint-sim-array-ref color-sims local-index))
                             (moved-joint (joint-array-ref (world-joints world)
                                                           (joint-sim-joint-id moved-sim))))
                        (b2-assert (= (joint-local-index moved-joint) moved-index))
                        (setf (joint-local-index moved-joint) local-index))))
                  (setf (joint-set-index joint) sleep-set-id
                        (joint-color-index joint) +null-index+
                        (joint-local-index joint) sleep-joint-index))))))

        ;; move island struct
        (b2-assert (= (island-set-index island) +awake-set+))
        (let* ((island-index (island-local-index island))
               (awake-island-sims (solver-set-island-sims awake-set)))
          (int-array-push (solver-set-island-sims sleep-set) island-id)
          (let ((moved-island-index (int-array-remove-swap awake-island-sims island-index)))
            (when (/= moved-island-index +null-index+)
              ;; fix index on moved element
              (let ((moved-island (island-array-ref (world-islands world)
                                                    (int-array-ref awake-island-sims island-index))))
                (b2-assert (= (island-local-index moved-island) moved-island-index))
                (setf (island-local-index moved-island) island-index))))
          (setf (island-set-index island) sleep-set-id
                (island-local-index island) 0))

        (when (= (world-split-island-id world) island-id)
          (setf (world-split-island-id world) +null-index+))

        #+loom-box2d-debug (validate-solver-sets world))))
  nil)

(defun merge-solver-sets (world set-id1 set-id2)
  "b2MergeSolverSets: move everything of the sleeping set with fewer bodies
into the other one and destroy it. Called when a joint is created between two
sleeping sets, so both may keep sleeping; their islands merge on waking."
  (declare (type world world) (type i32 set-id1 set-id2))
  (b2-assert (>= set-id1 +first-sleeping-set+))
  (b2-assert (>= set-id2 +first-sleeping-set+))
  (let* ((sets (world-solver-sets world))
         (set1 (solver-set-array-ref sets set-id1))
         (set2 (solver-set-array-ref sets set-id2)))
    ;; Move the fewest number of bodies
    (when (< (body-sim-array-count (solver-set-body-sims set1))
             (body-sim-array-count (solver-set-body-sims set2)))
      (rotatef set1 set2)
      (rotatef set-id1 set-id2))

    ;; transfer bodies
    (let ((src (solver-set-body-sims set2)) (dst (solver-set-body-sims set1)))
      (dotimes (i (body-sim-array-count src))
        (let* ((sim-src (body-sim-array-ref src i))
               (body (body-array-ref (world-bodies world) (body-sim-body-id sim-src))))
          (b2-assert (= (body-set-index body) set-id2))
          (setf (body-set-index body) set-id1
                (body-local-index body) (body-sim-array-count dst))
          (copy-body-sim-into (body-sim-array-emplace dst) sim-src))))

    ;; transfer contacts
    (let ((src (solver-set-contact-sims set2)) (dst (solver-set-contact-sims set1)))
      (dotimes (i (contact-sim-array-count src))
        (let* ((contact-src (contact-sim-array-ref src i))
               (contact (contact-array-ref (world-contacts world)
                                           (contact-sim-contact-id contact-src))))
          (b2-assert (= (contact-set-index contact) set-id2))
          (setf (contact-set-index contact) set-id1
                (contact-local-index contact) (contact-sim-array-count dst))
          (copy-contact-sim-into (contact-sim-array-emplace dst) contact-src))))

    ;; transfer joints
    (let ((src (solver-set-joint-sims set2)) (dst (solver-set-joint-sims set1)))
      (dotimes (i (joint-sim-array-count src))
        (let* ((joint-src (joint-sim-array-ref src i))
               (joint (joint-array-ref (world-joints world) (joint-sim-joint-id joint-src))))
          (b2-assert (= (joint-set-index joint) set-id2))
          (setf (joint-set-index joint) set-id1
                (joint-local-index joint) (joint-sim-array-count dst))
          (copy-joint-sim-into (joint-sim-array-emplace dst) joint-src))))

    ;; transfer islands
    (let ((src (solver-set-island-sims set2)) (dst (solver-set-island-sims set1)))
      (dotimes (i (int-array-count src))
        (let* ((island-id (int-array-ref src i))
               (island (island-array-ref (world-islands world) island-id)))
          (setf (island-set-index island) set-id1
                (island-local-index island) (int-array-count dst))
          (int-array-push dst island-id))))

    ;; destroy the merged set
    (destroy-solver-set world set-id2)

    #+loom-box2d-debug (validate-solver-sets world))
  nil)

(defun remove-body-sim (world set local-index)
  "b2RemoveBodySim: remove the body sim at LOCAL-INDEX of SET (by remove-swap)
and return the body whose sim moved into LOCAL-INDEX, with its local index
fixed, or NIL if the removed sim was the last one. The body states of the
awake set are not touched."
  (declare (type world world) (type solver-set set) (type i32 local-index))
  (let ((sims (solver-set-body-sims set)))
    (b2-assert (and (<= 0 local-index) (< local-index (body-sim-array-count sims))))
    (let ((last-index (body-sim-array-remove-swap sims local-index)))
      (when (/= last-index +null-index+)
        (let ((moved-body (body-array-ref (world-bodies world)
                                          (body-sim-body-id (body-sim-array-ref sims local-index)))))
          (b2-assert (= (body-local-index moved-body) last-index))
          (setf (body-local-index moved-body) local-index)
          moved-body)))))

(defun transfer-body (world target-set source-set body)
  "b2TransferBody: move BODY's sim from SOURCE-SET to TARGET-SET (body states
follow when the awake set is involved) and clear its transient flags. The
body must have no contacts (callers destroy them first)."
  (declare (type world world) (type solver-set target-set source-set) (type body body))
  (b2-assert (= (body-head-contact-key body) +null-index+))
  (when (eq target-set source-set)
    (return-from transfer-body nil))
  (let* ((source-index (body-local-index body))
         (source-sim (body-sim-array-ref (solver-set-body-sims source-set) source-index))
         (target-index (body-sim-array-count (solver-set-body-sims target-set)))
         (target-sim (copy-body-sim-into (body-sim-array-emplace (solver-set-body-sims target-set))
                                         source-sim)))
    ;; Clear transient body flags
    (setf (body-flags body) (logandc2 (body-flags body) +body-transient-flags+)
          (body-sim-flags target-sim) (logandc2 (body-sim-flags target-sim)
                                                (logior +is-fast+ +body-transient-flags+)))
    ;; Remove body sim from solver set that owns it
    (let ((moved-body (remove-body-sim world source-set source-index)))
      (when moved-body
        ;; Fix up the moved body's contact sims.
        (refresh-body-contact-indices world moved-body)))
    (cond ((= (solver-set-set-index source-set) +awake-set+)
           (body-state-array-remove-swap (solver-set-body-states source-set) source-index))
          ((= (solver-set-set-index target-set) +awake-set+)
           (let* ((states (solver-set-body-states target-set))
                  (state (body-state-array-emplace states))
                  (data (body-state-array-data states)))
             (setf (body-state-values data state) (identity-body-state))
             (setf (body-state-flags data state) (body-flags body)))))
    (setf (body-set-index body) (solver-set-set-index target-set)
          (body-local-index body) target-index))
  nil)

(defun transfer-joint (world target-set source-set joint)
  "b2TransferJoint: move JOINT's sim from SOURCE-SET to TARGET-SET; the awake
set's joint sims live in the constraint graph."
  (declare (type world world) (type solver-set target-set source-set) (type joint joint))
  (when (eq target-set source-set)
    (return-from transfer-joint nil))
  (let* ((local-index (joint-local-index joint))
         (color-index (joint-color-index joint))
         ;; Retrieve source.
         (source-sim
           (if (= (solver-set-set-index source-set) +awake-set+)
               (progn
                 (b2-assert (and (<= 0 color-index) (< color-index +graph-color-count+)))
                 (joint-sim-array-ref
                  (graph-color-joint-sims (graph-color (world-constraint-graph world) color-index))
                  local-index))
               (progn
                 (b2-assert (= color-index +null-index+))
                 (joint-sim-array-ref (solver-set-joint-sims source-set) local-index)))))
    ;; Create target and copy. Fix joint.
    (if (= (solver-set-set-index target-set) +awake-set+)
        (progn
          (add-joint-to-graph world source-sim joint)
          (setf (joint-set-index joint) +awake-set+))
        (let ((target-sims (solver-set-joint-sims target-set)))
          (setf (joint-set-index joint) (solver-set-set-index target-set)
                (joint-local-index joint) (joint-sim-array-count target-sims)
                (joint-color-index joint) +null-index+)
          (copy-joint-sim-into (joint-sim-array-emplace target-sims) source-sim)))
    ;; Destroy source.
    (if (= (solver-set-set-index source-set) +awake-set+)
        (remove-joint-from-graph world (joint-edge-body-id joint 0) (joint-edge-body-id joint 1)
                                 color-index local-index)
        (let* ((source-sims (solver-set-joint-sims source-set))
               (moved-index (joint-sim-array-remove-swap source-sims local-index)))
          (when (/= moved-index +null-index+)
            ;; fix swapped element
            (let ((moved-sim (joint-sim-array-ref source-sims local-index)))
              (setf (joint-local-index (joint-array-ref (world-joints world)
                                                        (joint-sim-joint-id moved-sim)))
                    local-index))))))
  nil)
