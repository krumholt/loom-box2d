;;;; tests for src/solver-set.lisp
;;;;
;;;; Two layers:
;;;;  1. Hand-built miniature worlds (MAKE-WORLD plus the data-model API, no
;;;;     public API): the MINI-* helpers below mirror the C helpers of
;;;;     tests/golden/solver-set.c, and REPLAY-SETS-GOLDEN replays that
;;;;     program's operations and compares every (:state ...) dump. The
;;;;     island test replays island.sexp (no sleeping) now; the solver-set
;;;;     replay also needs body.lisp's REFRESH-BODY-CONTACT-INDICES.
;;;;  2. Whole scenes through the public API (tests/golden/solver-set-scenes.c),
;;;;     skipped until the world, body, shape and contact files are merged.

(in-package #:loom-box2d/test)

;;; ------------------------------------------------------------------------
;;; Miniature worlds

(defun skip (name reason)
  (format t "~&SKIP ~(~a~): ~a~%" name reason))

(defun fbound-in-box2d-p (name)
  (let ((symbol (find-symbol (string-upcase name) :loom-box2d)))
    (and symbol (fboundp symbol))))

(defun mini-world (&key (static-bodies 0) (dynamic-bodies 0) (contacts 0))
  "An empty world with a created graph and the static, disabled and awake sets."
  (let ((w (make-world)) (cap (make-capacity)))
    (setf (capacity-static-body-count cap) static-bodies
          (capacity-dynamic-body-count cap) dynamic-bodies
          (capacity-contact-count cap) contacts)
    (create-graph (world-constraint-graph w) cap)
    (dotimes (i 3)
      (let ((set (solver-set-array-emplace (world-solver-sets w))))
        (reset-solver-set set)
        (setf (solver-set-set-index set) (alloc-id (world-solver-set-id-pool w)))))
    (setf (world-split-island-id w) +null-index+)
    w))

(defun mini-set (w i) (solver-set-array-ref (world-solver-sets w) i))
(defun mini-body (w i) (body-array-ref (world-bodies w) i))
(defun mini-contact (w i) (contact-array-ref (world-contacts w) i))
(defun mini-joint (w i) (joint-array-ref (world-joints w) i))
(defun mini-island (w i) (island-array-ref (world-islands w) i))

(defun mini-body-type (i)
  "bodyType of solver-set.c"
  (cond ((zerop (mod i 6)) +static-body+)
        ((= (mod i 9) 4) +kinematic-body+)
        (t +dynamic-body+)))

(defun mini-create-body (w i &key (type (mini-body-type i)))
  "createBody of solver-set.c: a body in the static set, or in the awake set
with a body state and its own island. Returns the body id."
  (let* ((set-id (if (= type +static-body+) +static-set+ +awake-set+))
         (body-id (alloc-id (world-body-id-pool w)))
         (set (mini-set w set-id))
         (flags (logior (if (= type +dynamic-body+) +dynamic-flag+ 0)
                        +enable-sleep+
                        (if (zerop (mod i 3)) +is-speed-capped+ 0)
                        (if (zerop (mod i 5)) +had-time-of-impact+ 0))))
    (let ((sim (body-sim-array-emplace (solver-set-body-sims set))))
      (reset-body-sim sim)
      (setf (body-sim-body-id sim) body-id
            (body-sim-inv-mass sim) (if (= type +dynamic-body+) (/ 1f0 (float (+ i 1) 1f0)) 0f0)
            (body-sim-inv-inertia sim) (if (= type +dynamic-body+) (/ 0.25f0 (float (+ i 1) 1f0)) 0f0)
            (body-sim-flags sim) (logior flags (if (zerop (mod i 4)) +is-fast+ 0))))
    (when (= set-id +awake-set+)
      (let* ((states (solver-set-body-states set))
             (k (body-state-array-emplace states)))
        (setf (body-state-values (body-state-array-data states) k) (identity-body-state))
        (setf (body-state-flags (body-state-array-data states) k) flags)))
    (when (= body-id (body-array-count (world-bodies w)))
      (body-array-emplace (world-bodies w)))
    (let ((body (mini-body w body-id)))
      (setf (body-set-index body) set-id
            (body-local-index body) (- (body-sim-array-count (solver-set-body-sims set)) 1)
            (body-generation body) (logand (1+ (body-generation body)) #xffff)
            (body-head-contact-key body) +null-index+
            (body-head-joint-key body) +null-index+
            (body-head-shape-id body) +null-index+
            (body-head-chain-id body) +null-index+
            (body-island-id body) +null-index+
            (body-island-index body) +null-index+
            (body-body-move-index body) (if (oddp i) i +null-index+)
            (body-id body) body-id
            (body-type body) type
            (body-flags body) flags
            (body-sleep-time body) 1f0)
      (when (>= set-id +awake-set+)
        (let ((island (create-island w set-id)))
          (int-array-push (island-bodies island) body-id)
          (setf (body-island-id body) (island-island-id island)
                (body-island-index body) 0))))
    body-id))

(defun mini-create-contact (w a b)
  "createContact of solver-set.c (b2CreateContact without shapes): a
non-touching contact in the awake set (or the disabled set if neither body is
awake), linked at the head of both bodies' contact lists. Returns its id."
  (let* ((body-a (mini-body w a))
         (body-b (mini-body w b))
         (set-index (if (or (= (body-set-index body-a) +awake-set+)
                            (= (body-set-index body-b) +awake-set+))
                        +awake-set+ +disabled-set+))
         (set (mini-set w set-index))
         (contact-id (alloc-id (world-contact-id-pool w))))
    (when (= contact-id (contact-array-count (world-contacts w)))
      (contact-array-emplace (world-contacts w)))
    (let ((contact (mini-contact w contact-id)))
      (setf (contact-contact-id contact) contact-id
            (contact-generation contact) (1+ (contact-generation contact))
            (contact-set-index contact) set-index
            (contact-color-index contact) +null-index+
            (contact-local-index contact) (contact-sim-array-count (solver-set-contact-sims set))
            (contact-island-id contact) +null-index+
            (contact-island-index contact) +null-index+
            (contact-flags contact) 0)
      (loop for edge from 0 to 1
            for body in (list body-a body-b)
            for body-id in (list a b)
            for key = (logior (ash contact-id 1) edge)
            for head = (body-head-contact-key body)
            do (setf (contact-edge-body-id contact edge) body-id
                     (contact-edge-prev-key contact edge) +null-index+
                     (contact-edge-next-key contact edge) head)
               (when (/= head +null-index+)
                 (setf (contact-edge-prev-key (mini-contact w (ash head -1)) (logand head 1)) key))
               (setf (body-head-contact-key body) key)
               (incf (body-contact-count body)))
      (let ((sim (contact-sim-array-emplace (solver-set-contact-sims set))))
        (setf (contact-sim-contact-id sim) contact-id
              (contact-sim-encoded-body-sim-a sim) (encode-body-sim-index body-a)
              (contact-sim-encoded-body-sim-b sim) (encode-body-sim-index body-b)
              (contact-sim-sim-flags sim) 0
              (contact-sim-inv-mass-a sim) 0f0 (contact-sim-inv-i-a sim) 0f0
              (contact-sim-inv-mass-b sim) 0f0 (contact-sim-inv-i-b sim) 0f0
              (contact-sim-friction sim) (float contact-id 1f0))
        (reset-manifold (contact-sim-manifold sim))))
    contact-id))

(defun mini-remove-non-touching-contact (w set-index local-index)
  "b2RemoveNonTouchingContact (static in physics_world.c)"
  (let* ((sims (solver-set-contact-sims (mini-set w set-index)))
         (moved (contact-sim-array-remove-swap sims local-index)))
    (when (/= moved +null-index+)
      (setf (contact-local-index
             (mini-contact w (contact-sim-contact-id (contact-sim-array-ref sims local-index))))
            local-index))))

(defun mini-begin-touch (w id)
  "beginTouch of solver-set.c: the started-touching branch of b2UpdateContact."
  (let* ((contact (mini-contact w id))
         (local-index (contact-local-index contact))
         (sim (contact-sim-array-ref (solver-set-contact-sims (mini-set w +awake-set+)) local-index)))
    (setf (manifold-point-count (contact-sim-manifold sim)) 1
          (contact-sim-sim-flags sim) (logior (contact-sim-sim-flags sim) +sim-touching-flag+)
          (contact-flags contact) (logior (contact-flags contact) +contact-touching-flag+))
    (link-contact w contact)
    (add-contact-to-graph w (contact-sim-array-ref (solver-set-contact-sims (mini-set w +awake-set+))
                                                   local-index)
                          contact)
    (mini-remove-non-touching-contact w +awake-set+ local-index)))

(defun mini-end-touch (w id)
  "endTouch of solver-set.c: the stopped-touching branch of b2UpdateContact."
  (let* ((contact (mini-contact w id))
         (color-index (contact-color-index contact))
         (local-index (contact-local-index contact))
         (sim (contact-sim-array-ref (graph-color-contact-sims
                                      (graph-color (world-constraint-graph w) color-index))
                                     local-index)))
    (setf (manifold-point-count (contact-sim-manifold sim)) 0
          (contact-sim-sim-flags sim) (logandc2 (contact-sim-sim-flags sim) +sim-touching-flag+)
          (contact-flags contact) (logandc2 (contact-flags contact) +contact-touching-flag+))
    (unlink-contact w contact)
    ;; b2AddNonTouchingContact
    (let ((sims (solver-set-contact-sims (mini-set w +awake-set+))))
      (setf (contact-color-index contact) +null-index+
            (contact-local-index contact) (contact-sim-array-count sims))
      (copy-contact-sim-into (contact-sim-array-emplace sims) sim))
    (remove-contact-from-graph w (contact-edge-body-id contact 0) (contact-edge-body-id contact 1)
                               color-index local-index)))

(defun mini-create-joint (w a b)
  "createJoint of solver-set.c: the set logic of b2CreateJointInternal, then
b2LinkJoint. Returns the joint id."
  (let* ((body-a (mini-body w a))
         (body-b (mini-body w b))
         (max-set-index (max (body-set-index body-a) (body-set-index body-b)))
         (joint-id (alloc-id (world-joint-id-pool w))))
    (when (= joint-id (joint-array-count (world-joints w)))
      (joint-array-emplace (world-joints w)))
    (let ((joint (mini-joint w joint-id))
          (joint-sim nil))
      (setf (joint-joint-id joint) joint-id
            (joint-type joint) :revolute
            (joint-generation joint) (1+ (joint-generation joint))
            (joint-set-index joint) +null-index+
            (joint-color-index joint) +null-index+
            (joint-local-index joint) +null-index+
            (joint-island-id joint) +null-index+
            (joint-island-index joint) +null-index+)
      (dotimes (edge 2)
        (setf (joint-edge-body-id joint edge) (if (= edge 0) a b)
              (joint-edge-prev-key joint edge) +null-index+
              (joint-edge-next-key joint edge) +null-index+))
      (cond
        ((and (/= (body-type body-a) +dynamic-body+) (/= (body-type body-b) +dynamic-body+))
         (let ((sims (solver-set-joint-sims (mini-set w +static-set+))))
           (setf (joint-set-index joint) +static-set+
                 (joint-local-index joint) (joint-sim-array-count sims)
                 joint-sim (reset-joint-sim (joint-sim-array-emplace sims) :revolute))))
        ((or (= (body-set-index body-a) +awake-set+) (= (body-set-index body-b) +awake-set+))
         (when (>= max-set-index +first-sleeping-set+)
           (wake-solver-set w max-set-index))
         (setf (joint-set-index joint) +awake-set+
               joint-sim (create-joint-in-graph w joint)))
        (t
         (let* ((set-index max-set-index)
                (sims (solver-set-joint-sims (mini-set w set-index))))
           (setf (joint-set-index joint) set-index
                 (joint-local-index joint) (joint-sim-array-count sims)
                 joint-sim (reset-joint-sim (joint-sim-array-emplace sims) :revolute))
           (setf (joint-sim-joint-id joint-sim) joint-id
                 (joint-sim-body-id-a joint-sim) a
                 (joint-sim-body-id-b joint-sim) b)
           (when (and (/= (body-set-index body-a) (body-set-index body-b))
                      (>= (body-set-index body-a) +first-sleeping-set+)
                      (>= (body-set-index body-b) +first-sleeping-set+))
             (merge-solver-sets w (body-set-index body-a) (body-set-index body-b))
             (setf joint-sim (joint-sim-array-ref
                              (solver-set-joint-sims (mini-set w (body-set-index body-a)))
                              (joint-local-index joint)))))))
      (setf (joint-sim-joint-id joint-sim) joint-id
            (joint-sim-body-id-a joint-sim) a
            (joint-sim-body-id-b joint-sim) b
            (joint-sim-constraint-hertz joint-sim) (float joint-id 1f0))
      (when (> (joint-set-index joint) +disabled-set+)
        (link-joint w joint)))
    joint-id))

;;; ------------------------------------------------------------------------
;;; The state dump of solver-set.c, as a list

(defun signed64 (x) (if (logbitp 63 x) (- x (ash 1 64)) x))

(defun dump-contact-sims (sims)
  (loop for i below (contact-sim-array-count sims)
        for s = (contact-sim-array-ref sims i)
        collect (list (contact-sim-contact-id s) (contact-sim-encoded-body-sim-a s)
                      (contact-sim-encoded-body-sim-b s) (contact-sim-inv-mass-a s)
                      (contact-sim-inv-mass-b s))))

(defun dump-joint-sims (sims)
  (loop for i below (joint-sim-array-count sims)
        collect (joint-sim-joint-id (joint-sim-array-ref sims i))))

(defun dump-bit-words (bit-set)
  (loop for i below (bit-set-block-count bit-set)
        collect (signed64 (aref (bit-set-bits bit-set) i))))

(defun dump-state (w)
  "The (:state ...) record of solver-set.c for world W."
  (list
   :state
   (cons :sets
         (loop for s below (solver-set-array-count (world-solver-sets w))
               for set = (mini-set w s)
               collect (list (solver-set-set-index set)
                             (loop with sims = (solver-set-body-sims set)
                                   for i below (body-sim-array-count sims)
                                   for sim = (body-sim-array-ref sims i)
                                   collect (body-sim-body-id sim) collect (body-sim-flags sim))
                             (let ((states (solver-set-body-states set)))
                               (loop for i below (body-state-array-count states)
                                     collect (body-state-flags (body-state-array-data states) i)))
                             (dump-contact-sims (solver-set-contact-sims set))
                             (dump-joint-sims (solver-set-joint-sims set))
                             (let ((ids (solver-set-island-sims set)))
                               (loop for i below (int-array-count ids)
                                     collect (int-array-ref ids i))))))
   (cons :colors
         (loop for k below +graph-color-count+
               for color = (graph-color (world-constraint-graph w) k)
               collect (list (dump-contact-sims (graph-color-contact-sims color))
                             (dump-joint-sims (graph-color-joint-sims color))
                             (dump-bit-words (graph-color-body-set color)))))
   (cons :islands
         (loop for i below (island-array-count (world-islands w))
               for island = (mini-island w i)
               collect (list (island-island-id island) (island-set-index island)
                             (island-local-index island) (island-constraint-remove-count island)
                             (let ((b (island-bodies island)))
                               (loop for k below (int-array-count b) collect (int-array-ref b k)))
                             (let ((l (island-contacts island)))
                               (loop for k below (* 3 (contact-link-array-count l))
                                     collect (aref (contact-link-array-data l) k)))
                             (let ((l (island-joints island)))
                               (loop for k below (* 3 (joint-link-array-count l))
                                     collect (aref (joint-link-array-data l) k))))))
   (cons :bodies
         (loop for i below (body-array-count (world-bodies w))
               for b = (mini-body w i)
               collect (list (body-set-index b) (body-local-index b) (body-island-id b)
                             (body-island-index b) (body-flags b) (body-body-move-index b)
                             (body-sleep-time b))))
   (cons :contacts
         (loop for i below (contact-array-count (world-contacts w))
               for c = (mini-contact w i)
               collect (list (contact-set-index c) (contact-color-index c) (contact-local-index c)
                             (contact-island-id c) (contact-island-index c) (contact-flags c))))
   (cons :joints
         (loop for i below (joint-array-count (world-joints w))
               for j = (mini-joint w i)
               collect (list (joint-set-index j) (joint-color-index j) (joint-local-index j)
                             (joint-island-id j) (joint-island-index j))))
   (cons :events
         (loop with events = (world-body-move-events w)
               for i below (body-move-event-array-count events)
               collect (body-move-event-fell-asleep (body-move-event-array-ref events i))))
   (list :misc (world-split-island-id w) (get-id-count (world-solver-set-id-pool w))
         (get-id-count (world-island-id-pool w)))))

(defun compare-state (expected w where)
  "Compare a golden (:state ...) record with W section by section. Returns T if
equal; reports the first differing section otherwise."
  (let ((got (dump-state w)))
    (incf loom-box2d/test::*checks*)
    (loop for e in (rest expected)
          for g in (rest got)
          unless (equal e g)
            do (loom-box2d/test::report-failure
                where "section ~s differs~%     expected ~s~%     got      ~s"
                (first e) (rest e) (rest g))
               (return-from compare-state nil))
    t))

(defun replay-sets-golden (name)
  "Replay the operations of tests/golden/NAME.sexp (solver-set.c or island.c)
on a miniature world, comparing every state dump. Stops at the first mismatch."
  (let ((w (mini-world)) (op nil) (n 0))
    (dolist (record (read-golden name))
      (destructuring-bind (kind &rest args) record
        (ecase kind
          (:body (is= (first args) (mini-create-body w (first args)))
           (is= (second args) (body-type (mini-body w (first args)))))
          (:contact (is= (first args) (mini-create-contact w (second args) (third args))))
          (:begin (mini-begin-touch w (first args)))
          (:end (mini-end-touch w (first args)))
          (:joint (is= (first args) (mini-create-joint w (second args) (third args))))
          (:split (setf (world-split-island-id w) (first args))
           (split-island-task w))
          (:sleep (try-sleep-island w (first args)))
          (:wake (wake-solver-set w (first args)))
          (:merge (merge-solver-sets w (first args) (second args)))
          (:state
           (when (= n 0)
             ;; the move events are made after the bodies, before the first dump
             (dotimes (i (body-array-count (world-bodies w)))
               (let ((event (body-move-event-array-emplace (world-body-move-events w))))
                 (setf (body-move-event-body-id event) (make-body-id (1+ i) 0 (if (= i 5) 7 1))
                       (body-move-event-fell-asleep event) nil))))
           (unless (compare-state record w (list name n op))
             (return-from replay-sets-golden nil))
           (incf n)))
        (unless (eq kind :state) (setf op record))))
    n))

;;; ------------------------------------------------------------------------
;;; Golden replay

(deftest solver-set-golden-replay
  ;; try-sleep-island and transfer-body call refresh-body-contact-indices
  ;; (body.c), which calls get-contact-sim (contact.c)
  (let ((missing (remove-if #'fbound-in-box2d-p
                            '("refresh-body-contact-indices" "get-contact-sim"))))
    (if missing
        (skip 'solver-set-golden-replay (format nil "needs ~{~a~^, ~}" missing))
        (is (> (replay-sets-golden "solver-set") 400)))))

;;; ------------------------------------------------------------------------
;;; Hand-built tests that need nothing from other files

(defun sleepy-world ()
  "Dynamic bodies 1..4 in one island (a chain of touching contacts, bodies 1-2
also jointed) plus static body 0 touching body 1. Every awake body is in the
one island, so sleeping never moves a body of another island (no
refresh-body-contact-indices)."
  (let ((w (mini-world)))
    (dotimes (i 5) (mini-create-body w i :type (if (= i 0) +static-body+ +dynamic-body+)))
    (let ((c01 (mini-create-contact w 0 1))
          (c12 (mini-create-contact w 1 2))
          (c23 (mini-create-contact w 2 3))
          (c34 (mini-create-contact w 3 4)))
      (dolist (c (list c01 c12 c23 c34)) (mini-begin-touch w c)))
    (mini-create-joint w 1 2)
    w))

(defun awake-island-ids (w)
  (let ((ids (solver-set-island-sims (mini-set w +awake-set+))))
    (loop for i below (int-array-count ids) collect (int-array-ref ids i))))

(deftest solver-set-sleep-and-wake
  (let* ((w (sleepy-world))
         (island-id (body-island-id (mini-body w 1))))
    (is= 1 (length (awake-island-ids w)))
    (dotimes (i 4) (validate-island w (body-island-id (mini-body w (1+ i)))))
    (try-sleep-island w island-id)
    ;; a new sleeping set 3 holds everything; the awake set and graph are empty
    (let ((sleep-set (mini-set w 3))
          (awake (mini-set w +awake-set+)))
      (is= 3 (solver-set-set-index sleep-set))
      (is= 4 (body-sim-array-count (solver-set-body-sims sleep-set)))
      (is= 4 (contact-sim-array-count (solver-set-contact-sims sleep-set)))
      (is= 1 (joint-sim-array-count (solver-set-joint-sims sleep-set)))
      (is= 0 (body-sim-array-count (solver-set-body-sims awake)))
      (is= 0 (body-state-array-count (solver-set-body-states awake)))
      (is= 0 (int-array-count (solver-set-island-sims awake)))
      (dotimes (k +graph-color-count+)
        (let ((color (graph-color (world-constraint-graph w) k)))
          (is= 0 (contact-sim-array-count (graph-color-contact-sims color)))
          (is= 0 (joint-sim-array-count (graph-color-joint-sims color)))
          (is= 0 (count-set-bits (graph-color-body-set color)))))
      ;; transient flags cleared, sleeping encodings: static stays, awake -> -1
      (dotimes (i 4)
        (let ((body (mini-body w (1+ i))))
          (is= 3 (body-set-index body))
          (is= 0 (logand (body-flags body) +body-transient-flags+))))
      (let ((sim (contact-sim-array-ref (solver-set-contact-sims sleep-set)
                                        (contact-local-index (mini-contact w 0)))))
        (is= -2 (contact-sim-encoded-body-sim-a sim))
        (is= -1 (contact-sim-encoded-body-sim-b sim)))
      (validate-island w island-id))
    ;; wake it again
    (wake-solver-set w 3)
    (is= -1 (solver-set-set-index (mini-set w 3)))
    (is= (list island-id) (awake-island-ids w))
    (is= 4 (body-state-array-count (solver-set-body-states (mini-set w +awake-set+))))
    (dotimes (i 4) (is= +awake-set+ (body-set-index (mini-body w (1+ i)))))
    (dotimes (i 4) (is (/= +null-index+ (contact-color-index (mini-contact w i)))))
    (is (/= +null-index+ (joint-color-index (mini-joint w 0))))
    (validate-island w island-id)
    ;; sleeping set ids are recycled
    (try-sleep-island w island-id)
    (is= 3 (body-set-index (mini-body w 1)))))

(deftest solver-set-sleep-refused-with-pending-split
  (let* ((w (sleepy-world))
         (island-id (body-island-id (mini-body w 1))))
    (mini-end-touch w 2)                ; contact 2-3 stops touching
    (is= 1 (island-constraint-remove-count (mini-island w island-id)))
    (try-sleep-island w island-id)
    (is= +awake-set+ (island-set-index (mini-island w island-id)))
    (is= 3 (solver-set-array-count (world-solver-sets w)))))

(deftest solver-set-non-touching-contacts-move-to-disabled
  ;; Two separate islands {1} and {2} joined by a non-touching contact. When
  ;; 2 (the last awake body) sleeps the contact stays awake (1 is awake), with
  ;; 2's encoded index -1; when 1 sleeps too it moves to the disabled set; on
  ;; waking 2 it comes back to the awake set.
  (let ((w (mini-world)))
    (dotimes (i 3) (mini-create-body w i :type (if (= i 0) +static-body+ +dynamic-body+)))
    (let* ((c (mini-create-contact w 1 2))
           (contact (mini-contact w c)))
      (try-sleep-island w (body-island-id (mini-body w 2)))
      (is= +awake-set+ (contact-set-index contact))
      (let ((sim (contact-sim-array-ref (solver-set-contact-sims (mini-set w +awake-set+))
                                        (contact-local-index contact))))
        (is= 0 (contact-sim-encoded-body-sim-a sim))
        (is= -1 (contact-sim-encoded-body-sim-b sim)))
      (try-sleep-island w (body-island-id (mini-body w 1)))
      (is= +disabled-set+ (contact-set-index contact))
      (is= 1 (contact-sim-array-count (solver-set-contact-sims (mini-set w +disabled-set+))))
      (is= 4 (body-set-index (mini-body w 1)))
      (wake-solver-set w 3)             ; body 2's set
      (is= +awake-set+ (contact-set-index contact))
      (is= 0 (contact-sim-array-count (solver-set-contact-sims (mini-set w +disabled-set+))))
      (let ((sim (contact-sim-array-ref (solver-set-contact-sims (mini-set w +awake-set+))
                                        (contact-local-index contact))))
        (is= -1 (contact-sim-encoded-body-sim-a sim))
        (is= 0 (contact-sim-encoded-body-sim-b sim))))))

(deftest solver-set-move-event-fell-asleep
  (let ((w (mini-world)))
    (mini-create-body w 1 :type +dynamic-body+) ; body id 0, odd i -> move index 1
    (dotimes (i 2)
      (let ((e (body-move-event-array-emplace (world-body-move-events w))))
        (setf (body-move-event-body-id e) (make-body-id (1+ i) 0 1)
              (body-move-event-fell-asleep e) nil)))
    ;; event 1 names body id 1, not body 0: not marked; the index is cleared
    (try-sleep-island w (body-island-id (mini-body w 0)))
    (is= nil (body-move-event-fell-asleep (body-move-event-array-ref (world-body-move-events w) 1)))
    (is= +null-index+ (body-body-move-index (mini-body w 0)))
    (wake-solver-set w 3)
    (setf (body-body-move-index (mini-body w 0)) 0)
    (try-sleep-island w (body-island-id (mini-body w 0)))
    (is= t (body-move-event-fell-asleep (body-move-event-array-ref (world-body-move-events w) 0)))))

(deftest solver-set-merge
  (let ((w (mini-world)))
    (dotimes (i 4) (mini-create-body w i :type +dynamic-body+))
    ;; sleep bodies from the end so no body of another island moves
    (mini-begin-touch w (mini-create-contact w 2 3))
    (try-sleep-island w (body-island-id (mini-body w 3))) ; set 3: bodies 2 3
    (try-sleep-island w (body-island-id (mini-body w 1))) ; set 4: body 1
    (is= 3 (body-set-index (mini-body w 2)))
    (is= 4 (body-set-index (mini-body w 1)))
    ;; set 4 has fewer bodies, so it moves into set 3 whatever the argument order
    (merge-solver-sets w 4 3)
    (is= -1 (solver-set-set-index (mini-set w 4)))
    (is= '(3 3 3) (mapcar (lambda (i) (body-set-index (mini-body w i))) '(1 2 3)))
    (is= '(0 1 2) (mapcar (lambda (i) (body-local-index (mini-body w i))) '(2 3 1)))
    (let ((ids (solver-set-island-sims (mini-set w 3))))
      (is= 2 (int-array-count ids))
      (dotimes (k 2) (is= k (island-local-index (mini-island w (int-array-ref ids k))))))
    (is= 1 (contact-sim-array-count (solver-set-contact-sims (mini-set w 3))))
    (wake-solver-set w 3)
    (is= 4 (body-sim-array-count (solver-set-body-sims (mini-set w +awake-set+))))))

(deftest solver-set-remove-body-sim
  (let ((w (mini-world)))
    (dotimes (i 3) (mini-create-body w i :type +dynamic-body+))
    (let ((awake (mini-set w +awake-set+)))
      (is= nil (remove-body-sim w awake 2))
      (let ((moved (remove-body-sim w awake 0)))
        (is (eq moved (mini-body w 1)))
        (is= 0 (body-local-index moved))
        (is= 1 (body-sim-body-id (body-sim-array-ref (solver-set-body-sims awake) 0)))))))

(deftest solver-set-transfer-body-and-joint
  (let ((w (mini-world)))
    (dotimes (i 3) (mini-create-body w i :type (if (= i 0) +static-body+ +dynamic-body+)))
    (let* ((j (mini-create-joint w 1 2))
           (joint (mini-joint w j))
           (awake (mini-set w +awake-set+))
           (disabled (mini-set w +disabled-set+))
           (body (mini-body w 2)))
      (is= +awake-set+ (joint-set-index joint))
      (is= 0 (joint-color-index joint))
      ;; awake -> disabled: out of the graph, bits cleared
      (transfer-joint w disabled awake joint)
      (is= +disabled-set+ (joint-set-index joint))
      (is= +null-index+ (joint-color-index joint))
      (is= 0 (joint-local-index joint))
      (is= 0 (joint-sim-array-count (graph-color-joint-sims (graph-color (world-constraint-graph w) 0))))
      (is= nil (get-bit (graph-color-body-set (graph-color (world-constraint-graph w) 0)) 1))
      (is= :revolute (joint-sim-type (joint-sim-array-ref (solver-set-joint-sims disabled) 0)))
      (is= j (joint-sim-joint-id (joint-sim-array-ref (solver-set-joint-sims disabled) 0)))
      ;; the last awake body (no move, so no contact refresh) to disabled and back
      (setf (body-flags body) (logior (body-flags body) +had-time-of-impact+))
      (setf (body-sim-flags (body-sim-array-ref (solver-set-body-sims awake) 1))
            (logior +is-fast+ +is-speed-capped+ +dynamic-flag+))
      (transfer-body w disabled awake body)
      (is= +disabled-set+ (body-set-index body))
      (is= 0 (body-local-index body))
      (is= 1 (body-state-array-count (solver-set-body-states awake)))
      (is= 0 (logand (body-flags body) +body-transient-flags+))
      (is= +dynamic-flag+ (body-sim-flags (body-sim-array-ref (solver-set-body-sims disabled) 0)))
      (transfer-body w awake disabled body)
      (is= +awake-set+ (body-set-index body))
      (is= 1 (body-local-index body))
      (is= 2 (body-state-array-count (solver-set-body-states awake)))
      (is= (body-flags body) (body-state-flags (body-state-array-data (solver-set-body-states awake)) 1))
      (transfer-body w awake awake body)  ; same set: nothing
      (is= 1 (body-local-index body))
      ;; disabled -> awake: back into the graph
      (transfer-joint w awake disabled joint)
      (is= +awake-set+ (joint-set-index joint))
      (is= 0 (joint-color-index joint))
      (is= 0 (joint-sim-array-count (solver-set-joint-sims disabled)))
      (is= t (get-bit (graph-color-body-set (graph-color (world-constraint-graph w) 0)) 2)))))

(deftest solver-set-destroy
  (let ((w (mini-world)))
    (mini-create-body w 1 :type +dynamic-body+)
    (try-sleep-island w 0)
    (is= 4 (get-id-count (world-solver-set-id-pool w)))
    (destroy-solver-set w 3)
    (is= 3 (get-id-count (world-solver-set-id-pool w)))
    (is= -1 (solver-set-set-index (mini-set w 3)))
    (is= 0 (body-sim-array-count (solver-set-body-sims (mini-set w 3))))))

(deftest solver-set-sleep-wake-does-not-allocate
  (let* ((w (sleepy-world))
         (island-id (body-island-id (mini-body w 1))))
    (flet ((cycle ()
             (mini-end-touch w 1)        ; 1-2 stays connected by the joint
             (setf (world-split-island-id w) island-id)
             (split-island-task w)       ; still connected: early out
             (mini-begin-touch w 1)
             (try-sleep-island w island-id)
             (wake-solver-set w 3)))
      (dotimes (i 3) (cycle))
      (let ((before (sb-ext:get-bytes-consed)))
        (dotimes (i 10) (cycle))
        (is= 0 (- (sb-ext:get-bytes-consed) before))))
    (validate-island w island-id)))

;;; ------------------------------------------------------------------------
;;; Whole scenes through the public API (tests/golden/solver-set-scenes.c).
;;; Skipped until every public function the scenes use exists.

(defparameter *scene-api*
  '("create-world" "destroy-world" "create-body" "destroy-body" "body-set-awake"
    "create-polygon-shape" "create-revolute-joint" "world-step" "begin-solve")
  "Contract names (box2d.h) the scenes need.")

(defvar *scene-golden* nil "The records of solver-set-scenes.sexp not consumed yet.")
(defvar *scene-bodies* nil "The body ids of the current scene, in creation order.")
(defvar *scene-world* nil "The WORLD object of the current scene.")

(defun scene-expect (kind &optional value)
  "Pop the next golden record, which must be (KIND [VALUE])."
  (let ((record (pop *scene-golden*)))
    (unless (and (eq (first record) kind) (or (null value) (equal (second record) value)))
      (error "solver-set-scenes: expected (~s ~s), found ~s" kind value record))
    record))

(defun scene-add-box (world-id type x y hx hy)
  (let ((bd (default-body-def)))
    (setf (body-def-type bd) type
          (body-def-position bd) (values x y))
    (let ((id (loom-box2d::create-body world-id bd))
          (box (make-box hx hy (make-polygon))))
      (loom-box2d::create-polygon-shape id (default-shape-def) box)
      (vector-push-extend id *scene-bodies*)
      id)))

(defun scene-add-hinge (world-id a b xa xb)
  (let ((jd (default-revolute-joint-def)))
    (setf (joint-def-body-id-a jd) a
          (joint-def-body-id-b jd) b
          (joint-def-local-frame-a.px jd) xa
          (joint-def-local-frame-a.py jd) 0f0
          (joint-def-local-frame-b.px jd) xb
          (joint-def-local-frame-b.py jd) 0f0)
    (loom-box2d::create-revolute-joint world-id jd)))

(defun scene-begin (name)
  (scene-expect :scene name)
  (let ((world-id (loom-box2d::create-world (default-world-def))))
    (setf *scene-world* (svref *worlds* (1- (world-id-index1 world-id)))
          *scene-bodies* (make-array 0 :adjustable t :fill-pointer t))
    (scene-add-box world-id +static-body+ 0d0 -1d0 20f0 1f0)
    world-id))

(defun scene-step (world-id i dump)
  (loom-box2d::world-step world-id (/ 1f0 60f0) 4)
  (when (or dump (zerop (mod i 5)))
    (scene-expect :step i)
    (unless (compare-state (scene-expect :state) *scene-world* (list :step i))
      (throw 'scene-mismatch nil))))

(defun scene-pyramid ()
  (let ((world-id (scene-begin :pyramid)) (rows 4))
    (dotimes (row rows)
      (dotimes (k (- rows row))
        (scene-add-box world-id +dynamic-body+
                       (+ (* -0.5d0 (- rows row 1)) (* (float k 1d0) 1d0) (* 0.01d0 row))
                       (+ 0.5d0 (* 1d0 row)) 0.5f0 0.5f0)))
    (dotimes (i 420)
      (let ((dump nil))
        (when (= i 150)
          (scene-expect :awake 10)
          (loom-box2d::body-set-awake (aref *scene-bodies* 10) t)
          (setf dump t))
        (when (= i 200)
          (scene-expect :destroy 2)
          (loom-box2d::destroy-body (aref *scene-bodies* 2))
          (setf dump t))
        (scene-step world-id i (or dump (< 150 i 154) (< 200 i 204)))))
    (loom-box2d::destroy-world world-id)))

(defun scene-chain ()
  (let* ((world-id (scene-begin :chain))
         (prev (scene-add-box world-id +static-body+ 0d0 10d0 0.25f0 0.25f0)))
    (dotimes (k 6)
      (let ((link (scene-add-box world-id +dynamic-body+ (+ 0.25d0 (* 0.5d0 k)) 10d0 0.25f0 0.125f0)))
        (scene-add-hinge world-id prev link (if (= k 0) 0f0 0.25f0) -0.25f0)
        (scene-expect :joint (- (length *scene-bodies*) 2))
        (setf prev link)))
    (scene-add-box world-id +dynamic-body+ 5d0 0.5d0 0.5f0 0.5f0)
    (dotimes (i 300)
      (let ((dump nil))
        (when (= i 100)
          (scene-expect :destroy 5)
          (loom-box2d::destroy-body (aref *scene-bodies* 5))
          (setf dump t))
        (scene-step world-id i (or dump (< 100 i 104)))))
    (loom-box2d::destroy-world world-id)))

(defun scene-drops ()
  (let ((world-id (scene-begin :drops)))
    (scene-add-box world-id +dynamic-body+ -4d0 0.5d0 0.5f0 0.5f0)
    (scene-add-box world-id +dynamic-body+ 0d0 0.5d0 0.5f0 0.5f0)
    (scene-add-box world-id +dynamic-body+ 1.5d0 0.5d0 0.5f0 0.5f0)
    (dotimes (i 320)
      (let ((dump nil))
        (when (= i 100)
          (scene-expect :create 4)
          (scene-add-box world-id +dynamic-body+ -4d0 2d0 0.5f0 0.5f0)
          (setf dump t))
        (when (= i 220)
          (scene-expect :joint 2)
          (scene-add-hinge world-id (aref *scene-bodies* 2) (aref *scene-bodies* 3) 0.75f0 -0.75f0)
          (setf dump t))
        (scene-step world-id i (or dump (< 100 i 104) (< 220 i 224)))))
    (loom-box2d::destroy-world world-id)))

(deftest solver-set-scenes-golden
  (let ((missing (remove-if #'fbound-in-box2d-p *scene-api*)))
    (if missing
        (skip 'solver-set-scenes-golden (format nil "needs ~{~a~^, ~}" missing))
        (let ((*scene-golden* (read-golden "solver-set-scenes")))
          (catch 'scene-mismatch
            (with-ieee-arithmetic ()
              (scene-pyramid)
              (scene-chain)
              (scene-drops))
            (is (null *scene-golden*)))))))
