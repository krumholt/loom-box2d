;;;; constraint-graph.lisp -- graph coloring of the awake constraints
;;;;   (constraint_graph.c, constraint_graph.h)
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; Solver using graph coloring. Islands are only used for sleep. Touching
;;;; awake contacts and awake joints live in the colors of WORLD-CONSTRAINT-GRAPH
;;;; (structs in world-types.lisp: CONSTRAINT-GRAPH, GRAPH-COLOR; constants
;;;; +OVERFLOW-INDEX+ and +DYNAMIC-COLOR-COUNT+). A color's BODY-SET has a bit per
;;;; body id that has a constraint of that color; the overflow color has none.
;;;; Dynamic-vs-dynamic constraints take the lowest free color in
;;;; [0, +dynamic-color-count+); constraints with one static (or kinematic) body
;;;; take the highest free color in [1, +overflow-index+), so they are solved
;;;; later, with higher priority. Kinematic bodies are colored like static ones.
;;;;
;;;; Pure bookkeeping: the same color choices, array order and remove-swap
;;;; fix-ups as box2d, so the solve order is identical.

(in-package #:loom-box2d/internal)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(create-graph destroy-graph add-contact-to-graph remove-contact-from-graph
            create-joint-in-graph add-joint-to-graph remove-joint-from-graph get-graph-color
            +force-overflow+)))

(declaim #.*optimize-default*)

(defconstant +force-overflow+ nil
  "B2_FORCE_OVERFLOW: when true every constraint goes to the overflow color
(debugging; the solve order differs).")

(defun %get-linear-share (total ramp-count ramp-index)
  "b2GetLinearShare (static): TOTAL * weight / weightSum in 64-bit integers."
  (declare (type i32 total ramp-count ramp-index))
  (let ((weight (- ramp-count ramp-index))
        (weight-sum (truncate (* ramp-count (+ ramp-count 1)) 2)))
    (truncate (* total weight) weight-sum)))

(defun create-graph (graph capacity)
  "b2CreateGraph: initialize GRAPH (zeroed) for the CAPACITY hints: a body bit
set per color except the overflow color, and contact sim capacity spread over
the dynamic and static color ramps. Allocates (world creation only)."
  (declare (type constraint-graph graph) (type capacity capacity))
  ;; *graph = (b2ConstraintGraph){ 0 }
  (dotimes (i +graph-color-count+)
    (let ((color (graph-color graph i)))
      (setf (graph-color-body-set color) (create-bit-set 0))
      (contact-sim-array-clear (graph-color-contact-sims color))
      (joint-sim-array-clear (graph-color-joint-sims color))
      (setf (graph-color-wide-constraint-start color) +null-index+
            (graph-color-wide-constraint-count color) 0
            (graph-color-overflow-constraints color) nil)))
  (let* ((body-capacity (max (+ (capacity-static-body-count capacity)
                                (capacity-dynamic-body-count capacity))
                             16))
         (static-contact-count (truncate (capacity-contact-count capacity) 8))
         (dynamic-contact-count (- (capacity-contact-count capacity) static-contact-count))
         (dynamic-ramp-count (truncate +dynamic-color-count+ 2))
         (static-ramp-count (- +graph-color-count+ +dynamic-color-count+)))
    ;; No bit set for the overflow color.
    (dotimes (i +overflow-index+)
      (let ((color (graph-color graph i))
            (contact-capacity 0))
        (setf (graph-color-body-set color) (create-bit-set body-capacity))
        (set-bit-count-and-clear (graph-color-body-set color) body-capacity)
        (when (< i dynamic-ramp-count)
          (incf contact-capacity (%get-linear-share dynamic-contact-count dynamic-ramp-count i)))
        (let ((static-ramp-index (- +overflow-index+ 1 i)))
          (when (< static-ramp-index static-ramp-count)
            (incf contact-capacity
                  (%get-linear-share static-contact-count static-ramp-count static-ramp-index))))
        (contact-sim-array-reserve (graph-color-contact-sims color) (max 16 contact-capacity)))))
  graph)

(defun destroy-graph (graph)
  "b2DestroyGraph: release the colors' bit sets and empty their arrays (the
array storage is kept, see DATA-MODEL.md)."
  (declare (type constraint-graph graph))
  (dotimes (i +graph-color-count+)
    (let ((color (graph-color graph i)))
      ;; The bit set is never used on the overflow color.
      (b2-assert (or (/= i +overflow-index+)
                     (= 0 (bit-set-block-count (graph-color-body-set color)))))
      (setf (graph-color-body-set color) (create-bit-set 0))
      (contact-sim-array-clear (graph-color-contact-sims color))
      (joint-sim-array-clear (graph-color-joint-sims color))))
  nil)

;;; Notice that a joint cannot share the same color as a contact between the
;;; same two bodies. This means contacts and joints can be solved in parallel
;;; within each color.
(defun assign-joint-color (graph body-id-a body-id-b type-a type-b)
  "b2AssignJointColor (static): the color for a constraint between bodies
BODY-ID-A and BODY-ID-B of types TYPE-A and TYPE-B; marks the bodies in that
color's body set. b2AddContactToGraph inlines the identical search; the port
calls this function for both."
  (declare (type constraint-graph graph) (type i32 body-id-a body-id-b)
           (type body-type type-a type-b))
  (b2-assert (or (= type-a +dynamic-body+) (= type-b +dynamic-body+)))
  (unless +force-overflow+
    (cond ((and (= type-a +dynamic-body+) (= type-b +dynamic-body+))
           ;; Dynamic constraint colors cannot encroach on colors reserved for
           ;; static constraints.
           (dotimes (i +dynamic-color-count+)
             (let ((set (graph-color-body-set (graph-color graph i))))
               (unless (or (get-bit set body-id-a) (get-bit set body-id-b))
                 (set-bit-grow set body-id-a)
                 (set-bit-grow set body-id-b)
                 (return-from assign-joint-color i)))))
          ((= type-a +dynamic-body+)
           ;; Static constraint colors build from the end to get higher priority
           ;; than dyn-dyn constraints.
           (loop for i from (- +overflow-index+ 1) downto 1
                 do (let ((set (graph-color-body-set (graph-color graph i))))
                      (unless (get-bit set body-id-a)
                        (set-bit-grow set body-id-a)
                        (return-from assign-joint-color i)))))
          ((= type-b +dynamic-body+)
           (loop for i from (- +overflow-index+ 1) downto 1
                 do (let ((set (graph-color-body-set (graph-color graph i))))
                      (unless (get-bit set body-id-b)
                        (set-bit-grow set body-id-b)
                        (return-from assign-joint-color i)))))))
  +overflow-index+)

(defun add-contact-to-graph (world contact-sim contact)
  "b2AddContactToGraph: copy the touching CONTACT-SIM into a color chosen for
CONTACT's bodies, set CONTACT's color and local index, and fill the copy's
encoded body sim indices and inverse masses. Contacts are always created as
non-touching; they move into the graph once they are found to be touching."
  (declare (type world world) (type contact-sim contact-sim) (type contact contact))
  (b2-assert (> (manifold-point-count (contact-sim-manifold contact-sim)) 0))
  (b2-assert (/= 0 (logand (contact-sim-sim-flags contact-sim) +sim-touching-flag+)))
  (b2-assert (/= 0 (logand (contact-flags contact) +contact-touching-flag+)))
  (let* ((graph (world-constraint-graph world))
         (body-id-a (contact-edge-body-id contact 0))
         (body-id-b (contact-edge-body-id contact 1))
         (body-a (body-array-ref (world-bodies world) body-id-a))
         (body-b (body-array-ref (world-bodies world) body-id-b))
         (type-a (body-type body-a))
         (type-b (body-type body-b))
         (color-index (assign-joint-color graph body-id-a body-id-b type-a type-b))
         (color (graph-color graph color-index)))
    (setf (contact-color-index contact) color-index
          (contact-local-index contact) (contact-sim-array-count (graph-color-contact-sims color)))
    (let ((new-contact (contact-sim-array-emplace (graph-color-contact-sims color))))
      (copy-contact-sim-into new-contact contact-sim)
      ;; todo perhaps skip this if the contact is already awake
      (if (= type-a +static-body+)
          (setf (contact-sim-encoded-body-sim-a new-contact) (encode-body-sim-index body-a)
                (contact-sim-inv-mass-a new-contact) 0f0
                (contact-sim-inv-i-a new-contact) 0f0)
          (progn
            (b2-assert (= (body-set-index body-a) +awake-set+))
            (let* ((awake-set (solver-set-array-ref (world-solver-sets world) +awake-set+))
                   (local-index (body-local-index body-a))
                   (body-sim-a (body-sim-array-ref (solver-set-body-sims awake-set) local-index)))
              (setf (contact-sim-encoded-body-sim-a new-contact) local-index
                    (contact-sim-inv-mass-a new-contact) (body-sim-inv-mass body-sim-a)
                    (contact-sim-inv-i-a new-contact) (body-sim-inv-inertia body-sim-a)))))
      (if (= type-b +static-body+)
          (setf (contact-sim-encoded-body-sim-b new-contact) (encode-body-sim-index body-b)
                (contact-sim-inv-mass-b new-contact) 0f0
                (contact-sim-inv-i-b new-contact) 0f0)
          (progn
            (b2-assert (= (body-set-index body-b) +awake-set+))
            (let* ((awake-set (solver-set-array-ref (world-solver-sets world) +awake-set+))
                   (local-index (body-local-index body-b))
                   (body-sim-b (body-sim-array-ref (solver-set-body-sims awake-set) local-index)))
              (setf (contact-sim-encoded-body-sim-b new-contact) local-index
                    (contact-sim-inv-mass-b new-contact) (body-sim-inv-mass body-sim-b)
                    (contact-sim-inv-i-b new-contact) (body-sim-inv-inertia body-sim-b)))))))
  nil)

(defun remove-contact-from-graph (world body-id-a body-id-b color-index local-index)
  "b2RemoveContactFromGraph: remove the contact sim at LOCAL-INDEX of color
COLOR-INDEX, clearing the bodies' bits, and fix the local index of the contact
swapped into its place."
  (declare (type world world) (type i32 body-id-a body-id-b color-index local-index))
  (b2-assert (and (<= 0 color-index) (< color-index +graph-color-count+)))
  (let ((color (graph-color (world-constraint-graph world) color-index)))
    (when (/= color-index +overflow-index+)
      ;; This might clear a bit for a kinematic or static body, with no effect.
      (clear-bit (graph-color-body-set color) body-id-a)
      (clear-bit (graph-color-body-set color) body-id-b))
    (let* ((sims (graph-color-contact-sims color))
           (moved-index (contact-sim-array-remove-swap sims local-index)))
      (when (/= moved-index +null-index+)
        ;; Fix the moved contact.
        (let* ((moved-sim (contact-sim-array-ref sims local-index))
               (moved-contact (contact-array-ref (world-contacts world)
                                                 (contact-sim-contact-id moved-sim))))
          (b2-assert (= (contact-set-index moved-contact) +awake-set+))
          (b2-assert (= (contact-color-index moved-contact) color-index))
          (b2-assert (= (contact-local-index moved-contact) moved-index))
          (setf (contact-local-index moved-contact) local-index)))))
  nil)

(defun create-joint-in-graph (world joint)
  "b2CreateJointInGraph: append a zeroed joint sim (of JOINT's type, see
RESET-JOINT-SIM) to the color chosen for JOINT's bodies, set JOINT's color and
local index, and return the sim."
  (declare (type world world) (type joint joint))
  (let* ((graph (world-constraint-graph world))
         (body-id-a (joint-edge-body-id joint 0))
         (body-id-b (joint-edge-body-id joint 1))
         (body-a (body-array-ref (world-bodies world) body-id-a))
         (body-b (body-array-ref (world-bodies world) body-id-b))
         (color-index (assign-joint-color graph body-id-a body-id-b
                                          (body-type body-a) (body-type body-b)))
         (sims (graph-color-joint-sims (graph-color graph color-index)))
         (joint-sim (joint-sim-array-emplace sims)))
    (reset-joint-sim joint-sim (joint-type joint))
    (setf (joint-color-index joint) color-index
          (joint-local-index joint) (- (joint-sim-array-count sims) 1))
    joint-sim))

(defun add-joint-to-graph (world joint-sim joint)
  "b2AddJointToGraph: copy JOINT-SIM into the graph color chosen for JOINT."
  (declare (type world world) (type joint-sim joint-sim) (type joint joint))
  (copy-joint-sim-into (create-joint-in-graph world joint) joint-sim)
  nil)

(defun remove-joint-from-graph (world body-id-a body-id-b color-index local-index)
  "b2RemoveJointFromGraph: remove the joint sim at LOCAL-INDEX of color
COLOR-INDEX, clearing the bodies' bits, and fix the local index of the joint
swapped into its place."
  (declare (type world world) (type i32 body-id-a body-id-b color-index local-index))
  (b2-assert (and (<= 0 color-index) (< color-index +graph-color-count+)))
  (let ((color (graph-color (world-constraint-graph world) color-index)))
    (when (/= color-index +overflow-index+)
      ;; May clear static bodies, no effect.
      (clear-bit (graph-color-body-set color) body-id-a)
      (clear-bit (graph-color-body-set color) body-id-b))
    (let* ((sims (graph-color-joint-sims color))
           (moved-index (joint-sim-array-remove-swap sims local-index)))
      (when (/= moved-index +null-index+)
        (let* ((moved-sim (joint-sim-array-ref sims local-index))
               (moved-joint (joint-array-ref (world-joints world) (joint-sim-joint-id moved-sim))))
          (b2-assert (= (joint-set-index moved-joint) +awake-set+))
          (b2-assert (= (joint-color-index moved-joint) color-index))
          (b2-assert (= (joint-local-index moved-joint) moved-index))
          (setf (joint-local-index moved-joint) local-index)))))
  nil)

(sb-ext:defglobal **graph-colors**
    (make-array +graph-color-count+
                :element-type 'u32
                :initial-contents
                ;; red orange yellow lime-green spring-green aqua dodger-blue
                ;; blue-violet magenta deep-pink crimson coral gold green-yellow
                ;; medium-sea-green turquoise deep-sky-blue cornflower-blue
                ;; medium-slate-blue medium-orchid hot-pink tomato khaki silver
                '(#xFF0000 #xFFA500 #xFFFF00 #x32CD32 #x00FF7F #x00FFFF #x1E90FF
                  #x8A2BE2 #xFF00FF #xFF1493 #xDC143C #xFF7F50 #xFFD700 #xADFF2F
                  #x3CB371 #x40E0D0 #x00BFFF #x6495ED #x7B68EE #xBA55D3 #xFF69B4
                  #xFF6347 #xF0E68C #xC0C0C0))
  "b2_graphColors: the debug draw color (b2HexColor, 0xRRGGBB) of each graph color.")
(declaim (type (simple-array u32 (#.+graph-color-count+)) **graph-colors**))

(defun get-graph-color (index)
  "b2GetGraphColor: the debug draw color of graph color INDEX as a b2HexColor
integer 0xRRGGBB."
  (declare (type i32 index))
  (b2-assert (and (<= 0 index) (< index +graph-color-count+)))
  (aref **graph-colors** index))
