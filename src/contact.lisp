;;;; contact.lisp -- contacts between shapes: creation, destruction and the
;;;; narrow phase of one contact (contact.c, contact.h)
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; Structure differs from the C where it saves time:
;;;;  - b2_contactRegistry (the b2ContactRegister table of manifold function
;;;;    pointers and primary flags) is a byte table, +CONTACT-REGISTRY+, holding a
;;;;    small integer code for the manifold function and the primary bit. The
;;;;    twelve static manifold wrappers (b2CircleManifold ...
;;;;    b2ChainSegmentAndPolygonManifold) are the clauses of a CASE on that code
;;;;    inside UPDATE-CONTACT, which SBCL compiles to a jump table; there is no
;;;;    call through a function object.
;;;;  - b2UpdateContact keeps only the fields of the old manifold it reads (point
;;;;    count, rolling impulse, and id / normal impulse / tangent impulse of each
;;;;    point) in locals instead of copying the whole b2Manifold.
;;;;  - b2MixFriction / b2MixRestitution (contact.h inlines) and b2GetShapeRadius
;;;;    already live in world-types.lisp (MIX-FRICTION, MIX-RESTITUTION,
;;;;    GET-SHAPE-RADIUS).

(in-package #:loom-box2d/internal)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(can-collide create-contact destroy-contact get-contact-sim update-contact
            contact-get-data)))

(declaim #.*optimize-default*)

;;; ------------------------------------------------------------------ registry

(eval-when (:compile-toplevel :load-toplevel :execute)
  (defparameter *manifold-functions*
    ;; code  C wrapper                          the b2Collide* call (A, B geometry accessors)
    '((1  "b2CircleManifold"                  collide-circles                  shape-circle        shape-circle)
      (2  "b2CapsuleAndCircleManifold"        collide-capsule-and-circle       shape-capsule       shape-circle)
      (3  "b2CapsuleManifold"                 collide-capsules                 shape-capsule       shape-capsule)
      (4  "b2PolygonAndCircleManifold"        collide-polygon-and-circle       shape-polygon       shape-circle)
      (5  "b2PolygonAndCapsuleManifold"       collide-polygon-and-capsule      shape-polygon       shape-capsule)
      (6  "b2PolygonManifold"                 collide-polygons                 shape-polygon       shape-polygon)
      (7  "b2SegmentAndCircleManifold"        collide-segment-and-circle       shape-segment       shape-circle)
      (8  "b2SegmentAndCapsuleManifold"       collide-segment-and-capsule      shape-segment       shape-capsule)
      (9  "b2SegmentAndPolygonManifold"       collide-segment-and-polygon      shape-segment       shape-polygon)
      (10 "b2ChainSegmentAndCircleManifold"   collide-chain-segment-and-circle shape-chain-segment shape-circle)
      (11 "b2ChainSegmentAndCapsuleManifold"  collide-chain-segment-and-capsule shape-chain-segment shape-capsule :cache)
      (12 "b2ChainSegmentAndPolygonManifold"  collide-chain-segment-and-polygon shape-chain-segment shape-polygon :cache))
    "The static manifold wrappers of contact.c: (code c-name collide accessor-a accessor-b [:cache]).")

  (defparameter *contact-registry-entries*
    ;; (type-a type-b code primary), as b2_contactRegistry is initialised
    `((,+circle-shape+ ,+circle-shape+ 1 t)
      (,+circle-shape+ ,+capsule-shape+ 2 nil)
      (,+circle-shape+ ,+segment-shape+ 7 nil)
      (,+circle-shape+ ,+polygon-shape+ 4 nil)
      (,+circle-shape+ ,+chain-segment-shape+ 10 nil)
      (,+capsule-shape+ ,+circle-shape+ 2 t)
      (,+capsule-shape+ ,+capsule-shape+ 3 t)
      (,+capsule-shape+ ,+segment-shape+ 8 nil)
      (,+capsule-shape+ ,+polygon-shape+ 5 nil)
      (,+capsule-shape+ ,+chain-segment-shape+ 11 nil)
      (,+segment-shape+ ,+circle-shape+ 7 t)
      (,+segment-shape+ ,+capsule-shape+ 8 t)
      (,+segment-shape+ ,+polygon-shape+ 9 t)
      (,+polygon-shape+ ,+circle-shape+ 4 t)
      (,+polygon-shape+ ,+capsule-shape+ 5 t)
      (,+polygon-shape+ ,+segment-shape+ 9 nil)
      (,+polygon-shape+ ,+polygon-shape+ 6 t)
      (,+polygon-shape+ ,+chain-segment-shape+ 12 nil)
      (,+chain-segment-shape+ ,+circle-shape+ 10 t)
      (,+chain-segment-shape+ ,+capsule-shape+ 11 t)
      (,+chain-segment-shape+ ,+polygon-shape+ 12 t))
    "b2_contactRegistry[typeA][typeB] = { fcn, primary }.")

  (defconstant +registry-primary-bit+ #x80)
  (defconstant +registry-code-mask+ #x7f))

(sb-ext:defglobal +contact-registry+
    (let ((table (make-array (* +shape-type-count+ +shape-type-count+)
                             :element-type '(unsigned-byte 8) :initial-element 0)))
      (loop for (a b code primary) in *contact-registry-entries*
            do (setf (aref table (+ (* a +shape-type-count+) b))
                     (logior code (if primary +registry-primary-bit+ 0))))
      table)
  "b2_contactRegistry: entry [type-a * 5 + type-b] is the manifold function code
(0 = no collision) ORed with +REGISTRY-PRIMARY-BIT+ when the pair is primary.")
(declaim (type (simple-array (unsigned-byte 8) (25)) +contact-registry+))

(declaim (inline registry-entry))
(defun registry-entry (type-a type-b)
  "b2_contactRegistry[TYPE-A][TYPE-B] as a byte."
  (declare (type shape-type type-a type-b))
  (aref +contact-registry+ (+ (* type-a +shape-type-count+) type-b)))

(defun can-collide (type-a type-b)
  "b2CanCollide: true if the registry has a manifold function for the pair."
  (declare (type shape-type type-a type-b))
  (/= 0 (logand (registry-entry type-a type-b) +registry-code-mask+)))

(defmacro %call-manifold-fcn (code shape-a shape-b xf cache manifold)
  "The registry's manifold function CODE (b2CircleManifold ...
b2ChainSegmentAndPolygonManifold) on SHAPE-A, SHAPE-B, the relative transform
XF, CACHE; fills the LOCAL-MANIFOLD MANIFOLD. A CASE: a jump table."
  `(case ,code
     ,@(loop for (c nil collide acc-a acc-b cachep) in *manifold-functions*
             collect `(,c ,(if cachep
                               `(,collide (,acc-a ,shape-a) (,acc-b ,shape-b) ,xf ,cache ,manifold)
                               `(,collide (,acc-a ,shape-a) (,acc-b ,shape-b) ,xf ,manifold))))
     (t (clear-local-manifold ,manifold))))

;;; ------------------------------------------------------------------ public data

(defun get-contact-full-id (world contact-id)
  "b2GetContactFullId (static): the contact of the public CONTACT-ID."
  (declare (type world world) (type contact-id contact-id))
  (let* ((id (1- (contact-id-index1 contact-id)))
         (contact (contact-array-ref (world-contacts world) id)))
    (b2-assert (and (= (contact-contact-id contact) id)
                    (= (contact-generation contact) (contact-id-generation contact-id))))
    contact))

(defun contact-get-data (contact-id &optional (data (make-contact-data)))
  "b2Contact_GetData: fill and return the CONTACT-DATA DATA (the C return value;
a fresh one by default) with the contact id, both shape ids and a copy of the
manifold."
  (declare (type contact-id contact-id) (type contact-data data))
  (let* ((world (get-world (contact-id-world0 contact-id)))
         (contact (get-contact-full-id world contact-id))
         (contact-sim (get-contact-sim world contact))
         (shapes (world-shapes world))
         (shape-a (shape-array-ref shapes (contact-shape-id-a contact)))
         (shape-b (shape-array-ref shapes (contact-shape-id-b contact)))
         (world0 (contact-id-world0 contact-id)))
    (setf (contact-data-contact-id data) contact-id
          (contact-data-shape-id-a data)
          (make-shape-id (1+ (shape-id shape-a)) world0 (shape-generation shape-a))
          (contact-data-shape-id-b data)
          (make-shape-id (1+ (shape-id shape-b)) world0 (shape-generation shape-b)))
    (copy-manifold-into (contact-data-manifold data) (contact-sim-manifold contact-sim))
    data))

;;; ------------------------------------------------------------------ create / destroy

(define-resetter %reset-contact contact)

(defun create-contact (world shape-a shape-b)
  "b2CreateContact: create the (non-touching) contact of SHAPE-A and SHAPE-B, in
the registry's primary order. Never fails for a pair the pair set does not
hold; does nothing for pairs that cannot collide."
  (declare (type world world) (type shape shape-a shape-b))
  (let* ((type1 (shape-type shape-a))
         (type2 (shape-type shape-b))
         (entry (registry-entry type1 type2)))
    (b2-assert (and (<= 0 type1) (< type1 +shape-type-count+)))
    (b2-assert (and (<= 0 type2) (< type2 +shape-type-count+)))
    (when (= 0 (logand entry +registry-code-mask+))
      ;; For example, no segment vs segment collision
      (return-from create-contact nil))
    (when (= 0 (logand entry +registry-primary-bit+))
      ;; flip order
      (create-contact world shape-b shape-a)
      (return-from create-contact nil))
    (let* ((bodies (world-bodies world))
           (body-a (body-array-ref bodies (shape-body-id shape-a)))
           (body-b (body-array-ref bodies (shape-body-id shape-b))))
      (b2-assert (and (/= (body-set-index body-a) +disabled-set+)
                      (/= (body-set-index body-b) +disabled-set+)))
      (b2-assert (or (/= (body-set-index body-a) +static-set+)
                     (/= (body-set-index body-b) +static-set+)))
      (let* ((set-index (if (or (= (body-set-index body-a) +awake-set+)
                                (= (body-set-index body-b) +awake-set+))
                            +awake-set+
                            ;; sleeping and non-touching contacts live in the disabled set
                            ;; later if this set is found to be touching then the sleeping
                            ;; islands will be linked and the contact moved to the merged island
                            +disabled-set+))
             (set (solver-set-array-ref (world-solver-sets world) set-index))
             (contacts (world-contacts world))
             ;; Create contact key and contact
             (contact-id (alloc-id (world-contact-id-pool world))))
        (when (= contact-id (contact-array-count contacts))
          (%reset-contact (contact-array-emplace contacts)))
        (let ((shape-id-a (shape-id shape-a))
              (shape-id-b (shape-id shape-b))
              (contact (contact-array-ref contacts contact-id)))
          (setf (contact-contact-id contact) contact-id
                (contact-generation contact) (ldb (byte 32 0) (1+ (contact-generation contact)))
                (contact-set-index contact) set-index
                (contact-color-index contact) +null-index+
                (contact-local-index contact) (contact-sim-array-count (solver-set-contact-sims set))
                (contact-island-id contact) +null-index+
                (contact-island-index contact) +null-index+
                (contact-shape-id-a contact) shape-id-a
                (contact-shape-id-b contact) shape-id-b
                (contact-flags contact) 0)
          ;; Both bodies must enable recycling. Disable for pre-solve.
          (when (and (/= 0 (logand (body-flags body-a) +body-enable-contact-recycling+))
                     (/= 0 (logand (body-flags body-b) +body-enable-contact-recycling+))
                     (not (shape-enable-pre-solve-events shape-a))
                     (not (shape-enable-pre-solve-events shape-b)))
            (setf (contact-flags contact) (logior (contact-flags contact) +contact-recycle-flag+)))
          (b2-assert (and (= (shape-sensor-index shape-a) +null-index+)
                          (= (shape-sensor-index shape-b) +null-index+)))
          (when (or (shape-enable-contact-events shape-a) (shape-enable-contact-events shape-b))
            (setf (contact-flags contact) (logior (contact-flags contact) +contact-enable-contact-events+)))
          ;; Connect to body A
          (setf (contact-edge-body-id contact 0) (shape-body-id shape-a)
                (contact-edge-prev-key contact 0) +null-index+
                (contact-edge-next-key contact 0) (body-head-contact-key body-a))
          (let ((key-a (logior (ash contact-id 1) 0))
                (head-contact-key (body-head-contact-key body-a)))
            (when (/= head-contact-key +null-index+)
              (let ((head-contact (contact-array-ref contacts (ash head-contact-key -1))))
                (setf (contact-edge-prev-key head-contact (logand head-contact-key 1)) key-a)))
            (setf (body-head-contact-key body-a) key-a)
            (incf (body-contact-count body-a)))
          ;; Connect to body B
          (setf (contact-edge-body-id contact 1) (shape-body-id shape-b)
                (contact-edge-prev-key contact 1) +null-index+
                (contact-edge-next-key contact 1) (body-head-contact-key body-b))
          (let ((key-b (logior (ash contact-id 1) 1))
                (head-contact-key (body-head-contact-key body-b)))
            (when (/= (body-head-contact-key body-b) +null-index+)
              (let ((head-contact (contact-array-ref contacts (ash head-contact-key -1))))
                (setf (contact-edge-prev-key head-contact (logand head-contact-key 1)) key-b)))
            (setf (body-head-contact-key body-b) key-b)
            (incf (body-contact-count body-b)))
          ;; Add to pair set for fast lookup.
          (add-key (broad-phase-pair-set (world-broad-phase world)) (shape-pair-key shape-id-a shape-id-b))
          ;; Contacts are created as non-touching. Later if they are found to be touching
          ;; they will link islands and be moved into the constraint graph.
          (let ((contact-sim (contact-sim-array-emplace (solver-set-contact-sims set)))
                (material-a (shape-material shape-a))
                (material-b (shape-material shape-b)))
            (setf (contact-sim-contact-id contact-sim) contact-id
                  ;; B2_ENABLE_VALIDATION only in C; the slots always exist here
                  (contact-sim-body-id-a contact-sim) (shape-body-id shape-a)
                  (contact-sim-body-id-b contact-sim) (shape-body-id shape-b)
                  (contact-sim-encoded-body-sim-a contact-sim) (encode-body-sim-index body-a)
                  (contact-sim-encoded-body-sim-b contact-sim) (encode-body-sim-index body-b)
                  (contact-sim-inv-mass-a contact-sim) 0f0
                  (contact-sim-inv-i-a contact-sim) 0f0
                  (contact-sim-inv-mass-b contact-sim) 0f0
                  (contact-sim-inv-i-b contact-sim) 0f0
                  (contact-sim-shape-id-a contact-sim) shape-id-a
                  (contact-sim-shape-id-b contact-sim) shape-id-b)
            (let ((cache (contact-sim-cache contact-sim)))
              (setf (simplex-cache-count cache) 0)
              (fill (simplex-cache-index-a cache) 0)
              (fill (simplex-cache-index-b cache) 0))
            (reset-manifold (contact-sim-manifold contact-sim))
            ;; These get updated in the narrow phase, but these are needed for first touch
            (setf (contact-sim-friction contact-sim)
                  (let ((callback (world-friction-callback world)))
                    (if (null callback)
                        (mix-friction (surface-material-friction material-a)
                                      (surface-material-friction material-b))
                        (the single-float
                             (funcall callback
                                      (surface-material-friction material-a)
                                      (surface-material-user-material-id material-a)
                                      (surface-material-friction material-b)
                                      (surface-material-user-material-id material-b))))))
            (setf (contact-sim-restitution contact-sim)
                  (let ((callback (world-restitution-callback world)))
                    (if (null callback)
                        (mix-restitution (surface-material-restitution material-a)
                                         (surface-material-restitution material-b))
                        (the single-float
                             (funcall callback
                                      (surface-material-restitution material-a)
                                      (surface-material-user-material-id material-a)
                                      (surface-material-restitution material-b)
                                      (surface-material-user-material-id material-b))))))
            (setf (contact-sim-tangent-speed contact-sim) 0f0
                  (contact-sim-sim-flags contact-sim) (contact-flags contact))
            (when (or (shape-enable-pre-solve-events shape-a) (shape-enable-pre-solve-events shape-b))
              (setf (contact-sim-sim-flags contact-sim)
                    (logior (contact-sim-sim-flags contact-sim) +sim-enable-pre-solve-events+)))
            (when (or (= (shape-type shape-a) +chain-segment-shape+)
                      (= (shape-type shape-b) +chain-segment-shape+))
              (setf (contact-sim-sim-flags contact-sim)
                    (logior (contact-sim-sim-flags contact-sim) +sim-chain-segment+)))))))
    nil))

(defun destroy-contact (world contact)
  "b2DestroyContact: unlink CONTACT from its bodies, island and set or graph
color, push the end touch event if it was touching, free its id (keeping the
generation) and wake both bodies if it was touching. A contact is destroyed
when the broad-phase proxies stop overlapping, a body is destroyed, disabled or
changes type away from dynamic, a shape is destroyed, or filtering changes."
  (declare (type world world) (type contact contact))
  ;; Remove pair from set
  (remove-key (broad-phase-pair-set (world-broad-phase world))
              (shape-pair-key (contact-shape-id-a contact) (contact-shape-id-b contact)))
  (let* ((contacts (world-contacts world))
         (body-id-a (contact-edge-body-id contact 0))
         (body-id-b (contact-edge-body-id contact 1))
         (body-a (body-array-ref (world-bodies world) body-id-a))
         (body-b (body-array-ref (world-bodies world) body-id-b))
         (flags (contact-flags contact))
         (touching (/= 0 (logand flags +contact-touching-flag+))))
    ;; End touch event
    (when (and touching (/= 0 (logand flags +contact-enable-contact-events+)))
      (let* ((world-id (world-world-id world))
             (shape-a (shape-array-ref (world-shapes world) (contact-shape-id-a contact)))
             (shape-b (shape-array-ref (world-shapes world) (contact-shape-id-b contact)))
             (event (contact-end-touch-event-array-emplace
                     (svref (world-contact-end-events world) (world-end-event-array-index world)))))
        (setf (contact-end-touch-event-shape-id-a event)
              (make-shape-id (1+ (shape-id shape-a)) world-id (shape-generation shape-a))
              (contact-end-touch-event-shape-id-b event)
              (make-shape-id (1+ (shape-id shape-b)) world-id (shape-generation shape-b))
              (contact-end-touch-event-contact-id event)
              (make-contact-id (1+ (contact-contact-id contact)) world-id (contact-generation contact)))))
    ;; Remove from body A
    (let ((prev-key (contact-edge-prev-key contact 0))
          (next-key (contact-edge-next-key contact 0)))
      (when (/= prev-key +null-index+)
        (setf (contact-edge-next-key (contact-array-ref contacts (ash prev-key -1)) (logand prev-key 1))
              next-key))
      (when (/= next-key +null-index+)
        (setf (contact-edge-prev-key (contact-array-ref contacts (ash next-key -1)) (logand next-key 1))
              prev-key)))
    (let* ((contact-id (contact-contact-id contact))
           (edge-key-a (logior (ash contact-id 1) 0))
           (edge-key-b (logior (ash contact-id 1) 1)))
      (when (= (body-head-contact-key body-a) edge-key-a)
        (setf (body-head-contact-key body-a) (contact-edge-next-key contact 0)))
      (decf (body-contact-count body-a))
      ;; Remove from body B
      (let ((prev-key (contact-edge-prev-key contact 1))
            (next-key (contact-edge-next-key contact 1)))
        (when (/= prev-key +null-index+)
          (setf (contact-edge-next-key (contact-array-ref contacts (ash prev-key -1)) (logand prev-key 1))
                next-key))
        (when (/= next-key +null-index+)
          (setf (contact-edge-prev-key (contact-array-ref contacts (ash next-key -1)) (logand next-key 1))
                prev-key)))
      (when (= (body-head-contact-key body-b) edge-key-b)
        (setf (body-head-contact-key body-b) (contact-edge-next-key contact 1)))
      (decf (body-contact-count body-b))
      ;; Remove contact from island.
      (when (/= (contact-island-id contact) +null-index+)
        (unlink-contact world contact))
      (if (/= (contact-color-index contact) +null-index+)
          (progn
            ;; contact is an active constraint
            (b2-assert (= (contact-set-index contact) +awake-set+))
            (remove-contact-from-graph world body-id-a body-id-b
                                       (contact-color-index contact) (contact-local-index contact)))
          (progn
            ;; contact is non-touching or is sleeping
            (b2-assert (or (/= (contact-set-index contact) +awake-set+)
                           (= 0 (logand (contact-flags contact) +contact-touching-flag+))))
            (let* ((set (solver-set-array-ref (world-solver-sets world) (contact-set-index contact)))
                   (sims (solver-set-contact-sims set))
                   (local-index (contact-local-index contact))
                   (moved-index (contact-sim-array-remove-swap sims local-index)))
              (when (/= moved-index +null-index+)
                (let* ((moved-contact-sim (contact-sim-array-ref sims local-index))
                       (moved-contact (contact-array-ref contacts (contact-sim-contact-id moved-contact-sim))))
                  (setf (contact-local-index moved-contact) local-index))))))
      ;; Free contact and id (preserve generation)
      (setf (contact-contact-id contact) +null-index+
            (contact-set-index contact) +null-index+
            (contact-color-index contact) +null-index+
            (contact-local-index contact) +null-index+)
      (free-id (world-contact-id-pool world) contact-id))
    (when touching
      (wake-body world body-a)
      (wake-body world body-b))
    nil))

(defun get-contact-sim (world contact)
  "b2GetContactSim: the contact sim of CONTACT, in its graph color if it is an
awake touching constraint, else in its solver set."
  (declare (type world world) (type contact contact))
  (if (and (= (contact-set-index contact) +awake-set+)
           (/= (contact-color-index contact) +null-index+))
      ;; contact lives in constraint graph
      (progn
        (b2-assert (and (<= 0 (contact-color-index contact))
                        (< (contact-color-index contact) +graph-color-count+)))
        (contact-sim-array-ref
         (graph-color-contact-sims (graph-color (world-constraint-graph world) (contact-color-index contact)))
         (contact-local-index contact)))
      (contact-sim-array-ref
       (solver-set-contact-sims (solver-set-array-ref (world-solver-sets world) (contact-set-index contact)))
       (contact-local-index contact))))

;;; ------------------------------------------------------------------ narrow phase

;;; RESET-MANIFOLD (world-types.lisp) inlined: `manifold = (b2Manifold){ 0 }` on
;;; every narrow-phase update; three full calls cost about 5 ns there.
(declaim (inline %zero-manifold-point %zero-manifold))
(define-resetter %zero-manifold-point manifold-point)
(define-resetter %zero-manifold manifold
  (point1 (%zero-manifold-point (manifold-point1 object)))
  (point2 (%zero-manifold-point (manifold-point2 object))))

(declaim (inline get-rolling-radius))
(defun get-rolling-radius (shape)
  "b2GetRollingRadius (static): rolling resistance radius; for a polygon its
radius plus a quarter of its inner radius."
  (declare (type shape shape))
  (if (/= (shape-type shape) +polygon-shape+)
      (get-shape-radius shape)
      (let* ((polygon (shape-polygon shape))
             (vertices (polygon-vertices polygon))
             (normals (polygon-normals polygon))
             (inner-radius +flt-max+))
        (declare (type single-float inner-radius))
        (with-arithmetic (:f32)
          (dotimes (i (polygon-count polygon))
            (let ((offset (v2-dot (v2-aref normals i) (v2- (v2-aref vertices i) (polygon-centroid polygon)))))
              (setf inner-radius (min-float inner-radius offset))))
          (f+ (polygon-radius polygon) (f* 0.25f0 inner-radius))))))

;; MAYBE-INLINE: COLLIDE-TASK declares it INLINE, since a full call boxes the
;; four doubles of the two transforms (per contact per step).
(declaim (sb-ext:maybe-inline %update-contact))

(defvfun update-contact (world contact-sim shape-a (transform-a xf) (center-offset-a v2 single-float)
                               shape-b (transform-b xf) (center-offset-b v2 single-float))
  "b2UpdateContact: update the manifold of CONTACT-SIM in place from the world
transforms of the two shapes' bodies (TRANSFORM-A/B: px py double, c s single)
and the rotated local centers CENTER-OFFSET-A/B; mix the materials, run the
pre-solve callback, carry matched impulses over and set the touching flag.
Returns true if touching. Do not assume the shape AABBs overlap or are valid."
  (declare #.*optimize-hot*)
  (declare (type world world) (type contact-sim contact-sim) (type shape shape-a shape-b)
           (type double-float transform-a.px transform-a.py transform-b.px transform-b.py)
           (type single-float transform-a.c transform-a.s transform-b.c transform-b.s))
  (with-arithmetic (:f32)
    (let* ((manifold (contact-sim-manifold contact-sim))
           (mp1 (manifold-point1 manifold))
           (mp2 (manifold-point2 manifold))
           ;; Save old manifold (the fields read below)
           (old-point-count (manifold-point-count manifold))
           (old-rolling-impulse (manifold-rolling-impulse manifold))
           (old-id1 (manifold-point-id mp1))
           (old-normal-impulse1 (manifold-point-normal-impulse mp1))
           (old-tangent-impulse1 (manifold-point-tangent-impulse mp1))
           (old-id2 (manifold-point-id mp2))
           (old-normal-impulse2 (manifold-point-normal-impulse mp2))
           (old-tangent-impulse2 (manifold-point-tangent-impulse mp2))
           (material-a (shape-material shape-a))
           (material-b (shape-material shape-b)))
      (declare (type i32 old-point-count))
      (let ((local (make-local-manifold)))
        (declare (dynamic-extent local))
        ;; Compute the manifold in frame A, then marshal it to world anchors relative to each
        ;; shape origin. The relative pose differences the two world positions before the
        ;; narrow phase runs in frame A, so precision is retained far from the origin.
        ;; anchorB = worldPoint - pB = rot(qA, localAnchorA) + pA - pB = anchorA + (pA - pB)
        (vlet* (((relative-transform xf) (wxf-inv-mul transform-a transform-b)))
          (%call-manifold-fcn (logand (registry-entry (shape-type shape-a) (shape-type shape-b))
                                      +registry-code-mask+)
                              shape-a shape-b relative-transform (contact-sim-cache contact-sim) local))
        (%zero-manifold manifold)
        (vlet* (((qa rot) (rot transform-a.c transform-a.s))
                ((origin-delta v2) (pos-sub (v2 transform-a.px transform-a.py)
                                            (v2 transform-b.px transform-b.py))))
          (setf (manifold-normal manifold) (rot-rotate qa (local-manifold-normal local))
                (manifold-point-count manifold) (local-manifold-point-count local))
          (dotimes (i (local-manifold-point-count local))
            (let ((mp (if (= i 0) mp1 mp2))
                  (lp (if (= i 0) (local-manifold-point1 local) (local-manifold-point2 local))))
              (vlet* (((anchor-a v2) (rot-rotate qa (local-manifold-point-point lp))))
                ;; Convert anchors to be relative to the center of mass. Pre-solve sees these anchors.
                (setf (manifold-point-anchor-a mp) (v2- anchor-a center-offset-a)
                      (manifold-point-anchor-b mp) (v2- (v2+ anchor-a origin-delta) center-offset-b)
                      (manifold-point-separation mp) (local-manifold-point-separation lp)
                      (manifold-point-id mp) (local-manifold-point-id lp)))))))
      ;; Keep these updated in case the values on the shapes are modified.
      ;; (A user material id above most-positive-fixnum is boxed for the callback.)
      (locally (declare (sb-ext:muffle-conditions sb-ext:compiler-note))
      (setf (contact-sim-friction contact-sim)
            (let ((callback (world-friction-callback world)))
              (if (null callback)
                  (mix-friction (surface-material-friction material-a) (surface-material-friction material-b))
                  (the single-float
                       (funcall (the function callback)
                                (surface-material-friction material-a)
                                (surface-material-user-material-id material-a)
                                (surface-material-friction material-b)
                                (surface-material-user-material-id material-b))))))
      (setf (contact-sim-restitution contact-sim)
            (let ((callback (world-restitution-callback world)))
              (if (null callback)
                  (mix-restitution (surface-material-restitution material-a)
                                   (surface-material-restitution material-b))
                  (the single-float
                       (funcall (the function callback)
                                (surface-material-restitution material-a)
                                (surface-material-user-material-id material-a)
                                (surface-material-restitution material-b)
                                (surface-material-user-material-id material-b)))))))
      (setf (contact-sim-rolling-resistance contact-sim)
            (if (or (> (surface-material-rolling-resistance material-a) 0f0)
                    (> (surface-material-rolling-resistance material-b) 0f0))
                (let* ((radius-a (get-rolling-radius shape-a))
                       (radius-b (get-rolling-radius shape-b))
                       (max-radius (max-float radius-a radius-b)))
                  (f* (max-float (surface-material-rolling-resistance material-a)
                                 (surface-material-rolling-resistance material-b))
                      max-radius))
                0f0))
      (setf (contact-sim-tangent-speed contact-sim)
            (f+ (surface-material-tangent-speed material-a) (surface-material-tangent-speed material-b)))
      (let* ((point-count (manifold-point-count manifold))
             (touching (> point-count 0))
             (pre-solve (world-pre-solve-fcn world)))
        (declare (type i32 point-count))
        (when (and touching pre-solve
                   (/= 0 (logand (contact-sim-sim-flags contact-sim) +sim-enable-pre-solve-events+)))
          (let ((world-id (world-world-id world)))
            (declare (sb-ext:muffle-conditions sb-ext:compiler-note)) ; a shape id is a fixnum in practice
            ;; This call assumes thread safety.
            (funcall (the function pre-solve)
                     (make-shape-id (1+ (shape-id shape-a)) world-id (shape-generation shape-a))
                     (make-shape-id (1+ (shape-id shape-b)) world-id (shape-generation shape-b))
                     manifold))
          ;; Keep these current.
          (setf point-count (manifold-point-count manifold)
                touching (> point-count 0))
          ;; Mark recycling dirty.
          (unless touching
            (setf (contact-sim-sim-flags contact-sim)
                  (logandc2 (contact-sim-sim-flags contact-sim) +sim-relative-transform-valid+))))
        (setf (contact-sim-sim-flags contact-sim)
              (if (and touching (or (shape-enable-hit-events shape-a) (shape-enable-hit-events shape-b)))
                  (logior (contact-sim-sim-flags contact-sim) +sim-enable-hit-event+)
                  (logandc2 (contact-sim-sim-flags contact-sim) +sim-enable-hit-event+)))
        (when (> point-count 0)
          (setf (manifold-rolling-impulse manifold) old-rolling-impulse)
          ;; Match old contact ids to new contact ids and copy the
          ;; stored impulses to warm start the solver.
          (dotimes (i point-count)
            (let ((mp (if (= i 0) mp1 mp2)))
              (setf (manifold-point-normal-impulse mp) 0f0
                    (manifold-point-tangent-impulse mp) 0f0
                    (manifold-point-total-normal-impulse mp) 0f0
                    (manifold-point-normal-velocity mp) 0f0
                    (manifold-point-persisted mp) nil)
              (let ((id2 (manifold-point-id mp)))
                (dotimes (j old-point-count)
                  (when (= (if (= j 0) old-id1 old-id2) id2)
                    (setf (manifold-point-normal-impulse mp)
                          (if (= j 0) old-normal-impulse1 old-normal-impulse2)
                          (manifold-point-tangent-impulse mp)
                          (if (= j 0) old-tangent-impulse1 old-tangent-impulse2)
                          (manifold-point-persisted mp) t)
                    (return)))))))
        (setf (contact-sim-sim-flags contact-sim)
              (if touching
                  (logior (contact-sim-sim-flags contact-sim) +sim-touching-flag+)
                  (logandc2 (contact-sim-sim-flags contact-sim) +sim-touching-flag+)))
        touching))))
