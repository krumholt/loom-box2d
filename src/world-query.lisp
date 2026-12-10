;;;; world-query.lisp -- the world queries of physics_world.c: overlaps, ray and
;;;; shape casts, the character mover queries and explosions
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; Precision. Query origins are world positions (b2Pos, double). As in box2d's
;;;; BOX2D_DOUBLE_PRECISION build, the broad-phase trees are single-float, so
;;;; each query lifts its origin-relative box to a conservative float box
;;;; (b2OffsetAABB: round down / round up), and each shape test runs in the
;;;; single-float frame of the query origin (b2ToRelativeTransform). Results
;;;; are lifted back to world positions with b2OffsetPos.
;;;;
;;;; Order. The three trees are visited static, kinematic, dynamic, as in C.
;;;; Casts carry the clipped fraction from one tree to the next and stop when a
;;;; callback returned 0.
;;;;
;;;; Callbacks are functions (no void* context). Tree callbacks are DYNAMIC-
;;;; EXTENT closures and all scratch inputs and outputs are stack-allocated, so
;;;; a query allocates nothing apart from what the user callback does.
;;;; Sensor shapes are not special here: box2d's queries test every shape in
;;;; the trees that passes b2ShouldQueryCollide, and so does the port.
;;;;
;;;; Not ported: recording (b2RecQuery*).

(in-package #:loom-box2d)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(world-overlap-aabb world-overlap-shape world-cast-ray world-cast-ray-closest
            world-cast-shape world-cast-mover world-collide-mover world-explode)))

(declaim #.*optimize-default*)

;;; ------------------------------------------------------------ helpers

;; COORDINATOR: b2OffsetAABB (aabb.h, static inline) is not ported elsewhere
;; (no aabb.lisp; geometry.lisp holds aabb.c). Private macro here.
(defmacro %world-query-offset-aabb (box origin)
  "b2OffsetAABB: the single-float BOX (an aabb form) relative to the world
position ORIGIN (a v2 form of doubles), lifted to a conservative world float
box: lower bounds rounded down, upper bounds rounded up. Four values."
  (let ((lx (gensym "LX")) (ly (gensym "LY")) (ux (gensym "UX")) (uy (gensym "UY"))
        (ox (gensym "OX")) (oy (gensym "OY")))
    `(multiple-value-bind (,lx ,ly ,ux ,uy) ,box
       (multiple-value-bind (,ox ,oy) ,origin
         (declare (type double-float ,ox ,oy) (type single-float ,lx ,ly ,ux ,uy))
         (values (round-down-float (+ ,ox (coerce ,lx 'double-float)))
                 (round-down-float (+ ,oy (coerce ,ly 'double-float)))
                 (round-up-float (+ ,ox (coerce ,ux 'double-float)))
                 (round-up-float (+ ,oy (coerce ,uy 'double-float))))))))

(defmacro %world-query-shape-public-id (world shape-id shape)
  "(b2ShapeId){ shapeId + 1, world->worldId, shape->generation }"
  `(make-shape-id (1+ ,shape-id) (world-world-id ,world) (shape-generation ,shape)))

(defmacro %world-query-relative-transform (world shape origin)
  "b2ToRelativeTransform( b2GetBodyTransformQuick( world, body ), origin ) for
the body of SHAPE: four single-float values."
  `(wxf-to-relative (get-body-transform-quick
                     ,world (body-array-ref (world-bodies ,world) (shape-body-id ,shape)))
                    ,origin))

(defmacro %world-query-stats-loop ((world i tree) &body body)
  "Run BODY for each body type I (static, kinematic, dynamic) with TREE bound
to the broad-phase tree of that type."
  `(dotimes (,i +body-type-count+)
     (let ((,tree (broad-phase-tree (world-broad-phase ,world) ,i)))
       ,@body)))

(defmacro %world-query-cast-result (fcn)
  "The single-float a user cast callback returned."
  `(let ((value ,fcn))
     (if (typep value 'single-float) value (coerce value 'single-float))))

;;; ------------------------------------------------------------ overlap AABB

(defvfun world-overlap-aabb (world-id (origin v2 double-float) (aabb aabb single-float)
                                      filter fcn)
  "b2World_OverlapAABB: call FCN for every shape whose fat AABB *potentially*
overlaps AABB, given relative to the world position ORIGIN, and that passes the
QUERY-FILTER FILTER.
FCN: (lambda (shape-id)) -> generalized boolean; false stops the query.
Returns b2TreeStats as two values: node visits and leaf visits."
  (declare (type world-id world-id) (type query-filter filter) (type function fcn))
  (let ((world (get-world-from-id world-id))
        (node-visits 0) (leaf-visits 0))
    (declare (type fixnum node-visits leaf-visits))
    (b2-assert (not (world-locked world)))
    (when (world-locked world)
      (return-from %world-overlap-aabb (values 0 0)))
    (b2-assert (pos-valid-p origin))
    (b2-assert (aabb-valid-p aabb))
    ;; Lift to a world float box with outward rounding so the conservative tree
    ;; test never misses
    (vlet* (((world-box aabb) (%world-query-offset-aabb aabb origin)))
      (flet ((tree-query-callback (proxy-id user-data)
               ;; TreeQueryCallback
               (declare (ignore proxy-id) (type u64 user-data))
               (let* ((shape-id (ldb (byte 32 0) user-data))
                      (shape (shape-array-ref (world-shapes world) shape-id)))
                 (if (not (should-query-collide (shape-filter shape) filter))
                     t
                     (funcall fcn (%world-query-shape-public-id world shape-id shape))))))
        (declare (dynamic-extent #'tree-query-callback))
        (%world-query-stats-loop (world i tree)
          (multiple-value-bind (nodes leaves)
              (dynamic-tree-overlap-aabb tree world-box (query-filter-mask-bits filter)
                                         #'tree-query-callback)
            (incf node-visits nodes)
            (incf leaf-visits leaves)))))
    (values node-visits leaf-visits)))

;;; ------------------------------------------------------------ overlap shape

(defvfun world-overlap-shape (world-id (origin v2 double-float) proxy filter fcn)
  "b2World_OverlapShape: call FCN for every shape that overlaps the
SHAPE-PROXY PROXY, whose points are relative to the world position ORIGIN, and
passes the QUERY-FILTER FILTER. Overlap is GJK distance <= 0.1 linear slop.
FCN: (lambda (shape-id)) -> generalized boolean; false stops the query.
Returns b2TreeStats as two values: node visits and leaf visits."
  (declare (type world-id world-id) (type shape-proxy proxy) (type query-filter filter)
           (type function fcn))
  (let ((world (get-world-from-id world-id))
        (node-visits 0) (leaf-visits 0))
    (declare (type fixnum node-visits leaf-visits))
    (b2-assert (not (world-locked world)))
    (when (world-locked world)
      (return-from %world-overlap-shape (values 0 0)))
    (b2-assert (pos-valid-p origin))
    ;; Relative box lifted to world float with outward rounding, conservative for the tree
    (vlet* (((box aabb) (%world-query-offset-aabb
                         (with-arithmetic (:f32)
                           (make-aabb (shape-proxy-points proxy) (shape-proxy-count proxy)
                                      (shape-proxy-radius proxy)))
                         origin)))
      (let* ((proxy-b (make-shape-proxy))
             (input (make-distance-input :proxy-a proxy :proxy-b proxy-b))
             (cache (make-simplex-cache))
             (output (make-distance-output)))
        (declare (dynamic-extent proxy-b input cache output))
        (setf (distance-input-use-radii input) t)
        (flet ((tree-overlap-callback (proxy-id user-data)
                 ;; TreeOverlapCallback
                 (declare (ignore proxy-id) (type u64 user-data))
                 (let* ((shape-id (ldb (byte 32 0) user-data))
                        (shape (shape-array-ref (world-shapes world) shape-id)))
                   (unless (should-query-collide (shape-filter shape) filter)
                     (return-from tree-overlap-callback t))
                   ;; Re-center on the query origin so the distance test stays in float
                   ;; precision far from the world origin
                   (setf (distance-input-transform input)
                         (%world-query-relative-transform world shape origin))
                   (make-shape-distance-proxy shape proxy-b)
                   (setf (simplex-cache-count cache) 0)
                   (shape-distance input cache output)
                   (let ((tolerance (* 0.1f0 (linear-slop))))
                     (when (> (distance-output-distance output) tolerance)
                       (return-from tree-overlap-callback t)))
                   (funcall fcn (%world-query-shape-public-id world (shape-id shape) shape)))))
          (declare (dynamic-extent #'tree-overlap-callback))
          (%world-query-stats-loop (world i tree)
            (multiple-value-bind (nodes leaves)
                (dynamic-tree-overlap-aabb tree box (query-filter-mask-bits filter)
                                           #'tree-overlap-callback)
              (incf node-visits nodes)
              (incf leaf-visits leaves))))))
    (values node-visits leaf-visits)))

;;; ------------------------------------------------------------ ray casts

(defmacro %world-query-report-hit (fcn world shape-id shape origin output)
  "Call the b2CastResultCallbackFcn FCN for the hit in the CAST-OUTPUT OUTPUT
(origin relative), lifting the point to a world position; returns FCN's
single-float."
  `(multiple-value-bind (px py) (pos-offset ,origin (cast-output-point ,output))
     (multiple-value-bind (nx ny) (cast-output-normal ,output)
       (%world-query-cast-result
        (funcall ,fcn (%world-query-shape-public-id ,world ,shape-id ,shape)
                 px py nx ny (cast-output-fraction ,output))))))

(defmacro %with-world-ray-cast ((world origin filter fcn fraction) &body body)
  "Bind RAY-CAST-CALLBACK (box2d's RayCastCallback with a WorldRayCastContext
of WORLD, FCN, FILTER, ORIGIN; FRACTION is the context's fraction, a variable
the callback updates) around BODY."
  `(let* ((local-input (make-ray-cast-input))
          (local-output (make-cast-output)))
     (declare (dynamic-extent local-input local-output))
     (flet ((ray-cast-callback (input proxy-id user-data)
              ;; RayCastCallback
              (declare (ignore proxy-id) (type ray-cast-input input) (type u64 user-data))
              (let* ((shape-id (ldb (byte 32 0) user-data))
                     (shape (shape-array-ref (world-shapes ,world) shape-id)))
                (unless (should-query-collide (shape-filter shape) ,filter)
                  (return-from ray-cast-callback (ray-cast-input-max-fraction input)))
                (vlet* (((transform xf) (%world-query-relative-transform ,world shape ,origin)))
                  (setf (ray-cast-input-origin local-input) (v2 0f0 0f0)
                        (ray-cast-input-translation local-input) (ray-cast-input-translation input)
                        (ray-cast-input-max-fraction local-input) (ray-cast-input-max-fraction input))
                  (reset-cast-output local-output)
                  (ray-cast-shape local-input shape transform local-output))
                (if (cast-output-hit local-output)
                    (let ((fraction (%world-query-report-hit ,fcn ,world shape-id shape ,origin
                                                             local-output)))
                      ;; The user may return -1 to skip this shape
                      (when (and (<= 0f0 fraction) (<= fraction 1f0))
                        (setf ,fraction fraction))
                      fraction)
                    (ray-cast-input-max-fraction input)))))
       (declare (dynamic-extent #'ray-cast-callback))
       ,@body)))


(defvfun world-cast-ray (world-id (origin v2 double-float) (translation v2 single-float) filter fcn)
  "b2World_CastRay: cast a ray from the world position ORIGIN along
TRANSLATION, calling FCN for every shape it hits that passes the QUERY-FILTER
FILTER (in tree order, not sorted).
FCN: (lambda (shape-id px py nx ny fraction)) -> single-float, where PX PY is
the hit point (world position, doubles), NX NY the surface normal and FRACTION
the hit fraction of TRANSLATION. Return -1 to ignore this shape and continue, 0
to terminate, FRACTION to clip the ray to this hit, 1 to continue unclipped.
Returns b2TreeStats as two values: node visits and leaf visits."
  (declare (type world-id world-id) (type query-filter filter) (type function fcn))
  (let ((world (get-world-from-id world-id))
        (node-visits 0) (leaf-visits 0))
    (declare (type fixnum node-visits leaf-visits))
    (b2-assert (not (world-locked world)))
    (when (world-locked world)
      (return-from %world-cast-ray (values 0 0)))
    (b2-assert (pos-valid-p origin))
    (b2-assert (v2-valid-p translation))
    ;; Tree traversal sees the origin truncated to float, displacing the ray by up
    ;; to one coordinate ULP. Per-shape casts re-difference against the full
    ;; precision origin.
    (let ((input (make-ray-cast-input))
          (world-fraction 1f0))
      (declare (dynamic-extent input) (type single-float world-fraction))
      (setf (ray-cast-input-origin input) (pos-to-v2 origin)
            (ray-cast-input-translation input) translation
            (ray-cast-input-max-fraction input) 1f0)
      (%with-world-ray-cast (world origin filter fcn world-fraction)
        (%world-query-stats-loop (world i tree)
          (multiple-value-bind (nodes leaves)
              (dynamic-tree-cast-ray tree input (query-filter-mask-bits filter) #'ray-cast-callback)
            (incf node-visits nodes)
            (incf leaf-visits leaves))
          (when (= world-fraction 0f0)
            (return))
          (setf (ray-cast-input-max-fraction input) world-fraction))))
    (values node-visits leaf-visits)))

;; Inline (one caller): a full call would box the hit point's doubles.
(declaim (inline ray-cast-closest-fcn))
(defun ray-cast-closest-fcn (result shape-id px py nx ny fraction)
  "b2RayCastClosestFcn (static; RESULT is the context, a RAY-RESULT): record
the hit and clip the ray to it. Ignores initial overlap (fraction 0)."
  (declare (type ray-result result) (type single-float fraction))
  ;; Ignore initial overlap
  (when (= fraction 0f0)
    (return-from ray-cast-closest-fcn -1f0))
  (setf (ray-result-shape-id result) shape-id
        (ray-result-point result) (v2 px py)
        (ray-result-normal result) (v2 nx ny)
        (ray-result-fraction result) fraction
        (ray-result-hit result) t)
  fraction)

(defvfun world-cast-ray-closest (world-id (origin v2 double-float) (translation v2 single-float)
                                          filter result)
  "b2World_CastRayClosest: the closest hit of the ray from the world position
ORIGIN along TRANSLATION among shapes passing the QUERY-FILTER FILTER, ignoring
initial overlap. The b2RayResult is written into the RAY-RESULT RESULT (first
zeroed, as C's { 0 }), which is returned; its node and leaf visits are the tree
stats."
  (declare (type world-id world-id) (type query-filter filter) (type ray-result result))
  (setf (ray-result-shape-id result) 0
        (ray-result-point result) (v2 0d0 0d0)
        (ray-result-normal result) (v2 0f0 0f0)
        (ray-result-fraction result) 0f0
        (ray-result-node-visits result) 0
        (ray-result-leaf-visits result) 0
        (ray-result-hit result) nil)
  (let ((world (get-world-from-id world-id)))
    (b2-assert (not (world-locked world)))
    (when (world-locked world)
      (return-from %world-cast-ray-closest result))
    (b2-assert (pos-valid-p origin))
    (b2-assert (v2-valid-p translation))
    (let ((input (make-ray-cast-input))
          (world-fraction 1f0))
      (declare (dynamic-extent input) (type single-float world-fraction))
      (setf (ray-cast-input-origin input) (pos-to-v2 origin)
            (ray-cast-input-translation input) translation
            (ray-cast-input-max-fraction input) 1f0)
      (flet ((closest (shape-id px py nx ny fraction)
               (ray-cast-closest-fcn result shape-id px py nx ny fraction)))
        (declare (dynamic-extent #'closest))
        (%with-world-ray-cast (world origin filter #'closest world-fraction)
          (%world-query-stats-loop (world i tree)
            (multiple-value-bind (nodes leaves)
                (dynamic-tree-cast-ray tree input (query-filter-mask-bits filter) #'ray-cast-callback)
              (incf (ray-result-node-visits result) nodes)
              (incf (ray-result-leaf-visits result) leaves))
            (when (= world-fraction 0f0)
              (return))
            (setf (ray-cast-input-max-fraction input) world-fraction)))))
    result))

;;; ------------------------------------------------------------ shape cast

(defvfun world-cast-shape (world-id (origin v2 double-float) proxy (translation v2 single-float)
                                    filter fcn)
  "b2World_CastShape: sweep the SHAPE-PROXY PROXY (points relative to the
world position ORIGIN) along TRANSLATION, calling FCN for every shape it hits
that passes the QUERY-FILTER FILTER.
FCN: (lambda (shape-id px py nx ny fraction)) -> single-float, as for
WORLD-CAST-RAY: -1 ignore, 0 terminate, FRACTION clip, 1 continue.
Returns b2TreeStats as two values: node visits and leaf visits."
  (declare (type world-id world-id) (type shape-proxy proxy) (type query-filter filter)
           (type function fcn))
  (let ((world (get-world-from-id world-id))
        (node-visits 0) (leaf-visits 0))
    (declare (type fixnum node-visits leaf-visits))
    (b2-assert (not (world-locked world)))
    (when (world-locked world)
      (return-from %world-cast-shape (values 0 0)))
    (b2-assert (pos-valid-p origin))
    (b2-assert (v2-valid-p translation))
    (let* ((context-proxy (make-shape-proxy))
           ;; worldContext.input: the origin relative input
           (local-input (make-shape-cast-input :proxy context-proxy))
           (output (make-cast-output))
           (tree-input (make-box-cast-input))
           (world-fraction 1f0))
      (declare (dynamic-extent context-proxy local-input output tree-input)
               (type single-float world-fraction))
      (replace (shape-proxy-points context-proxy) (shape-proxy-points proxy))
      (setf (shape-proxy-count context-proxy) (shape-proxy-count proxy)
            (shape-proxy-radius context-proxy) (shape-proxy-radius proxy)
            (shape-cast-input-translation local-input) translation
            (shape-cast-input-can-encroach local-input) nil)
      ;; Create a conservative world space box from the proxy and origin.
      (setf (box-cast-input-box tree-input)
            (%world-query-offset-aabb
             (with-arithmetic (:f32)
               (make-aabb (shape-proxy-points proxy) (shape-proxy-count proxy)
                          (shape-proxy-radius proxy)))
             origin)
            (box-cast-input-translation tree-input) translation
            (box-cast-input-max-fraction tree-input) 1f0)
      (flet ((shape-cast-callback (input proxy-id user-data)
               ;; ShapeCastCallback
               (declare (ignore proxy-id) (type box-cast-input input) (type u64 user-data))
               (let* ((shape-id (ldb (byte 32 0) user-data))
                      (shape (shape-array-ref (world-shapes world) shape-id)))
                 (unless (should-query-collide (shape-filter shape) filter)
                   (return-from shape-cast-callback (box-cast-input-max-fraction input)))
                 ;; Rebuild from the origin relative input, taking only the advancing
                 ;; fraction from the tree.
                 (setf (shape-cast-input-max-fraction local-input) (box-cast-input-max-fraction input))
                 (vlet* (((local-transform xf) (%world-query-relative-transform world shape origin)))
                   (shape-cast-shape local-input shape local-transform output))
                 (if (cast-output-hit output)
                     (let ((fraction (%world-query-report-hit fcn world shape-id shape origin
                                                              output)))
                       ;; The user may return -1 to skip this shape
                       (when (and (<= 0f0 fraction) (<= fraction 1f0))
                         (setf world-fraction fraction))
                       fraction)
                     (box-cast-input-max-fraction input)))))
        (declare (dynamic-extent #'shape-cast-callback))
        (%world-query-stats-loop (world i tree)
          (multiple-value-bind (nodes leaves)
              (dynamic-tree-cast-box tree tree-input (query-filter-mask-bits filter)
                                     #'shape-cast-callback)
            (incf node-visits nodes)
            (incf leaf-visits leaves))
          (when (= world-fraction 0f0)
            (return))
          (setf (box-cast-input-max-fraction tree-input) world-fraction))))
    (values node-visits leaf-visits)))

;;; ------------------------------------------------------------ mover

(defvfun world-cast-mover (world-id (origin v2 double-float) mover (translation v2 single-float)
                                    filter)
  "b2World_CastMover: sweep the mover CAPSULE MOVER (relative to the world
position ORIGIN) along TRANSLATION against the shapes passing the QUERY-FILTER
FILTER. Shapes the mover already overlaps (fraction 0) are ignored. Returns the
fraction of TRANSLATION the mover can travel (1 when nothing is hit, or when
the world is locked)."
  (declare (type world-id world-id) (type capsule mover) (type query-filter filter))
  (b2-assert (pos-valid-p origin))
  (b2-assert (v2-valid-p translation))
  (b2-assert (> (capsule-radius mover) (* 2f0 (linear-slop))))
  (let ((world (get-world-from-id world-id)))
    (b2-assert (not (world-locked world)))
    (when (world-locked world)
      (return-from %world-cast-mover 1f0))
    (let* ((context-proxy (make-shape-proxy))
           (local-input (make-shape-cast-input :proxy context-proxy))
           (output (make-cast-output))
           (tree-input (make-box-cast-input))
           (world-fraction 1f0))
      (declare (dynamic-extent context-proxy local-input output tree-input)
               (type single-float world-fraction))
      (let ((points (shape-proxy-points context-proxy)))
        (setf (v2-aref points 0) (capsule-center1 mover)
              (v2-aref points 1) (capsule-center2 mover)
              (shape-proxy-count context-proxy) 2
              (shape-proxy-radius context-proxy) (capsule-radius mover)
              (shape-cast-input-translation local-input) translation
              (shape-cast-input-max-fraction local-input) 1f0
              (shape-cast-input-can-encroach local-input) t)
        ;; Bound the capsule in origin relative space then lift to a conservative
        ;; world float box
        (setf (box-cast-input-box tree-input)
              (%world-query-offset-aabb
               (with-arithmetic (:f32) (make-aabb points 2 (capsule-radius mover)))
               origin)
              (box-cast-input-translation tree-input) translation
              (box-cast-input-max-fraction tree-input) 1f0))
      (flet ((mover-cast-callback (input proxy-id user-data)
               ;; MoverCastCallback
               (declare (ignore proxy-id) (type box-cast-input input) (type u64 user-data))
               (let* ((shape-id (ldb (byte 32 0) user-data))
                      (shape (shape-array-ref (world-shapes world) shape-id)))
                 (unless (should-query-collide (shape-filter shape) filter)
                   (return-from mover-cast-callback world-fraction))
                 ;; Rebuild from the origin relative input, taking only the advancing
                 ;; fraction from the tree
                 (setf (shape-cast-input-max-fraction local-input) (box-cast-input-max-fraction input))
                 (vlet* (((transform xf) (%world-query-relative-transform world shape origin)))
                   (shape-cast-shape local-input shape transform output))
                 (when (= (cast-output-fraction output) 0f0)
                   ;; Ignore overlapping shapes
                   (return-from mover-cast-callback world-fraction))
                 (setf world-fraction (cast-output-fraction output))
                 (cast-output-fraction output))))
        (declare (dynamic-extent #'mover-cast-callback))
        (%world-query-stats-loop (world i tree)
          (dynamic-tree-cast-box tree tree-input (query-filter-mask-bits filter) #'mover-cast-callback)
          (when (= world-fraction 0f0)
            (return))
          (setf (box-cast-input-max-fraction tree-input) world-fraction)))
      world-fraction)))

(defvfun world-collide-mover (world-id (origin v2 double-float) mover filter fcn)
  "b2World_CollideMover: collide the mover CAPSULE MOVER (relative to the world
position ORIGIN) with the shapes passing the QUERY-FILTER FILTER, calling FCN
with each collision plane whose normal is a unit vector.
FCN: (lambda (shape-id plane-result)) -> generalized boolean; false stops the
query. PLANE-RESULT is a PLANE-RESULT (plane and point relative to ORIGIN, as
the mover) that is stack-allocated and reused: it is only valid during the
call; copy it (COPY-PLANE-RESULT-INTO) to keep it. Returns NIL."
  (declare (type world-id world-id) (type capsule mover) (type query-filter filter)
           (type function fcn))
  (let ((world (get-world-from-id world-id)))
    (b2-assert (not (world-locked world)))
    (when (world-locked world)
      (return-from %world-collide-mover nil))
    (b2-assert (pos-valid-p origin))
    ;; Relative box lifted to world float with outward rounding, conservative for the tree
    (vlet* (((box aabb)
             (%world-query-offset-aabb
              (with-arithmetic (:f32)
                (vlet* (((r v2) (v2 (capsule-radius mover) (capsule-radius mover))))
                  (aabb-from-bounds
                   (v2- (v2-min (capsule-center1 mover) (capsule-center2 mover)) r)
                   (v2+ (v2-max (capsule-center1 mover) (capsule-center2 mover)) r))))
              origin)))
      (let ((result (make-plane-result)))
        (declare (dynamic-extent result))
        (flet ((tree-collide-callback (proxy-id user-data)
                 ;; TreeCollideCallback
                 (declare (ignore proxy-id) (type u64 user-data))
                 (let* ((shape-id (ldb (byte 32 0) user-data))
                        (shape (shape-array-ref (world-shapes world) shape-id)))
                   (unless (should-query-collide (shape-filter shape) filter)
                     (return-from tree-collide-callback t))
                   ;; Re-center on the query origin, the mover and the resulting planes
                   ;; are origin relative
                   (vlet* (((transform xf) (%world-query-relative-transform world shape origin)))
                     (set-plane-result result (collide-mover* mover shape transform)))
                   ;; todo handle deep overlap
                   (if (and (plane-result-hit result)
                            (with-arithmetic (:f32)
                              (v2-normalized-p (plane-normal (plane-result-plane result)))))
                       (funcall fcn (%world-query-shape-public-id world (shape-id shape) shape) result)
                       t))))
          (declare (dynamic-extent #'tree-collide-callback))
          (%world-query-stats-loop (world i tree)
            (dynamic-tree-overlap-aabb tree box (query-filter-mask-bits filter)
                                       #'tree-collide-callback)))))
    nil))

;;; ------------------------------------------------------------ explosion

;; Inline (one caller): a full call would box the explosion position's doubles.
(declaim (inline %world-query-explosion-callback))
(defun %world-query-explosion-callback (world px py radius falloff impulse-per-length shape-id)
  "ExplosionCallback (static): apply the explosion at world position PX PY to
the body of SHAPE-ID. Always continues (returns T)."
  (declare (type world world) (type double-float px py)
           (type single-float radius falloff impulse-per-length) (type i32 shape-id))
  (let* ((shape (shape-array-ref (world-shapes world) shape-id))
         (body (body-array-ref (world-bodies world) (shape-body-id shape))))
    (b2-assert (= (body-type body) +dynamic-body+))
    (vlet* (((xf xf) (get-body-transform-quick world body))
            ;; Re-center the explosion into the shape local frame so distance and
            ;; direction stay precise far from the origin.
            ((local-position v2) (wxf-inv-point xf (v2 px py))))
      (let* ((proxy-a (make-shape-proxy))
             (proxy-b (make-shape-proxy))
             (input (make-distance-input :proxy-a proxy-a :proxy-b proxy-b))
             (cache (make-simplex-cache))
             (output (make-distance-output)))
        (declare (dynamic-extent proxy-a proxy-b input cache output))
        (make-shape-distance-proxy shape proxy-a)
        ;; b2MakeProxy( &localPosition, 1, 0.0f )
        (setf (v2-aref (shape-proxy-points proxy-b) 0) local-position
              (shape-proxy-count proxy-b) 1
              (shape-proxy-radius proxy-b) 0f0
              (distance-input-transform input) (xf 0f0 0f0 1f0 0f0)
              (distance-input-use-radii input) t)
        (shape-distance input cache output)
        (let ((distance (distance-output-distance output)))
          (when (> distance (+ radius falloff))
            (return-from %world-query-explosion-callback t))
          (wake-body world body)
          (when (/= (body-set-index body) +awake-set+)
            (return-from %world-query-explosion-callback t))
          (with-arithmetic (:f32)
            (vlet* (((closest-point v2) (if (= distance 0f0)
                                            (get-shape-centroid shape)
                                            (distance-output-point-a output)))
                    ((direction v2) (v2- closest-point local-position)))
              (if (> (v2-length-squared direction)
                     (* (* 100f0 1.1920929f-7) 1.1920929f-7))
                  (setf direction (v2-normalize direction))
                  (setf direction (v2 1f0 0f0)))
              (vlet* (((local-line v2) (v2-left-perp direction))
                      (perimeter (get-shape-projected-perimeter shape local-line))
                      (scale 1f0))
                (when (and (> distance radius) (> falloff 0f0))
                  (setf scale (clamp (/ (- (+ radius falloff) distance) falloff) 0f0 1f0)))
                (vlet* ((magnitude (* (* impulse-per-length perimeter) scale))
                        ((q rot) (xf-q xf))
                        ((impulse v2) (v2-scale magnitude (rot-rotate q direction)))
                        (local-index (body-local-index body))
                        (awake-set (solver-set-array-ref (world-solver-sets world) +awake-set+))
                        (states (body-state-array-data (solver-set-body-states awake-set)))
                        (body-sim (body-sim-array-ref (solver-set-body-sims awake-set) local-index)))
                  (setf (body-state-linear-velocity states local-index)
                        (v2-mul-add (body-state-linear-velocity states local-index)
                                    (body-sim-inv-mass body-sim) impulse))
                  ;; Lever arm from the center of mass to the closest point, rotated to world
                  (vlet* (((r v2) (rot-rotate q (v2- closest-point (body-sim-local-center body-sim)))))
                    (setf (body-state-angular-velocity states local-index)
                          (+ (body-state-angular-velocity states local-index)
                             (* (body-sim-inv-inertia body-sim) (v2-cross r impulse))))))))))))
    t))

(defun world-explode (world-id explosion-def)
  "b2World_Explode: apply a radial impulse to the awake dynamic bodies (waking
sleeping ones) whose shapes lie within RADIUS + FALLOFF of the EXPLOSION-DEF's
position (a world position) and match its mask bits. The impulse is
IMPULSE-PER-LENGTH times the shape's projected perimeter, scaled down linearly
over FALLOFF. Changes velocities only; returns NIL."
  (declare (type world-id world-id) (type explosion-def explosion-def))
  (let ((mask-bits (explosion-def-mask-bits explosion-def))
        (radius (explosion-def-radius explosion-def))
        (falloff (explosion-def-falloff explosion-def))
        (impulse-per-length (explosion-def-impulse-per-length explosion-def)))
    (multiple-value-bind (px py) (explosion-def-position explosion-def)
      (declare (type double-float px py))
      (%with-check-input-block
        (%check-input-return (pos-valid-p (v2 px py)) nil)
        (%check-input-return (and (valid-float-p radius) (>= radius 0f0)) nil)
        (%check-input-return (and (valid-float-p falloff) (>= falloff 0f0)) nil)
        (%check-input-return (valid-float-p impulse-per-length) nil)
        (let ((world (get-world-from-id world-id)))
          (b2-assert (not (world-locked world)))
          (when (world-locked world)
            (return-from world-explode nil))
          ;; The broad-phase tree is float, so translate a local query box out to
          ;; world with outward rounding.
          (let ((extent (+ radius falloff)))
            (vlet* (((box aabb) (%world-query-offset-aabb (aabb (- extent) (- extent) extent extent)
                                                          (v2 px py))))
              (flet ((explosion-callback (proxy-id user-data)
                       (declare (ignore proxy-id) (type u64 user-data))
                       ;; The position is read again from the def rather than closed
                       ;; over: a closure would box the two doubles.
                       (multiple-value-bind (px py) (explosion-def-position explosion-def)
                         (declare (type double-float px py))
                         (%world-query-explosion-callback world px py radius falloff
                                                          impulse-per-length
                                                          (ldb (byte 32 0) user-data)))))
                (declare (dynamic-extent #'explosion-callback))
                (dynamic-tree-overlap-aabb (broad-phase-tree (world-broad-phase world) +dynamic-body+)
                                           box mask-bits #'explosion-callback)))))))
    nil))
