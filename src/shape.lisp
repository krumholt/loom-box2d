;;;; shape.lisp -- shapes and chains: creation, destruction, queries, the
;;;; b2Shape_* and b2Chain_* API (shape.c, shape.h inlines, and
;;;; b2ComputeFatShapeAABB of geometry.c)
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; Conventions of this file (PORTING.md contract rule 4):
;;;;  - b2MassData (4 scalars), b2ShapeExtent, b2AABB, b2Vec2/b2Pos, b2PlaneResult
;;;;    (6 scalars), b2Filter (3), b2Circle (3), b2Capsule (5), b2Segment (4) and
;;;;    b2SurfaceMaterial (6) results come back as multiple values in C field order.
;;;;  - b2CastOutput, b2WorldCastOutput, b2ShapeProxy, b2Polygon and b2ChainSegment
;;;;    results are written into a destination passed as the last argument
;;;;    (optional, fresh by default, for the two public getters).
;;;;  - Struct parameters passed by value that are not loom-math composites
;;;;    (b2Filter in b2Shape_SetFilter) are objects; they are copied, never stored.
;;;;  - API functions that fill caller arrays (b2Shape_GetContactData,
;;;;    b2Shape_GetSensorData, b2Chain_GetSegments) keep the C form: the caller
;;;;    passes a vector and a capacity, the function returns the count written.
;;;;    The contact data vector holds CONTACT-DATA objects that are filled in
;;;;    place; the id vectors receive integer ids.
;;;;
;;;; Name clashes (the * rule): b2Shape_Enable{Sensor,Contact,PreSolve,Hit}Events
;;;; would be the slot accessors SHAPE-ENABLE-*-EVENTS, so they are
;;;; SHAPE-ENABLE-*-EVENTS*. b2CollideMover would be COLLIDE-MOVER, a helper of
;;;; geometry.lisp, so it is COLLIDE-MOVER*.
;;;;
;;;; Testable cores of world-level functions: the float math of b2Shape_ApplyWind,
;;;; b2Shape_ApplyBuoyancy, b2Shape_GetClosestPoint, b2Shape_CastRay and
;;;; b2Shape_TestPoint is in helpers (SHAPE-WIND-FORCE, SHAPE-SUBMERGED-MASS,
;;;; BUOYANCY-FORCE, SHAPE-CLOSEST-POINT, SHAPE-CAST-RAY-AT, SHAPE-TEST-POINT-AT)
;;;; that take the body data as arguments; the API functions look the data up and
;;;; call them. The arithmetic is box2d's, in the same order.
;;;;
;;;; Sensors: the sensor array reuses the arrays of removed sensors (see
;;;; DATA-MODEL.md 4.15), so creation clears them and destruction clears them
;;;; instead of freeing.

(in-package #:loom-box2d)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(;; shape.h
            create-shape-proxy %create-shape-proxy destroy-shape-proxy free-chain-data
            compute-shape-mass compute-shape-extent %compute-shape-extent
            compute-shape-aabb %compute-shape-aabb
            compute-fat-shape-aabb %compute-fat-shape-aabb
            get-shape-centroid get-shape-perimeter
            get-shape-projected-perimeter %get-shape-projected-perimeter
            make-shape-distance-proxy ray-cast-shape %ray-cast-shape
            shape-cast-shape %shape-cast-shape collide-mover* %collide-mover*
            ;; creation and destruction
            create-circle-shape create-capsule-shape create-polygon-shape
            create-segment-shape create-chain-segment-shape destroy-shape
            create-chain destroy-chain
            ;; b2Chain_*
            chain-get-world chain-get-segment-count chain-get-segments
            chain-set-surface-material chain-set-all-surface-materials
            chain-get-surface-material
            ;; b2Shape_*
            shape-get-body shape-get-world shape-set-user-data shape-get-user-data
            shape-is-sensor shape-test-point %shape-test-point
            shape-cast-ray %shape-cast-ray
            shape-set-density shape-get-density shape-set-friction shape-get-friction
            shape-set-restitution shape-get-restitution shape-set-user-material
            shape-get-user-material shape-get-surface-material shape-set-surface-material
            shape-get-filter shape-set-filter
            shape-enable-sensor-events* shape-are-sensor-events-enabled
            shape-enable-contact-events* shape-are-contact-events-enabled
            shape-enable-pre-solve-events* shape-are-pre-solve-events-enabled
            shape-enable-hit-events* shape-are-hit-events-enabled
            shape-get-type shape-get-circle shape-get-segment shape-get-chain-segment
            shape-get-capsule shape-get-polygon
            shape-set-circle shape-set-capsule shape-set-segment shape-set-polygon
            shape-set-chain-segment shape-get-parent-chain
            shape-get-contact-capacity shape-get-contact-data
            shape-get-sensor-capacity shape-get-sensor-data
            shape-get-bounds shape-compute-mass-data
            shape-get-closest-point %shape-get-closest-point
            shape-apply-wind %shape-apply-wind
            shape-apply-buoyancy %shape-apply-buoyancy)))

(declaim #.*optimize-default*)

;;; ------------------------------------------------------------------ helpers

;; COORDINATOR: B2_CHECK_INPUT / B2_CHECK_INPUT_RETURN belong in core.lisp
;; (core.h). Local versions until they exist there.
(defmacro %with-check-input-block (&body body)
  "The block %CHECK-INPUT-RETURN returns from."
  `(block %check-input-block ,@body))

(defmacro %check-input-return (condition result)
  "B2_CHECK_INPUT_RETURN (and B2_CHECK_INPUT with RESULT nil): if CONDITION is
false, assert (debug builds) and return RESULT from the enclosing
%WITH-CHECK-INPUT-BLOCK."
  `(unless ,condition
     (b2-assert nil)
     (return-from %check-input-block ,result)))

(defmacro %shape-validate-solver-sets (world)
  "b2ValidateSolverSets, compiled in only with :loom-box2d-debug."
  #+loom-box2d-debug `(validate-solver-sets ,world)
  #-loom-box2d-debug (declare (ignore world))
  #-loom-box2d-debug nil)

(defmacro with-chain-segment-as-segment ((segment chain-segment) &body body)
  "Bind SEGMENT to a stack-allocated SEGMENT holding the points of the
CHAIN-SEGMENT (C's &shape->chainSegment.segment)."
  (let ((cs (gensym "CS")))
    `(let ((,cs ,chain-segment)
           (,segment (make-segment)))
       (declare (dynamic-extent ,segment) (type chain-segment ,cs))
       (setf (segment-point1 ,segment) (chain-segment-point1 ,cs)
             (segment-point2 ,segment) (chain-segment-point2 ,cs))
       ,@body)))

(declaim (inline next-generation))
(defun next-generation (generation)
  "generation += 1 on a uint16_t."
  (declare (type u16 generation))
  (ldb (byte 16 0) (1+ generation)))

(defun get-shape (world shape-id)
  "b2GetShape (static): the shape of the public SHAPE-ID."
  (declare (type world world) (type shape-id shape-id))
  (let* ((id (1- (shape-id-index1 shape-id)))
         (shape (shape-array-ref (world-shapes world) id)))
    (b2-assert (and (= (shape-id shape) id)
                    (= (shape-generation shape) (shape-id-generation shape-id))))
    shape))

(defun get-chain-shape (world chain-id)
  "b2GetChainShape (static): the chain of the public CHAIN-ID."
  (declare (type world world) (type chain-id chain-id))
  (let* ((id (1- (chain-id-index1 chain-id)))
         (chain (chain-shape-array-ref (world-chain-shapes world) id)))
    (b2-assert (and (= (chain-shape-id chain) id)
                    (= (chain-shape-generation chain) (chain-id-generation chain-id))))
    chain))

;;; ------------------------------------------------------- shape geometry

(defun compute-shape-margin (shape)
  "b2ComputeShapeMargin (static)"
  (declare (type shape shape))
  (with-arithmetic (:f32)
    (let ((margin 0f0))
      (declare (single-float margin))
      (case (shape-type shape)
        (#.+capsule-shape+
         (let ((c (shape-capsule shape)))
           (setf margin (+ (* 0.5f0 (v2-distance (capsule-center2 c) (capsule-center1 c)))
                           (capsule-radius c)))))
        (#.+circle-shape+
         (setf margin (circle-radius (shape-circle shape))))
        (#.+polygon-shape+
         (let* ((poly (shape-polygon shape))
                (vs (polygon-vertices poly))
                (max-extent-sqr 0f0))
           (declare (single-float max-extent-sqr))
           (dotimes (i (polygon-count poly))
             (let ((distance-sqr (v2-distance-squared (v2-aref vs i) (polygon-centroid poly))))
               (setf max-extent-sqr (fmax max-extent-sqr distance-sqr))))
           (setf margin (fsqrt max-extent-sqr))))
        (#.+segment-shape+
         (let ((s (shape-segment shape)))
           (setf margin (* 0.5f0 (v2-distance (segment-point1 s) (segment-point2 s))))))
        (#.+chain-segment-shape+
         (let ((s (shape-chain-segment shape)))
           (setf margin (* 0.5f0 (v2-distance (chain-segment-point1 s) (chain-segment-point2 s))))))
        (t
         (b2-validate nil)
         (return-from compute-shape-margin (max-aabb-margin))))
      (fmin (max-aabb-margin) (* (aabb-margin-fraction) margin)))))

;; MAYBE-INLINE: the per-step callers (finalize bodies, continuous) declare these
;; INLINE, since a full call boxes the two doubles of XF.
(declaim (sb-ext:maybe-inline %compute-fat-shape-aabb %compute-shape-aabb))

(defvfun compute-fat-shape-aabb (shape (xf xf) extra)
  "b2ComputeFatShapeAABB (geometry.c): the conservative world AABB (four values)
of SHAPE under world transform XF, inflated by EXTRA; built in double and
rounded outward."
  (declare (type shape shape) (type single-float extra)
           (type double-float xf.px xf.py) (type single-float xf.c xf.s)
           (inline %compute-circle-fat-aabb %compute-capsule-fat-aabb
                   %compute-polygon-fat-aabb %compute-segment-fat-aabb)
           #.*optimize-hot*)
  (case (shape-type shape)
    (#.+capsule-shape+ (compute-capsule-fat-aabb (shape-capsule shape) xf extra))
    (#.+circle-shape+ (compute-circle-fat-aabb (shape-circle shape) xf extra))
    (#.+polygon-shape+ (compute-polygon-fat-aabb (shape-polygon shape) xf extra))
    (#.+segment-shape+ (compute-segment-fat-aabb (shape-segment shape) xf extra))
    (#.+chain-segment-shape+
     (with-chain-segment-as-segment (segment (shape-chain-segment shape))
       (compute-segment-fat-aabb segment xf extra)))
    (t
     (b2-assert nil)
     (aabb 0f0 0f0 0f0 0f0))))

(defvfun compute-shape-aabb (shape (xf xf))
  "b2ComputeShapeAABB: the world AABB (four values) of SHAPE under world transform XF."
  ;; b2Compute<Shape>AABB is b2Compute<Shape>FatAABB with zero extra (geometry.c):
  ;; called directly so that the inlined fat versions serve both.
  (declare (type shape shape) (type double-float xf.px xf.py) (type single-float xf.c xf.s)
           (inline %compute-circle-fat-aabb %compute-capsule-fat-aabb
                   %compute-polygon-fat-aabb %compute-segment-fat-aabb))
  (case (shape-type shape)
    (#.+capsule-shape+ (compute-capsule-fat-aabb (shape-capsule shape) xf 0f0))
    (#.+circle-shape+ (compute-circle-fat-aabb (shape-circle shape) xf 0f0))
    (#.+polygon-shape+ (compute-polygon-fat-aabb (shape-polygon shape) xf 0f0))
    (#.+segment-shape+ (compute-segment-fat-aabb (shape-segment shape) xf 0f0))
    (#.+chain-segment-shape+
     (with-chain-segment-as-segment (segment (shape-chain-segment shape))
       (compute-segment-fat-aabb segment xf 0f0)))
    (t
     (b2-assert nil)
     (aabb 0f0 0f0 0f0 0f0))))

(defun get-shape-centroid (shape)
  "b2GetShapeCentroid: two values."
  (declare (type shape shape))
  (with-arithmetic (:f32)
    (case (shape-type shape)
      (#.+capsule-shape+
       (let ((c (shape-capsule shape)))
         (v2-lerp (capsule-center1 c) (capsule-center2 c) 0.5f0)))
      (#.+circle-shape+ (circle-center (shape-circle shape)))
      (#.+polygon-shape+ (polygon-centroid (shape-polygon shape)))
      (#.+segment-shape+
       (let ((s (shape-segment shape)))
         (v2-lerp (segment-point1 s) (segment-point2 s) 0.5f0)))
      (#.+chain-segment-shape+
       (let ((s (shape-chain-segment shape)))
         (v2-lerp (chain-segment-point1 s) (chain-segment-point2 s) 0.5f0)))
      (t (v2 0f0 0f0)))))

(defun get-shape-perimeter (shape)
  "b2GetShapePerimeter"
  (declare (type shape shape))
  (with-arithmetic (:f32)
    (let ((two-pi (* 2f0 +b2-pi+)))
      (case (shape-type shape)
        (#.+capsule-shape+
         (let ((c (shape-capsule shape)))
           (+ (* 2f0 (v2-length (v2- (capsule-center1 c) (capsule-center2 c))))
              (* two-pi (capsule-radius c)))))
        (#.+circle-shape+ (* two-pi (circle-radius (shape-circle shape))))
        (#.+polygon-shape+
         (let* ((poly (shape-polygon shape))
                (points (polygon-vertices poly))
                (count (polygon-count poly))
                (perimeter (* two-pi (polygon-radius poly))))
           (declare (single-float perimeter))
           (b2-assert (> count 0))
           (vlet* (((prev v2) (v2-aref points (- count 1))))
             (dotimes (i count)
               (vlet* (((next v2) (v2-aref points i)))
                 (setf perimeter (+ perimeter (v2-length (v2- next prev))))
                 (setf prev next))))
           perimeter))
        (#.+segment-shape+
         (let ((s (shape-segment shape)))
           (* 2f0 (v2-length (v2- (segment-point1 s) (segment-point2 s))))))
        (#.+chain-segment-shape+
         (let ((s (shape-chain-segment shape)))
           (* 2f0 (v2-length (v2- (chain-segment-point1 s) (chain-segment-point2 s))))))
        (t 0f0)))))

(defvfun get-shape-projected-perimeter (shape (line v2 single-float))
  "b2GetShapeProjectedPerimeter: the shape perimeter projected onto an infinite line."
  (declare (type shape shape))
  (with-arithmetic (:f32)
    (case (shape-type shape)
      (#.+capsule-shape+
       (let ((c (shape-capsule shape)))
         (vlet* (((axis v2) (v2- (capsule-center2 c) (capsule-center1 c)))
                 (projected-length (abs-float (v2-dot axis line))))
           (+ projected-length (* 2f0 (capsule-radius c))))))
      (#.+circle-shape+ (* 2f0 (circle-radius (shape-circle shape))))
      (#.+polygon-shape+
       (let* ((poly (shape-polygon shape))
              (points (polygon-vertices poly))
              (count (polygon-count poly)))
         (b2-assert (> count 0))
         (let* ((value (v2-dot (v2-aref points 0) line))
                (lower value)
                (upper value))
           (declare (single-float value lower upper))
           (loop for i from 1 below count
                 do (setf value (v2-dot (v2-aref points i) line)
                          lower (fmin lower value)
                          upper (fmax upper value)))
           (+ (- upper lower) (* 2f0 (polygon-radius poly))))))
      (#.+segment-shape+
       (let* ((s (shape-segment shape))
              (value1 (v2-dot (segment-point1 s) line))
              (value2 (v2-dot (segment-point2 s) line)))
         (abs-float (- value2 value1))))
      (#.+chain-segment-shape+
       (let* ((s (shape-chain-segment shape))
              (value1 (v2-dot (chain-segment-point1 s) line))
              (value2 (v2-dot (chain-segment-point2 s) line)))
         (abs-float (- value2 value1))))
      (t 0f0))))

(defun compute-shape-mass (shape)
  "b2ComputeShapeMass: the b2MassData as four values: mass, center x y,
rotational inertia. Zero for segments and chain segments."
  (declare (type shape shape))
  (let ((md (make-mass-data)))
    (declare (dynamic-extent md))
    (case (shape-type shape)
      (#.+capsule-shape+ (compute-capsule-mass (shape-capsule shape) (shape-density shape) md))
      (#.+circle-shape+ (compute-circle-mass (shape-circle shape) (shape-density shape) md))
      (#.+polygon-shape+ (compute-polygon-mass (shape-polygon shape) (shape-density shape) md))
      (t (return-from compute-shape-mass (values 0f0 0f0 0f0 0f0))))
    (multiple-value-call #'values
      (mass-data-mass md) (mass-data-center md) (mass-data-rotational-inertia md))))

(defvfun compute-shape-extent (shape (local-center v2 single-float))
  "b2ComputeShapeExtent: the b2ShapeExtent as two values, min extent and max extent."
  (declare (type shape shape))
  (with-arithmetic (:f32)
    (case (shape-type shape)
      (#.+capsule-shape+
       (let* ((c (shape-capsule shape))
              (radius (capsule-radius c)))
         (vlet* (((c1 v2) (v2- (capsule-center1 c) local-center))
                 ((c2 v2) (v2- (capsule-center2 c) local-center)))
           (values radius
                   (+ (fsqrt (fmax (v2-length-squared c1) (v2-length-squared c2))) radius)))))
      (#.+circle-shape+
       (let* ((c (shape-circle shape))
              (radius (circle-radius c)))
         (values radius (+ (v2-length (v2- (circle-center c) local-center)) radius))))
      (#.+polygon-shape+
       (let* ((poly (shape-polygon shape))
              (vs (polygon-vertices poly))
              (ns (polygon-normals poly))
              (min-extent (huge))
              (max-extent-sqr 0f0))
         (declare (single-float min-extent max-extent-sqr))
         (dotimes (i (polygon-count poly))
           (vlet* (((v v2) (v2-aref vs i))
                   (plane-offset (v2-dot (v2-aref ns i) (v2- v (polygon-centroid poly))))
                   (distance-sqr (v2-length-squared (v2- v local-center))))
             (setf min-extent (fmin min-extent plane-offset)
                   max-extent-sqr (fmax max-extent-sqr distance-sqr))))
         (values (+ min-extent (polygon-radius poly))
                 (+ (fsqrt max-extent-sqr) (polygon-radius poly)))))
      (#.+segment-shape+
       (let ((s (shape-segment shape)))
         (vlet* (((c1 v2) (v2- (segment-point1 s) local-center))
                 ((c2 v2) (v2- (segment-point2 s) local-center)))
           (values 0f0 (fsqrt (fmax (v2-length-squared c1) (v2-length-squared c2)))))))
      (#.+chain-segment-shape+
       (let ((s (shape-chain-segment shape)))
         (vlet* (((c1 v2) (v2- (chain-segment-point1 s) local-center))
                 ((c2 v2) (v2- (chain-segment-point2 s) local-center)))
           (values 0f0 (fsqrt (fmax (v2-length-squared c1) (v2-length-squared c2)))))))
      (t (values 0f0 0f0)))))

(defun make-shape-distance-proxy (shape proxy)
  "b2MakeShapeDistanceProxy: fill and return the SHAPE-PROXY PROXY."
  (declare (type shape shape) (type shape-proxy proxy))
  (let ((points (shape-proxy-points proxy)))
    (macrolet ((two (p1 p2 radius)
                 `(progn (setf (v2-aref points 0) ,p1
                               (v2-aref points 1) ,p2
                               (shape-proxy-count proxy) 2
                               (shape-proxy-radius proxy) ,radius)
                         proxy)))
      (case (shape-type shape)
        (#.+capsule-shape+
         (let ((c (shape-capsule shape)))
           (two (capsule-center1 c) (capsule-center2 c) (capsule-radius c))))
        (#.+circle-shape+
         (let ((c (shape-circle shape)))
           (setf (v2-aref points 0) (circle-center c)
                 (shape-proxy-count proxy) 1
                 (shape-proxy-radius proxy) (circle-radius c))
           proxy))
        (#.+polygon-shape+
         (let ((p (shape-polygon shape)))
           (make-proxy (polygon-vertices p) (polygon-count p) (polygon-radius p) proxy)))
        (#.+segment-shape+
         (let ((s (shape-segment shape)))
           (two (segment-point1 s) (segment-point2 s) 0f0)))
        (#.+chain-segment-shape+
         (let ((s (shape-chain-segment shape)))
           (two (chain-segment-point1 s) (chain-segment-point2 s) 0f0)))
        (t
         (b2-assert nil)
         (fill points 0f0)
         (setf (shape-proxy-count proxy) 0 (shape-proxy-radius proxy) 0f0)
         proxy)))))

;;; ---------------------------------------------------- casts and the mover

(defvfun ray-cast-shape (input shape (transform xf single-float) output)
  "b2RayCastShape: cast the RAY-CAST-INPUT INPUT (in the frame of TRANSFORM)
against SHAPE placed at TRANSFORM. The result, in the same frame, is written
into the CAST-OUTPUT OUTPUT, which is returned."
  (declare (type ray-cast-input input) (type shape shape) (type cast-output output))
  (let ((local-input (make-ray-cast-input)))
    (declare (dynamic-extent local-input))
    (with-arithmetic (:f32)
      (setf (ray-cast-input-origin local-input) (xf-inv-point transform (ray-cast-input-origin input))
            (ray-cast-input-translation local-input)
            (rot-inv-rotate (xf-q transform) (ray-cast-input-translation input))
            (ray-cast-input-max-fraction local-input) (ray-cast-input-max-fraction input)))
    (case (shape-type shape)
      (#.+capsule-shape+ (cast-ray-capsule (shape-capsule shape) local-input output))
      (#.+circle-shape+ (cast-ray-circle (shape-circle shape) local-input output))
      (#.+polygon-shape+ (cast-ray-polygon (shape-polygon shape) local-input output))
      (#.+segment-shape+ (cast-ray-segment (shape-segment shape) local-input nil output))
      (#.+chain-segment-shape+
       (with-chain-segment-as-segment (segment (shape-chain-segment shape))
         (cast-ray-segment segment local-input t output)))
      (t (return-from %ray-cast-shape (reset-cast-output output))))
    ;; The output point stays in the frame of the input transform, a caller
    ;; chosen frame that is typically re-centered near the origin.
    (with-arithmetic (:f32)
      (setf (cast-output-point output) (xf-point transform (cast-output-point output))
            (cast-output-normal output) (rot-rotate (xf-q transform) (cast-output-normal output))))
    output))

(defvfun shape-cast-shape (input shape (transform xf single-float) output)
  "b2ShapeCastShape: cast the SHAPE-CAST-INPUT INPUT (in the frame of
TRANSFORM) against SHAPE placed at TRANSFORM, written into the CAST-OUTPUT
OUTPUT, which is returned."
  (declare (type shape-cast-input input) (type shape shape) (type cast-output output))
  (reset-cast-output output)
  (let ((count (shape-proxy-count (shape-cast-input-proxy input))))
    (when (= count 0)
      (return-from %shape-cast-shape output))
    (let* ((proxy (make-shape-proxy))
           (local-input (make-shape-cast-input :proxy proxy)))
      (declare (dynamic-extent proxy local-input))
      (let ((src (shape-cast-input-proxy input)))
        (replace (shape-proxy-points proxy) (shape-proxy-points src))
        (setf (shape-proxy-count proxy) count
              (shape-proxy-radius proxy) (shape-proxy-radius src))
        (with-arithmetic (:f32)
          (let ((pts (shape-proxy-points proxy))
                (src-pts (shape-proxy-points src)))
            (dotimes (i count)
              (setf (v2-aref pts i) (xf-inv-point transform (v2-aref src-pts i)))))
          (setf (shape-cast-input-translation local-input)
                (rot-inv-rotate (xf-q transform) (shape-cast-input-translation input))))
        (setf (shape-cast-input-max-fraction local-input) (shape-cast-input-max-fraction input)
              (shape-cast-input-can-encroach local-input) (shape-cast-input-can-encroach input))
        (case (shape-type shape)
          (#.+capsule-shape+ (cast-shape-capsule (shape-capsule shape) local-input output))
          (#.+circle-shape+ (cast-shape-circle (shape-circle shape) local-input output))
          (#.+polygon-shape+ (cast-shape-polygon (shape-polygon shape) local-input output))
          (#.+segment-shape+ (cast-shape-segment (shape-segment shape) local-input output))
          (#.+chain-segment-shape+
           ;; Check for back side collision
           (let ((pts (shape-proxy-points proxy))
                 (cs (shape-chain-segment shape)))
             (with-arithmetic (:f32)
               (vlet* (((approximate-centroid v2) (v2-aref pts 0)))
                 (loop for i from 1 below count
                       do (setf approximate-centroid (v2+ approximate-centroid (v2-aref pts i))))
                 (setf approximate-centroid
                       (v2-scale (/ 1f0 (float count 1f0)) approximate-centroid))
                 (vlet* (((edge v2) (v2- (chain-segment-point2 cs) (chain-segment-point1 cs)))
                         ((r v2) (v2- approximate-centroid (chain-segment-point1 cs))))
                   (when (< (v2-cross r edge) 0f0)
                     ;; Shape cast starts behind
                     (return-from %shape-cast-shape output)))))
             (with-chain-segment-as-segment (segment cs)
               (cast-shape-segment segment local-input output))))
          (t (return-from %shape-cast-shape output)))))
    ;; Same frame contract as RAY-CAST-SHAPE
    (with-arithmetic (:f32)
      (setf (cast-output-point output) (xf-point transform (cast-output-point output))
            (cast-output-normal output) (rot-rotate (xf-q transform) (cast-output-normal output))))
    output))

(defvfun collide-mover* (mover shape (transform xf single-float))
  "b2CollideMover (COLLIDE-MOVER is a helper of geometry.lisp): the mover
capsule MOVER (in the frame of TRANSFORM) against SHAPE placed at TRANSFORM. The
b2PlaneResult as six values: plane normal x y, plane offset, point x y, hit.
On a hit the normal is rotated into the frame of TRANSFORM; the point is not."
  (declare (type capsule mover) (type shape shape))
  (let ((local-mover (make-capsule)))
    (declare (dynamic-extent local-mover))
    (with-arithmetic (:f32)
      (setf (capsule-center1 local-mover) (xf-inv-point transform (capsule-center1 mover))
            (capsule-center2 local-mover) (xf-inv-point transform (capsule-center2 mover))
            (capsule-radius local-mover) (capsule-radius mover)))
    (multiple-value-bind (nx ny offset px py hit)
        (case (shape-type shape)
          (#.+capsule-shape+ (collide-mover-and-capsule local-mover (shape-capsule shape)))
          (#.+circle-shape+ (collide-mover-and-circle local-mover (shape-circle shape)))
          (#.+polygon-shape+ (collide-mover-and-polygon local-mover (shape-polygon shape)))
          (#.+segment-shape+ (collide-mover-and-segment local-mover (shape-segment shape)))
          (#.+chain-segment-shape+
           (let ((cs (shape-chain-segment shape)))
             (with-arithmetic (:f32)
               (vlet* (((centroid v2) (v2-lerp (capsule-center1 local-mover)
                                               (capsule-center2 local-mover) 0.5f0))
                       ((edge v2) (v2- (chain-segment-point2 cs) (chain-segment-point1 cs)))
                       ((r v2) (v2- centroid (chain-segment-point1 cs))))
                 ;; Skip backside collision.
                 (when (< (v2-cross r edge) 0f0)
                   (return-from %collide-mover* (values 0f0 0f0 0f0 0f0 0f0 nil)))))
             (with-chain-segment-as-segment (segment cs)
               (collide-mover-and-segment local-mover segment))))
          (t (values 0f0 0f0 0f0 0f0 0f0 nil)))
      (declare (single-float nx ny offset px py))
      (if hit
          (multiple-value-call #'values
            (with-arithmetic (:f32) (rot-rotate (xf-q transform) (v2 nx ny)))
            offset px py hit)
          (values nx ny offset px py hit)))))

;;; ---------------------------------------------------------------- proxies

(defvfun update-shape-aabbs (shape fat-aabbs index (transform xf) proxy-type)
  "b2UpdateShapeAABBs (static): set SHAPE's AABB and its fat AABB, element INDEX
of the AABB-ARRAY FAT-AABBS (C's fatAABB pointer)."
  (declare (type shape shape) (type aabb-array fat-aabbs) (type fixnum index)
           (type double-float transform.px transform.py)
           (type single-float transform.c transform.s) (type body-type proxy-type))
  ;; Compute a bounding box with a speculative margin
  (let ((speculative-distance (speculative-distance))
        (aabb-margin (shape-aabb-margin shape)))
    (vlet* (((box aabb) (compute-fat-shape-aabb shape transform speculative-distance)))
      (setf (shape-aabb shape) box)
      ;; Smaller margin for static bodies. Cannot be zero due to TOI tolerance.
      (let ((margin (if (= proxy-type +static-body+) speculative-distance aabb-margin)))
        (setf (aabb-array-ref fat-aabbs index)
              (aabb (- box.lx margin) (- box.ly margin) (+ box.ux margin) (+ box.uy margin))))))
  nil)

(defvfun create-shape-proxy (world shape type (transform xf) force-pair-creation)
  "b2CreateShapeProxy: TRANSFORM is the body's world transform."
  (declare (type world world) (type shape shape) (type body-type type)
           (type double-float transform.px transform.py)
           (type single-float transform.c transform.s))
  (b2-assert (= (shape-proxy-key shape) +null-index+))
  (let ((fat-aabbs (world-fat-aabbs world))
        (id (shape-id shape)))
    (update-shape-aabbs shape fat-aabbs id transform type)
    ;; Create proxies in the broad-phase.
    (setf (shape-proxy-key shape)
          (multiple-value-call #'%broad-phase-create-proxy
            (world-broad-phase world) type (aabb-array-ref fat-aabbs id)
            (filter-category-bits (shape-filter shape)) id force-pair-creation))
    (b2-assert (< (proxy-type (shape-proxy-key shape)) +body-type-count+)))
  nil)

(defun destroy-shape-proxy (shape bp)
  "b2DestroyShapeProxy"
  (declare (type shape shape))
  (when (/= (shape-proxy-key shape) +null-index+)
    (broad-phase-destroy-proxy bp (shape-proxy-key shape))
    (setf (shape-proxy-key shape) +null-index+))
  nil)

(defun destroy-shape-contacts (world body shape-id)
  "The contact loop of b2DestroyShapeInternal and b2ResetProxy: destroy the
contacts of BODY that involve SHAPE-ID."
  (declare (type world world) (type body body) (type i32 shape-id))
  (let ((contact-key (body-head-contact-key body)))
    (loop while (/= contact-key +null-index+)
          do (let* ((contact-id (ash contact-key -1))
                    (edge-index (logand contact-key 1))
                    (contact (contact-array-ref (world-contacts world) contact-id)))
               (setf contact-key (contact-edge-next-key contact edge-index))
               (when (or (= (contact-shape-id-a contact) shape-id)
                         (= (contact-shape-id-b contact) shape-id))
                 (destroy-contact world contact)))))
  nil)

(defun reset-proxy (world shape destroy-proxy)
  "b2ResetProxy (static)"
  (declare (type world world) (type shape shape))
  (let* ((body (body-array-ref (world-bodies world) (shape-body-id shape)))
         (shape-id (shape-id shape))
         (fat-aabbs (world-fat-aabbs world)))
    ;; destroy all contacts associated with this shape
    (destroy-shape-contacts world body shape-id)
    (vlet* (((transform xf) (get-body-transform-quick world body)))
      (if (/= (shape-proxy-key shape) +null-index+)
          (let ((proxy-type (proxy-type (shape-proxy-key shape))))
            (update-shape-aabbs shape fat-aabbs shape-id transform proxy-type)
            (if destroy-proxy
                (progn
                  (broad-phase-destroy-proxy (world-broad-phase world) (shape-proxy-key shape))
                  (let ((force-pair-creation t))
                    (setf (shape-proxy-key shape)
                          (multiple-value-call #'%broad-phase-create-proxy
                            (world-broad-phase world) proxy-type (aabb-array-ref fat-aabbs shape-id)
                            (filter-category-bits (shape-filter shape)) shape-id
                            force-pair-creation))))
                (multiple-value-call #'%broad-phase-move-proxy
                  (world-broad-phase world) (shape-proxy-key shape)
                  (aabb-array-ref fat-aabbs shape-id))))
          (let ((proxy-type (body-type body)))
            (update-shape-aabbs shape fat-aabbs shape-id transform proxy-type))))
    (%shape-validate-solver-sets world))
  nil)

;;; ------------------------------------------------------------- validity

(defun valid-material-p (material)
  "b2IsValidMaterial (static)"
  (declare (type surface-material material))
  (let ((friction (surface-material-friction material))
        (restitution (surface-material-restitution material))
        (rolling (surface-material-rolling-resistance material)))
    (and (valid-float-p friction) (>= friction 0f0)
         (valid-float-p restitution) (>= restitution 0f0)
         (valid-float-p rolling) (>= rolling 0f0)
         (valid-float-p (surface-material-tangent-speed material)))))

(defun valid-circle-p (circle)
  "b2IsValidCircle (static)"
  (declare (type circle circle))
  (and (v2-valid-p (circle-center circle))
       (valid-float-p (circle-radius circle)) (>= (circle-radius circle) 0f0)))

(defun valid-capsule-p (capsule)
  "b2IsValidCapsule (static)"
  (declare (type capsule capsule))
  (and (v2-valid-p (capsule-center1 capsule)) (v2-valid-p (capsule-center2 capsule))
       (valid-float-p (capsule-radius capsule)) (>= (capsule-radius capsule) 0f0)))

(defun valid-segment-p (segment)
  "b2IsValidSegment (static)"
  (declare (type segment segment))
  (and (v2-valid-p (segment-point1 segment)) (v2-valid-p (segment-point2 segment))))

(defun valid-chain-segment-p (chain-segment)
  "b2IsValidChainSegment (static)"
  (declare (type chain-segment chain-segment))
  (and (v2-valid-p (chain-segment-ghost1 chain-segment))
       (v2-valid-p (chain-segment-point1 chain-segment))
       (v2-valid-p (chain-segment-point2 chain-segment))
       (v2-valid-p (chain-segment-ghost2 chain-segment))))

(defun fix-ghost-vertices (chain-segment)
  "b2FixGhostVertices (static): degenerate ghost vertices become convex corners.
Returns CHAIN-SEGMENT."
  (declare (type chain-segment chain-segment))
  (with-arithmetic (:f32)
    (vlet* (((p1 v2) (chain-segment-point1 chain-segment))
            ((p2 v2) (chain-segment-point2 chain-segment))
            (tol-sqr (* (linear-slop) (linear-slop))))
      ;; normal is computed twice in the worst case, but neither should happen normally.
      (when (<= (v2-distance-squared (chain-segment-ghost1 chain-segment) p1) tol-sqr)
        (vlet* (((normal v2) (v2-right-perp (v2-normalize (v2- p2 p1)))))
          (setf (chain-segment-ghost1 chain-segment) (v2- p1 normal))))
      (when (<= (v2-distance-squared (chain-segment-ghost2 chain-segment) p2) tol-sqr)
        (vlet* (((normal v2) (v2-right-perp (v2-normalize (v2- p2 p1)))))
          (setf (chain-segment-ghost2 chain-segment) (v2- p2 normal))))))
  chain-segment)

(defun valid-polygon-p (polygon)
  "b2IsValidPolygon (static)"
  (declare (type polygon polygon))
  (let ((count (polygon-count polygon)))
    (when (or (< count 1) (> count +max-polygon-vertices+))
      (return-from valid-polygon-p nil))
    (when (or (not (valid-float-p (polygon-radius polygon))) (< (polygon-radius polygon) 0f0))
      (return-from valid-polygon-p nil))
    (unless (v2-valid-p (polygon-centroid polygon))
      (return-from valid-polygon-p nil))
    (let ((vs (polygon-vertices polygon)) (ns (polygon-normals polygon)))
      (dotimes (i count)
        (unless (and (v2-valid-p (v2-aref vs i)) (v2-valid-p (v2-aref ns i)))
          (return-from valid-polygon-p nil))))
    t))

(defmacro %within-linear-slop-p (p1 p2)
  "b2DistanceSquared( P1, P2 ) <= B2_LINEAR_SLOP * B2_LINEAR_SLOP"
  `(with-arithmetic (:f32)
     (<= (v2-distance-squared ,p1 ,p2) (* (linear-slop) (linear-slop)))))

;;; -------------------------------------------------- creation and destruction

(defvfun create-shape-internal (world body (transform xf) def geometry shape-type)
  "b2CreateShapeInternal (static): returns the new shape."
  (declare (type world world) (type body body) (type shape-def def)
           (type shape-type shape-type)
           (type double-float transform.px transform.py)
           (type single-float transform.c transform.s))
  (let* ((shapes (world-shapes world))
         (fat-aabbs (world-fat-aabbs world))
         (shape-id (alloc-id (world-shape-id-pool world))))
    (if (= shape-id (shape-array-count shapes))
        (let ((new (shape-array-emplace shapes)))
          ;; (b2Shape){ 0 }: every slot but the generation is set below
          (setf (shape-generation new) 0)
          (aabb-array-push fat-aabbs (aabb 0f0 0f0 0f0 0f0)))
        (b2-assert (= (shape-id (shape-array-ref shapes shape-id)) +null-index+)))
    (b2-assert (= (aabb-array-count fat-aabbs) (shape-array-count shapes)))
    (let ((shape (shape-array-ref shapes shape-id)))
      (set-shape-geometry shape shape-type geometry)
      (setf (shape-id shape) shape-id
            (shape-body-id shape) (body-id body)
            (shape-type shape) shape-type
            (shape-density shape) (shape-def-density def))
      (copy-surface-material-into (shape-material shape) (shape-def-material def))
      (copy-filter-into (shape-filter shape) (shape-def-filter def))
      (setf (shape-user-data shape) (shape-def-user-data def)
            (shape-enable-sensor-events shape) (shape-def-enable-sensor-events def)
            (shape-enable-contact-events shape) (shape-def-enable-contact-events def)
            (shape-enable-custom-filtering shape) (shape-def-enable-custom-filtering def)
            (shape-enable-hit-events shape) (shape-def-enable-hit-events def)
            (shape-enable-pre-solve-events shape) (shape-def-enable-pre-solve-events def)
            (shape-proxy-key shape) +null-index+
            (shape-local-centroid shape) (get-shape-centroid shape)
            (shape-aabb-margin shape) (compute-shape-margin shape)
            (shape-aabb shape) (aabb 0f0 0f0 0f0 0f0)
            (aabb-array-ref fat-aabbs shape-id) (aabb 0f0 0f0 0f0 0f0)
            (shape-generation shape) (next-generation (shape-generation shape)))
      (when (/= (body-set-index body) +disabled-set+)
        (let ((proxy-type (body-type body)))
          (create-shape-proxy world shape proxy-type transform
                              (or (shape-def-invoke-contact-creation def)
                                  (shape-def-is-sensor def)))))
      ;; Add to shape doubly linked list
      (when (/= (body-head-shape-id body) +null-index+)
        (let ((head-shape (shape-array-ref shapes (body-head-shape-id body))))
          (setf (shape-prev-shape-id head-shape) shape-id)))
      (setf (shape-prev-shape-id shape) +null-index+
            (shape-next-shape-id shape) (body-head-shape-id body)
            (body-head-shape-id body) shape-id
            (body-shape-count body) (+ (body-shape-count body) 1))
      (if (shape-def-is-sensor def)
          (let ((sensors (world-sensors world)))
            (setf (shape-sensor-index shape) (sensor-array-count sensors))
            ;; b2Sensor sensor = { 0 } with fresh arrays of capacity 4, 16, 16.
            ;; The emplaced sensor may hold the arrays of a removed one: clear them.
            (let ((sensor (sensor-array-emplace sensors)))
              (setf (sensor-shape-id sensor) shape-id)
              (visitor-array-clear (sensor-hits sensor))
              (visitor-array-reserve (sensor-hits sensor) 4)
              (visitor-array-clear (sensor-overlaps1 sensor))
              (visitor-array-reserve (sensor-overlaps1 sensor) 16)
              (visitor-array-clear (sensor-overlaps2 sensor))
              (visitor-array-reserve (sensor-overlaps2 sensor) 16)))
          (setf (shape-sensor-index shape) +null-index+))
      (%shape-validate-solver-sets world)
      shape)))

(defun create-shape (body-id def geometry shape-type)
  "b2CreateShape (static): returns the new shape id, or the null id."
  (declare (type body-id body-id) (type shape-def def))
  (%with-check-input-block
    (b2-assert (= (shape-def-internal-value def) +secret-cookie+))
    (%check-input-return (and (valid-float-p (shape-def-density def))
                              (>= (shape-def-density def) 0f0))
                         +null-shape-id+)
    (%check-input-return (valid-material-p (shape-def-material def)) +null-shape-id+)
    (let ((world (get-world-locked (body-id-world0 body-id))))
      (when (null world)
        (return-from create-shape +null-shape-id+))
      (let ((body (get-body-full-id world body-id)))
        (vlet* (((transform xf) (get-body-transform-quick world body)))
          (let ((shape (create-shape-internal world body transform def geometry shape-type)))
            (cond ((shape-def-update-body-mass def)
                   (update-body-mass-data world body))
                  ((= 0 (logand (body-flags body) +dirty-mass+))
                   (setf (body-flags body) (logior (body-flags body) +dirty-mass+))
                   (sync-body-flags world body)))
            (%shape-validate-solver-sets world)
            (make-shape-id (1+ (shape-id shape)) (body-id-world0 body-id)
                           (shape-generation shape))))))))

(defun create-circle-shape (body-id def circle)
  "b2CreateCircleShape: returns the shape id (the null id on invalid input).
CIRCLE is copied."
  (declare (type circle circle))
  (%with-check-input-block
    (%check-input-return (valid-circle-p circle) +null-shape-id+)
    (create-shape body-id def circle +circle-shape+)))

(defun create-capsule-shape (body-id def capsule)
  "b2CreateCapsuleShape: returns the shape id; the null id for invalid input or
centers closer than the linear slop. CAPSULE is copied."
  (declare (type capsule capsule))
  (%with-check-input-block
    (%check-input-return (valid-capsule-p capsule) +null-shape-id+)
    (when (%within-linear-slop-p (capsule-center1 capsule) (capsule-center2 capsule))
      (return-from create-capsule-shape +null-shape-id+))
    (create-shape body-id def capsule +capsule-shape+)))

(defun create-polygon-shape (body-id def polygon)
  "b2CreatePolygonShape: returns the shape id (the null id on invalid input).
POLYGON is copied."
  (declare (type polygon polygon))
  (%with-check-input-block
    (%check-input-return (valid-polygon-p polygon) +null-shape-id+)
    (create-shape body-id def polygon +polygon-shape+)))

(defun create-segment-shape (body-id def segment)
  "b2CreateSegmentShape: returns the shape id; the null id for invalid input or a
segment shorter than the linear slop. SEGMENT is copied."
  (declare (type segment segment))
  (%with-check-input-block
    (%check-input-return (valid-segment-p segment) +null-shape-id+)
    (when (%within-linear-slop-p (segment-point1 segment) (segment-point2 segment))
      (b2-assert nil)
      (return-from create-segment-shape +null-shape-id+))
    (create-shape body-id def segment +segment-shape+)))

(defun create-chain-segment-shape (body-id def chain-segment)
  "b2CreateChainSegmentShape: a chain segment without a parent chain. CHAIN-SEGMENT
is not modified (its ghost vertices are fixed in a copy)."
  (declare (type chain-segment chain-segment))
  (%with-check-input-block
    (%check-input-return (valid-chain-segment-p chain-segment) +null-shape-id+)
    (when (%within-linear-slop-p (chain-segment-point1 chain-segment)
                                 (chain-segment-point2 chain-segment))
      (b2-assert nil)
      (return-from create-chain-segment-shape +null-shape-id+))
    ;; No parent chain shape
    (let ((local (make-chain-segment)))
      (declare (dynamic-extent local))
      (copy-chain-segment-into local chain-segment)
      (setf (chain-segment-chain-id local) +null-index+)
      (fix-ghost-vertices local)
      (create-shape body-id def local +chain-segment-shape+))))

(defun destroy-shape-internal (world shape body)
  "b2DestroyShapeInternal (static): destroy a shape on a body. This doesn't
need to be called when destroying a body."
  (declare (type world world) (type shape shape) (type body body))
  (let ((shapes (world-shapes world))
        (shape-id (shape-id shape)))
    ;; Remove the shape from the body's doubly linked list.
    (when (/= (shape-prev-shape-id shape) +null-index+)
      (let ((prev-shape (shape-array-ref shapes (shape-prev-shape-id shape))))
        (setf (shape-next-shape-id prev-shape) (shape-next-shape-id shape))))
    (when (/= (shape-next-shape-id shape) +null-index+)
      (let ((next-shape (shape-array-ref shapes (shape-next-shape-id shape))))
        (setf (shape-prev-shape-id next-shape) (shape-prev-shape-id shape))))
    (when (= shape-id (body-head-shape-id body))
      (setf (body-head-shape-id body) (shape-next-shape-id shape)))
    (setf (body-shape-count body) (- (body-shape-count body) 1))
    ;; Remove from broad-phase.
    (destroy-shape-proxy shape (world-broad-phase world))
    ;; Destroy any contacts associated with the shape.
    (destroy-shape-contacts world body shape-id)
    (when (/= (shape-sensor-index shape) +null-index+)
      (let* ((sensors (world-sensors world))
             (sensor-index (shape-sensor-index shape))
             (sensor (sensor-array-ref sensors sensor-index))
             (overlaps2 (sensor-overlaps2 sensor))
             (data (visitor-array-data overlaps2))
             (events (svref (world-sensor-end-events world) (world-end-event-array-index world)))
             (world0 (world-world-id world)))
        (dotimes (i (visitor-array-count overlaps2))
          (multiple-value-bind (visitor-shape-id generation) (visitor-aref data i)
            (let ((event (sensor-end-touch-event-array-emplace events)))
              (setf (sensor-end-touch-event-sensor-shape-id event)
                    (make-shape-id (1+ shape-id) world0 (shape-generation shape))
                    (sensor-end-touch-event-visitor-shape-id event)
                    (make-shape-id (1+ visitor-shape-id) world0 generation)))))
        ;; Destroy sensor: the arrays are cleared and parked with the removed
        ;; sensor object (reused by the next emplace) instead of freed.
        (visitor-array-clear (sensor-hits sensor))
        (visitor-array-clear (sensor-overlaps1 sensor))
        (visitor-array-clear (sensor-overlaps2 sensor))
        (let ((moved-index (sensor-array-remove-swap sensors sensor-index)))
          (when (/= moved-index +null-index+)
            ;; Fixup moved sensor
            (let* ((moved-sensor (sensor-array-ref sensors sensor-index))
                   (other-sensor-shape (shape-array-ref shapes (sensor-shape-id moved-sensor))))
              (setf (shape-sensor-index other-sensor-shape) sensor-index))))))
    ;; Return shape to free list.
    (free-id (world-shape-id-pool world) shape-id)
    (setf (shape-id shape) +null-index+)
    (%shape-validate-solver-sets world))
  nil)

(defun destroy-shape (shape-id update-body-mass)
  "b2DestroyShape"
  (declare (type shape-id shape-id))
  (let ((world (get-world-locked (shape-id-world0 shape-id))))
    (when (null world)
      (return-from destroy-shape nil))
    (let ((shape (get-shape world shape-id)))
      ;; Cannot destroy a chain segment that has a parent chain shape
      (when (and (= (shape-type shape) +chain-segment-shape+)
                 (/= (chain-segment-chain-id (shape-chain-segment shape)) +null-index+))
        (b2-assert nil)
        (return-from destroy-shape nil))
      (let ((body (body-array-ref (world-bodies world) (shape-body-id shape))))
        (destroy-shape-internal world shape body)
        (when update-body-mass
          (update-body-mass-data world body)))))
  nil)

(defun create-chain (body-id def)
  "b2CreateChain: returns the chain id, or the null id on invalid input."
  (declare (type body-id body-id) (type chain-def def))
  (%with-check-input-block
    (b2-assert (= (chain-def-internal-value def) +secret-cookie+))
    (%check-input-return (if (chain-def-is-loop def)
                             (>= (chain-def-point-count def) 3)
                             (>= (chain-def-point-count def) 2))
                         +null-chain-id+)
    (let* ((segment-count (if (chain-def-is-loop def)
                              (chain-def-point-count def)
                              (- (chain-def-point-count def) 1)))
           (points (chain-def-points def))
           (materials (chain-def-materials def))
           (material-count (chain-def-material-count def)))
      (%check-input-return (or (= material-count 1) (= material-count segment-count))
                           +null-chain-id+)
      (dotimes (i (chain-def-point-count def))
        (%check-input-return (v2-valid-p (v2-aref points i)) +null-chain-id+))
      (dotimes (i material-count)
        (%check-input-return (valid-material-p (svref materials i)) +null-chain-id+))
      (unless (chain-def-is-loop def)
        ;; These are set to INFINITY in the default def as a sentinel to ensure they are set.
        (%check-input-return (v2-valid-p (chain-def-ghost1 def)) +null-chain-id+)
        (%check-input-return (v2-valid-p (chain-def-ghost2 def)) +null-chain-id+))
      (let ((world (get-world-locked (body-id-world0 body-id))))
        (when (null world)
          (return-from create-chain +null-chain-id+))
        (let* ((body (get-body-full-id world body-id))
               (chain-shapes (world-chain-shapes world)))
          (vlet* (((transform xf) (get-body-transform-quick world body)))
            (let ((chain-id (alloc-id (world-chain-id-pool world))))
              (if (= chain-id (chain-shape-array-count chain-shapes))
                  ;; (b2ChainShape){ 0 }: every slot but the generation is set below
                  (setf (chain-shape-generation (chain-shape-array-emplace chain-shapes)) 0)
                  (b2-assert (= (chain-shape-id (chain-shape-array-ref chain-shapes chain-id))
                                +null-index+)))
              (let ((chain-shape (chain-shape-array-ref chain-shapes chain-id))
                    (n segment-count))
                (setf (chain-shape-id chain-shape) chain-id
                      (chain-shape-body-id chain-shape) (body-id body)
                      (chain-shape-next-chain-id chain-shape) (body-head-chain-id body)
                      (chain-shape-segment-count chain-shape) segment-count
                      (chain-shape-generation chain-shape)
                      (next-generation (chain-shape-generation chain-shape))
                      (body-head-chain-id body) chain-id)
                (let ((shape-def (default-shape-def))
                      (indices (make-array n :element-type 'i32 :initial-element 0))
                      (chain-segment (make-chain-segment)))
                  (setf (shape-def-user-data shape-def) (chain-def-user-data def))
                  (copy-filter-into (shape-def-filter shape-def) (chain-def-filter def))
                  (setf (shape-def-enable-sensor-events shape-def) (chain-def-enable-sensor-events def)
                        (shape-def-enable-contact-events shape-def) nil
                        (shape-def-enable-hit-events shape-def) nil
                        (chain-shape-shape-indices chain-shape) indices)
                  (flet ((add-segment (i)
                           (setf (chain-segment-chain-id chain-segment) chain-id)
                           (copy-surface-material-into
                            (shape-def-material shape-def)
                            (svref materials (if (= material-count 1) 0 i)))
                           (let ((shape (create-shape-internal world body transform shape-def
                                                               chain-segment +chain-segment-shape+)))
                             (setf (aref indices i) (shape-id shape)))))
                    (if (chain-def-is-loop def)
                        (let ((prev-index (- n 1)))
                          (dotimes (i n)
                            (setf (chain-segment-ghost1 chain-segment) (v2-aref points prev-index)
                                  (chain-segment-point1 chain-segment) (v2-aref points i)
                                  (chain-segment-point2 chain-segment) (v2-aref points (mod (+ i 1) n))
                                  (chain-segment-ghost2 chain-segment) (v2-aref points (mod (+ i 2) n)))
                            (b2-assert (not (%within-linear-slop-p
                                             (chain-segment-ghost1 chain-segment)
                                             (chain-segment-point1 chain-segment))))
                            (b2-assert (not (%within-linear-slop-p
                                             (chain-segment-point1 chain-segment)
                                             (chain-segment-point2 chain-segment))))
                            (setf prev-index i)
                            (add-segment i)))
                        (dotimes (i n)
                          (b2-assert (< (+ i 1) (chain-def-point-count def)))
                          (setf (chain-segment-ghost1 chain-segment)
                                (if (= i 0) (chain-def-ghost1 def) (v2-aref points (- i 1)))
                                (chain-segment-point1 chain-segment) (v2-aref points i)
                                (chain-segment-point2 chain-segment) (v2-aref points (+ i 1))
                                (chain-segment-ghost2 chain-segment)
                                (if (= i (- n 1)) (chain-def-ghost2 def) (v2-aref points (+ i 2))))
                          (b2-assert (not (%within-linear-slop-p
                                           (chain-segment-ghost1 chain-segment)
                                           (chain-segment-point1 chain-segment))))
                          (b2-assert (not (%within-linear-slop-p
                                           (chain-segment-point1 chain-segment)
                                           (chain-segment-point2 chain-segment))))
                          (b2-assert (not (%within-linear-slop-p
                                           (chain-segment-point2 chain-segment)
                                           (chain-segment-ghost2 chain-segment))))
                          (add-segment i)))))
                (make-chain-id (1+ chain-id) (world-world-id world)
                               (chain-shape-generation chain-shape))))))))))

(defun free-chain-data (chain)
  "b2FreeChainData: drop the chain's shape index array."
  (declare (type chain-shape chain))
  (setf (chain-shape-shape-indices chain) (make-array 0 :element-type 'i32))
  nil)

(defun destroy-chain (chain-id)
  "b2DestroyChain"
  (declare (type chain-id chain-id))
  (let ((world (get-world-locked (chain-id-world0 chain-id))))
    (when (null world)
      (return-from destroy-chain nil))
    (let* ((chain (get-chain-shape world chain-id))
           (chain-shapes (world-chain-shapes world))
           (body (body-array-ref (world-bodies world) (chain-shape-body-id chain)))
           (found nil))
      ;; Remove the chain from the body's singly linked list. PREV is the chain
      ;; whose next-chain-id is C's *chainIdPtr, or -1 for body->headChainId.
      (let ((prev +null-index+)
            (current (body-head-chain-id body)))
        (loop while (/= current +null-index+)
              do (when (= current (chain-shape-id chain))
                   (if (= prev +null-index+)
                       (setf (body-head-chain-id body) (chain-shape-next-chain-id chain))
                       (setf (chain-shape-next-chain-id (chain-shape-array-ref chain-shapes prev))
                             (chain-shape-next-chain-id chain)))
                   (setf found t)
                   (return))
                 (setf prev current
                       current (chain-shape-next-chain-id (chain-shape-array-ref chain-shapes current)))))
      (b2-assert found)
      (unless found
        (return-from destroy-chain nil))
      (let ((indices (chain-shape-shape-indices chain)))
        (dotimes (i (chain-shape-segment-count chain))
          (let ((shape (shape-array-ref (world-shapes world) (aref indices i))))
            (destroy-shape-internal world shape body))))
      (free-chain-data chain)
      ;; Return chain to free list.
      (free-id (world-chain-id-pool world) (chain-shape-id chain))
      (setf (chain-shape-id chain) +null-index+)
      (%shape-validate-solver-sets world)))
  nil)

;;; ---------------------------------------------------------------- b2Chain_*

(defun chain-get-world (chain-id)
  "b2Chain_GetWorld"
  (declare (type chain-id chain-id))
  (let ((world (get-world (chain-id-world0 chain-id))))
    (make-world-id (1+ (chain-id-world0 chain-id)) (world-generation world))))

(defun chain-get-segment-count (chain-id)
  "b2Chain_GetSegmentCount"
  (declare (type chain-id chain-id))
  (let ((world (get-world-locked (chain-id-world0 chain-id))))
    (if (null world)
        0
        (chain-shape-segment-count (get-chain-shape world chain-id)))))

(defun chain-get-segments (chain-id segment-array capacity)
  "b2Chain_GetSegments: write up to CAPACITY segment shape ids into the vector
SEGMENT-ARRAY; returns the count written."
  (declare (type chain-id chain-id) (type vector segment-array) (type fixnum capacity))
  (let ((world (get-world-locked (chain-id-world0 chain-id))))
    (when (null world)
      (return-from chain-get-segments 0))
    (let* ((chain (get-chain-shape world chain-id))
           (count (min (chain-shape-segment-count chain) capacity))
           (indices (chain-shape-shape-indices chain)))
      (dotimes (i count)
        (let* ((shape-id (aref indices i))
               (shape (shape-array-ref (world-shapes world) shape-id)))
          (setf (aref segment-array i)
                (make-shape-id (1+ shape-id) (chain-id-world0 chain-id) (shape-generation shape)))))
      count)))

(defun chain-set-surface-material (chain-id material segment-index)
  "b2Chain_SetSurfaceMaterial: MATERIAL is copied."
  (declare (type chain-id chain-id) (type surface-material material))
  (%with-check-input-block
    (%check-input-return (valid-material-p material) nil)
    (let ((world (get-world-locked (chain-id-world0 chain-id))))
      (when (null world)
        (return-from chain-set-surface-material nil))
      (let ((chain-shape (get-chain-shape world chain-id)))
        (b2-assert (and (<= 0 segment-index) (< segment-index (chain-shape-segment-count chain-shape))))
        (let* ((shape-id (aref (chain-shape-shape-indices chain-shape) segment-index))
               (shape (shape-array-ref (world-shapes world) shape-id)))
          (copy-surface-material-into (shape-material shape) material))))
    nil))

(defun chain-set-all-surface-materials (chain-id material)
  "b2Chain_SetAllSurfaceMaterials: MATERIAL is copied."
  (declare (type chain-id chain-id) (type surface-material material))
  (%with-check-input-block
    (%check-input-return (valid-material-p material) nil)
    (let ((world (get-world-locked (chain-id-world0 chain-id))))
      (when (null world)
        (return-from chain-set-all-surface-materials nil))
      (let ((chain-shape (get-chain-shape world chain-id)))
        (dotimes (i (chain-shape-segment-count chain-shape))
          (let* ((shape-id (aref (chain-shape-shape-indices chain-shape) i))
                 (shape (shape-array-ref (world-shapes world) shape-id)))
            (copy-surface-material-into (shape-material shape) material)))))
    nil))

(defun %material-values (m)
  "A b2SurfaceMaterial as six values."
  (declare (type surface-material m))
  (values (surface-material-friction m) (surface-material-restitution m)
          (surface-material-rolling-resistance m) (surface-material-tangent-speed m)
          (surface-material-user-material-id m) (surface-material-custom-color m)))

(defun chain-get-surface-material (chain-id segment-index)
  "b2Chain_GetSurfaceMaterial: six values in b2SurfaceMaterial order: friction,
restitution, rolling resistance, tangent speed, user material id, custom color."
  (declare (type chain-id chain-id))
  (let* ((world (get-world (chain-id-world0 chain-id)))
         (chain-shape (get-chain-shape world chain-id)))
    (b2-assert (and (<= 0 segment-index) (< segment-index (chain-shape-segment-count chain-shape))))
    (let* ((shape-id (aref (chain-shape-shape-indices chain-shape) segment-index))
           (shape (shape-array-ref (world-shapes world) shape-id)))
      (%material-values (shape-material shape)))))

;;; ---------------------------------------------------------------- b2Shape_*

(defun shape-get-body (shape-id)
  "b2Shape_GetBody"
  (declare (type shape-id shape-id))
  (let* ((world (get-world (shape-id-world0 shape-id)))
         (shape (get-shape world shape-id)))
    (make-body-id* world (shape-body-id shape))))

(defun shape-get-world (shape-id)
  "b2Shape_GetWorld"
  (declare (type shape-id shape-id))
  (let ((world (get-world (shape-id-world0 shape-id))))
    (make-world-id (1+ (shape-id-world0 shape-id)) (world-generation world))))

(defun shape-set-user-data (shape-id user-data)
  "b2Shape_SetUserData"
  (let ((world (get-world (shape-id-world0 shape-id))))
    (setf (shape-user-data (get-shape world shape-id)) user-data)
    nil))

(defun shape-get-user-data (shape-id)
  "b2Shape_GetUserData"
  (let ((world (get-world (shape-id-world0 shape-id))))
    (shape-user-data (get-shape world shape-id))))

(defun shape-is-sensor (shape-id)
  "b2Shape_IsSensor"
  (let ((world (get-world (shape-id-world0 shape-id))))
    (/= (shape-sensor-index (get-shape world shape-id)) +null-index+)))

(defvfun shape-test-point-at (shape (transform xf) (point v2))
  "The body of b2Shape_TestPoint: is world position POINT inside SHAPE placed at
world transform TRANSFORM? Never for segments and chain segments."
  (declare (type shape shape)
           (type double-float transform.px transform.py point.x point.y)
           (type single-float transform.c transform.s))
  (vlet* (((local-point v2) (wxf-inv-point transform point)))
    (case (shape-type shape)
      (#.+capsule-shape+ (point-in-capsule (shape-capsule shape) local-point))
      (#.+circle-shape+ (point-in-circle (shape-circle shape) local-point))
      (#.+polygon-shape+ (point-in-polygon (shape-polygon shape) local-point))
      (t nil))))

(defvfun shape-test-point (shape-id (point v2 double-float))
  "b2Shape_TestPoint: POINT is a world position."
  (declare (type shape-id shape-id))
  (let* ((world (get-world (shape-id-world0 shape-id)))
         (shape (get-shape world shape-id)))
    (vlet* (((transform xf) (get-body-transform world (shape-body-id shape))))
      (shape-test-point-at shape transform point))))

(defvfun shape-cast-ray-at (shape (body-transform xf) (origin v2) (translation v2 single-float)
                                  output)
  "The body of b2Shape_CastRay for SHAPE on a body at world transform
BODY-TRANSFORM: written into the WORLD-CAST-OUTPUT OUTPUT, which is returned."
  (declare (type shape shape) (type world-cast-output output)
           (type double-float body-transform.px body-transform.py origin.x origin.y)
           (type single-float body-transform.c body-transform.s))
  (let ((input (make-ray-cast-input))
        (local (make-cast-output)))
    (declare (dynamic-extent input local))
    ;; Re-center on the origin so the cast runs in float precision
    (vlet* (((transform xf) (wxf-to-relative body-transform origin)))
      ;; The ray starts at the origin, so its origin in the re-centered frame is zero
      (setf (ray-cast-input-origin input) (v2 0f0 0f0)
            (ray-cast-input-translation input) translation
            (ray-cast-input-max-fraction input) 1f0)
      (ray-cast-shape input shape transform local))
    ;; Lift the re-centered float result back to a world position
    (setf (world-cast-output-normal output) (cast-output-normal local)
          (world-cast-output-point output) (pos-offset origin (cast-output-point local))
          (world-cast-output-fraction output) (cast-output-fraction local)
          (world-cast-output-iterations output) (cast-output-iterations local)
          (world-cast-output-hit output) (cast-output-hit local))
    output))

(defvfun shape-cast-ray (shape-id (origin v2 double-float) (translation v2 single-float) output)
  "b2Shape_CastRay: ORIGIN is a world position. Written into the
WORLD-CAST-OUTPUT OUTPUT, which is returned."
  (declare (type shape-id shape-id))
  (b2-assert (pos-valid-p origin))
  (b2-assert (v2-valid-p translation))
  (let* ((world (get-world (shape-id-world0 shape-id)))
         (shape (get-shape world shape-id)))
    (vlet* (((transform xf) (get-body-transform world (shape-body-id shape))))
      (shape-cast-ray-at shape transform origin translation output))))

(defun shape-set-density (shape-id density update-body-mass)
  "b2Shape_SetDensity"
  (declare (type shape-id shape-id) (type single-float density))
  (%with-check-input-block
    (%check-input-return (and (valid-float-p density) (>= density 0f0)) nil)
    (let ((world (get-world-locked (shape-id-world0 shape-id))))
      (when (null world)
        (return-from shape-set-density nil))
      (let ((shape (get-shape world shape-id)))
        (when (= density (shape-density shape))
          ;; early return to avoid expensive function
          (return-from shape-set-density nil))
        (setf (shape-density shape) density)
        (when update-body-mass
          (update-body-mass-data world (body-array-ref (world-bodies world) (shape-body-id shape))))))
    nil))

(defun shape-get-density (shape-id)
  "b2Shape_GetDensity"
  (let ((world (get-world (shape-id-world0 shape-id))))
    (shape-density (get-shape world shape-id))))

(defun invalidate-contact-recycling (world shape)
  "b2InvalidateContactRecycling (static)"
  (declare (type world world) (type shape shape))
  (let* ((body (body-array-ref (world-bodies world) (shape-body-id shape)))
         (edge-key (body-head-contact-key body)))
    (loop while (/= edge-key +null-index+)
          do (let* ((contact-id (ash edge-key -1))
                    (edge-index (logand edge-key 1))
                    (contact (contact-array-ref (world-contacts world) contact-id)))
               (when (or (= (contact-shape-id-a contact) (shape-id shape))
                         (= (contact-shape-id-b contact) (shape-id shape)))
                 (let ((contact-sim (get-contact-sim world contact)))
                   (setf (contact-sim-sim-flags contact-sim)
                         (logand (contact-sim-sim-flags contact-sim)
                                 (ldb (byte 32 0) (lognot +sim-relative-transform-valid+))))))
               (setf edge-key (contact-edge-next-key contact edge-index)))))
  nil)

(defmacro %with-unlocked-shape-world ((world shape-id) &body body)
  "b2GetWorld, then B2_ASSERT( world->locked == false ) and return NIL if locked."
  `(let ((,world (get-world (shape-id-world0 ,shape-id))))
     (b2-assert (not (world-locked ,world)))
     (unless (world-locked ,world)
       ,@body)
     nil))

(defun shape-set-friction (shape-id friction)
  "b2Shape_SetFriction"
  (declare (type single-float friction))
  (%with-check-input-block
    (%check-input-return (and (valid-float-p friction) (>= friction 0f0)) nil)
    (%with-unlocked-shape-world (world shape-id)
      (let ((shape (get-shape world shape-id)))
        (setf (surface-material-friction (shape-material shape)) friction)
        (invalidate-contact-recycling world shape)))))

(defun shape-get-friction (shape-id)
  "b2Shape_GetFriction"
  (let ((world (get-world (shape-id-world0 shape-id))))
    (surface-material-friction (shape-material (get-shape world shape-id)))))

(defun shape-set-restitution (shape-id restitution)
  "b2Shape_SetRestitution"
  (declare (type single-float restitution))
  (%with-check-input-block
    (%check-input-return (and (valid-float-p restitution) (>= restitution 0f0)) nil)
    (%with-unlocked-shape-world (world shape-id)
      (let ((shape (get-shape world shape-id)))
        (setf (surface-material-restitution (shape-material shape)) restitution)
        (invalidate-contact-recycling world shape)))))

(defun shape-get-restitution (shape-id)
  "b2Shape_GetRestitution"
  (let ((world (get-world (shape-id-world0 shape-id))))
    (surface-material-restitution (shape-material (get-shape world shape-id)))))

(defun shape-set-user-material (shape-id material)
  "b2Shape_SetUserMaterial"
  (declare (type u64 material))
  (%with-unlocked-shape-world (world shape-id)
    (let ((shape (get-shape world shape-id)))
      (setf (surface-material-user-material-id (shape-material shape)) material)
      (invalidate-contact-recycling world shape))))

(defun shape-get-user-material (shape-id)
  "b2Shape_GetUserMaterial"
  (let ((world (get-world (shape-id-world0 shape-id))))
    (surface-material-user-material-id (shape-material (get-shape world shape-id)))))

(defun shape-get-surface-material (shape-id)
  "b2Shape_GetSurfaceMaterial: six values, see CHAIN-GET-SURFACE-MATERIAL."
  (let ((world (get-world (shape-id-world0 shape-id))))
    (%material-values (shape-material (get-shape world shape-id)))))

(defun shape-set-surface-material (shape-id surface-material)
  "b2Shape_SetSurfaceMaterial: SURFACE-MATERIAL is copied."
  (declare (type surface-material surface-material))
  (%with-check-input-block
    (%check-input-return (valid-material-p surface-material) nil)
    (let* ((world (get-world (shape-id-world0 shape-id)))
           (shape (get-shape world shape-id)))
      (copy-surface-material-into (shape-material shape) surface-material)
      (invalidate-contact-recycling world shape))
    nil))

(defun shape-get-filter (shape-id)
  "b2Shape_GetFilter: three values: category bits, mask bits, group index."
  (let* ((world (get-world (shape-id-world0 shape-id)))
         (filter (shape-filter (get-shape world shape-id))))
    (values (filter-category-bits filter) (filter-mask-bits filter) (filter-group-index filter))))

(defun shape-set-filter (shape-id filter)
  "b2Shape_SetFilter: FILTER (a FILTER object, by value in C) is copied. Does not
update sensor overlaps immediately; they are updated the next time step."
  (declare (type filter filter))
  (let ((world (get-world-locked (shape-id-world0 shape-id))))
    (when (null world)
      (return-from shape-set-filter nil))
    (let* ((shape (get-shape world shape-id))
           (own (shape-filter shape)))
      (when (and (= (filter-mask-bits filter) (filter-mask-bits own))
                 (= (filter-category-bits filter) (filter-category-bits own))
                 (= (filter-group-index filter) (filter-group-index own)))
        (return-from shape-set-filter nil))
      ;; If the category bits change, I need to destroy the proxy because it affects the tree sorting.
      (let ((destroy-proxy (/= (filter-category-bits filter) (filter-category-bits own))))
        (copy-filter-into own filter)
        (reset-proxy world shape destroy-proxy))))
  nil)

(defun shape-enable-sensor-events* (shape-id flag)
  "b2Shape_EnableSensorEvents (SHAPE-ENABLE-SENSOR-EVENTS is the slot accessor)"
  (let ((world (get-world-locked (shape-id-world0 shape-id))))
    (when world
      (setf (shape-enable-sensor-events (get-shape world shape-id)) (and flag t))))
  nil)

(defun shape-are-sensor-events-enabled (shape-id)
  "b2Shape_AreSensorEventsEnabled"
  (let ((world (get-world (shape-id-world0 shape-id))))
    (shape-enable-sensor-events (get-shape world shape-id))))

(defun shape-enable-contact-events* (shape-id flag)
  "b2Shape_EnableContactEvents (SHAPE-ENABLE-CONTACT-EVENTS is the slot accessor)"
  (let ((world (get-world-locked (shape-id-world0 shape-id))))
    (when world
      (setf (shape-enable-contact-events (get-shape world shape-id)) (and flag t))))
  nil)

(defun shape-are-contact-events-enabled (shape-id)
  "b2Shape_AreContactEventsEnabled"
  (let ((world (get-world (shape-id-world0 shape-id))))
    (shape-enable-contact-events (get-shape world shape-id))))

(defun shape-enable-pre-solve-events* (shape-id flag)
  "b2Shape_EnablePreSolveEvents (SHAPE-ENABLE-PRE-SOLVE-EVENTS is the slot
accessor). Refreshes the cached flags of the shape's contacts."
  (let ((world (get-world-locked (shape-id-world0 shape-id)))
        (flag (and flag t)))
    (when (null world)
      (return-from shape-enable-pre-solve-events* nil))
    (let ((shape (get-shape world shape-id)))
      (when (eq (shape-enable-pre-solve-events shape) flag)
        (return-from shape-enable-pre-solve-events* nil))
      (setf (shape-enable-pre-solve-events shape) flag)
      ;; Refresh the cached flags on contacts.
      (let* ((shapes (world-shapes world))
             (bodies (world-bodies world))
             (body (body-array-ref bodies (shape-body-id shape)))
             (contact-key (body-head-contact-key body))
             (not-recycle (ldb (byte 32 0) (lognot +contact-recycle-flag+)))
             (not-pre-solve (ldb (byte 32 0) (lognot +sim-enable-pre-solve-events+))))
        (loop while (/= contact-key +null-index+)
              do (let* ((contact-id (ash contact-key -1))
                        (edge-index (logand contact-key 1))
                        (contact (contact-array-ref (world-contacts world) contact-id)))
                   (when (or (= (contact-shape-id-a contact) (shape-id shape))
                             (= (contact-shape-id-b contact) (shape-id shape)))
                     (let* ((shape-a (shape-array-ref shapes (contact-shape-id-a contact)))
                            (shape-b (shape-array-ref shapes (contact-shape-id-b contact)))
                            (body-a (body-array-ref bodies (shape-body-id shape-a)))
                            (body-b (body-array-ref bodies (shape-body-id shape-b)))
                            (recycle (and (/= 0 (logand (body-flags body-a)
                                                        +body-enable-contact-recycling+))
                                          (/= 0 (logand (body-flags body-b)
                                                        +body-enable-contact-recycling+))
                                          (not (shape-enable-pre-solve-events shape-a))
                                          (not (shape-enable-pre-solve-events shape-b)))))
                       (setf (contact-flags contact)
                             (if recycle
                                 (logior (contact-flags contact) +contact-recycle-flag+)
                                 (logand (contact-flags contact) not-recycle)))
                       (let ((contact-sim (get-contact-sim world contact)))
                         ;; box2d sets the (low) contact recycle flag in the sim flags too
                         (setf (contact-sim-sim-flags contact-sim)
                               (if recycle
                                   (logior (contact-sim-sim-flags contact-sim) +contact-recycle-flag+)
                                   (logand (contact-sim-sim-flags contact-sim) not-recycle)))
                         (setf (contact-sim-sim-flags contact-sim)
                               (if (or (shape-enable-pre-solve-events shape-a)
                                       (shape-enable-pre-solve-events shape-b))
                                   (logior (contact-sim-sim-flags contact-sim)
                                           +sim-enable-pre-solve-events+)
                                   (logand (contact-sim-sim-flags contact-sim) not-pre-solve))))))
                   (setf contact-key (contact-edge-next-key contact edge-index)))))))
  nil)

(defun shape-are-pre-solve-events-enabled (shape-id)
  "b2Shape_ArePreSolveEventsEnabled"
  (let ((world (get-world (shape-id-world0 shape-id))))
    (shape-enable-pre-solve-events (get-shape world shape-id))))

(defun shape-enable-hit-events* (shape-id flag)
  "b2Shape_EnableHitEvents (SHAPE-ENABLE-HIT-EVENTS is the slot accessor)"
  (let ((world (get-world-locked (shape-id-world0 shape-id))))
    (when world
      (let ((shape (get-shape world shape-id)))
        (setf (shape-enable-hit-events shape) (and flag t))
        (invalidate-contact-recycling world shape))))
  nil)

(defun shape-are-hit-events-enabled (shape-id)
  "b2Shape_AreHitEventsEnabled"
  (let ((world (get-world (shape-id-world0 shape-id))))
    (shape-enable-hit-events (get-shape world shape-id))))

(defun shape-get-type (shape-id)
  "b2Shape_GetType: the shape type constant (+CIRCLE-SHAPE+ ...)."
  (let ((world (get-world (shape-id-world0 shape-id))))
    (shape-type (get-shape world shape-id))))

(defun shape-get-circle (shape-id)
  "b2Shape_GetCircle: three values: center x y, radius."
  (let* ((world (get-world (shape-id-world0 shape-id)))
         (shape (get-shape world shape-id)))
    (b2-assert (= (shape-type shape) +circle-shape+))
    (let ((c (shape-circle shape)))
      (multiple-value-call #'values (circle-center c) (circle-radius c)))))

(defun shape-get-segment (shape-id)
  "b2Shape_GetSegment: four values: point1 x y, point2 x y."
  (let* ((world (get-world (shape-id-world0 shape-id)))
         (shape (get-shape world shape-id)))
    (b2-assert (= (shape-type shape) +segment-shape+))
    (let ((s (shape-segment shape)))
      (multiple-value-call #'values (segment-point1 s) (segment-point2 s)))))

(defun shape-get-chain-segment (shape-id &optional (result (make-chain-segment)))
  "b2Shape_GetChainSegment: copied into RESULT (a CHAIN-SEGMENT, fresh by
default), which is returned."
  (declare (type chain-segment result))
  (let* ((world (get-world (shape-id-world0 shape-id)))
         (shape (get-shape world shape-id)))
    (b2-assert (= (shape-type shape) +chain-segment-shape+))
    (copy-chain-segment-into result (shape-chain-segment shape))))

(defun shape-get-capsule (shape-id)
  "b2Shape_GetCapsule: five values: center1 x y, center2 x y, radius."
  (let* ((world (get-world (shape-id-world0 shape-id)))
         (shape (get-shape world shape-id)))
    (b2-assert (= (shape-type shape) +capsule-shape+))
    (let ((c (shape-capsule shape)))
      (multiple-value-call #'values (capsule-center1 c) (capsule-center2 c) (capsule-radius c)))))

(defun shape-get-polygon (shape-id &optional (result (make-polygon)))
  "b2Shape_GetPolygon: copied into RESULT (a POLYGON, fresh by default), which
is returned."
  (declare (type polygon result))
  (let* ((world (get-world (shape-id-world0 shape-id)))
         (shape (get-shape world shape-id)))
    (b2-assert (= (shape-type shape) +polygon-shape+))
    (copy-polygon-into result (shape-polygon shape))))

(defun %set-geometry-and-reset-proxy (world shape type geometry)
  "The common tail of b2Shape_SetCircle / Capsule / Segment / Polygon."
  (declare (type world world) (type shape shape))
  (set-shape-geometry shape type geometry)
  (setf (shape-local-centroid shape) (get-shape-centroid shape)
        (shape-aabb-margin shape) (compute-shape-margin shape))
  (let ((destroy-proxy t))
    (reset-proxy world shape destroy-proxy)))

(defun shape-set-circle (shape-id circle)
  "b2Shape_SetCircle: CIRCLE is copied."
  (declare (type circle circle))
  (%with-check-input-block
    (%check-input-return (valid-circle-p circle) nil)
    (let ((world (get-world-locked (shape-id-world0 shape-id))))
      (when world
        (%set-geometry-and-reset-proxy world (get-shape world shape-id) +circle-shape+ circle)))
    nil))

(defun shape-set-capsule (shape-id capsule)
  "b2Shape_SetCapsule: ignored if the centers are closer than the linear slop.
CAPSULE is copied."
  (declare (type capsule capsule))
  (%with-check-input-block
    (%check-input-return (valid-capsule-p capsule) nil)
    (let ((world (get-world-locked (shape-id-world0 shape-id))))
      (when (null world)
        (return-from shape-set-capsule nil))
      (when (%within-linear-slop-p (capsule-center1 capsule) (capsule-center2 capsule))
        (return-from shape-set-capsule nil))
      (%set-geometry-and-reset-proxy world (get-shape world shape-id) +capsule-shape+ capsule))
    nil))

(defun shape-set-segment (shape-id segment)
  "b2Shape_SetSegment: SEGMENT is copied."
  (declare (type segment segment))
  (%with-check-input-block
    (%check-input-return (valid-segment-p segment) nil)
    (let ((world (get-world-locked (shape-id-world0 shape-id))))
      (when world
        (%set-geometry-and-reset-proxy world (get-shape world shape-id) +segment-shape+ segment)))
    nil))

(defun shape-set-polygon (shape-id polygon)
  "b2Shape_SetPolygon: POLYGON is copied."
  (declare (type polygon polygon))
  (%with-check-input-block
    (%check-input-return (valid-polygon-p polygon) nil)
    (let ((world (get-world-locked (shape-id-world0 shape-id))))
      (when world
        (%set-geometry-and-reset-proxy world (get-shape world shape-id) +polygon-shape+ polygon)))
    nil))

(defun shape-set-chain-segment (shape-id chain-segment)
  "b2Shape_SetChainSegment: not allowed on a segment of a chain; ignored if the
segment is shorter than the linear slop. CHAIN-SEGMENT is copied, not modified."
  (declare (type chain-segment chain-segment))
  (%with-check-input-block
    (%check-input-return (valid-chain-segment-p chain-segment) nil)
    (let ((world (get-world-locked (shape-id-world0 shape-id))))
      (when (null world)
        (return-from shape-set-chain-segment nil))
      (let ((shape (get-shape world shape-id)))
        ;; Cannot modify a chain segment that has a parent chain shape
        (when (and (= (shape-type shape) +chain-segment-shape+)
                   (/= (chain-segment-chain-id (shape-chain-segment shape)) +null-index+))
          (b2-assert nil)
          (return-from shape-set-chain-segment nil))
        (when (%within-linear-slop-p (chain-segment-point1 chain-segment)
                                     (chain-segment-point2 chain-segment))
          (return-from shape-set-chain-segment nil))
        (set-shape-geometry shape +chain-segment-shape+ chain-segment)
        (setf (chain-segment-chain-id (shape-chain-segment shape)) +null-index+)
        (fix-ghost-vertices (shape-chain-segment shape))
        (setf (shape-local-centroid shape) (get-shape-centroid shape)
              (shape-aabb-margin shape) (compute-shape-margin shape))
        (let ((destroy-proxy t))
          (reset-proxy world shape destroy-proxy))))
    nil))

(defun shape-get-parent-chain (shape-id)
  "b2Shape_GetParentChain: the chain id, or the null chain id."
  (let* ((world (get-world (shape-id-world0 shape-id)))
         (shape (get-shape world shape-id)))
    (when (= (shape-type shape) +chain-segment-shape+)
      (let ((chain-id (chain-segment-chain-id (shape-chain-segment shape))))
        (when (/= chain-id +null-index+)
          (let ((chain (chain-shape-array-ref (world-chain-shapes world) chain-id)))
            (return-from shape-get-parent-chain
              (make-chain-id (1+ chain-id) (shape-id-world0 shape-id)
                             (chain-shape-generation chain)))))))
    +null-chain-id+))

(defun shape-get-contact-capacity (shape-id)
  "b2Shape_GetContactCapacity: conservative, the body's contact count."
  (let ((world (get-world-locked (shape-id-world0 shape-id))))
    (when (null world)
      (return-from shape-get-contact-capacity 0))
    (let ((shape (get-shape world shape-id)))
      (if (/= (shape-sensor-index shape) +null-index+)
          0
          ;; Conservative and fast
          (body-contact-count (body-array-ref (world-bodies world) (shape-body-id shape)))))))

(defun shape-get-contact-data (shape-id contact-data capacity)
  "b2Shape_GetContactData: fill the CONTACT-DATA objects of the vector
CONTACT-DATA (at least CAPACITY of them) with the shape's touching contacts;
returns the count written."
  (declare (type vector contact-data) (type fixnum capacity))
  (let ((world (get-world-locked (shape-id-world0 shape-id))))
    (when (null world)
      (return-from shape-get-contact-data 0))
    (let ((shape (get-shape world shape-id)))
      (when (/= (shape-sensor-index shape) +null-index+)
        (return-from shape-get-contact-data 0))
      (let* ((shapes (world-shapes world))
             (world0 (shape-id-world0 shape-id))
             (index1 (shape-id-index1 shape-id))
             (body (body-array-ref (world-bodies world) (shape-body-id shape)))
             (contact-key (body-head-contact-key body))
             (index 0))
        (declare (type fixnum index))
        (loop while (and (/= contact-key +null-index+) (< index capacity))
              do (let* ((contact-id (ash contact-key -1))
                        (edge-index (logand contact-key 1))
                        (contact (contact-array-ref (world-contacts world) contact-id)))
                   ;; Does contact involve this shape and is it touching?
                   (when (and (or (= (contact-shape-id-a contact) (- index1 1))
                                  (= (contact-shape-id-b contact) (- index1 1)))
                              (/= 0 (logand (contact-flags contact) +contact-touching-flag+)))
                     (let ((shape-a (shape-array-ref shapes (contact-shape-id-a contact)))
                           (shape-b (shape-array-ref shapes (contact-shape-id-b contact)))
                           (data (aref contact-data index)))
                       (declare (type contact-data data))
                       (setf (contact-data-contact-id data)
                             (make-contact-id (1+ (contact-contact-id contact)) world0
                                              (contact-generation contact))
                             (contact-data-shape-id-a data)
                             (make-shape-id (1+ (shape-id shape-a)) world0 (shape-generation shape-a))
                             (contact-data-shape-id-b data)
                             (make-shape-id (1+ (shape-id shape-b)) world0 (shape-generation shape-b)))
                       (copy-manifold-into (contact-data-manifold data)
                                           (contact-sim-manifold (get-contact-sim world contact)))
                       (incf index)))
                   (setf contact-key (contact-edge-next-key contact edge-index))))
        (b2-assert (<= index capacity))
        index))))

(defun shape-get-sensor-capacity (shape-id)
  "b2Shape_GetSensorCapacity"
  (let ((world (get-world-locked (shape-id-world0 shape-id))))
    (when (null world)
      (return-from shape-get-sensor-capacity 0))
    (let ((shape (get-shape world shape-id)))
      (if (= (shape-sensor-index shape) +null-index+)
          0
          (visitor-array-count
           (sensor-overlaps2 (sensor-array-ref (world-sensors world) (shape-sensor-index shape))))))))

(defun shape-get-sensor-data (shape-id visitor-ids capacity)
  "b2Shape_GetSensorData: write up to CAPACITY overlapping shape ids into the
vector VISITOR-IDS; returns the count written."
  (declare (type vector visitor-ids) (type fixnum capacity))
  (let ((world (get-world-locked (shape-id-world0 shape-id))))
    (when (null world)
      (return-from shape-get-sensor-data 0))
    (let ((shape (get-shape world shape-id)))
      (when (= (shape-sensor-index shape) +null-index+)
        (return-from shape-get-sensor-data 0))
      (let* ((sensor (sensor-array-ref (world-sensors world) (shape-sensor-index shape)))
             (overlaps (sensor-overlaps2 sensor))
             (count (min (visitor-array-count overlaps) capacity))
             (refs (visitor-array-data overlaps)))
        (dotimes (i count)
          (multiple-value-bind (visitor-shape-id generation) (visitor-aref refs i)
            (setf (aref visitor-ids i)
                  (make-shape-id (1+ visitor-shape-id) (shape-id-world0 shape-id) generation))))
        count))))

(defun shape-get-bounds (shape-id)
  "b2Shape_GetBounds: the shape's AABB (four values)."
  (let ((world (get-world (shape-id-world0 shape-id))))
    (if (null world)
        (values 0f0 0f0 0f0 0f0)
        (shape-aabb (get-shape world shape-id)))))

(defun shape-compute-mass-data (shape-id)
  "b2Shape_ComputeMassData: four values, see COMPUTE-SHAPE-MASS."
  (let ((world (get-world (shape-id-world0 shape-id))))
    (if (null world)
        (values 0f0 0f0 0f0 0f0)
        (compute-shape-mass (get-shape world shape-id)))))

(defvfun shape-closest-point (shape (transform xf) (target v2))
  "The body of b2Shape_GetClosestPoint: the point of SHAPE (on a body at world
transform TRANSFORM) closest to the world position TARGET, as a world position
(two doubles)."
  (declare (type shape shape)
           (type double-float transform.px transform.py target.x target.y)
           (type single-float transform.c transform.s))
  ;; The target rides in as the frame of proxy B, so the relative pose is
  ;; differenced in double and the result stays exact far from the origin
  (let* ((proxy-a (make-shape-proxy))
         (proxy-b (make-shape-proxy))
         (input (make-distance-input :proxy-a proxy-a :proxy-b proxy-b))
         (cache (make-simplex-cache))
         (output (make-distance-output)))
    (declare (dynamic-extent proxy-a proxy-b input cache output))
    (make-shape-distance-proxy shape proxy-a)
    (setf (v2-aref (shape-proxy-points proxy-b) 0) (v2 0f0 0f0)
          (shape-proxy-count proxy-b) 1
          (shape-proxy-radius proxy-b) 0f0)
    (setf (distance-input-transform input) (wxf-inv-mul transform (xf target.x target.y 1f0 0f0))
          (distance-input-use-radii input) t)
    (shape-distance input cache output)
    (wxf-point transform (distance-output-point-a output))))

(defvfun shape-get-closest-point (shape-id (target v2 double-float))
  "b2Shape_GetClosestPoint: TARGET and the result are world positions."
  (let ((world (get-world (shape-id-world0 shape-id))))
    (when (null world)
      (return-from %shape-get-closest-point (values 0d0 0d0)))
    (let* ((shape (get-shape world shape-id))
           (body (body-array-ref (world-bodies world) (shape-body-id shape))))
      (vlet* (((transform xf) (get-body-transform-quick world body)))
        (shape-closest-point shape transform target)))))

;;; ------------------------------------------------------------------- wind

(defvfun shape-wind-force (shape (q rot single-float) (local-center v2 single-float)
                                 (v v2 single-float) w inv-mass inv-inertia inv-dt
                                 (wind v2 single-float) drag lift)
  "The force of b2Shape_ApplyWind on SHAPE (circle, capsule or polygon) of a
body with rotation Q, local center LOCAL-CENTER, linear velocity V, angular
velocity W and inverse mass and inertia, in a world with INV-DT: three values,
force x y and torque, to be added to the body sim."
  (declare (type shape shape) (single-float w inv-mass inv-inertia inv-dt drag lift))
  (with-arithmetic (:f32)
    (let* ((length-units (the single-float (length-units-per-meter)))
           (volume-units (* (* length-units length-units) length-units))
           ;; In 2D I'm assuming unit depth
           (air-density (/ 1.2250f0 volume-units)))
      (vlet* (((centroid v2) (shape-local-centroid shape))
              ((lever v2) (rot-rotate q (v2- centroid local-center)))
              ((shape-velocity v2) (v2+ v (v2-cross-sv w lever)))
              ((relative-velocity v2) (v2-mul-sub wind drag shape-velocity)))
        (multiple-value-bind (dx dy speed) (v2-length-and-normalize relative-velocity)
          (declare (single-float dx dy speed))
          (let ((fx 0f0) (fy 0f0) (torque 0f0))
            (declare (single-float fx fy torque))
            (vlet* (((direction v2) (v2 dx dy)))
              (case (shape-type shape)
                (#.+circle-shape+
                 (let* ((radius (circle-radius (shape-circle shape)))
                        (projected-area (* 2f0 radius)))
                   (setf (values fx fy)
                         (v2-scale (* (* (* (* 0.5f0 air-density) projected-area) speed) speed)
                                   direction))
                   (setf torque (v2-cross lever (v2 fx fy)))))
                (#.+capsule-shape+
                 (let ((c (shape-capsule shape)))
                   (vlet* (((d v2) (rot-rotate q (v2- (capsule-center2 c) (capsule-center1 c))))
                           (radius (capsule-radius c))
                           (projected-area (+ (* 2f0 radius) (abs-float (v2-cross d direction))))
                           ;; Normal that opposes the wind
                           ((normal v2) (v2-left-perp (v2-normalize d))))
                     (when (> (v2-dot normal direction) 0f0)
                       (setf normal (v2-neg normal)))
                     ;; portion of wind that is perpendicular to surface
                     (vlet* (((lift-direction v2) (v2-cross-sv (v2-cross normal direction) direction))
                             (force-magnitude (* (* (* (* 0.5f0 air-density) projected-area) speed)
                                                 speed)))
                       (setf (values fx fy)
                             (v2-scale force-magnitude (v2-mul-add direction lift lift-direction)))
                       (vlet* (((edge-lever v2) (v2-mul-add lever radius normal)))
                         (setf torque (v2-cross edge-lever (v2 fx fy))))))))
                (#.+polygon-shape+
                 ;; polygon radius is ignored for simplicity
                 (let* ((poly (shape-polygon shape))
                        (count (polygon-count poly))
                        (vertices (polygon-vertices poly)))
                   (vlet* (((v1 v2) (v2-aref vertices (- count 1))))
                     (dotimes (i count)
                       (vlet* (((v2 v2) (v2-aref vertices i))
                               ((d v2) (v2- v2 v1))
                               ((edge-center v2) (v2-lerp v1 v2 0.5f0)))
                         (setf v1 v2)
                         (setf d (rot-rotate q d))
                         (let ((projected-area (v2-cross d direction)))
                           ;; back facing when <= 0
                           (when (> projected-area 0f0)
                             (vlet* (((normal v2) (v2-right-perp (v2-normalize d)))
                                     ;; portion of wind that is perpendicular to surface
                                     ((lift-direction v2)
                                      (v2-cross-sv (v2-cross normal direction) direction))
                                     (force-magnitude
                                      (* (* (* (* 0.5f0 air-density) projected-area) speed) speed))
                                     ((f v2) (v2-scale force-magnitude
                                                       (v2-mul-add direction lift lift-direction)))
                                     ((edge-lever v2)
                                      (rot-rotate q (v2- edge-center local-center))))
                               (setf (values fx fy) (v2+ (v2 fx fy) f))
                               (setf torque (+ torque (v2-cross edge-lever f)))))))))))
                (t nil))
              ;; Clamp wind for stability. Don't let it stop the velocity in one step.
              (when (and (> drag 0f0) (> speed 0f0))
                (let* ((k (+ inv-mass (* inv-inertia (v2-length-squared lever))))
                       (push (* (* drag k) (v2-dot (v2 fx fy) direction)))
                       (limit (* speed inv-dt)))
                  (when (> push limit)
                    (let ((scale (/ limit push)))
                      (setf (values fx fy) (v2-scale scale (v2 fx fy)))
                      (setf torque (* torque scale)))))))
            (values fx fy torque)))))))

(defun %awake-state-data (world)
  "The flat body states of the awake set. b2GetBodyState of an awake body is
the state at its local index there."
  (declare (type world world))
  (body-state-array-data
   (solver-set-body-states (solver-set-array-ref (world-solver-sets world) +awake-set+))))

(defvfun shape-apply-wind (shape-id (wind v2 single-float) drag lift wake)
  "b2Shape_ApplyWind: wind force on a circle, capsule or polygon of a dynamic
body. Waits for a non-zero time step."
  (declare (type single-float drag lift))
  (unless (and (v2-valid-p wind) (valid-float-p drag) (valid-float-p lift))
    (b2-assert nil)
    (return-from %shape-apply-wind nil))
  (let ((world (get-world (shape-id-world0 shape-id))))
    ;; Don't apply a force if there is a zero time step. This may delay the force for one time step.
    (when (or (null world) (= (world-inv-dt world) 0f0))
      (return-from %shape-apply-wind nil))
    (let* ((shape (get-shape world shape-id))
           (shape-type (shape-type shape)))
      (unless (or (= shape-type +circle-shape+) (= shape-type +capsule-shape+)
                  (= shape-type +polygon-shape+))
        (return-from %shape-apply-wind nil))
      (let ((body (body-array-ref (world-bodies world) (shape-body-id shape))))
        (when (or (/= (body-type body) +dynamic-body+) (= (body-set-index body) +disabled-set+))
          (return-from %shape-apply-wind nil))
        (when (and (>= (body-set-index body) +first-sleeping-set+) (not wake))
          (return-from %shape-apply-wind nil))
        (when (/= (body-set-index body) +awake-set+)
          ;; Must wake for state to exist
          (wake-body world body))
        (b2-assert (= (body-set-index body) +awake-set+))
        (let* ((sim (get-body-sim world body))
               (states (%awake-state-data world))
               (state-index (body-local-index body)))
          (multiple-value-bind (fx fy torque)
              (shape-wind-force shape (body-sim-transform-q sim) (body-sim-local-center sim)
                                (body-state-linear-velocity states state-index)
                                (body-state-angular-velocity states state-index)
                                (body-sim-inv-mass sim) (body-sim-inv-inertia sim)
                                (world-inv-dt world) wind drag lift)
            (declare (single-float fx fy torque))
            (setf (body-sim-force sim) (v2+ (body-sim-force sim) (v2 fx fy))
                  (body-sim-torque sim) (+ (body-sim-torque sim) torque)))))))
  nil)

;;; -------------------------------------------------------------- buoyancy

(defconstant +buoyancy-arc-count+ 16 "B2_BUOYANCY_ARC_COUNT")
(defconstant +buoyancy-max-points+ 64 "B2_BUOYANCY_MAX_POINTS")

(declaim (type (simple-array single-float (34)) *arc-rotations*))
(sb-ext:defglobal *arc-rotations*
    (make-array 34 :element-type 'single-float
                   :initial-contents
                   '(1.000000000f0 0.000000000f0 0.980785280f0 0.195090322f0
                     0.923879533f0 0.382683432f0 0.831469612f0 0.555570233f0
                     0.707106781f0 0.707106781f0 0.555570233f0 0.831469612f0
                     0.382683432f0 0.923879533f0 0.195090322f0 0.980785280f0
                     0.000000000f0 1.000000000f0 -0.195090322f0 0.980785280f0
                     -0.382683432f0 0.923879533f0 -0.555570233f0 0.831469612f0
                     -0.707106781f0 0.707106781f0 -0.831469612f0 0.555570233f0
                     -0.923879533f0 0.382683432f0 -0.980785280f0 0.195090322f0
                     -1.000000000f0 0.000000000f0))
  "b2_arcRotations: rotations by k * pi / 16, k = 0 .. 16, flat (c s).")

(defmacro with-buoyancy-points ((&rest names) &body body)
  "Bind each of NAMES to a stack-allocated flat array of B2_BUOYANCY_MAX_POINTS + 1 points."
  `(let ,(loop for n in names
               collect `(,n (make-array ,(* 2 (1+ +buoyancy-max-points+))
                                        :element-type 'single-float :initial-element 0f0)))
     (declare (dynamic-extent ,@names) (type (simple-array single-float (*)) ,@names))
     ,@body))

(defun make-rounded-outline (points vertices normals count radius)
  "b2MakeRoundedOutline (static): approximate a rounded polygon as a polygon;
fills POINTS and returns the point count."
  (declare (type (simple-array single-float (*)) points) (type point-array vertices normals)
           (type fixnum count) (single-float radius))
  (with-arithmetic (:f32)
    ;; Sine of a quarter step, drops a direction that nearly lands on the end normal
    (let ((min-sine 0.049067674f0)
          (point-count 0))
      (declare (type fixnum point-count))
      (dotimes (i count)
        (vlet* (((v v2) (v2-aref vertices i))
                ((n1 v2) (v2-aref normals (if (= i 0) (- count 1) (- i 1))))
                ((n2 v2) (v2-aref normals i)))
          (setf (v2-aref points point-count) (v2-mul-add v radius n1))
          (incf point-count)
          (loop for k from 1 below +buoyancy-arc-count+
                do (vlet* (((n v2) (rot-rotate (rot-aref *arc-rotations* k) n1)))
                     (when (<= (v2-cross n n2) min-sine)
                       (return))
                     (setf (v2-aref points point-count) (v2-mul-add v radius n))
                     (incf point-count)))
          (setf (v2-aref points point-count) (v2-mul-add v radius n2))
          (incf point-count)
          (b2-assert (<= point-count +buoyancy-max-points+))))
      point-count)))

(defun compute-outline-mass (points count)
  "b2ComputeOutlineMass (static): area (as mass), centroid and rotational
inertia about the centroid of the convex polygon POINTS. Four values."
  (declare (type (simple-array single-float (*)) points) (type fixnum count))
  (with-arithmetic (:f32)
    ;; Triangle fan about the first vertex. Relative coordinates keep precision.
    (vlet* (((origin v2) (v2-aref points 0))
            ((center v2) (v2 0f0 0f0)))
      (let ((area 0f0) (inertia 0f0))
        (declare (single-float area inertia))
        (loop for i from 1 below (- count 1)
              do (vlet* (((e1 v2) (v2- (v2-aref points i) origin))
                         ((e2 v2) (v2- (v2-aref points (+ i 1)) origin))
                         (d (v2-cross e1 e2))
                         (triangle-area (* 0.5f0 d)))
                   (setf area (+ area triangle-area))
                   (setf center (v2-mul-add center (/ triangle-area 3f0) (v2+ e1 e2)))
                   (let ((intx2 (+ (+ (* e1.x e1.x) (* e2.x e1.x)) (* e2.x e2.x)))
                         (inty2 (+ (+ (* e1.y e1.y) (* e2.y e1.y)) (* e2.y e2.y))))
                     (setf inertia (+ inertia (* (* (/ 0.25f0 3f0) d) (+ intx2 inty2)))))))
        (when (<= area 0f0)
          (return-from compute-outline-mass (values 0f0 0f0 0f0 0f0)))
        ;; Shift inertia from the fan origin to the centroid
        (setf center (v2-scale (/ 1f0 area) center))
        (multiple-value-call #'values
          area (v2+ origin center) (fmax 0f0 (- inertia (* area (v2-dot center center)))))))))

(defvfun compute-submerged-polygon (points count (plane plane single-float))
  "b2ComputeSubmergedPolygon (static): clip POINTS against PLANE and return the
mass data (four values, see COMPUTE-OUTLINE-MASS) of the part below the surface."
  (declare (type (simple-array single-float (*)) points) (type fixnum count))
  (with-buoyancy-points (clipped)
    (let ((clipped-count 0))
      (declare (type fixnum clipped-count))
      (with-arithmetic (:f32)
        ;; One clip edge of Sutherland-Hodgman
        (vlet* (((p1 v2) (v2-aref points (- count 1)))
                (s1 (plane-separation plane p1)))
          (dotimes (i count)
            (vlet* (((p2 v2) (v2-aref points i))
                    (s2 (plane-separation plane p2)))
              (unless (eq (< s1 0f0) (< s2 0f0))
                (let ((fraction (/ s1 (- s1 s2))))
                  (setf (v2-aref clipped clipped-count) (v2-lerp p1 p2 fraction))
                  (incf clipped-count)))
              (when (< s2 0f0)
                (setf (v2-aref clipped clipped-count) p2)
                (incf clipped-count))
              (setf p1 p2 s1 s2)))))
      (if (< clipped-count 3)
          (values 0f0 0f0 0f0 0f0)
          (compute-outline-mass clipped clipped-count)))))

(defvfun compute-submerged-circle (circle (plane plane single-float))
  "b2ComputeSubmergedCircle (static): four values, see COMPUTE-OUTLINE-MASS."
  (declare (type circle circle))
  (with-arithmetic (:f32)
    (let ((radius (circle-radius circle))
          (separation (plane-separation plane (circle-center circle))))
      (when (or (>= separation radius) (<= radius 0f0))
        (return-from %compute-submerged-circle (values 0f0 0f0 0f0 0f0)))
      (let ((rr (* radius radius)))
        (when (<= separation (- radius))
          (let ((mass (* +b2-pi+ rr)))
            (return-from %compute-submerged-circle
              (multiple-value-call #'values mass (circle-center circle) (* (* 0.5f0 rr) mass)))))
        ;; Circular segment below the surface, half angle measured from the downward normal
        (let* ((cosine (/ separation radius))
               (sine (fsqrt (fmax 0f0 (- 1f0 (* cosine cosine)))))
               (half-angle (atan2 sine cosine))
               (area (* rr (- half-angle (* sine cosine)))))
          (declare (single-float half-angle))
          (when (<= area 0f0)
            (return-from %compute-submerged-circle (values 0f0 0f0 0f0 0f0)))
          (let* ((center-distance (/ (* (* (* (* (* (/ 2f0 3f0) rr) radius) sine) sine) sine) area))
                 (sector-inertia (* (* (* 0.5f0 half-angle) rr) rr))
                 (triangle-area (* (* rr sine) cosine))
                 (triangle-inertia (* (/ triangle-area 6f0)
                                      (+ (* 2f0 rr) (* rr (- (* cosine cosine) (* sine sine))))))
                 (inertia (- (- sector-inertia triangle-inertia)
                             (* (* area center-distance) center-distance))))
            (multiple-value-call #'values
              area
              (v2-mul-sub (circle-center circle) center-distance (v2 plane.nx plane.ny))
              (fmax 0f0 inertia))))))))

(defvfun compute-submerged-capsule (capsule (plane plane single-float))
  "b2ComputeSubmergedCapsule (static): four values, see COMPUTE-OUTLINE-MASS."
  (declare (type capsule capsule))
  (with-arithmetic (:f32)
    (let* ((radius (capsule-radius capsule))
           (s1 (plane-separation plane (capsule-center1 capsule)))
           (s2 (plane-separation plane (capsule-center2 capsule))))
      (when (>= (fmin s1 s2) radius)
        (return-from %compute-submerged-capsule (values 0f0 0f0 0f0 0f0)))
      (multiple-value-bind (ax ay length)
          (v2-length-and-normalize (v2- (capsule-center2 capsule) (capsule-center1 capsule)))
        (declare (single-float ax ay length))
        (when (= length 0f0)
          (setf ax 1f0 ay 0f0))
        (vlet* ((half-length (* 0.5f0 length))
                ((center v2) (v2-lerp (capsule-center1 capsule) (capsule-center2 capsule) 0.5f0)))
          (when (<= (fmax s1 s2) (- radius))
            ;; The tessellated capsule is a rectangle plus two halves of a regular 32-gon,
            ;; so full submersion has a closed form that matches the clipped outline.
            (let* ((half-gon-area 1.560722576f0)
                   (half-gon-centroid 0.423048766f0)
                   (half-gon-inertia 0.775363147f0)
                   (rr (* radius radius))
                   (rectangle-area (* (* 4f0 half-length) radius))
                   (rectangle-inertia (/ (* rectangle-area
                                            (+ (* (* 4f0 half-length) half-length) (* 4f0 rr)))
                                         12f0))
                   (half-area (* half-gon-area rr))
                   (half-inertia (+ (* (* half-gon-inertia rr) rr)
                                    (* half-area
                                       (+ (* half-length half-length)
                                          (* (* (* 2f0 half-length) half-gon-centroid) radius))))))
              (return-from %compute-submerged-capsule
                (multiple-value-call #'values
                  (+ rectangle-area (* 2f0 half-area))
                  center
                  (+ rectangle-inertia (* 2f0 half-inertia))))))
          ;; Outline in the capsule frame from the static table.
          (vlet* (((q rot) (rot ax ay))
                  ((local-normal v2) (rot-inv-rotate q (v2 plane.nx plane.ny)))
                  (local-offset (- plane.offset (v2-dot (v2 plane.nx plane.ny) center))))
            (with-buoyancy-points (points)
              (dotimes (k (1+ +buoyancy-arc-count+))
                (vlet* (((d rot) (rot-aref *arc-rotations* k)))
                  (setf (v2-aref points k)
                        (v2 (+ half-length (* radius d.s)) (* (- radius) d.c))
                        (v2-aref points (+ (1+ +buoyancy-arc-count+) k))
                        (v2 (- (- half-length) (* radius d.s)) (* radius d.c)))))
              (multiple-value-bind (mass cx cy inertia)
                  (compute-submerged-polygon points (* 2 (1+ +buoyancy-arc-count+))
                                             (plane local-normal.x local-normal.y local-offset))
                (declare (single-float mass cx cy inertia))
                (multiple-value-call #'values
                  mass (v2+ center (rot-rotate q (v2 cx cy))) inertia)))))))))

(defvfun compute-submerged-rounded-polygon (polygon (plane plane single-float))
  "b2ComputeSubmergedRoundedPolygon (static): four values, see COMPUTE-OUTLINE-MASS."
  (declare (type polygon polygon))
  (let* ((count (polygon-count polygon))
         (vertices (polygon-vertices polygon))
         (min-separation (with-arithmetic (:f32) (plane-separation plane (v2-aref vertices 0))))
         (max-separation min-separation))
    (declare (single-float min-separation max-separation))
    (with-arithmetic (:f32)
      (loop for i from 1 below count
            do (let ((separation (plane-separation plane (v2-aref vertices i))))
                 (setf min-separation (fmin min-separation separation)
                       max-separation (fmax max-separation separation)))))
    (let ((radius (polygon-radius polygon)))
      (when (>= min-separation radius)
        (return-from %compute-submerged-rounded-polygon (values 0f0 0f0 0f0 0f0)))
      (when (= radius 0f0)
        (return-from %compute-submerged-rounded-polygon
          (if (<= max-separation 0f0)
              (compute-outline-mass vertices count)
              (compute-submerged-polygon vertices count plane))))
      (with-buoyancy-points (points)
        (let ((point-count (make-rounded-outline points vertices (polygon-normals polygon)
                                                 count radius)))
          (if (<= max-separation (- radius))
              (compute-outline-mass points point-count)
              (compute-submerged-polygon points point-count plane)))))))

(defvfun shape-submerged-mass (shape (transform xf) (water-normal v2 single-float)
                                     (water-position v2))
  "The submerged part of b2Shape_ApplyBuoyancy: the mass data (four values,
area as mass, in the body frame) of the part of SHAPE (circle, capsule or
polygon; on a body at world transform TRANSFORM) below the water surface."
  (declare (type shape shape)
           (type double-float transform.px transform.py water-position.x water-position.y)
           (type single-float transform.c transform.s))
  (vlet* (((local-normal v2) (with-arithmetic (:f32)
                               (rot-inv-rotate (xf-q transform) water-normal)))
          (local-offset (with-arithmetic (:f32)
                          (v2-dot water-normal
                                  (pos-sub water-position (v2 transform.px transform.py))))))
    (case (shape-type shape)
      (#.+circle-shape+
       (compute-submerged-circle (shape-circle shape)
                                 (plane local-normal.x local-normal.y local-offset)))
      (#.+capsule-shape+
       (compute-submerged-capsule (shape-capsule shape)
                                  (plane local-normal.x local-normal.y local-offset)))
      (t
       (compute-submerged-rounded-polygon (shape-polygon shape)
                                          (plane local-normal.x local-normal.y local-offset))))))

(defvfun buoyancy-force (submerged-mass (submerged-center v2 single-float)
                                        submerged-inertia (q rot single-float)
                                        (local-center v2 single-float) (v v2 single-float) w
                                        inv-mass inv-inertia inv-dt (gravity v2 single-float)
                                        density (water-velocity v2 single-float)
                                        linear-drag angular-drag)
  "The force of b2Shape_ApplyBuoyancy for submerged mass data (from
SHAPE-SUBMERGED-MASS) on a body with rotation Q, local center, velocities V
and W, inverse mass and inertia, in a world with INV-DT and GRAVITY: three
values, force x y and torque, to be added to the body sim."
  (declare (single-float submerged-mass submerged-inertia w inv-mass inv-inertia inv-dt
                         density linear-drag angular-drag))
  (with-arithmetic (:f32)
    (vlet* ((displaced-mass (* density submerged-mass))
            ((lever v2) (rot-rotate q (v2- submerged-center local-center)))
            ;; Weight of the displaced fluid acting at the center of buoyancy
            ((buoyancy-force v2) (v2-scale (- displaced-mass) gravity))
            ;; Linear drag scaled by displaced mass.
            ((point-velocity v2) (v2+ v (v2-cross-sv w lever))))
      (let ((linear-drag-coefficient (* linear-drag displaced-mass))
            (angular-drag-coefficient (* (* angular-drag density) submerged-inertia)))
        (declare (single-float linear-drag-coefficient angular-drag-coefficient))
        ;; Clamp the drag for stability. It should not bring velocity to zero in one step.
        (let* ((lever-squared (v2-length-squared lever))
               (k (+ inv-mass (* inv-inertia lever-squared))))
          (when (> k 0f0)
            (setf linear-drag-coefficient (fmin linear-drag-coefficient (/ inv-dt k))))
          (when (> inv-inertia 0f0)
            (let ((max-angular (- (/ inv-dt inv-inertia) (* linear-drag-coefficient lever-squared))))
              (setf angular-drag-coefficient
                    (fmin angular-drag-coefficient (fmax 0f0 max-angular))))))
        (vlet* (((drag-force v2) (v2-scale linear-drag-coefficient
                                           (v2- water-velocity point-velocity)))
                ((force v2) (v2+ buoyancy-force drag-force)))
          (let ((torque (v2-cross lever force)))
            ;; Heuristic rotational damping using the inertia of the displaced fluid.
            (setf torque (- torque (* angular-drag-coefficient w)))
            (values force.x force.y torque)))))))

(defvfun shape-apply-buoyancy (shape-id (water-normal v2 single-float) (water-position v2 double-float)
                                        density (water-velocity v2 single-float)
                                        linear-drag angular-drag wake)
  "b2Shape_ApplyBuoyancy: buoyancy and drag of water below the plane through
WATER-POSITION (a world position) with unit normal WATER-NORMAL, on a circle,
capsule or polygon of a dynamic body. Waits for a non-zero time step."
  (declare (single-float density linear-drag angular-drag))
  (unless (and (v2-valid-p water-normal) (v2-normalized-p water-normal)
               (pos-valid-p water-position)
               (valid-float-p density) (>= density 0f0)
               (v2-valid-p water-velocity)
               (valid-float-p linear-drag) (>= linear-drag 0f0)
               (valid-float-p angular-drag) (>= angular-drag 0f0))
    (b2-assert nil)
    (return-from %shape-apply-buoyancy nil))
  (let ((world (get-world (shape-id-world0 shape-id))))
    ;; Don't apply a force if there is a zero time step. This may delay the force for one time step.
    (when (or (null world) (= (world-inv-dt world) 0f0))
      (return-from %shape-apply-buoyancy nil))
    (let* ((shape (get-shape world shape-id))
           (shape-type (shape-type shape)))
      (unless (or (= shape-type +circle-shape+) (= shape-type +capsule-shape+)
                  (= shape-type +polygon-shape+))
        (return-from %shape-apply-buoyancy nil))
      (let ((body (body-array-ref (world-bodies world) (shape-body-id shape))))
        (when (or (/= (body-type body) +dynamic-body+) (= (body-set-index body) +disabled-set+))
          (return-from %shape-apply-buoyancy nil))
        (when (and (>= (body-set-index body) +first-sleeping-set+) (not wake))
          (return-from %shape-apply-buoyancy nil))
        (vlet* (((transform xf) (get-body-transform-quick world body)))
          (multiple-value-bind (mass cx cy inertia)
              (shape-submerged-mass shape transform water-normal water-position)
            (declare (single-float mass cx cy inertia))
            (when (<= mass 0f0)
              (return-from %shape-apply-buoyancy nil))
            (when (/= (body-set-index body) +awake-set+)
              (wake-body world body))
            (b2-assert (= (body-set-index body) +awake-set+))
            (let* ((sim (get-body-sim world body))
                   (states (%awake-state-data world))
                   (state-index (body-local-index body)))
              (multiple-value-bind (fx fy torque)
                  (buoyancy-force mass (v2 cx cy) inertia (xf-q transform)
                                  (body-sim-local-center sim)
                                  (body-state-linear-velocity states state-index)
                                  (body-state-angular-velocity states state-index)
                                  (body-sim-inv-mass sim) (body-sim-inv-inertia sim)
                                  (world-inv-dt world) (world-gravity world) density
                                  water-velocity linear-drag angular-drag)
                (declare (single-float fx fy torque))
                (setf (body-sim-force sim) (v2+ (body-sim-force sim) (v2 fx fy))
                      (body-sim-torque sim) (+ (body-sim-torque sim) torque)))))))))
  nil)
