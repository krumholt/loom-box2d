;;;; geometry.lisp -- shape construction, mass, bounds, point tests and casts (geometry.c, aabb.c)
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; Results that are box2d structs of more than a few scalars (b2Polygon,
;;;; b2MassData, b2CastOutput) are written into a destination object passed as
;;;; the last argument, which is returned. Small results (b2AABB, b2PlaneResult)
;;;; are multiple values.
;;;;
;;;; The shape casts, b2CastRayPolygon on rounded polygons, b2PointInPolygon and
;;;; the mover functions call into distance.c: MAKE-PROXY, SHAPE-CAST and
;;;; SHAPE-DISTANCE of src/distance.lisp, which loads after this file.

(in-package #:loom-box2d/internal)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(valid-ray-p compute-polygon-centroid
            make-polygon-from-hull make-offset-polygon make-offset-rounded-polygon
            make-square make-box make-rounded-box make-offset-box make-offset-rounded-box
            transform-polygon
            compute-circle-mass compute-capsule-mass compute-polygon-mass
            compute-circle-fat-aabb compute-capsule-fat-aabb compute-polygon-fat-aabb
            compute-segment-fat-aabb
            compute-circle-bounds compute-capsule-bounds compute-polygon-bounds
            compute-segment-bounds
            point-in-circle point-in-capsule point-in-polygon
            cast-ray-circle cast-ray-capsule cast-ray-segment cast-ray-polygon
            cast-shape-circle cast-shape-capsule cast-shape-segment cast-shape-polygon
            collide-mover-and-circle collide-mover-and-capsule
            collide-mover-and-polygon collide-mover-and-segment
            aabb-ray-cast
            +flt-epsilon+ +flt-max+)))

(declaim #.*optimize-default*)

(defconstant +flt-epsilon+ 1.1920929f-7 "FLT_EPSILON (twice CL's single-float-epsilon)")
(defconstant +flt-max+ most-positive-single-float "FLT_MAX")
(defconstant +b2-pi+ 3.14159265359f0 "B2_PI")

;;; ------------------------------------------------------------------ helpers

(defmacro with-point-arrays ((&rest names) &body body)
  "Bind each of NAMES to a zeroed, stack-allocated POINT-ARRAY (C's local
b2Vec2 name[B2_MAX_POLYGON_VERTICES])."
  `(let ,(loop for n in names
               collect `(,n (make-array ,(* 2 +max-polygon-vertices+)
                                        :element-type 'single-float :initial-element 0f0)))
     (declare (dynamic-extent ,@names) (type point-array ,@names))
     ,@body))

(declaim (inline reset-cast-output))
(defun reset-cast-output (output)
  "b2CastOutput output = { 0 }"
  (declare (type cast-output output))
  (setf (cast-output-normal output) (v2 0f0 0f0)
        (cast-output-point output) (v2 0f0 0f0)
        (cast-output-fraction output) 0f0
        (cast-output-iterations output) 0
        (cast-output-hit output) nil)
  output)

(declaim (inline reset-polygon))
(defun reset-polygon (polygon)
  "b2Polygon shape = { 0 }"
  (declare (type polygon polygon))
  (fill (polygon-vertices polygon) 0f0)
  (fill (polygon-normals polygon) 0f0)
  (setf (polygon-centroid polygon) (v2 0f0 0f0)
        (polygon-radius polygon) 0f0
        (polygon-count polygon) 0)
  polygon)

;;; ---------------------------------------------------------------- validity

(defun valid-ray-p (input)
  "b2IsValidRay: finite origin and translation, 0 <= max fraction < B2_HUGE.
Never signals, also on NaN or infinite input."
  (declare (type ray-cast-input input))
  (let ((max-fraction (ray-cast-input-max-fraction input)))
    (and (v2-valid-p (ray-cast-input-origin input))
         (v2-valid-p (ray-cast-input-translation input))
         (valid-float-p max-fraction)
         (<= 0f0 max-fraction)
         (< max-fraction (huge)))))

;;; ------------------------------------------------------------ construction

(defun compute-polygon-centroid (vertices count)
  "b2ComputePolygonCentroid (static in geometry.c): the centroid of the COUNT
vertices in the flat array VERTICES, as two values."
  (declare (type (simple-array single-float (*)) vertices) (type i32 count))
  (with-arithmetic (:f32)
    (vlet* (((center v2) (v2 0f0 0f0))
            ;; The first vertex is the reference point, to reduce round-off.
            ((origin v2) (v2-aref vertices 0)))
      (let ((area 0f0)
            (inv3 (/ 1f0 3f0)))
        (declare (type single-float area inv3))
        (loop for i of-type fixnum from 1 below (- count 1)
              do (vlet* (((e1 v2) (v2- (v2-aref vertices i) origin))
                         ((e2 v2) (v2- (v2-aref vertices (+ i 1)) origin))
                         (a (* 0.5f0 (v2-cross e1 e2))))
                   ;; Area weighted centroid
                   (setf center (v2-mul-add center (* a inv3) (v2+ e1 e2)))
                   (setf area (+ area a))))
        (b2-assert (> area +flt-epsilon+))
        (let ((inv-area (/ 1f0 area)))
          (setf center.x (* center.x inv-area)
                center.y (* center.y inv-area)))
        ;; Restore offset
        (v2+ origin center)))))

(defun compute-polygon-normals-and-centroid (polygon)
  "The common tail of b2MakePolygon and b2MakeOffsetRoundedPolygon."
  (declare (type polygon polygon))
  (let ((count (polygon-count polygon))
        (vs (polygon-vertices polygon))
        (ns (polygon-normals polygon)))
    (with-arithmetic (:f32)
      ;; Compute normals. Ensure the edges have non-zero length.
      (dotimes (i count)
        (let ((i2 (if (< (+ i 1) count) (+ i 1) 0)))
          (vlet* (((edge v2) (v2- (v2-aref vs i2) (v2-aref vs i))))
            (b2-assert (> (v2-dot edge edge) (* +flt-epsilon+ +flt-epsilon+)))
            (setf (v2-aref ns i) (v2-normalize (v2-cross-vs edge 1f0)))))))
    (setf (polygon-centroid polygon) (compute-polygon-centroid vs count))
    polygon))

(defun make-polygon-from-hull (hull radius polygon)
  "b2MakePolygon: the polygon of HULL with RADIUS, written into POLYGON.
Not named MAKE-POLYGON, which is the struct constructor. A hull of fewer than
3 points gives a 0.5 square, as box2d does without assertions."
  (declare (type hull hull) (type single-float radius) (type polygon polygon))
  (b2-assert (validate-hull hull))
  (when (< (hull-count hull) 3)
    ;; Handle a bad hull when assertions are disabled
    (return-from make-polygon-from-hull (make-square 0.5f0 polygon)))
  (reset-polygon polygon)
  (let ((count (hull-count hull))
        (vs (polygon-vertices polygon))
        (ps (hull-points hull)))
    (setf (polygon-count polygon) count
          (polygon-radius polygon) radius)
    (dotimes (i count)
      (setf (v2-aref vs i) (v2-aref ps i))))
  (compute-polygon-normals-and-centroid polygon))

(defvfun make-offset-rounded-polygon (hull (position v2 single-float) (rotation rot single-float)
                                           radius polygon)
  "b2MakeOffsetRoundedPolygon: the polygon of HULL moved by POSITION and
ROTATION, with RADIUS, written into POLYGON."
  (declare (type hull hull) (type single-float radius) (type polygon polygon))
  (b2-assert (validate-hull hull))
  (when (< (hull-count hull) 3)
    (return-from %make-offset-rounded-polygon (make-square 0.5f0 polygon)))
  (reset-polygon polygon)
  (let ((count (hull-count hull))
        (vs (polygon-vertices polygon))
        (ps (hull-points hull)))
    (setf (polygon-count polygon) count
          (polygon-radius polygon) radius)
    (dotimes (i count)
      (setf (v2-aref vs i) (xf-point (make-xf position rotation) (v2-aref ps i)))))
  (compute-polygon-normals-and-centroid polygon))

(defvfun make-offset-polygon (hull (position v2 single-float) (rotation rot single-float) polygon)
  "b2MakeOffsetPolygon: the polygon of HULL moved by POSITION and ROTATION,
written into POLYGON."
  (make-offset-rounded-polygon hull position rotation 0f0 polygon))

(defun make-box (half-width half-height polygon)
  "b2MakeBox: a box centred on the origin, written into POLYGON."
  (declare (type single-float half-width half-height) (type polygon polygon))
  (b2-assert (and (valid-float-p half-width) (> half-width 0f0)))
  (b2-assert (and (valid-float-p half-height) (> half-height 0f0)))
  (reset-polygon polygon)
  (let ((vs (polygon-vertices polygon))
        (ns (polygon-normals polygon)))
    (setf (polygon-count polygon) 4
          (v2-aref vs 0) (v2 (- half-width) (- half-height))
          (v2-aref vs 1) (v2 half-width (- half-height))
          (v2-aref vs 2) (v2 half-width half-height)
          (v2-aref vs 3) (v2 (- half-width) half-height)
          (v2-aref ns 0) (v2 0f0 -1f0)
          (v2-aref ns 1) (v2 1f0 0f0)
          (v2-aref ns 2) (v2 0f0 1f0)
          (v2-aref ns 3) (v2 -1f0 0f0)))
  polygon)

(defun make-square (half-width polygon)
  "b2MakeSquare: a square centred on the origin, written into POLYGON."
  (make-box half-width half-width polygon))

(defun make-rounded-box (half-width half-height radius polygon)
  "b2MakeRoundedBox: a rounded box centred on the origin, written into POLYGON."
  (declare (type single-float radius) (type polygon polygon))
  (b2-assert (and (valid-float-p radius) (>= radius 0f0)))
  (make-box half-width half-height polygon)
  (setf (polygon-radius polygon) radius)
  polygon)

(defvfun make-offset-rounded-box (half-width half-height (center v2 single-float)
                                             (rotation rot single-float) radius polygon)
  "b2MakeOffsetRoundedBox: a rounded box at CENTER rotated by ROTATION,
written into POLYGON."
  (declare (type single-float half-width half-height radius) (type polygon polygon))
  (b2-assert (and (valid-float-p radius) (>= radius 0f0)))
  (reset-polygon polygon)
  (let ((vs (polygon-vertices polygon))
        (ns (polygon-normals polygon))
        (nhw (- half-width))
        (nhh (- half-height)))
    (setf (polygon-count polygon) 4
          (v2-aref vs 0) (xf-point (make-xf center rotation) (v2 nhw nhh))
          (v2-aref vs 1) (xf-point (make-xf center rotation) (v2 half-width nhh))
          (v2-aref vs 2) (xf-point (make-xf center rotation) (v2 half-width half-height))
          (v2-aref vs 3) (xf-point (make-xf center rotation) (v2 nhw half-height))
          (v2-aref ns 0) (rot-rotate rotation (v2 0f0 -1f0))
          (v2-aref ns 1) (rot-rotate rotation (v2 1f0 0f0))
          (v2-aref ns 2) (rot-rotate rotation (v2 0f0 1f0))
          (v2-aref ns 3) (rot-rotate rotation (v2 -1f0 0f0))
          (polygon-radius polygon) radius
          (polygon-centroid polygon) center))
  polygon)

(defvfun make-offset-box (half-width half-height (center v2 single-float)
                                     (rotation rot single-float) polygon)
  "b2MakeOffsetBox: a box at CENTER rotated by ROTATION, written into POLYGON."
  (make-offset-rounded-box half-width half-height center rotation 0f0 polygon))

(defvfun transform-polygon ((transform xf single-float) polygon result)
  "b2TransformPolygon: POLYGON moved by TRANSFORM, written into RESULT (which
may be POLYGON itself)."
  (declare (type polygon polygon result) #.*optimize-hot*)
  (unless (eq polygon result)
    (replace (polygon-vertices result) (polygon-vertices polygon))
    (replace (polygon-normals result) (polygon-normals polygon))
    (setf (polygon-centroid result) (polygon-centroid polygon)
          (polygon-radius result) (polygon-radius polygon)
          (polygon-count result) (polygon-count polygon)))
  (let ((vs (polygon-vertices result))
        (ns (polygon-normals result)))
    (dotimes (i (polygon-count result))
      (setf (v2-aref vs i) (xf-point transform (v2-aref vs i))
            (v2-aref ns i) (rot-rotate (xf-q transform) (v2-aref ns i))))
    (setf (polygon-centroid result) (xf-point transform (polygon-centroid result))))
  result)

;;; -------------------------------------------------------------------- mass

(defvfun circle-mass-at ((center v2 single-float) radius density mass-data)
  "b2ComputeCircleMass of the circle at CENTER with RADIUS."
  (declare (type single-float radius density) (type mass-data mass-data))
  (let* ((rr (* radius radius))
         (mass (* (* density +b2-pi+) rr)))
    (setf (mass-data-mass mass-data) mass
          (mass-data-center mass-data) center
          ;; inertia about the center of mass
          (mass-data-rotational-inertia mass-data) (* (* mass 0.5f0) rr)))
  mass-data)

(defun compute-circle-mass (circle density mass-data)
  "b2ComputeCircleMass: written into MASS-DATA."
  (declare (type circle circle))
  (circle-mass-at (circle-center circle) (circle-radius circle) density mass-data))

(defvfun capsule-mass-of ((p1 v2 single-float) (p2 v2 single-float) radius density mass-data)
  "b2ComputeCapsuleMass of the capsule with centers P1, P2 and RADIUS."
  (declare (type single-float radius density) (type mass-data mass-data))
  (with-arithmetic (:f32)
    (let* ((rr (* radius radius))
           (length (v2-length (v2- p2 p1)))
           (ll (* length length))
           (circle-mass (* density (* (* +b2-pi+ radius) radius)))
           (box-mass (* density (* (* 2f0 radius) length)))
           ;; half circle centroid
           (lc (/ (* 4f0 radius) (* 3f0 +b2-pi+)))
           ;; half length of rectangular portion of capsule
           (h (* 0.5f0 length))
           (circle-inertia (* circle-mass (+ (+ (* 0.5f0 rr) (* h h)) (* (* 2f0 h) lc))))
           (box-inertia (/ (* box-mass (+ (* 4f0 rr) ll)) 12f0)))
      (setf (mass-data-mass mass-data) (+ circle-mass box-mass)
            (mass-data-center mass-data) (v2 (* 0.5f0 (+ p1.x p2.x)) (* 0.5f0 (+ p1.y p2.y)))
            (mass-data-rotational-inertia mass-data) (+ circle-inertia box-inertia))))
  mass-data)

(defun compute-capsule-mass (capsule density mass-data)
  "b2ComputeCapsuleMass: written into MASS-DATA."
  (declare (type capsule capsule))
  (capsule-mass-of (capsule-center1 capsule) (capsule-center2 capsule) (capsule-radius capsule)
                   density mass-data))

(defun compute-polygon-mass (polygon density mass-data)
  "b2ComputePolygonMass: written into MASS-DATA."
  (declare (type polygon polygon) (type single-float density) (type mass-data mass-data))
  (b2-assert (> (polygon-count polygon) 0))
  (let ((count (polygon-count polygon))
        (radius (polygon-radius polygon))
        (pv (polygon-vertices polygon))
        (pn (polygon-normals polygon)))
    (when (= count 1)
      (return-from compute-polygon-mass
        (circle-mass-at (v2-aref pv 0) radius density mass-data)))
    (when (= count 2)
      (return-from compute-polygon-mass
        (capsule-mass-of (v2-aref pv 0) (v2-aref pv 1) radius density mass-data)))
    (with-point-arrays (vertices)
      (with-arithmetic (:f32)
        (if (> radius 0f0)
            ;; Approximate mass of rounded polygons by pushing out the vertices.
            (let ((sqrt2 1.412f0))
              (dotimes (i count)
                (let ((j (if (= i 0) (- count 1) (- i 1))))
                  (vlet* (((mid v2) (v2-normalize (v2+ (v2-aref pn j) (v2-aref pn i)))))
                    (setf (v2-aref vertices i) (v2-mul-add (v2-aref pv i) (* sqrt2 radius) mid))))))
            (dotimes (i count)
              (setf (v2-aref vertices i) (v2-aref pv i))))
        (vlet* (((center v2) (v2 0f0 0f0))
                ;; The first vertex is the reference point, to reduce round-off.
                ((r v2) (v2-aref vertices 0)))
          (let ((area 0f0)
                (rotational-inertia 0f0)
                (inv3 (/ 1f0 3f0)))
            (declare (type single-float area rotational-inertia inv3))
            (loop for i of-type fixnum from 1 below (- count 1)
                  do (vlet* (((e1 v2) (v2- (v2-aref vertices i) r))
                             ((e2 v2) (v2- (v2-aref vertices (+ i 1)) r))
                             (d (v2-cross e1 e2))
                             (triangle-area (* 0.5f0 d)))
                       (setf area (+ area triangle-area))
                       ;; Area weighted centroid, r at origin
                       (setf center (v2-mul-add center (* triangle-area inv3) (v2+ e1 e2)))
                       (let ((intx2 (+ (+ (* e1.x e1.x) (* e2.x e1.x)) (* e2.x e2.x)))
                             (inty2 (+ (+ (* e1.y e1.y) (* e2.y e1.y)) (* e2.y e2.y))))
                         (setf rotational-inertia
                               (+ rotational-inertia (* (* (* 0.25f0 inv3) d) (+ intx2 inty2)))))))
            (let ((mass (* density area)))
              (b2-assert (> area +flt-epsilon+))
              (let ((inv-area (/ 1f0 area)))
                (setf center.x (* center.x inv-area)
                      center.y (* center.y inv-area)))
              (setf (mass-data-mass mass-data) mass
                    (mass-data-center mass-data) (v2+ r center)
                    ;; Inertia about r, shifted to the center of mass
                    (mass-data-rotational-inertia mass-data)
                    (- (* density rotational-inertia) (* mass (v2-dot center center))))
              ;; If this goes negative we are hosed
              (b2-assert (>= (mass-data-rotational-inertia mass-data) 0f0)))))))
    mass-data))

;;; ------------------------------------------------------------------ bounds
;;;
;;; AABBs are built in double and narrowed to float once, rounding outward.
;;; XF is a world transform: double position, single rotation.

(defmacro %fat-box (lx ly ux uy r)
  (let ((g (gensym "R")))
    `(let ((,g ,r))
       (aabb (round-down-float (- ,lx ,g)) (round-down-float (- ,ly ,g))
             (round-up-float (+ ,ux ,g)) (round-up-float (+ ,uy ,g))))))

(defmacro %wide-sum (a b)
  "(double)A + (double)B"
  `(+ (coerce ,a 'double-float) (coerce ,b 'double-float)))

;; MAYBE-INLINE: the per-step callers (via COMPUTE-FAT-SHAPE-AABB) declare them
;; INLINE, since a full call boxes the two doubles of XF.
(declaim (sb-ext:maybe-inline %compute-circle-fat-aabb %compute-capsule-fat-aabb
                              %compute-polygon-fat-aabb %compute-segment-fat-aabb))

(defvfun compute-circle-fat-aabb (circle (xf xf) extra)
  "b2ComputeCircleFatAABB (static in geometry.c): the bounds of CIRCLE under
world transform XF grown by EXTRA, as an AABB (four values). b2ComputeFatShapeAABB
(stage 2, needs b2Shape) dispatches to this and the three below."
  (declare (type circle circle) (type single-float extra)
           (type double-float xf.px xf.py) (type single-float xf.c xf.s)
           #.*optimize-hot*)
  (vlet* (((c v2) (wxf-point xf (circle-center circle)))
          (r (%wide-sum (circle-radius circle) extra)))
    (%fat-box c.x c.y c.x c.y r)))

(defvfun compute-capsule-fat-aabb (capsule (xf xf) extra)
  "b2ComputeCapsuleFatAABB (static in geometry.c): see COMPUTE-CIRCLE-FAT-AABB."
  (declare (type capsule capsule) (type single-float extra)
           (type double-float xf.px xf.py) (type single-float xf.c xf.s)
           #.*optimize-hot*)
  (vlet* (((v1 v2) (wxf-point xf (capsule-center1 capsule)))
          ((v2 v2) (wxf-point xf (capsule-center2 capsule)))
          (r (%wide-sum (capsule-radius capsule) extra)))
    (%fat-box (fmin v1.x v2.x) (fmin v1.y v2.y) (fmax v1.x v2.x) (fmax v1.y v2.y) r)))

(defvfun compute-polygon-fat-aabb (polygon (xf xf) extra)
  "b2ComputePolygonFatAABB (static in geometry.c): see COMPUTE-CIRCLE-FAT-AABB."
  (declare (type polygon polygon) (type single-float extra)
           (type double-float xf.px xf.py) (type single-float xf.c xf.s)
           #.*optimize-hot*)
  (b2-assert (> (polygon-count polygon) 0))
  (let ((vs (polygon-vertices polygon)))
    (vlet* (((v v2) (wxf-point xf (v2-aref vs 0))))
      (let ((lx v.x) (ly v.y) (ux v.x) (uy v.y))
        (declare (type double-float lx ly ux uy))
        (loop for i of-type fixnum from 1 below (polygon-count polygon)
              do (setf v (wxf-point xf (v2-aref vs i)))
                 (setf lx (fmin v.x lx)
                       ly (fmin v.y ly)
                       ux (fmax v.x ux)
                       uy (fmax v.y uy)))
        (%fat-box lx ly ux uy (%wide-sum (polygon-radius polygon) extra))))))

(defvfun compute-segment-fat-aabb (segment (xf xf) extra)
  "b2ComputeSegmentFatAABB (static in geometry.c): see COMPUTE-CIRCLE-FAT-AABB."
  (declare (type segment segment) (type single-float extra)
           (type double-float xf.px xf.py) (type single-float xf.c xf.s)
           #.*optimize-hot*)
  (vlet* (((v1 v2) (wxf-point xf (segment-point1 segment)))
          ((v2 v2) (wxf-point xf (segment-point2 segment)))
          (e (coerce extra 'double-float)))
    (%fat-box (fmin v1.x v2.x) (fmin v1.y v2.y) (fmax v1.x v2.x) (fmax v1.y v2.y) e)))

(defvfun compute-circle-bounds (circle (xf xf))
  "b2ComputeCircleBounds: the AABB (four values) of CIRCLE under world transform XF."
  (compute-circle-fat-aabb circle xf 0f0))

(defvfun compute-capsule-bounds (capsule (xf xf))
  "b2ComputeCapsuleBounds: the AABB (four values) of CAPSULE under world transform XF."
  (compute-capsule-fat-aabb capsule xf 0f0))

(defvfun compute-polygon-bounds (polygon (xf xf))
  "b2ComputePolygonBounds: the AABB (four values) of POLYGON under world transform XF."
  (compute-polygon-fat-aabb polygon xf 0f0))

(defvfun compute-segment-bounds (segment (xf xf))
  "b2ComputeSegmentBounds: the AABB (four values) of SEGMENT under world transform XF."
  (compute-segment-fat-aabb segment xf 0f0))

;;; ------------------------------------------------------------ point tests

(defvfun point-in-circle (circle (point v2 single-float))
  "b2PointInCircle"
  (declare (type circle circle))
  (let ((r (circle-radius circle)))
    (<= (v2-distance-squared point (circle-center circle)) (* r r))))

(defvfun point-in-capsule (capsule (point v2 single-float))
  "b2PointInCapsule"
  (declare (type capsule capsule))
  (with-arithmetic (:f32)
    (let ((rr (* (capsule-radius capsule) (capsule-radius capsule))))
      (vlet* (((p1 v2) (capsule-center1 capsule))
              ((p2 v2) (capsule-center2 capsule))
              ((d v2) (v2- p2 p1))
              (dd (v2-dot d d)))
        (if (= dd 0f0)
            ;; Capsule is really a circle
            (<= (v2-distance-squared point p1) rr)
            ;; Closest point on capsule segment: c = p1 + t d
            (let ((tt (clamp (/ (v2-dot (v2- point p1) d) dd) 0f0 1f0)))
              (<= (v2-distance-squared point (v2-mul-add p1 tt d)) rr)))))))

(defmacro with-identity-distance-input ((input proxy-a proxy-b) &body body)
  "Bind INPUT to a stack-allocated b2DistanceInput of PROXY-A and PROXY-B at
the identity transform, without radii."
  `(let ((,input (make-distance-input :proxy-a ,proxy-a :proxy-b ,proxy-b)))
     (declare (dynamic-extent ,input))
     (setf (distance-input-transform ,input) (xf 0f0 0f0 1f0 0f0)
           (distance-input-use-radii ,input) nil)
     ,@body))

(defvfun point-in-polygon (polygon (point v2 single-float))
  "b2PointInPolygon (uses SHAPE-DISTANCE)."
  (declare (type polygon polygon))
  (let ((proxy-a (make-shape-proxy))
        (proxy-b (make-shape-proxy)))
    (declare (dynamic-extent proxy-a proxy-b))
    (with-point-arrays (pts)
      (setf (v2-aref pts 0) point)
      (make-proxy (polygon-vertices polygon) (polygon-count polygon) 0f0 proxy-a)
      (make-proxy pts 1 0f0 proxy-b))
    (with-identity-distance-input (input proxy-a proxy-b)
      (let ((cache (make-simplex-cache))
            (output (make-distance-output)))
        (declare (dynamic-extent cache output))
        (shape-distance input cache output)
        (<= (distance-output-distance output) (polygon-radius polygon))))))

;;; -------------------------------------------------------------- ray casts

(defvfun cast-ray-circle-at ((p v2 single-float) radius input output)
  "b2CastRayCircle on the circle at P with RADIUS."
  (declare (type single-float radius) (type ray-cast-input input) (type cast-output output)
           #.*optimize-hot*)
  (b2-assert (valid-ray-p input))
  (reset-cast-output output)
  (with-arithmetic (:f32)
    (multiple-value-bind (dx dy length) (v2-length-and-normalize (ray-cast-input-translation input))
      (declare (type single-float dx dy length))
      (vlet* (;; Shift ray so circle center is the origin
              ((s v2) (v2- (ray-cast-input-origin input) p))
              (rr (* radius radius))
              ((d v2) (v2 dx dy)))
        (when (= length 0f0)
          ;; zero length ray
          (when (< (v2-length-squared s) rr)
            ;; initial overlap
            (setf (cast-output-point output) (ray-cast-input-origin input)
                  (cast-output-hit output) t))
          (return-from %cast-ray-circle-at output))
        ;; Find closest point on ray to origin: solve dot(s + t * d, d) = 0
        (vlet* ((tt (- (v2-dot s d)))
                ;; c is the closest point on the line to the origin
                ((c v2) (v2-mul-add s tt d))
                (cc (v2-dot c c)))
          (when (> cc rr)
            ;; closest point is outside the circle
            (return-from %cast-ray-circle-at output))
          ;; Pythagoras
          (let* ((h (sqrt (the (single-float 0f0) (- rr cc))))
                 (fraction (- tt h)))
            (when (or (< fraction 0f0)
                      (< (* (ray-cast-input-max-fraction input) length) fraction))
              ;; intersection is outside the range of the ray segment
              (when (< (v2-length-squared s) rr)
                ;; initial overlap
                (setf (cast-output-point output) (ray-cast-input-origin input)
                      (cast-output-hit output) t))
              (return-from %cast-ray-circle-at output))
            ;; hit point relative to center
            (vlet* (((hit-point v2) (v2-mul-add s fraction d))
                    ((normal v2) (v2-normalize hit-point)))
              (setf (cast-output-fraction output) (/ fraction length)
                    (cast-output-normal output) normal
                    (cast-output-point output) (v2-mul-add p radius normal)
                    (cast-output-hit output) t)
              output)))))))

(defun cast-ray-circle (circle input output)
  "b2CastRayCircle: written into OUTPUT (a CAST-OUTPUT)."
  (declare (type circle circle))
  (cast-ray-circle-at (circle-center circle) (circle-radius circle) input output))

(defun cast-ray-capsule (capsule input output)
  "b2CastRayCapsule: written into OUTPUT (a CAST-OUTPUT)."
  (declare (type capsule capsule) (type ray-cast-input input) (type cast-output output)
           #.*optimize-hot*)
  (b2-assert (valid-ray-p input))
  (reset-cast-output output)
  (with-arithmetic (:f32)
    (vlet* (((v1 v2) (capsule-center1 capsule))
            ((v2 v2) (capsule-center2 capsule))
            (radius (capsule-radius capsule)))
      (multiple-value-bind (ax ay capsule-length) (v2-length-and-normalize (v2- v2 v1))
        (declare (type single-float ax ay capsule-length))
        (when (< capsule-length +flt-epsilon+)
          ;; Capsule is really a circle
          (return-from cast-ray-capsule (cast-ray-circle-at v1 radius input output)))
        (vlet* (((a v2) (v2 ax ay))
                ((p1 v2) (ray-cast-input-origin input))
                ((d v2) (ray-cast-input-translation input))
                ;; Ray from capsule start to ray start
                ((q v2) (v2- p1 v1))
                (qa (v2-dot q a))
                ;; Vector to ray start that is perpendicular to capsule axis
                ((qp v2) (v2-mul-add q (- qa) a)))
          ;; Does the ray start within the infinite length capsule?
          (when (< (v2-dot qp qp) (* radius radius))
            (when (< qa 0f0)
              ;; start point behind capsule segment
              (return-from cast-ray-capsule (cast-ray-circle-at v1 radius input output)))
            (when (> qa capsule-length)
              ;; start point ahead of capsule segment
              (return-from cast-ray-capsule (cast-ray-circle-at v2 radius input output)))
            ;; ray starts inside capsule -> no hit
            (setf (cast-output-point output) (ray-cast-input-origin input)
                  (cast-output-hit output) t)
            (return-from cast-ray-capsule output))
          (multiple-value-bind (ux uy ray-length) (v2-length-and-normalize d)
            (declare (type single-float ux uy ray-length))
            (vlet* (;; Perpendicular to capsule axis, pointing right
                    ((n v2) (v2 a.y (- a.x)))
                    ((u v2) (v2 ux uy))
                    ;; Cramer's rule [a -u]
                    (den (+ (* (- a.x) u.y) (* u.x a.y))))
              (when (and (< (- +flt-epsilon+) den) (< den +flt-epsilon+))
                ;; Ray is parallel to capsule and outside infinite length capsule
                (return-from cast-ray-capsule output))
              (vlet* (((b1 v2) (v2-mul-sub q radius n))
                      ((b2 v2) (v2-mul-add q radius n))
                      (inv-den (/ 1f0 den))
                      ;; Cramer's rule [a b1]
                      (s21 (* (- (* a.x b1.y) (* b1.x a.y)) inv-den))
                      ;; Cramer's rule [a b2]
                      (s22 (* (- (* a.x b2.y) (* b2.x a.y)) inv-den))
                      (s2 0f0)
                      ((b v2) (v2 0f0 0f0)))
                (declare (type single-float s2))
                (if (< s21 s22)
                    (setf s2 s21
                          b b1)
                    (setf s2 s22
                          b b2
                          n (v2-neg n)))
                (when (or (< s2 0f0) (< (* (ray-cast-input-max-fraction input) ray-length) s2))
                  (return-from cast-ray-capsule output))
                ;; Cramer's rule [b -u]
                (let ((s1 (* (+ (* (- b.x) u.y) (* u.x b.y)) inv-den)))
                  (cond ((< s1 0f0)
                         ;; ray passes behind capsule segment
                         (cast-ray-circle-at v1 radius input output))
                        ((< capsule-length s1)
                         ;; ray passes ahead of capsule segment
                         (cast-ray-circle-at v2 radius input output))
                        (t
                         ;; ray hits capsule side
                         (setf (cast-output-fraction output) (/ s2 ray-length)
                               (cast-output-point output)
                               (v2+ (v2-lerp v1 v2 (/ s1 capsule-length)) (v2-scale radius n))
                               (cast-output-normal output) n
                               (cast-output-hit output) t)
                         output)))))))))))

(defun cast-ray-segment (segment input one-sided output)
  "b2CastRaySegment: ray against a line segment, written into OUTPUT. With
ONE-SIDED, a ray starting left of point1 -> point2 does not hit."
  (declare (type segment segment) (type ray-cast-input input) (type cast-output output)
           #.*optimize-hot*)
  (reset-cast-output output)
  (with-arithmetic (:f32)
    (vlet* (((p1 v2) (ray-cast-input-origin input))
            ((d v2) (ray-cast-input-translation input))
            ((v1 v2) (segment-point1 segment))
            ((v2 v2) (segment-point2 segment)))
      (when (and one-sided (< (v2-cross (v2- p1 v1) (v2- v2 v1)) 0f0))
        ;; Skip left-side collision
        (return-from cast-ray-segment output))
      (multiple-value-bind (ex ey length) (v2-length-and-normalize (v2- v2 v1))
        (declare (type single-float ex ey length))
        (when (= length 0f0)
          (return-from cast-ray-segment output))
        (vlet* (((e-unit v2) (v2 ex ey))
                ;; Normal points to the right, looking from v1 towards v2
                ((normal v2) (v2-right-perp e-unit))
                ;; Intersect ray with infinite segment using normal
                (numerator (v2-dot normal (v2- v1 p1)))
                (denominator (v2-dot normal d)))
          (when (= denominator 0f0)
            ;; parallel
            (return-from cast-ray-segment output))
          (let ((tt (/ numerator denominator)))
            (when (or (< tt 0f0) (< (ray-cast-input-max-fraction input) tt))
              ;; out of ray range
              (return-from cast-ray-segment output))
            ;; Intersection point on infinite segment
            (vlet* (((p v2) (v2-mul-add p1 tt d))
                    ;; Position of p along segment
                    (s (v2-dot (v2- p v1) e-unit)))
              (when (or (< s 0f0) (< length s))
                ;; out of segment range
                (return-from cast-ray-segment output))
              (when (> numerator 0f0)
                (setf normal (v2-neg normal)))
              (setf (cast-output-fraction output) tt
                    (cast-output-point output) p
                    (cast-output-normal output) normal
                    (cast-output-hit output) t)
              output)))))))

(defun cast-proxy-a (points count radius proxy-b translation-x translation-y max-fraction
                     can-encroach output)
  "The common part of b2CastRayPolygon (rounded) and b2CastShape*: SHAPE-CAST
of PROXY-B against the proxy of POINTS / COUNT / RADIUS, at the identity."
  (declare (type single-float radius translation-x translation-y max-fraction)
           (type shape-proxy proxy-b))
  (let ((proxy-a (make-shape-proxy)))
    (declare (dynamic-extent proxy-a))
    (make-proxy points count radius proxy-a)
    (let ((pair (make-shape-cast-pair-input :proxy-a proxy-a :proxy-b proxy-b)))
      (declare (dynamic-extent pair))
      (setf (shape-cast-pair-input-transform pair) (xf 0f0 0f0 1f0 0f0)
            (shape-cast-pair-input-translation-b pair) (v2 translation-x translation-y)
            (shape-cast-pair-input-max-fraction pair) max-fraction
            (shape-cast-pair-input-can-encroach pair) can-encroach)
      (shape-cast pair output))))

(defun cast-ray-polygon (polygon input output)
  "b2CastRayPolygon: written into OUTPUT (a CAST-OUTPUT). A rounded polygon is
cast with SHAPE-CAST."
  (declare (type polygon polygon) (type ray-cast-input input) (type cast-output output)
           #.*optimize-hot*)
  (b2-assert (valid-ray-p input))
  (unless (= (polygon-radius polygon) 0f0)
    (let ((proxy-b (make-shape-proxy)))
      (declare (dynamic-extent proxy-b))
      (with-point-arrays (pts)
        (setf (v2-aref pts 0) (ray-cast-input-origin input))
        (make-proxy pts 1 0f0 proxy-b))
      (return-from cast-ray-polygon
        (multiple-value-call #'cast-proxy-a
          (polygon-vertices polygon) (polygon-count polygon) (polygon-radius polygon) proxy-b
          (ray-cast-input-translation input) (ray-cast-input-max-fraction input) nil output))))
  (reset-cast-output output)
  (with-arithmetic (:f32)
    (let ((vs (polygon-vertices polygon))
          (ns (polygon-normals polygon)))
      ;; Shift all math to the first vertex since the polygon may be far from the origin.
      (vlet* (((base v2) (v2-aref vs 0))
              ((p1 v2) (v2- (ray-cast-input-origin input) base))
              ((d v2) (ray-cast-input-translation input)))
        (let ((lower 0f0)
              (upper (ray-cast-input-max-fraction input))
              (index -1))
          (declare (type single-float lower upper) (type fixnum index))
          (dotimes (edge-index (polygon-count polygon))
            ;; p = p1 + a * d, dot(normal, p - v) = 0
            (vlet* (((vertex v2) (v2- (v2-aref vs edge-index) base))
                    (numerator (v2-dot (v2-aref ns edge-index) (v2- vertex p1)))
                    (denominator (v2-dot (v2-aref ns edge-index) d)))
              (if (= denominator 0f0)
                  ;; Parallel and runs outside edge
                  (when (< numerator 0f0)
                    (return-from cast-ray-polygon output))
                  ;; lower < numerator / denominator, without the division
                  (cond ((and (< denominator 0f0) (< numerator (* lower denominator)))
                         ;; The segment enters this half-space.
                         (setf lower (/ numerator denominator)
                               index edge-index))
                        ((and (> denominator 0f0) (< numerator (* upper denominator)))
                         ;; The segment exits this half-space.
                         (setf upper (/ numerator denominator)))))
              (when (< upper lower)
                ;; Ray misses
                (return-from cast-ray-polygon output))))
          (b2-assert (and (<= 0f0 lower) (<= lower (ray-cast-input-max-fraction input))))
          (cond ((>= index 0)
                 (setf (cast-output-fraction output) lower
                       (cast-output-normal output) (v2-aref ns index)
                       (cast-output-point output) (v2-mul-add (ray-cast-input-origin input) lower d)
                       (cast-output-hit output) t))
                (t
                 ;; initial overlap
                 (setf (cast-output-point output) (ray-cast-input-origin input)
                       (cast-output-hit output) t)))
          output)))))

;;; ------------------------------------------------------------ shape casts

(defmacro %cast-shape (points count radius input output)
  (let ((in (gensym "INPUT")))
    `(let ((,in ,input))
       (declare (type shape-cast-input ,in))
       (multiple-value-call #'cast-proxy-a ,points ,count ,radius
         (shape-cast-input-proxy ,in) (shape-cast-input-translation ,in)
         (shape-cast-input-max-fraction ,in) (shape-cast-input-can-encroach ,in) ,output))))

(defun cast-shape-circle (circle input output)
  "b2CastShapeCircle: cast the proxy of INPUT (a SHAPE-CAST-INPUT) against
CIRCLE, written into OUTPUT (a CAST-OUTPUT). Uses SHAPE-CAST."
  (declare (type circle circle))
  (with-point-arrays (pts)
    (setf (v2-aref pts 0) (circle-center circle))
    (%cast-shape pts 1 (circle-radius circle) input output)))

(defun cast-shape-capsule (capsule input output)
  "b2CastShapeCapsule: see CAST-SHAPE-CIRCLE."
  (declare (type capsule capsule))
  (with-point-arrays (pts)
    (setf (v2-aref pts 0) (capsule-center1 capsule)
          (v2-aref pts 1) (capsule-center2 capsule))
    (%cast-shape pts 2 (capsule-radius capsule) input output)))

(defun cast-shape-segment (segment input output)
  "b2CastShapeSegment: see CAST-SHAPE-CIRCLE."
  (declare (type segment segment))
  (with-point-arrays (pts)
    (setf (v2-aref pts 0) (segment-point1 segment)
          (v2-aref pts 1) (segment-point2 segment))
    (%cast-shape pts 2 0f0 input output)))

(defun cast-shape-polygon (polygon input output)
  "b2CastShapePolygon: see CAST-SHAPE-CIRCLE."
  (declare (type polygon polygon))
  (%cast-shape (polygon-vertices polygon) (polygon-count polygon) (polygon-radius polygon)
               input output))

;;; ------------------------------------------------------------------ mover

(defun collide-mover (points count radius mover total-radius)
  "The body of b2CollideMoverAnd*: distance from the proxy of POINTS / COUNT /
RADIUS to the MOVER capsule. Returns the b2PlaneResult as six values: plane
normal x y, plane offset, point x y, hit."
  (declare (type capsule mover) (type single-float radius total-radius))
  (let ((proxy-a (make-shape-proxy))
        (proxy-b (make-shape-proxy)))
    (declare (dynamic-extent proxy-a proxy-b))
    (make-proxy points count radius proxy-a)
    (with-point-arrays (pts)
      (setf (v2-aref pts 0) (capsule-center1 mover)
            (v2-aref pts 1) (capsule-center2 mover))
      (make-proxy pts 2 (capsule-radius mover) proxy-b))
    (with-identity-distance-input (input proxy-a proxy-b)
      (let ((cache (make-simplex-cache))
            (output (make-distance-output)))
        (declare (dynamic-extent cache output))
        (shape-distance input cache output)
        (let ((distance (distance-output-distance output)))
          (if (<= distance total-radius)
              (multiple-value-call #'values
                (distance-output-normal output) (- total-radius distance)
                (distance-output-point-a output) t)
              (values 0f0 0f0 0f0 0f0 0f0 nil)))))))

(defun collide-mover-and-circle (mover circle)
  "b2CollideMoverAndCircle: the b2PlaneResult as six values: plane normal
x y, plane offset, point x y, hit. Uses SHAPE-DISTANCE."
  (declare (type capsule mover) (type circle circle))
  (with-point-arrays (pts)
    (setf (v2-aref pts 0) (circle-center circle))
    (collide-mover pts 1 0f0 mover (+ (capsule-radius mover) (circle-radius circle)))))

(defun collide-mover-and-capsule (mover capsule)
  "b2CollideMoverAndCapsule: see COLLIDE-MOVER-AND-CIRCLE."
  (declare (type capsule mover capsule))
  (with-point-arrays (pts)
    (setf (v2-aref pts 0) (capsule-center1 capsule)
          (v2-aref pts 1) (capsule-center2 capsule))
    (collide-mover pts 2 0f0 mover (+ (capsule-radius mover) (capsule-radius capsule)))))

(defun collide-mover-and-polygon (mover polygon)
  "b2CollideMoverAndPolygon: see COLLIDE-MOVER-AND-CIRCLE."
  (declare (type capsule mover) (type polygon polygon))
  (collide-mover (polygon-vertices polygon) (polygon-count polygon) (polygon-radius polygon)
                 mover (+ (capsule-radius mover) (polygon-radius polygon))))

(defun collide-mover-and-segment (mover segment)
  "b2CollideMoverAndSegment: see COLLIDE-MOVER-AND-CIRCLE."
  (declare (type capsule mover) (type segment segment))
  (with-point-arrays (pts)
    (setf (v2-aref pts 0) (segment-point1 segment)
          (v2-aref pts 1) (segment-point2 segment))
    (collide-mover pts 2 0f0 mover (capsule-radius mover))))

;;; ---------------------------------------------------------------- aabb.h

(defmacro offset-aabb (box origin)
  "b2OffsetAABB: the single-float BOX (a form of four values, relative to
ORIGIN) lifted to the world by ORIGIN (a form of two doubles), rounded
outward: lower bounds down, upper bounds up. Four values; BOX is evaluated
first."
  (let ((lx (gensym "LX")) (ly (gensym "LY")) (ux (gensym "UX")) (uy (gensym "UY"))
        (ox (gensym "OX")) (oy (gensym "OY")))
    `(multiple-value-bind (,lx ,ly ,ux ,uy) ,box
       (multiple-value-bind (,ox ,oy) ,origin
         (declare (type double-float ,ox ,oy) (type single-float ,lx ,ly ,ux ,uy))
         (values (round-down-float (+ ,ox (coerce ,lx 'double-float)))
                 (round-down-float (+ ,oy (coerce ,ly 'double-float)))
                 (round-up-float (+ ,ox (coerce ,ux 'double-float)))
                 (round-up-float (+ ,oy (coerce ,uy 'double-float))))))))

;;; ---------------------------------------------------------------- aabb.c

(defvfun aabb-ray-cast ((a aabb single-float) (p1 v2 single-float) (p2 v2 single-float) output)
  "b2AABB_RayCast: the segment P1 -> P2 against box A (radius not handled),
written into OUTPUT (a CAST-OUTPUT). No hit if P1 is inside A."
  (declare (type cast-output output) #.*optimize-hot*)
  (reset-cast-output output)
  (with-arithmetic (:f32)
    (let ((t-min (- +flt-max+))
          (t-max +flt-max+)
          (normal-x 0f0)
          (normal-y 0f0))
      (declare (type single-float t-min t-max normal-x normal-y))
      (vlet* (((p v2) p1)
              ((d v2) (v2- p2 p1))
              ((abs-d v2) (v2-abs d)))
        ;; x-coordinate
        (if (< abs-d.x +flt-epsilon+)
            ;; parallel
            (when (or (< p.x a.lx) (< a.ux p.x))
              (return-from %aabb-ray-cast output))
            (let* ((inv-d (/ 1f0 d.x))
                   (t1 (* (- a.lx p.x) inv-d))
                   (t2 (* (- a.ux p.x) inv-d))
                   ;; Sign of the normal vector.
                   (s -1f0))
              (declare (type single-float t1 t2 s))
              (when (> t1 t2)
                (rotatef t1 t2)
                (setf s 1f0))
              ;; Push the min up
              (when (> t1 t-min)
                (setf normal-y 0f0
                      normal-x s
                      t-min t1))
              ;; Pull the max down
              (setf t-max (fmin t-max t2))
              (when (> t-min t-max)
                (return-from %aabb-ray-cast output))))
        ;; y-coordinate
        (if (< abs-d.y +flt-epsilon+)
            ;; parallel
            (when (or (< p.y a.ly) (< a.uy p.y))
              (return-from %aabb-ray-cast output))
            (let* ((inv-d (/ 1f0 d.y))
                   (t1 (* (- a.ly p.y) inv-d))
                   (t2 (* (- a.uy p.y) inv-d))
                   (s -1f0))
              (declare (type single-float t1 t2 s))
              (when (> t1 t2)
                (rotatef t1 t2)
                (setf s 1f0))
              (when (> t1 t-min)
                (setf normal-x 0f0
                      normal-y s
                      t-min t1))
              (setf t-max (fmin t-max t2))
              (when (> t-min t-max)
                (return-from %aabb-ray-cast output))))
        ;; Does the ray start inside the box?
        (when (< t-min 0f0)
          (return-from %aabb-ray-cast output))
        ;; Does the ray intersect beyond the segment length?
        (when (< 1f0 t-min)
          (return-from %aabb-ray-cast output))
        ;; Intersection.
        (setf (cast-output-fraction output) t-min
              (cast-output-normal output) (v2 normal-x normal-y)
              (cast-output-point output) (v2-lerp p1 p2 t-min)
              (cast-output-hit output) t)
        output))))
