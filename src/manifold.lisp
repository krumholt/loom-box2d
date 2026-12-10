;;;; manifold.lisp -- contact manifolds between pairs of shapes (manifold.c)
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; At this box2d revision every b2Collide* function takes the two shapes and
;;;; the single-float transform of B relative to A (b2Transform xf) and returns
;;;; a b2LocalManifold in frame A. Here each is a DEFVFUN
;;;;
;;;;   (collide-polygons polygon-a polygon-b xf manifold)
;;;;
;;;; whose XF is a composite (px py c s) and whose last argument is the
;;;; destination LOCAL-MANIFOLD. The destination is filled completely, as the
;;;; C value is: normal, point count and both points (point, separation, id),
;;;; including the fields of a point beyond POINT-COUNT, which box2d leaves
;;;; zero or (after the vertex-vertex override of b2CollidePolygons) holding the
;;;; clipped point. It is returned.
;;;;
;;;; Structure differs from the C where it saves allocation and copies:
;;;;  - the polygon routines work on the flat vertex/normal arrays rather than on
;;;;    b2Polygon values; b2MakeCapsule writes into stack-allocated arrays;
;;;;  - b2FindMaxSeparation returns (values separation edge-index);
;;;;  - b2ClassifyNormal is a local macro over the b2ChainSegmentParams values;
;;;;  - b2CollideChainSegmentAndPolygon calls the GJK of distance.lisp directly
;;;;    (b2ComputeShapeDistance with useRadii false and an identity transform
;;;;    computes exactly that).
;;;; b2FindMaxSeparation follows box2d's SSE2 branch (taken on x86-64, where
;;;; B2_SIMD_SSE2 is always defined) for polygons of up to four vertices, with
;;;; the MINPS/MAXPS semantics of FMIN/FMAX. For finite inputs it agrees with
;;;; the scalar loop except in the sign of a zero separation, which is only
;;;; ever compared. The arithmetic is box2d's, operation for operation.

(in-package #:loom-box2d/internal)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(make-id
            collide-circles collide-capsule-and-circle collide-segment-and-circle
            collide-polygon-and-circle collide-capsules collide-segment-and-capsule
            collide-polygon-and-capsule collide-polygons collide-segment-and-polygon
            collide-chain-segment-and-circle collide-chain-segment-and-capsule
            collide-chain-segment-and-polygon)))

(declaim #.*optimize-default*)

;;; ------------------------------------------------------------------ helpers

(defmacro make-id (a b)
  "B2_MAKE_ID: (uint8_t)A << 8 | (uint8_t)B"
  `(logior (ash (ldb (byte 8 0) ,a) 8) (ldb (byte 8 0) ,b)))

(declaim (inline clear-local-manifold))
(defun clear-local-manifold (manifold)
  "b2LocalManifold manifold = { 0 }"
  (declare (type local-manifold manifold))
  (setf (local-manifold-normal manifold) (v2 0f0 0f0)
        (local-manifold-point-count manifold) 0)
  (let ((mp (local-manifold-point1 manifold)))
    (setf (local-manifold-point-point mp) (v2 0f0 0f0)
          (local-manifold-point-separation mp) 0f0
          (local-manifold-point-id mp) 0))
  (let ((mp (local-manifold-point2 manifold)))
    (setf (local-manifold-point-point mp) (v2 0f0 0f0)
          (local-manifold-point-separation mp) 0f0
          (local-manifold-point-id mp) 0))
  manifold)

(defmacro set-manifold-point (manifold index point separation id)
  "manifold.points[INDEX] = { POINT, SEPARATION, ID }; INDEX is 0 or 1."
  (let ((mp (gensym "MP")))
    `(let ((,mp (,(ecase index (0 'local-manifold-point1) (1 'local-manifold-point2)) ,manifold)))
       (setf (local-manifold-point-point ,mp) ,point
             (local-manifold-point-separation ,mp) ,separation
             (local-manifold-point-id ,mp) ,id))))

(defmacro shift-manifold-points (manifold origin)
  "Undo the origin shift: add ORIGIN (a v2 form) to the first POINT-COUNT points."
  (let ((m (gensym "M")) (ox (gensym "OX")) (oy (gensym "OY")) (mp (gensym "MP")))
    `(let ((,m ,manifold))
       (multiple-value-bind (,ox ,oy) ,origin
         (declare (single-float ,ox ,oy))
         (when (> (local-manifold-point-count ,m) 0)
           (let ((,mp (local-manifold-point1 ,m)))
             (setf (local-manifold-point-point ,mp)
                   (v2+ (local-manifold-point-point ,mp) (v2 ,ox ,oy)))))
         (when (> (local-manifold-point-count ,m) 1)
           (let ((,mp (local-manifold-point2 ,m)))
             (setf (local-manifold-point-point ,mp)
                   (v2+ (local-manifold-point-point ,mp) (v2 ,ox ,oy)))))))))

(defmacro next-index (i count)
  "i + 1 < count ? i + 1 : 0"
  `(if (< (+ ,i 1) ,count) (+ ,i 1) 0))

(defvfun make-capsule-polygon ((p1 v2 single-float) (p2 v2 single-float) vertices normals)
  "b2MakeCapsule (the static one of manifold.c): write the two vertices and
normals of the capsule polygon P1-P2 into VERTICES and NORMALS and return its
centroid as two values. The radius and count (2) are the caller's."
  (declare #.*optimize-hot*)
  (declare (type point-array vertices normals))
  (with-arithmetic (:f32)
    (vlet* (((d v2) (v2- p2 p1))
            ((axis v2) (v2-normalize d))
            ((normal v2) (v2-right-perp axis)))
      (b2-assert (> (v2-length-squared d) +flt-epsilon+))
      (setf (v2-aref vertices 0) p1
            (v2-aref vertices 1) p2
            (v2-aref normals 0) normal
            (v2-aref normals 1) (v2-neg normal))
      (v2-lerp p1 p2 0.5f0))))

;;; ---------------------------------------------------------- circles, capsules

(defvfun collide-circles (circle-a circle-b (xf xf single-float) manifold)
  "b2CollideCircles: the manifold of CIRCLE-A and CIRCLE-B, B placed in A's frame
by XF. Fills and returns the LOCAL-MANIFOLD MANIFOLD."
  (declare #.*optimize-hot*)
  (declare (type circle circle-a circle-b) (type local-manifold manifold))
  (clear-local-manifold manifold)
  (with-arithmetic (:f32)
    (vlet* (((point-a v2) (circle-center circle-a))
            ((point-b v2) (xf-point xf (circle-center circle-b))))
      (multiple-value-bind (nx ny distance) (v2-length-and-normalize (v2- point-b point-a))
        (declare (single-float nx ny distance))
        (let* ((radius-a (circle-radius circle-a))
               (radius-b (circle-radius circle-b))
               (separation (- (- distance radius-a) radius-b)))
          (unless (> separation (speculative-distance))
            (vlet* (((ca v2) (v2-mul-add point-a radius-a (v2 nx ny)))
                    ((cb v2) (v2-mul-add point-b (- radius-b) (v2 nx ny))))
              (setf (local-manifold-normal manifold) (v2 nx ny))
              (set-manifold-point manifold 0 (v2-lerp ca cb 0.5f0) separation 0)
              (setf (local-manifold-point-count manifold) 1)))
          manifold)))))

(defvfun capsule-circle-manifold ((p1 v2 single-float) (p2 v2 single-float) radius-a
                                  (center-b v2 single-float) radius-b (xf xf single-float) manifold)
  "b2CollideCapsuleAndCircle on the capsule P1-P2 of RADIUS-A and the circle
(CENTER-B, RADIUS-B)."
  (declare #.*optimize-hot*)
  (declare (single-float radius-a radius-b) (type local-manifold manifold))
  (clear-local-manifold manifold)
  (with-arithmetic (:f32)
    (vlet* (;; Compute circle position in the frame of the capsule.
            ((pb v2) (xf-point xf center-b))
            ;; Compute closest point
            ((e v2) (v2- p2 p1))
            (s1 (v2-dot (v2- pb p1) e))
            (s2 (v2-dot (v2- p2 pb) e))
            ((pa v2) (cond ((< s1 0f0)
                            ;; p1 region
                            p1)
                           ((< s2 0f0)
                            ;; p2 region
                            p2)
                           (t
                            ;; circle colliding with segment interior
                            (let ((s (/ s1 (v2-dot e e))))
                              (v2-mul-add p1 s e))))))
      (multiple-value-bind (nx ny distance) (v2-length-and-normalize (v2- pb pa))
        (declare (single-float nx ny distance))
        (let ((separation (- (- distance radius-a) radius-b)))
          (unless (> separation (speculative-distance))
            (vlet* (((ca v2) (v2-mul-add pa radius-a (v2 nx ny)))
                    ((cb v2) (v2-mul-add pb (- radius-b) (v2 nx ny))))
              (setf (local-manifold-normal manifold) (v2 nx ny))
              (set-manifold-point manifold 0 (v2-lerp ca cb 0.5f0) separation 0)
              (setf (local-manifold-point-count manifold) 1)))
          manifold)))))

(defvfun collide-capsule-and-circle (capsule-a circle-b (xf xf single-float) manifold)
  "b2CollideCapsuleAndCircle: fills and returns the LOCAL-MANIFOLD MANIFOLD."
  (declare #.*optimize-hot*)
  (declare (type capsule capsule-a) (type circle circle-b) (type local-manifold manifold))
  (capsule-circle-manifold (capsule-center1 capsule-a) (capsule-center2 capsule-a)
                           (capsule-radius capsule-a)
                           (circle-center circle-b) (circle-radius circle-b) xf manifold))

(defvfun collide-segment-and-circle (segment-a circle-b (xf xf single-float) manifold)
  "b2CollideSegmentAndCircle: the segment as a capsule of radius 0. Fills and
returns the LOCAL-MANIFOLD MANIFOLD."
  (declare #.*optimize-hot*)
  (declare (type segment segment-a) (type circle circle-b) (type local-manifold manifold))
  (capsule-circle-manifold (segment-point1 segment-a) (segment-point2 segment-a) 0f0
                           (circle-center circle-b) (circle-radius circle-b) xf manifold))

(defvfun collide-polygon-and-circle (polygon-a circle-b (xf xf single-float) manifold)
  "b2CollidePolygonAndCircle: fills and returns the LOCAL-MANIFOLD MANIFOLD."
  (declare #.*optimize-hot*)
  (declare (type polygon polygon-a) (type circle circle-b) (type local-manifold manifold))
  (clear-local-manifold manifold)
  (with-arithmetic (:f32)
    (let* ((speculative-distance (speculative-distance))
           (radius-a (polygon-radius polygon-a))
           (radius-b (circle-radius circle-b))
           (radius (+ radius-a radius-b))
           (vertices (polygon-vertices polygon-a))
           (normals (polygon-normals polygon-a))
           (vertex-count (polygon-count polygon-a))
           (normal-index 0)
           (separation (- +flt-max+)))
      (declare (fixnum normal-index) (single-float separation))
      ;; Compute circle position in the frame of the polygon.
      (vlet* (((center v2) (xf-point xf (circle-center circle-b))))
        ;; Find the min separating edge.
        (dotimes (i vertex-count)
          (let ((s (v2-dot (v2-aref normals i) (v2- center (v2-aref vertices i)))))
            (when (> s separation)
              (setf separation s
                    normal-index i))))
        (when (> separation (+ radius speculative-distance))
          (return-from %collide-polygon-and-circle manifold))
        ;; Vertices of the reference edge.
        (vlet* ((vert-index1 normal-index)
                (vert-index2 (next-index vert-index1 vertex-count))
                ((v1 v2) (v2-aref vertices vert-index1))
                ((v2 v2) (v2-aref vertices vert-index2))
                ;; Compute barycentric coordinates
                (u1 (v2-dot (v2- center v1) (v2- v2 v1)))
                (u2 (v2-dot (v2- center v2) (v2- v1 v2))))
          (macrolet ((vertex-contact (v)
                       ;; Circle center is closest to V and safely outside the polygon
                       `(vlet* (((normal v2) (v2-normalize (v2- center ,v))))
                          (setf separation (v2-dot (v2- center ,v) normal))
                          (when (> separation (+ radius speculative-distance))
                            (return-from %collide-polygon-and-circle manifold))
                          (vlet* (((ca v2) (v2-mul-add ,v radius-a normal))
                                  ((cb v2) (v2-mul-sub center radius-b normal)))
                            (setf (local-manifold-normal manifold) normal)
                            (set-manifold-point manifold 0 (v2-lerp ca cb 0.5f0)
                                                (v2-dot (v2- cb ca) normal) 0)
                            (setf (local-manifold-point-count manifold) 1)))))
            (cond ((and (< u1 0f0) (> separation +flt-epsilon+))
                   (vertex-contact v1))
                  ((and (< u2 0f0) (> separation +flt-epsilon+))
                   (vertex-contact v2))
                  (t
                   ;; Circle center is between v1 and v2. Center may be inside polygon
                   (vlet* (((normal v2) (v2-aref normals normal-index))
                           ;; cA is the projection of the circle center onto to the reference edge
                           ((ca v2) (v2-mul-add center (- radius-a (v2-dot (v2- center v1) normal))
                                                normal))
                           ;; cB is the deepest point on the circle with respect to the reference edge
                           ((cb v2) (v2-mul-sub center radius-b normal)))
                     (setf (local-manifold-normal manifold) normal)
                     ;; The contact point is the midpoint
                     (set-manifold-point manifold 0 (v2-lerp ca cb 0.5f0) (- separation radius) 0)
                     (setf (local-manifold-point-count manifold) 1))))))
        manifold))))

;;; Follows Ericson 5.1.9 Closest Points of Two Line Segments
;;; Adds some logic to support clipping to get two contact points
(defvfun capsules-manifold ((a1 v2 single-float) (a2 v2 single-float) radius-a
                            (b1 v2 single-float) (b2 v2 single-float) radius-b
                            (xf xf single-float) manifold)
  "b2CollideCapsules on capsule A (A1-A2, RADIUS-A) and capsule B (B1-B2, RADIUS-B)."
  (declare #.*optimize-hot*)
  (declare (single-float radius-a radius-b) (type local-manifold manifold))
  (clear-local-manifold manifold)
  (with-arithmetic (:f32)
    (vlet* (((origin v2) a1)
            ;; Shift to the origin in frame A for round-off, a pure translation in A's frame
            ((xfs xf) (make-xf (v2- (xf-p xf) origin) (xf-q xf)))
            ((p1 v2) (v2 0f0 0f0))
            ((q1 v2) (v2- a2 origin))
            ((p2 v2) (xf-point xfs b1))
            ((q2 v2) (xf-point xfs b2))
            ((d1 v2) (v2- q1 p1))
            ((d2 v2) (v2- q2 p2))
            (dd1 (v2-dot d1 d1))
            (dd2 (v2-dot d2 d2))
            (eps-sqr #.(* 1.1920929f-7 1.1920929f-7))
            ((r v2) (v2- p1 p2))
            (rd1 (v2-dot r d1))
            (rd2 (v2-dot r d2))
            (d12 (v2-dot d1 d2))
            (denom (- (* dd1 dd2) (* d12 d12)))
            ;; Fraction on segment 1
            (f1 0f0)
            (f2 0f0))
      (declare (single-float f1 f2))
      (b2-assert (and (> dd1 eps-sqr) (> dd2 eps-sqr)))
      (when (/= denom 0f0)
        ;; not parallel
        (setf f1 (clamp (/ (- (* d12 rd2) (* rd1 dd2)) denom) 0f0 1f0)))
      ;; Compute point on segment 2 closest to p1 + f1 * d1
      (setf f2 (/ (+ (* d12 f1) rd2) dd2))
      ;; Clamping of segment 2 requires a do over on segment 1
      (cond ((< f2 0f0)
             (setf f2 0f0
                   f1 (clamp (/ (- rd1) dd1) 0f0 1f0)))
            ((> f2 1f0)
             (setf f2 1f0
                   f1 (clamp (/ (- d12 rd1) dd1) 0f0 1f0))))
      (vlet* (((closest1 v2) (v2-mul-add p1 f1 d1))
              ((closest2 v2) (v2-mul-add p2 f2 d2))
              (distance-squared (v2-distance-squared closest1 closest2))
              (radius (+ radius-a radius-b))
              (max-distance (+ radius (speculative-distance))))
        (when (> distance-squared (* max-distance max-distance))
          (return-from %capsules-manifold manifold))
        (multiple-value-bind (u1x u1y length1) (v2-length-and-normalize d1)
          (declare (single-float u1x u1y length1))
          (multiple-value-bind (u2x u2y length2) (v2-length-and-normalize d2)
            (declare (single-float u2x u2y length2))
            (vlet* ((distance (fsqrt distance-squared))
                    ((u1 v2) (v2 u1x u1y))
                    ((u2 v2) (v2 u2x u2y))
                    (linear-slop (linear-slop))
                    ;; Does segment B project outside segment A?
                    (fp2 (v2-dot (v2- p2 p1) u1))
                    (fq2 (v2-dot (v2- q2 p1) u1))
                    (outside-a (or (and (<= fp2 0f0) (<= fq2 0f0))
                                   (and (>= fp2 length1) (>= fq2 length1))))
                    ;; Does segment A project outside segment B?
                    (fp1 (v2-dot (v2- p1 p2) u2))
                    (fq1 (v2-dot (v2- q1 p2) u2))
                    (outside-b (or (and (<= fp1 0f0) (<= fq1 0f0))
                                   (and (>= fp1 length2) (>= fq1 length2)))))
              (when (and (not outside-a) (not outside-b))
                ;; attempt to clip
                ;; this may yield contact points with excessive separation
                ;; in that case the algorithm falls back to single point collision

                ;; find reference edge using SAT
                (vlet* (((normal-a v2) (v2-left-perp u1))
                        (separation-a 0f0)
                        ((normal-b v2) (v2-left-perp u2))
                        (separation-b 0f0))
                  (declare (single-float separation-a separation-b))
                  (let* ((ss1 (v2-dot (v2- p2 p1) normal-a))
                         (ss2 (v2-dot (v2- q2 p1) normal-a))
                         (s1p (if (< ss1 ss2) ss1 ss2))
                         (s1n (if (< (- ss1) (- ss2)) (- ss1) (- ss2))))
                    (if (> s1p s1n)
                        (setf separation-a s1p)
                        (setf separation-a s1n
                              normal-a (v2-neg normal-a))))
                  (let* ((ss1 (v2-dot (v2- p1 p2) normal-b))
                         (ss2 (v2-dot (v2- q1 p2) normal-b))
                         (s1p (if (< ss1 ss2) ss1 ss2))
                         (s1n (if (< (- ss1) (- ss2)) (- ss1) (- ss2))))
                    (if (> s1p s1n)
                        (setf separation-b s1p)
                        (setf separation-b s1n
                              normal-b (v2-neg normal-b))))
                  ;; biased to avoid feature flip-flop
                  (if (>= (+ separation-a (* 0.1f0 linear-slop)) separation-b)
                      (vlet* (((cp v2) p2)
                              ((cq v2) q2))
                        (setf (local-manifold-normal manifold) normal-a)
                        ;; clip to p1
                        (cond ((and (< fp2 0f0) (> fq2 0f0))
                               (setf cp (v2-lerp p2 q2 (/ (- 0f0 fp2) (- fq2 fp2)))))
                              ((and (< fq2 0f0) (> fp2 0f0))
                               (setf cq (v2-lerp q2 p2 (/ (- 0f0 fq2) (- fp2 fq2))))))
                        ;; clip to q1
                        (cond ((and (> fp2 length1) (< fq2 length1))
                               (setf cp (v2-lerp p2 q2 (/ (- fp2 length1) (- fp2 fq2)))))
                              ((and (> fq2 length1) (< fp2 length1))
                               (setf cq (v2-lerp q2 p2 (/ (- fq2 length1) (- fq2 fp2))))))
                        (let ((sp (v2-dot (v2- cp p1) normal-a))
                              (sq (v2-dot (v2- cq p1) normal-a)))
                          (when (or (<= sp (+ distance linear-slop)) (<= sq (+ distance linear-slop)))
                            (set-manifold-point manifold 0
                                                (v2-mul-add cp (* 0.5f0 (- (- radius-a radius-b) sp)) normal-a)
                                                (- sp radius) (make-id 0 0))
                            (set-manifold-point manifold 1
                                                (v2-mul-add cq (* 0.5f0 (- (- radius-a radius-b) sq)) normal-a)
                                                (- sq radius) (make-id 0 1))
                            (setf (local-manifold-point-count manifold) 2))))
                      (vlet* (((cp v2) p1)
                              ((cq v2) q1))
                        ;; normal always points from A to B
                        (setf (local-manifold-normal manifold) (v2-neg normal-b))
                        ;; clip to p2
                        (cond ((and (< fp1 0f0) (> fq1 0f0))
                               (setf cp (v2-lerp p1 q1 (/ (- 0f0 fp1) (- fq1 fp1)))))
                              ((and (< fq1 0f0) (> fp1 0f0))
                               (setf cq (v2-lerp q1 p1 (/ (- 0f0 fq1) (- fp1 fq1))))))
                        ;; clip to q2
                        (cond ((and (> fp1 length2) (< fq1 length2))
                               (setf cp (v2-lerp p1 q1 (/ (- fp1 length2) (- fp1 fq1)))))
                              ((and (> fq1 length2) (< fp1 length2))
                               (setf cq (v2-lerp q1 p1 (/ (- fq1 length2) (- fq1 fp1))))))
                        (let ((sp (v2-dot (v2- cp p2) normal-b))
                              (sq (v2-dot (v2- cq p2) normal-b)))
                          (when (or (<= sp (+ distance linear-slop)) (<= sq (+ distance linear-slop)))
                            (set-manifold-point manifold 0
                                                (v2-mul-add cp (* 0.5f0 (- (- radius-b radius-a) sp)) normal-b)
                                                (- sp radius) (make-id 0 0))
                            (set-manifold-point manifold 1
                                                (v2-mul-add cq (* 0.5f0 (- (- radius-b radius-a) sq)) normal-b)
                                                (- sq radius) (make-id 1 0))
                            (setf (local-manifold-point-count manifold) 2)))))))
              (when (= (local-manifold-point-count manifold) 0)
                ;; single point collision
                (vlet* (((normal v2) (v2- closest2 closest1)))
                  (if (> (v2-dot normal normal) eps-sqr)
                      (setf normal (v2-normalize normal))
                      (setf normal (v2-left-perp u1)))
                  (vlet* (((c1 v2) (v2-mul-add closest1 radius-a normal))
                          ((c2 v2) (v2-mul-add closest2 (- radius-b) normal))
                          (i1 (if (= f1 0f0) 0 1))
                          (i2 (if (= f2 0f0) 0 1)))
                    (setf (local-manifold-normal manifold) normal)
                    (set-manifold-point manifold 0 (v2-lerp c1 c2 0.5f0)
                                        (- (fsqrt distance-squared) radius) (make-id i1 i2))
                    (setf (local-manifold-point-count manifold) 1))))
              ;; Undo the origin shift so points are in frame A
              (shift-manifold-points manifold origin)
              manifold)))))))

(defvfun collide-capsules (capsule-a capsule-b (xf xf single-float) manifold)
  "b2CollideCapsules: fills and returns the LOCAL-MANIFOLD MANIFOLD."
  (declare #.*optimize-hot*)
  (declare (type capsule capsule-a capsule-b) (type local-manifold manifold))
  (capsules-manifold (capsule-center1 capsule-a) (capsule-center2 capsule-a) (capsule-radius capsule-a)
                     (capsule-center1 capsule-b) (capsule-center2 capsule-b) (capsule-radius capsule-b)
                     xf manifold))

(defvfun collide-segment-and-capsule (segment-a capsule-b (xf xf single-float) manifold)
  "b2CollideSegmentAndCapsule: the segment as a capsule of radius 0. Fills and
returns the LOCAL-MANIFOLD MANIFOLD."
  (declare #.*optimize-hot*)
  (declare (type segment segment-a) (type capsule capsule-b) (type local-manifold manifold))
  (capsules-manifold (segment-point1 segment-a) (segment-point2 segment-a) 0f0
                     (capsule-center1 capsule-b) (capsule-center2 capsule-b) (capsule-radius capsule-b)
                     xf manifold))

;;; ----------------------------------------------------------------- polygons

(declaim (inline find-max-separation))
(defun find-max-separation (n1s v1s count1 v2s count2)
  "b2FindMaxSeparation: the max separation between poly1 (normals N1S, vertices
V1S) and poly2 (vertices V2S) using edge normals from poly1. Returns
(values separation edge-index). Polygons of up to four vertices take box2d's
SSE2 branch, whose MINPS/MAXPS reductions are reproduced lane by lane."
  (declare (type point-array n1s v1s v2s) (type (integer 0 8) count1 count2))
  (macrolet ((sij (i qx qy)
               ;; b2Dot( n1s[i], b2Sub( v2s[j], v1s[i] ) )
               `(+ (* (aref n1s (* 2 ,i)) (- ,qx (aref v1s (* 2 ,i))))
                   (* (aref n1s (+ (* 2 ,i) 1)) (- ,qy (aref v1s (+ (* 2 ,i) 1)))))))
    (if (<= count1 4)
        (let ((s0 +flt-max+) (s1 +flt-max+) (s2 +flt-max+) (s3 +flt-max+))
          (declare (single-float s0 s1 s2 s3))
          (dotimes (j count2)
            (let ((qx (aref v2s (* 2 j)))
                  (qy (aref v2s (+ (* 2 j) 1))))
              ;; s = _mm_min_ps( s, sj ); the lanes past count1 are discarded below
              (setf s0 (fmin s0 (sij 0 qx qy)))
              (when (> count1 1) (setf s1 (fmin s1 (sij 1 qx qy))))
              (when (> count1 2) (setf s2 (fmin s2 (sij 2 qx qy))))
              (when (> count1 3) (setf s3 (fmin s3 (sij 3 qx qy))))))
          ;; Invalid lanes become -FLT_MAX
          (when (<= count1 1) (setf s1 (- +flt-max+)))
          (when (<= count1 2) (setf s2 (- +flt-max+)))
          (when (<= count1 3) (setf s3 (- +flt-max+)))
          ;; Maximum separation: lane 0 of the two shuffled _mm_max_ps
          (let ((m (fmax (fmax s0 s2) (fmax s1 s3))))
            ;; Lowest lane holding the maximum
            (values m (cond ((= s0 m) 0) ((= s1 m) 1) ((= s2 m) 2) (t 3)))))
        (let ((best-index 0)
              (max-separation (- +flt-max+)))
          (declare (fixnum best-index) (single-float max-separation))
          (dotimes (i count1)
            ;; Find the deepest point for normal i.
            (let ((si +flt-max+))
              (declare (single-float si))
              (dotimes (j count2)
                (let ((sij (sij i (aref v2s (* 2 j)) (aref v2s (+ (* 2 j) 1)))))
                  (when (< sij si)
                    (setf si sij))))
              (when (> si max-separation)
                (setf max-separation si
                      best-index i))))
          (values max-separation best-index)))))

(defun clip-polygons (va na count-a radius-a vb nb count-b radius-b edge-a edge-b flip manifold)
  "b2ClipPolygons: polygon clipper used to compute contact points when there are
potentially two contact points. Polygon A is (VA NA COUNT-A RADIUS-A), B
likewise; FLIP makes B the reference polygon. Fills and returns MANIFOLD."
  (declare #.*optimize-hot*)
  (declare (type point-array va na vb nb) (type (integer 0 8) count-a count-b)
           (single-float radius-a radius-b) (type (integer 0 7) edge-a edge-b)
           (type local-manifold manifold))
  (clear-local-manifold manifold)
  (with-arithmetic (:f32)
    (multiple-value-bind (v1s n1s r1 i11 i12 v2s r2 i21 i22)
        (if flip
            (values vb nb radius-b edge-b (next-index edge-b count-b)
                    va radius-a edge-a (next-index edge-a count-a))
            (values va na radius-a edge-a (next-index edge-a count-a)
                    vb radius-b edge-b (next-index edge-b count-b)))
      (declare (type point-array v1s n1s v2s) (single-float r1 r2)
               (type (integer 0 7) i11 i12 i21 i22))
      (vlet* (((normal v2) (v2-aref n1s i11))
              ;; Reference edge vertices
              ((v11 v2) (v2-aref v1s i11))
              ((v12 v2) (v2-aref v1s i12))
              ;; Incident edge vertices
              ((v21 v2) (v2-aref v2s i21))
              ((v22 v2) (v2-aref v2s i22))
              ((tangent v2) (v2-cross-sv 1f0 normal))
              (lower1 0f0)
              (upper1 (v2-dot (v2- v12 v11) tangent))
              ;; Incident edge points opposite of tangent due to CCW winding
              (upper2 (v2-dot (v2- v21 v11) tangent))
              (lower2 (v2-dot (v2- v22 v11) tangent)))
        ;; Are the segments disjoint?
        (when (or (< upper2 lower1) (< upper1 lower2))
          (return-from clip-polygons manifold))
        (vlet* (((v-lower v2) (if (and (< lower2 lower1) (> (- upper2 lower2) +flt-epsilon+))
                                  (v2-lerp v22 v21 (/ (- lower1 lower2) (- upper2 lower2)))
                                  v22))
                ((v-upper v2) (if (and (> upper2 upper1) (> (- upper2 lower2) +flt-epsilon+))
                                  (v2-lerp v22 v21 (/ (- upper1 lower2) (- upper2 lower2)))
                                  v21))
                (separation-lower (v2-dot (v2- v-lower v11) normal))
                (separation-upper (v2-dot (v2- v-upper v11) normal)))
          ;; Put contact points at midpoint, accounting for radii
          (setf v-lower (v2-mul-add v-lower (* 0.5f0 (- (- r1 r2) separation-lower)) normal)
                v-upper (v2-mul-add v-upper (* 0.5f0 (- (- r1 r2) separation-upper)) normal))
          (let ((radius (+ r1 r2)))
            (if (not flip)
                (progn
                  (setf (local-manifold-normal manifold) normal)
                  (set-manifold-point manifold 0 v-lower (- separation-lower radius) (make-id i11 i22))
                  (set-manifold-point manifold 1 v-upper (- separation-upper radius) (make-id i12 i21)))
                (progn
                  (setf (local-manifold-normal manifold) (v2-neg normal))
                  (set-manifold-point manifold 0 v-upper (- separation-upper radius) (make-id i21 i12))
                  (set-manifold-point manifold 1 v-lower (- separation-lower radius) (make-id i22 i11))))
            (setf (local-manifold-point-count manifold) 2)
            manifold))))))

;;; Due to speculation, every polygon is rounded
;;; Algorithm:
;;;
;;; compute edge separation using the separating axis test (SAT)
;;; if (separation > speculation_distance)
;;;   return
;;; find reference and incident edge
;;; if separation >= 0.1f * B2_LINEAR_SLOP
;;;   compute closest points between reference and incident edge
;;;   if vertices are closest
;;;      single vertex-vertex contact
;;;   else
;;;      clip edges
;;;   end
;;; else
;;;   clip edges
;;; end
(defvfun polygons-manifold (va na count-a radius-a vb nb count-b radius-b (xf xf single-float) manifold)
  "b2CollidePolygons on polygon A (vertices VA, normals NA, COUNT-A, RADIUS-A)
and polygon B likewise."
  (declare #.*optimize-hot*)
  (declare (type point-array va na vb nb) (type (integer 0 8) count-a count-b)
           (single-float radius-a radius-b) (type local-manifold manifold))
  (with-arithmetic (:f32)
    (let ((linear-slop (linear-slop))
          (speculative-distance (speculative-distance))
          (lva (make-point-array))
          (lna (make-point-array))
          (lvb (make-point-array))
          (lnb (make-point-array)))
      (declare (dynamic-extent lva lna lvb lnb))
      (vlet* (((origin v2) (v2-aref va 0))
              ;; Shift to the origin in frame A for round-off, a pure translation in A's frame
              ((xfs xf) (make-xf (v2- (xf-p xf) origin) (xf-q xf))))
        (setf (v2-aref lva 0) (v2 0f0 0f0)
              (v2-aref lna 0) (v2-aref na 0))
        (loop for i of-type fixnum from 1 below count-a
              do (setf (v2-aref lva i) (v2- (v2-aref va i) origin)
                       (v2-aref lna i) (v2-aref na i)))
        ;; Put polyB in polyA's frame to reduce round-off error
        (dotimes (i count-b)
          (setf (v2-aref lvb i) (xf-point xfs (v2-aref vb i))
                (v2-aref lnb i) (rot-rotate (xf-q xfs) (v2-aref nb i))))
        (let ((radius (+ radius-a radius-b))
              (flip nil))
          (multiple-value-bind (separation-a edge-a) (find-max-separation lna lva count-a lvb count-b)
            (declare (single-float separation-a) (type (integer 0 7) edge-a))
            (when (> separation-a (+ speculative-distance radius))
              (return-from %polygons-manifold (clear-local-manifold manifold)))
            (multiple-value-bind (separation-b edge-b) (find-max-separation lnb lvb count-b lva count-a)
              (declare (single-float separation-b) (type (integer 0 7) edge-b))
              (when (> separation-b (+ speculative-distance radius))
                (return-from %polygons-manifold (clear-local-manifold manifold)))
              ;; Find incident edge
              (macrolet ((incident-edge (search-direction normals count)
                           ;; index of the normal of NORMALS most anti-parallel to SEARCH-DIRECTION
                           `(vlet* (((search-direction v2) ,search-direction)
                                    (edge 0)
                                    (min-dot +flt-max+))
                              (declare (type (integer 0 7) edge) (single-float min-dot))
                              (dotimes (i ,count)
                                (let ((dot (v2-dot search-direction (v2-aref ,normals i))))
                                  (when (< dot min-dot)
                                    (setf min-dot dot
                                          edge i))))
                              edge)))
                (if (>= separation-a separation-b)
                    ;; Find the incident edge on polyB
                    (setf flip nil
                          edge-b (incident-edge (v2-aref lna edge-a) lnb count-b))
                    ;; Find the incident edge on polyA
                    (setf flip t
                          edge-a (incident-edge (v2-aref lnb edge-b) lna count-a))))
              ;; Using slop here to ensure vertex-vertex normal vectors can be safely normalized
              ;; todo this means edge clipping needs to handle slightly non-overlapping edges.
              (if (or (> separation-a (* 0.1f0 linear-slop)) (> separation-b (* 0.1f0 linear-slop)))
                  ;; Edges are disjoint. Find closest points between reference edge and incident edge
                  ;; Reference edge on polygon A
                  (vlet* ((i11 edge-a)
                          (i12 (next-index edge-a count-a))
                          (i21 edge-b)
                          (i22 (next-index edge-b count-b))
                          ((v11 v2) (v2-aref lva i11))
                          ((v12 v2) (v2-aref lva i12))
                          ((v21 v2) (v2-aref lvb i21))
                          ((v22 v2) (v2-aref lvb i22)))
                    (multiple-value-bind (c1x c1y c2x c2y fraction1 fraction2 distance-squared)
                        (segment-distance v11 v12 v21 v22)
                      (declare (ignore c1x c1y c2x c2y)
                               (single-float fraction1 fraction2 distance-squared))
                      (b2-assert (> distance-squared 0f0))
                      (let* ((distance (fsqrt distance-squared))
                             (separation (- distance radius)))
                        (when (> (- distance radius) speculative-distance)
                          ;; This can happen in the vertex-vertex case
                          (return-from %polygons-manifold (clear-local-manifold manifold)))
                        ;; Attempt to clip edges
                        (clip-polygons lva lna count-a radius-a lvb lnb count-b radius-b
                                       edge-a edge-b flip manifold)
                        (let ((min-separation +flt-max+))
                          (declare (single-float min-separation))
                          (when (> (local-manifold-point-count manifold) 0)
                            (setf min-separation
                                  (fmin min-separation (local-manifold-point-separation
                                                        (local-manifold-point1 manifold)))))
                          (when (> (local-manifold-point-count manifold) 1)
                            (setf min-separation
                                  (fmin min-separation (local-manifold-point-separation
                                                        (local-manifold-point2 manifold)))))
                          ;; Does vertex-vertex have substantially larger separation?
                          (when (< (+ separation (* 0.1f0 linear-slop)) min-separation)
                            (macrolet ((vertex-vertex (va-name vb-name ia ib)
                                         `(vlet* (((normal v2) (v2- ,vb-name ,va-name))
                                                  (inv-distance (/ 1f0 distance)))
                                            (setf normal.x (* normal.x inv-distance)
                                                  normal.y (* normal.y inv-distance))
                                            (vlet* (((c1 v2) (v2-mul-add ,va-name radius-a normal))
                                                    ((c2 v2) (v2-mul-add ,vb-name (- radius-b) normal)))
                                              (setf (local-manifold-normal manifold) normal)
                                              (set-manifold-point manifold 0 (v2-lerp c1 c2 0.5f0)
                                                                  (- distance radius) (make-id ,ia ,ib))
                                              (setf (local-manifold-point-count manifold) 1)))))
                              (cond ((and (= fraction1 0f0) (= fraction2 0f0))
                                     ;; v11 - v21
                                     (vertex-vertex v11 v21 i11 i21))
                                    ((and (= fraction1 0f0) (= fraction2 1f0))
                                     ;; v11 - v22
                                     (vertex-vertex v11 v22 i11 i22))
                                    ((and (= fraction1 1f0) (= fraction2 0f0))
                                     ;; v12 - v21
                                     (vertex-vertex v12 v21 i12 i21))
                                    ((and (= fraction1 1f0) (= fraction2 1f0))
                                     ;; v12 - v22
                                     (vertex-vertex v12 v22 i12 i22)))))))))
                  ;; Polygons overlap
                  (clip-polygons lva lna count-a radius-a lvb lnb count-b radius-b
                                 edge-a edge-b flip manifold))
              ;; Undo the origin shift so points are in frame A
              (shift-manifold-points manifold origin)
              manifold)))))))

(defvfun collide-polygons (polygon-a polygon-b (xf xf single-float) manifold)
  "b2CollidePolygons: fills and returns the LOCAL-MANIFOLD MANIFOLD."
  (declare #.*optimize-hot*)
  (declare (type polygon polygon-a polygon-b) (type local-manifold manifold))
  (polygons-manifold (polygon-vertices polygon-a) (polygon-normals polygon-a)
                     (polygon-count polygon-a) (polygon-radius polygon-a)
                     (polygon-vertices polygon-b) (polygon-normals polygon-b)
                     (polygon-count polygon-b) (polygon-radius polygon-b)
                     xf manifold))

(defvfun collide-polygon-and-capsule (polygon-a capsule-b (xf xf single-float) manifold)
  "b2CollidePolygonAndCapsule: the capsule as a two-vertex rounded polygon. Fills
and returns the LOCAL-MANIFOLD MANIFOLD."
  (declare #.*optimize-hot*)
  (declare (type polygon polygon-a) (type capsule capsule-b) (type local-manifold manifold))
  (let ((vb (make-point-array)) (nb (make-point-array)))
    (declare (dynamic-extent vb nb))
    (make-capsule-polygon (capsule-center1 capsule-b) (capsule-center2 capsule-b) vb nb)
    (polygons-manifold (polygon-vertices polygon-a) (polygon-normals polygon-a)
                       (polygon-count polygon-a) (polygon-radius polygon-a)
                       vb nb 2 (capsule-radius capsule-b)
                       xf manifold)))

(defvfun collide-segment-and-polygon (segment-a polygon-b (xf xf single-float) manifold)
  "b2CollideSegmentAndPolygon: the segment as a two-vertex polygon of radius 0.
Fills and returns the LOCAL-MANIFOLD MANIFOLD."
  (declare #.*optimize-hot*)
  (declare (type segment segment-a) (type polygon polygon-b) (type local-manifold manifold))
  (let ((va (make-point-array)) (na (make-point-array)))
    (declare (dynamic-extent va na))
    (make-capsule-polygon (segment-point1 segment-a) (segment-point2 segment-a) va na)
    (polygons-manifold va na 2 0f0
                       (polygon-vertices polygon-b) (polygon-normals polygon-b)
                       (polygon-count polygon-b) (polygon-radius polygon-b)
                       xf manifold)))

;;; ----------------------------------------------------------- chain segments

(defvfun collide-chain-segment-and-circle (segment-a circle-b (xf xf single-float) manifold)
  "b2CollideChainSegmentAndCircle: one-sided collision (the normal points to the
right of point1 -> point2) with the ghost vertices' Voronoi regions excluded.
Fills and returns the LOCAL-MANIFOLD MANIFOLD."
  (declare #.*optimize-hot*)
  (declare (type chain-segment segment-a) (type circle circle-b) (type local-manifold manifold))
  (clear-local-manifold manifold)
  (with-arithmetic (:f32)
    (vlet* (;; Compute circle in frame of segment
            ((pb v2) (xf-point xf (circle-center circle-b)))
            ((p1 v2) (chain-segment-point1 segment-a))
            ((p2 v2) (chain-segment-point2 segment-a))
            ((e v2) (v2- p2 p1))
            ;; Normal points to the right
            (offset (v2-dot (v2-right-perp e) (v2- pb p1))))
      (when (< offset 0f0)
        ;; collision is one-sided
        (return-from %collide-chain-segment-and-circle manifold))
      (vlet* (;; Barycentric coordinates
              (u (v2-dot e (v2- p2 pb)))
              (v (v2-dot e (v2- pb p1)))
              ((pa v2) (cond ((<= v 0f0)
                              ;; Behind point1?
                              ;; Is pB in the Voronoi region of the previous edge?
                              (vlet* (((prev-edge v2) (v2- p1 (chain-segment-ghost1 segment-a)))
                                      (u-prev (v2-dot prev-edge (v2- pb p1))))
                                (when (<= u-prev 0f0)
                                  (return-from %collide-chain-segment-and-circle manifold))
                                p1))
                             ((<= u 0f0)
                              ;; Ahead of point2?
                              (vlet* (((next-edge v2) (v2- (chain-segment-ghost2 segment-a) p2))
                                      (v-next (v2-dot next-edge (v2- pb p2))))
                                ;; Is pB in the Voronoi region of the next edge?
                                (when (> v-next 0f0)
                                  (return-from %collide-chain-segment-and-circle manifold))
                                p2))
                             (t
                              (vlet* ((ee (v2-dot e e))
                                      ((pa v2) (v2 (+ (* u p1.x) (* v p2.x)) (+ (* u p1.y) (* v p2.y)))))
                                (if (> ee 0f0) (v2-scale (/ 1f0 ee) pa) p1))))))
        (multiple-value-bind (nx ny distance) (v2-length-and-normalize (v2- pb pa))
          (declare (single-float nx ny distance))
          (let* ((radius (circle-radius circle-b))
                 (separation (- distance radius)))
            (unless (> separation (speculative-distance))
              (vlet* (((ca v2) pa)
                      ((cb v2) (v2-mul-add pb (- radius) (v2 nx ny))))
                (setf (local-manifold-normal manifold) (v2 nx ny))
                (set-manifold-point manifold 0 (v2-lerp ca cb 0.5f0) separation 0)
                (setf (local-manifold-point-count manifold) 1)))
            manifold))))))

(defvfun clip-segments ((a1 v2 single-float) (a2 v2 single-float) (b1 v2 single-float)
                        (b2 v2 single-float) (normal v2 single-float) ra rb id1 id2 manifold)
  "b2ClipSegments: clip the incident segment B1-B2 against the reference segment
A1-A2 with NORMAL. Fills and returns MANIFOLD (two points, or zero when the
segments do not overlap along the tangent)."
  (declare #.*optimize-hot*)
  (declare (single-float ra rb) (type u16 id1 id2) (type local-manifold manifold))
  (clear-local-manifold manifold)
  (with-arithmetic (:f32)
    (vlet* (((tangent v2) (v2-left-perp normal))
            ;; Barycentric coordinates of each point relative to a1 along tangent
            (lower1 0f0)
            (upper1 (v2-dot (v2- a2 a1) tangent))
            ;; Incident edge points opposite of tangent due to CCW winding
            (upper2 (v2-dot (v2- b1 a1) tangent))
            (lower2 (v2-dot (v2- b2 a1) tangent)))
      ;; Do segments overlap?
      (when (or (< upper2 lower1) (< upper1 lower2))
        (return-from %clip-segments manifold))
      (vlet* (((v-lower v2) (if (and (< lower2 lower1) (> (- upper2 lower2) +flt-epsilon+))
                                (v2-lerp b2 b1 (/ (- lower1 lower2) (- upper2 lower2)))
                                b2))
              ((v-upper v2) (if (and (> upper2 upper1) (> (- upper2 lower2) +flt-epsilon+))
                                (v2-lerp b2 b1 (/ (- upper1 lower2) (- upper2 lower2)))
                                b1))
              (separation-lower (v2-dot (v2- v-lower a1) normal))
              (separation-upper (v2-dot (v2- v-upper a1) normal)))
        ;; Put contact points at midpoint, accounting for radii
        (setf v-lower (v2-mul-add v-lower (* 0.5f0 (- (- ra rb) separation-lower)) normal)
              v-upper (v2-mul-add v-upper (* 0.5f0 (- (- ra rb) separation-upper)) normal))
        (let ((radius (+ ra rb)))
          (setf (local-manifold-normal manifold) normal)
          (set-manifold-point manifold 0 v-lower (- separation-lower radius) id1)
          (set-manifold-point manifold 1 v-upper (- separation-upper radius) id2)
          (setf (local-manifold-point-count manifold) 2)
          manifold)))))

(defvfun chain-segment-polygon-manifold ((ghost1 v2 single-float) (p1 v2 single-float)
                                         (p2 v2 single-float) (ghost2 v2 single-float)
                                         vb nb count radius-b (centroid v2 single-float)
                                         (xf xf single-float) cache manifold)
  "b2CollideChainSegmentAndPolygon on the chain segment GHOST1 P1 P2 GHOST2 and the
polygon (VB, NB, COUNT, RADIUS-B, CENTROID)."
  (declare #.*optimize-hot*)
  (declare (type point-array vb nb) (type (integer 1 8) count) (single-float radius-b)
           (type simplex-cache cache) (type local-manifold manifold))
  (clear-local-manifold manifold)
  (with-arithmetic (:f32)
    (vlet* (((centroid-b v2) (xf-point xf centroid))
            ((edge1 v2) (v2-normalize (v2- p2 p1)))
            ;; b2ChainSegmentParams
            (convex-tol 0.01f0)
            ((edge0 v2) (v2-normalize (v2- p1 ghost1)))
            ((normal0 v2) (v2-right-perp edge0))
            (convex1 (>= (v2-cross edge0 edge1) convex-tol))
            ((edge2 v2) (v2-normalize (v2- ghost2 p2)))
            ((normal2 v2) (v2-right-perp edge2))
            (convex2 (>= (v2-cross edge1 edge2) convex-tol))
            ;; Normal points to the right
            ((normal1 v2) (v2-right-perp edge1))
            (behind1 (< (v2-dot normal1 (v2- centroid-b p1)) 0f0))
            (behind0 (if convex1 (< (v2-dot normal0 (v2- centroid-b p1)) 0f0) t))
            (behind2 (if convex2 (< (v2-dot normal2 (v2- centroid-b p2)) 0f0) t)))
      (when (and behind1 behind0 behind2)
        ;; one-sided collision
        (return-from %chain-segment-polygon-manifold manifold))
      (macrolet ((classify (normal-form)
                   ;; b2ClassifyNormal: evaluate the Gauss map.
                   ;; See https://box2d.org/posts/2020/06/ghost-collisions/
                   `(vlet* (((cn v2) ,normal-form)
                            (sin-tol 0.01f0))
                      (if (<= (v2-dot cn edge1) 0f0)
                          ;; Normal points towards the segment tail
                          (if convex1
                              (if (> (v2-cross cn normal0) sin-tol) :skip :admit)
                              :snap)
                          ;; Normal points towards segment head
                          (if convex2
                              (if (> (v2-cross normal2 cn) sin-tol) :skip :admit)
                              :snap))))
                 (done () `(return-from %chain-segment-polygon-manifold manifold)))
        ;; Get polygonB in frameA
        (let ((proxy-a (make-shape-proxy))
              (proxy-b (make-shape-proxy))
              (normals (make-point-array)))
          (declare (dynamic-extent proxy-a proxy-b normals))
          (let ((vertices (shape-proxy-points proxy-b)))
            (dotimes (i count)
              (setf (v2-aref vertices i) (xf-point xf (v2-aref vb i))
                    (v2-aref normals i) (rot-rotate (xf-q xf) (v2-aref nb i))))
            ;; Distance doesn't work correctly with partial polygons
            (setf (v2-aref (shape-proxy-points proxy-a) 0) p1
                  (v2-aref (shape-proxy-points proxy-a) 1) p2
                  (shape-proxy-count proxy-a) 2
                  (shape-proxy-radius proxy-a) 0f0
                  (shape-proxy-count proxy-b) count
                  (shape-proxy-radius proxy-b) 0f0)
            (multiple-value-bind (pax pay pbx pby gnx gny output-distance iterations new-count)
                (gjk proxy-a proxy-b (xf 0f0 0f0 1f0 0f0) (simplex-cache-count cache)
                     (simplex-cache-index-a cache) (simplex-cache-index-b cache))
              (declare (single-float pax pay pbx pby output-distance) (ignore gnx gny iterations))
              (setf (simplex-cache-count cache) new-count)
              (when (> output-distance (+ radius-b (speculative-distance)))
                (done))
              (let ((cache-a (simplex-cache-index-a cache))
                    (cache-b (simplex-cache-index-b cache))
                    ;; Index of incident vertex on polygon
                    (incident-index -1)
                    (incident-normal -1)
                    (linear-slop (linear-slop)))
                (declare (fixnum incident-index incident-normal))
                (vlet* (;; Snap concave normals for partial polygon
                        ((n0 v2) (if convex1 normal0 normal1))
                        ((n2 v2) (if convex2 normal2 normal1)))
                  (if (and (not behind1) (> output-distance (* 0.1f0 linear-slop)))
                      ;; The closest features may be two vertices or an edge and a vertex even
                      ;; when there should be face contact
                      (if (= (simplex-cache-count cache) 1)
                          ;; vertex-vertex collision
                          (vlet* (((pa v2) (v2 pax pay))
                                  ((pb v2) (v2 pbx pby))
                                  ((normal v2) (v2-normalize (v2- pb pa)))
                                  (normal-type (classify normal)))
                            (when (eq normal-type :skip)
                              (done))
                            (when (eq normal-type :admit)
                              ;; Try to get two points for more reliable CCD.
                              (let ((face-separation (v2-dot normal1 (v2- pb p1))))
                                (when (> face-separation (- output-distance (* 0.1f0 linear-slop)))
                                  (let* ((i2 (aref cache-b 0))
                                         (i1 (if (> i2 0) (- i2 1) (- count 1)))
                                         (ib1 (if (< (v2-dot normal1 (v2-aref normals i1))
                                                     (v2-dot normal1 (v2-aref normals i2)))
                                                  i1 i2))
                                         (ib2 (if (< ib1 (- count 1)) (+ ib1 1) 0)))
                                    (clip-segments p1 p2 (v2-aref vertices ib1) (v2-aref vertices ib2)
                                                   normal1 0f0 radius-b
                                                   (make-id 0 ib2) (make-id 1 ib1) manifold)
                                    (when (= (local-manifold-point-count manifold) 2)
                                      (done)))))
                              ;; MANIFOLD is zero here: b2ClipSegments found no overlap, or was not called
                              (setf (local-manifold-normal manifold) normal)
                              (set-manifold-point manifold 0 pa (- output-distance radius-b)
                                                  (make-id (aref cache-a 0) (aref cache-b 0)))
                              (setf (local-manifold-point-count manifold) 1)
                              (done))
                            ;; fall through b2_normalSnap
                            (setf incident-index (aref cache-b 0)))
                          ;; vertex-edge collision
                          (let ((ia1 (aref cache-a 0))
                                (ia2 (aref cache-a 1))
                                (ib1 (aref cache-b 0))
                                (ib2 (aref cache-b 1)))
                            (declare (fixnum ib1 ib2))
                            (b2-assert (= (simplex-cache-count cache) 2))
                            (if (= ia1 ia2)
                                ;; 1 point on A, expect 2 points on B
                                (progn
                                  (b2-assert (/= ib1 ib2))
                                  ;; Find polygon normal most aligned with vector between closest points.
                                  ;; This effectively sorts ib1 and ib2
                                  (vlet* (((normal-b v2) (v2- (v2 pax pay) (v2 pbx pby)))
                                          (dot1 (v2-dot normal-b (v2-aref normals ib1)))
                                          (dot2 (v2-dot normal-b (v2-aref normals ib2)))
                                          (ib (if (> dot1 dot2) ib1 ib2)))
                                    ;; Use accurate normal
                                    (setf normal-b (v2-aref normals ib))
                                    (let ((normal-type (classify (v2-neg normal-b))))
                                      (when (eq normal-type :skip)
                                        (done))
                                      (when (eq normal-type :admit)
                                        ;; Get polygon edge associated with normal
                                        (setf ib1 ib
                                              ib2 (if (< ib (- count 1)) (+ ib 1) 0))
                                        (vlet* (((b1 v2) (v2-aref vertices ib1))
                                                ((b2 v2) (v2-aref vertices ib2)))
                                          ;; Find incident segment vertex
                                          (setf dot1 (v2-dot normal-b (v2- p1 b1))
                                                dot2 (v2-dot normal-b (v2- p2 b1)))
                                          (if (< dot1 dot2)
                                              (when (< (v2-dot n0 normal-b) (v2-dot normal1 normal-b))
                                                ;; Neighbor is incident
                                                (done))
                                              (when (< (v2-dot n2 normal-b) (v2-dot normal1 normal-b))
                                                ;; Neighbor is incident
                                                (done)))
                                          (clip-segments b1 b2 p1 p2 normal-b radius-b 0f0
                                                         (make-id ib1 1) (make-id ib2 0) manifold)
                                          (b2-assert (member (local-manifold-point-count manifold) '(0 2)))
                                          (when (= (local-manifold-point-count manifold) 2)
                                            (setf (local-manifold-normal manifold) (v2-neg normal-b)))
                                          (done)))
                                      ;; fall through b2_normalSnap
                                      (setf incident-normal ib))))
                                ;; Get index of incident polygonB vertex
                                (let ((dot1 (v2-dot normal1 (v2- (v2-aref vertices ib1) p1)))
                                      (dot2 (v2-dot normal1 (v2- (v2-aref vertices ib2) p2))))
                                  (setf incident-index (if (< dot1 dot2) ib1 ib2))))))
                      ;; SAT edge normal
                      (let ((edge-separation +flt-max+))
                        (declare (single-float edge-separation))
                        (dotimes (i count)
                          (let ((s (v2-dot normal1 (v2- (v2-aref vertices i) p1))))
                            (when (< s edge-separation)
                              (setf edge-separation s
                                    incident-index i))))
                        ;; Check convex neighbor for edge separation
                        (when convex1
                          (let ((s0 +flt-max+))
                            (declare (single-float s0))
                            (dotimes (i count)
                              (let ((s (v2-dot normal0 (v2- (v2-aref vertices i) p1))))
                                (when (< s s0)
                                  (setf s0 s))))
                            (when (> s0 edge-separation)
                              (setf edge-separation s0
                                    ;; Indicate neighbor owns edge separation
                                    incident-index -1))))
                        ;; Check convex neighbor for edge separation
                        (when convex2
                          (let ((s2 +flt-max+))
                            (declare (single-float s2))
                            (dotimes (i count)
                              (let ((s (v2-dot normal2 (v2- (v2-aref vertices i) p2))))
                                (when (< s s2)
                                  (setf s2 s))))
                            (when (> s2 edge-separation)
                              (setf edge-separation s2
                                    ;; Indicate neighbor owns edge separation
                                    incident-index -1))))
                        ;; SAT polygon normals
                        (let ((polygon-separation (- +flt-max+))
                              (reference-index -1))
                          (declare (single-float polygon-separation) (fixnum reference-index))
                          (dotimes (i count)
                            (vlet* (((n v2) (v2-aref normals i)))
                              (when (eq (classify (v2-neg n)) :admit)
                                (vlet* (((p v2) (v2-aref vertices i))
                                        (s (fmin (v2-dot n (v2- p2 p)) (v2-dot n (v2- p1 p)))))
                                  (when (> s polygon-separation)
                                    (setf polygon-separation s
                                          reference-index i))))))
                          (when (> polygon-separation edge-separation)
                            (vlet* ((ia1 reference-index)
                                    (ia2 (if (< ia1 (- count 1)) (+ ia1 1) 0))
                                    ((a1 v2) (v2-aref vertices ia1))
                                    ((a2 v2) (v2-aref vertices ia2))
                                    ((n v2) (v2-aref normals ia1))
                                    (dot1 (v2-dot n (v2- p1 a1)))
                                    (dot2 (v2-dot n (v2- p2 a1))))
                              (if (< dot1 dot2)
                                  (when (< (v2-dot n0 n) (v2-dot normal1 n))
                                    ;; Neighbor is incident
                                    (done))
                                  (when (< (v2-dot n2 n) (v2-dot normal1 n))
                                    ;; Neighbor is incident
                                    (done)))
                              (clip-segments a1 a2 p1 p2 (v2-aref normals ia1) radius-b 0f0
                                             (make-id ia1 1) (make-id ia2 0) manifold)
                              (b2-assert (member (local-manifold-point-count manifold) '(0 2)))
                              (when (= (local-manifold-point-count manifold) 2)
                                (setf (local-manifold-normal manifold) (v2-neg (v2-aref normals ia1))))
                              (done)))
                          (when (= incident-index -1)
                            ;; neighboring segment is the separating axis
                            (done))
                          ;; fall through segment normal axis
                          )))
                  (b2-assert (or (/= incident-normal -1) (/= incident-index -1)))
                  ;; Segment normal

                  ;; Find incident polygon normal: normal adjacent to deepest vertex that is
                  ;; most anti-parallel to segment normal
                  (let ((ib1 0) (ib2 0))
                    (declare (fixnum ib1 ib2))
                    (if (/= incident-normal -1)
                        (setf ib1 incident-normal
                              ib2 (if (< ib1 (- count 1)) (+ ib1 1) 0))
                        (let* ((i2 incident-index)
                               (i1 (if (> i2 0) (- i2 1) (- count 1)))
                               (d1 (v2-dot normal1 (v2-aref normals i1)))
                               (d2 (v2-dot normal1 (v2-aref normals i2))))
                          (if (< d1 d2)
                              (setf ib1 i1
                                    ib2 i2)
                              (setf ib1 i2
                                    ib2 (if (< i2 (- count 1)) (+ i2 1) 0)))))
                    (clip-segments p1 p2 (v2-aref vertices ib1) (v2-aref vertices ib2) normal1
                                   0f0 radius-b (make-id 0 ib2) (make-id 1 ib1) manifold)
                    (b2-assert (member (local-manifold-point-count manifold) '(0 2)))
                    manifold))))))))))

(defvfun collide-chain-segment-and-polygon (segment-a polygon-b (xf xf single-float) cache manifold)
  "b2CollideChainSegmentAndPolygon: one-sided, ghost-aware collision of a chain
segment and a rounded polygon. CACHE is the SIMPLEX-CACHE of the pair, read
and updated (zero it for a new pair). Fills and returns the LOCAL-MANIFOLD
MANIFOLD."
  (declare #.*optimize-hot*)
  (declare (type chain-segment segment-a) (type polygon polygon-b)
           (type simplex-cache cache) (type local-manifold manifold))
  (chain-segment-polygon-manifold (chain-segment-ghost1 segment-a) (chain-segment-point1 segment-a)
                                  (chain-segment-point2 segment-a) (chain-segment-ghost2 segment-a)
                                  (polygon-vertices polygon-b) (polygon-normals polygon-b)
                                  (polygon-count polygon-b) (polygon-radius polygon-b)
                                  (polygon-centroid polygon-b) xf cache manifold))

(defvfun collide-chain-segment-and-capsule (segment-a capsule-b (xf xf single-float) cache manifold)
  "b2CollideChainSegmentAndCapsule: the capsule as a two-vertex rounded polygon.
CACHE is the SIMPLEX-CACHE of the pair, read and updated. Fills and returns the
LOCAL-MANIFOLD MANIFOLD."
  (declare #.*optimize-hot*)
  (declare (type chain-segment segment-a) (type capsule capsule-b)
           (type simplex-cache cache) (type local-manifold manifold))
  (let ((vb (make-point-array)) (nb (make-point-array)))
    (declare (dynamic-extent vb nb))
    (multiple-value-bind (cx cy)
        (make-capsule-polygon (capsule-center1 capsule-b) (capsule-center2 capsule-b) vb nb)
      (chain-segment-polygon-manifold (chain-segment-ghost1 segment-a) (chain-segment-point1 segment-a)
                                      (chain-segment-point2 segment-a) (chain-segment-ghost2 segment-a)
                                      vb nb 2 (capsule-radius capsule-b) (v2 cx cy)
                                      xf cache manifold))))
