;;;; distance.lisp -- GJK distance, shape cast and time of impact (distance.c)
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; Structure differs from the C where it saves allocation:
;;;;  - GJK (GJK / %GJK) works on a stack-allocated flat simplex (21 floats and
;;;;    6 fixnums) instead of a b2Simplex struct, and returns its result as
;;;;    multiple values; SHAPE-DISTANCE, SHAPE-CAST and TIME-OF-IMPACT call it.
;;;;  - The separation function of the TOI is a handful of values (kind, local
;;;;    point, axis) instead of a struct.
;;;;  - b2ComputeShapeDistance's debug simplex array is dropped: box2d fills it
;;;;    only in debug builds, and SIMPLEX-COUNT of the output is always 0, as in
;;;;    box2d when no array is passed.
;;;; The arithmetic is box2d's, operation for operation.

(in-package #:loom-box2d/internal)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(get-sweep-transform segment-distance %segment-distance compute-segment-distance
            make-proxy make-offset-proxy %make-offset-proxy
            shape-distance shape-cast time-of-impact)))

(declaim #.*optimize-default*)

;;; ------------------------------------------------------------------ sweeps

(declaim (inline sweep-xf))
(defun sweep-xf (sweep time)
  "b2GetSweepTransform, inlined in this file (see GET-SWEEP-TRANSFORM)."
  (declare (type sweep sweep) (single-float time))
  (with-arithmetic (:f32)
    (vlet* (((c1 v2) (sweep-c1 sweep))
            ((c2 v2) (sweep-c2 sweep))
            ((q1 rot) (sweep-q1 sweep))
            ((q2 rot) (sweep-q2 sweep))
            ((p v2) (v2+ (v2-scale (- 1f0 time) c1) (v2-scale time c2)))
            ((q rot) (rot-normalize (rot (+ (* (- 1f0 time) q1.c) (* time q2.c))
                                         (+ (* (- 1f0 time) q1.s) (* time q2.s))))))
      ;; Shift to origin
      (make-xf (v2- p (rot-rotate q (sweep-local-center sweep))) q))))

(declaim (ftype (function (sweep single-float)
                          (values single-float single-float single-float single-float &optional))
                get-sweep-transform))
(defun get-sweep-transform (sweep time)
  "b2GetSweepTransform: the transform of SWEEP at TIME, as four values px py c s."
  (declare #.*optimize-hot*)
  (sweep-xf sweep time))

;;; ------------------------------------------------------- segment distance

(declaim (ftype (function (single-float single-float single-float single-float
                           single-float single-float single-float single-float)
                          (values single-float single-float single-float single-float
                                  single-float single-float single-float &optional))
                %segment-distance))
(defvfun segment-distance ((p1 v2 single-float) (q1 v2 single-float)
                           (p2 v2 single-float) (q2 v2 single-float))
  "b2ComputeSegmentDistance: closest points of segments P1-Q1 and P2-Q2 (Ericson
5.1.9). Returns seven values: closest1.x closest1.y closest2.x closest2.y
fraction1 fraction2 distance-squared. See COMPUTE-SEGMENT-DISTANCE for the
variant filling a SEGMENT-DISTANCE-RESULT."
  (declare #.*optimize-hot*)
  (with-arithmetic (:f32)
    (vlet* (((d1 v2) (v2- q1 p1))
            ((d2 v2) (v2- q2 p2))
            ((r v2) (v2- p1 p2))
            (dd1 (v2-dot d1 d1))
            (dd2 (v2-dot d2 d2))
            (rd1 (v2-dot r d1))
            (rd2 (v2-dot r d2))
            ;; FLT_EPSILON * FLT_EPSILON
            (eps-sqr #.(* 1.1920929f-7 1.1920929f-7)))
      (let ((f1 0f0) (f2 0f0))
        (declare (single-float f1 f2))
        (if (or (< dd1 eps-sqr) (< dd2 eps-sqr))
            ;; Handle all degeneracies
            (cond ((>= dd1 eps-sqr)
                   ;; Segment 2 is degenerate
                   (setf f1 (clamp (/ (- rd1) dd1) 0f0 1f0)))
                  ((>= dd2 eps-sqr)
                   ;; Segment 1 is degenerate
                   (setf f2 (clamp (/ rd2 dd2) 0f0 1f0))))
            ;; Non-degenerate segments
            (let* ((d12 (v2-dot d1 d2))
                   (denominator (- (* dd1 dd2) (* d12 d12))))
              ;; Fraction on segment 1
              (when (/= denominator 0f0)
                ;; not parallel
                (setf f1 (clamp (/ (- (* d12 rd2) (* rd1 dd2)) denominator) 0f0 1f0)))
              ;; Compute point on segment 2 closest to p1 + f1 * d1
              (setf f2 (/ (+ (* d12 f1) rd2) dd2))
              ;; Clamping of segment 2 requires a do over on segment 1
              (cond ((< f2 0f0)
                     (setf f2 0f0
                           f1 (clamp (/ (- rd1) dd1) 0f0 1f0)))
                    ((> f2 1f0)
                     (setf f2 1f0
                           f1 (clamp (/ (- d12 rd1) dd1) 0f0 1f0))))))
        (vlet* (((c1 v2) (v2-mul-add p1 f1 d1))
                ((c2 v2) (v2-mul-add p2 f2 d2)))
          (values c1.x c1.y c2.x c2.y f1 f2 (v2-distance-squared c1 c2)))))))

(defun compute-segment-distance (p1x p1y q1x q1y p2x p2y q2x q2y result)
  "b2ComputeSegmentDistance, filling the SEGMENT-DISTANCE-RESULT RESULT (last
argument) and returning it. The points are given as eight single-floats."
  (declare (single-float p1x p1y q1x q1y p2x p2y q2x q2y) (type segment-distance-result result))
  (multiple-value-bind (c1x c1y c2x c2y f1 f2 dsq)
      (segment-distance (v2 p1x p1y) (v2 q1x q1y) (v2 p2x p2y) (v2 q2x q2y))
    (setf (segment-distance-result-closest1 result) (v2 c1x c1y)
          (segment-distance-result-closest2 result) (v2 c2x c2y)
          (segment-distance-result-fraction1 result) f1
          (segment-distance-result-fraction2 result) f2
          (segment-distance-result-distance-squared result) dsq)
    result))

;;; ------------------------------------------------------------------ proxies

(defun make-proxy (points count radius proxy)
  "b2MakeProxy: fill the SHAPE-PROXY PROXY with the first COUNT points (at most
B2_MAX_POLYGON_VERTICES) of the flat float array POINTS (x0 y0 x1 y1 ...) and
RADIUS. Returns PROXY. Despite the name it does not allocate."
  (declare #.*optimize-hot*)
  (declare (type (simple-array single-float (*)) points) (type i32 count)
           (single-float radius) (type shape-proxy proxy))
  (let ((count (min-int count +max-polygon-vertices+))
        (dst (shape-proxy-points proxy)))
    (dotimes (i count)
      (setf (v2-aref dst i) (v2-aref points i)))
    (setf (shape-proxy-count proxy) count
          (shape-proxy-radius proxy) radius)
    proxy))

(defvfun make-offset-proxy (points count radius (position v2 single-float)
                                   (rotation rot single-float) proxy)
  "b2MakeOffsetProxy: as MAKE-PROXY, with each point transformed by (POSITION,
ROTATION). Called like an operator: (make-offset-proxy pts n r p q proxy)."
  (declare #.*optimize-hot*)
  (declare (type (simple-array single-float (*)) points) (type i32 count)
           (single-float radius) (type shape-proxy proxy))
  (let ((count (min-int count +max-polygon-vertices+))
        (dst (shape-proxy-points proxy)))
    (dotimes (i count)
      (setf (v2-aref dst i) (xf-point (make-xf position rotation) (v2-aref points i))))
    (setf (shape-proxy-count proxy) count
          (shape-proxy-radius proxy) radius)
    proxy))

;;; ------------------------------------------------------------------ simplex
;;;
;;; A b2Simplex is held in a flat single-float array SF of three vertices of 7
;;; floats each (wA.x wA.y wB.x wB.y w.x w.y a) and a fixnum array SI of three
;;; (indexA indexB) pairs. Vertex K is b2Simplex.v{K+1}.

(deftype simplex-floats () '(simple-array single-float (21)))
(deftype simplex-indices () '(simple-array fixnum (6)))

(defmacro sv-wa (sf k) `(v2-ref ,sf (* 7 ,k)))
(defmacro sv-wb (sf k) `(v2-ref ,sf (+ (* 7 ,k) 2)))
(defmacro sv-w (sf k) `(v2-ref ,sf (+ (* 7 ,k) 4)))
(defmacro sv-a (sf k) `(aref ,sf (+ (* 7 ,k) 6)))
(defmacro si-a (si k) `(aref ,si (* 2 ,k)))
(defmacro si-b (si k) `(aref ,si (+ (* 2 ,k) 1)))

(defmacro copy-simplex-vertex (sf si from to)
  "s->v{TO+1} = s->v{FROM+1}; FROM and TO are constants."
  `(progn
     ,@(loop for j below 7
             collect `(setf (aref ,sf ,(+ (* 7 to) j)) (aref ,sf ,(+ (* 7 from) j))))
     (setf (si-a ,si ,to) (si-a ,si ,from)
           (si-b ,si ,to) (si-b ,si ,from))))

(declaim (inline find-support))
(defun find-support (points count dx dy)
  "b2FindSupport: index of the point of POINTS (COUNT of them) furthest along (DX, DY)."
  (declare #.*optimize-hot*)
  (declare (type point-array points) (type i32 count) (single-float dx dy))
  (let ((best-index 0)
        (best-value (v2-dot (v2-aref points 0) (v2 dx dy))))
    (declare (fixnum best-index) (single-float best-value))
    (loop for i of-type fixnum from 1 below count
          do (let ((value (v2-dot (v2-aref points i) (v2 dx dy))))
               (when (> value best-value)
                 (setf best-index i
                       best-value value))))
    best-index))

(deftype cache-indices () '(simple-array u8 (3)))

(declaim (inline write-simplex-cache))
(defun write-simplex-cache (ca cb si count)
  "b2MakeSimplexCache: store the indices of the simplex (SI, COUNT) in the cache
index arrays CA, CB (the count is returned by the caller). Unused entries are
zeroed, as box2d starts from a zero-initialized cache."
  (declare #.*optimize-hot*)
  (declare (type cache-indices ca cb) (type simplex-indices si) (fixnum count))
  (dotimes (i 3)
    (if (< i count)
        (setf (aref ca i) (ldb (byte 8 0) (si-a si i))
              (aref cb i) (ldb (byte 8 0) (si-b si i)))
        (setf (aref ca i) 0
              (aref cb i) 0)))
  (ldb (byte 16 0) count))

(declaim (inline witness-points))
(defun witness-points (sf count)
  "b2ComputeWitnessPoints: the closest points on A and B of the simplex, as four
values a.x a.y b.x b.y."
  (declare #.*optimize-hot*)
  (declare (type simplex-floats sf) (fixnum count))
  (case count
    (1 (values (aref sf 0) (aref sf 1) (aref sf 2) (aref sf 3)))
    (2 (let ((a1 (sv-a sf 0)) (a2 (sv-a sf 1)))
         ;; b2Weight2
         (values (+ (* a1 (aref sf 0)) (* a2 (aref sf 7)))
                 (+ (* a1 (aref sf 1)) (* a2 (aref sf 8)))
                 (+ (* a1 (aref sf 2)) (* a2 (aref sf 9)))
                 (+ (* a1 (aref sf 3)) (* a2 (aref sf 10))))))
    (3 (let* ((a1 (sv-a sf 0)) (a2 (sv-a sf 1)) (a3 (sv-a sf 2))
              ;; b2Weight3; b is a copy of a, as in box2d
              (x (+ (+ (* a1 (aref sf 0)) (* a2 (aref sf 7))) (* a3 (aref sf 14))))
              (y (+ (+ (* a1 (aref sf 1)) (* a2 (aref sf 8))) (* a3 (aref sf 15)))))
         (values x y x y)))
    (t (values 0f0 0f0 0f0 0f0))))

(declaim (inline solve-simplex2))
(defun solve-simplex2 (sf si)
  "b2SolveSimplex2: reduce the 2-simplex; returns the search direction (towards
the origin) and the new count as three values."
  (declare #.*optimize-hot*)
  (declare (type simplex-floats sf) (type simplex-indices si))
  (vlet* (((w1 v2) (sv-w sf 0))
          ((w2 v2) (sv-w sf 1))
          ((e12 v2) (v2- w2 w1))
          ;; w1 region
          (d12-2 (- (v2-dot w1 e12))))
    (if (<= d12-2 0f0)
        ;; a2 <= 0, so we clamp it to 0
        (progn (setf (sv-a sf 0) 1f0)
               (values (- w1.x) (- w1.y) 1))
        ;; w2 region
        (let ((d12-1 (v2-dot w2 e12)))
          (if (<= d12-1 0f0)
              ;; a1 <= 0, so we clamp it to 0
              (progn (setf (sv-a sf 1) 1f0)
                     (copy-simplex-vertex sf si 1 0)
                     (values (- w2.x) (- w2.y) 1))
              ;; Must be in e12 region.
              (let ((inv-d12 (/ 1f0 (+ d12-1 d12-2))))
                (setf (sv-a sf 0) (* d12-1 inv-d12)
                      (sv-a sf 1) (* d12-2 inv-d12))
                (vlet* (((d v2) (v2-cross-sv (v2-cross (v2+ w1 w2) e12) e12)))
                  (values d.x d.y 2))))))))

(declaim (inline solve-simplex3))
(defun solve-simplex3 (sf si)
  "b2SolveSimplex3: reduce the 3-simplex; returns the search direction and the new
count as three values (direction zero and count 3 when the origin is inside)."
  (declare #.*optimize-hot*)
  (declare (type simplex-floats sf) (type simplex-indices si))
  (vlet* (((w1 v2) (sv-w sf 0))
          ((w2 v2) (sv-w sf 1))
          ((w3 v2) (sv-w sf 2))
          ;; Edge12
          ((e12 v2) (v2- w2 w1))
          (w1e12 (v2-dot w1 e12))
          (w2e12 (v2-dot w2 e12))
          (d12-1 w2e12)
          (d12-2 (- w1e12))
          ;; Edge13
          ((e13 v2) (v2- w3 w1))
          (w1e13 (v2-dot w1 e13))
          (w3e13 (v2-dot w3 e13))
          (d13-1 w3e13)
          (d13-2 (- w1e13))
          ;; Edge23
          ((e23 v2) (v2- w3 w2))
          (w2e23 (v2-dot w2 e23))
          (w3e23 (v2-dot w3 e23))
          (d23-1 w3e23)
          (d23-2 (- w2e23))
          ;; Triangle123
          (n123 (v2-cross e12 e13))
          (d123-1 (* n123 (v2-cross w2 w3)))
          (d123-2 (* n123 (v2-cross w3 w1)))
          (d123-3 (* n123 (v2-cross w1 w2))))
    (cond
      ;; w1 region
      ((and (<= d12-2 0f0) (<= d13-2 0f0))
       (setf (sv-a sf 0) 1f0)
       (values (- w1.x) (- w1.y) 1))
      ;; e12
      ((and (> d12-1 0f0) (> d12-2 0f0) (<= d123-3 0f0))
       (let ((inv-d12 (/ 1f0 (+ d12-1 d12-2))))
         (setf (sv-a sf 0) (* d12-1 inv-d12)
               (sv-a sf 1) (* d12-2 inv-d12))
         (vlet* (((d v2) (v2-cross-sv (v2-cross (v2+ w1 w2) e12) e12)))
           (values d.x d.y 2))))
      ;; e13
      ((and (> d13-1 0f0) (> d13-2 0f0) (<= d123-2 0f0))
       (let ((inv-d13 (/ 1f0 (+ d13-1 d13-2))))
         (setf (sv-a sf 0) (* d13-1 inv-d13)
               (sv-a sf 2) (* d13-2 inv-d13))
         (copy-simplex-vertex sf si 2 1)
         (vlet* (((d v2) (v2-cross-sv (v2-cross (v2+ w1 w3) e13) e13)))
           (values d.x d.y 2))))
      ;; w2 region
      ((and (<= d12-1 0f0) (<= d23-2 0f0))
       (setf (sv-a sf 1) 1f0)
       (copy-simplex-vertex sf si 1 0)
       (values (- w2.x) (- w2.y) 1))
      ;; w3 region
      ((and (<= d13-1 0f0) (<= d23-1 0f0))
       (setf (sv-a sf 2) 1f0)
       (copy-simplex-vertex sf si 2 0)
       (values (- w3.x) (- w3.y) 1))
      ;; e23
      ((and (> d23-1 0f0) (> d23-2 0f0) (<= d123-1 0f0))
       (let ((inv-d23 (/ 1f0 (+ d23-1 d23-2))))
         (setf (sv-a sf 1) (* d23-1 inv-d23)
               (sv-a sf 2) (* d23-2 inv-d23))
         (copy-simplex-vertex sf si 2 0)
         (vlet* (((d v2) (v2-cross-sv (v2-cross (v2+ w2 w3) e23) e23)))
           (values d.x d.y 2))))
      ;; Must be in triangle123
      (t
       (let ((inv-d123 (/ 1f0 (+ (+ d123-1 d123-2) d123-3))))
         (setf (sv-a sf 0) (* d123-1 inv-d123)
               (sv-a sf 1) (* d123-2 inv-d123)
               (sv-a sf 2) (* d123-3 inv-d123))
         ;; No search direction
         (values 0f0 0f0 3))))))

;;; --------------------------------------------------------------------- GJK

(defconstant +gjk-max-iterations+ 20)

(declaim (ftype (function (shape-proxy shape-proxy single-float single-float single-float single-float
                           u16 cache-indices cache-indices)
                          (values single-float single-float single-float single-float
                                  single-float single-float single-float fixnum u16 &optional))
                %gjk))
(defvfun gjk (proxy-a proxy-b (transform xf single-float) cache-count ca cb)
  "b2ComputeShapeDistance without radii: GJK distance between PROXY-A and
PROXY-B, B placed in A's frame by TRANSFORM. The simplex cache is given as its
count CACHE-COUNT and index arrays CA, CB (b2SimplexCache.indexA/B); it
warm-starts the simplex, and the final simplex is written back to CA, CB.
Returns nine values: point-a.x point-a.y point-b.x point-b.y normal.x normal.y
distance iterations new-cache-count. ITERATIONS is 0 exactly when box2d returns
early on overlap (normal zero, radii not to be applied)."
  (declare #.*optimize-hot*)
  (declare (type shape-proxy proxy-a proxy-b) (type u16 cache-count) (type cache-indices ca cb))
  (let ((points-a (shape-proxy-points proxy-a))
        (count-a (shape-proxy-count proxy-a))
        (count-b (shape-proxy-count proxy-b))
        (points-b (make-array #.(* 2 +max-polygon-vertices+) :element-type 'single-float))
        (sf (make-array 21 :element-type 'single-float))
        (si (make-array 6 :element-type 'fixnum))
        ;; saveA in 0..2, saveB in 3..5
        (save (make-array 6 :element-type 'fixnum))
        (count 0))
    (declare (dynamic-extent points-b sf si save) (fixnum count))
    ;; Get proxyB in frame A to avoid further transforms in the main loop.
    (let ((src (shape-proxy-points proxy-b)))
      (dotimes (i count-b)
        (setf (v2-aref points-b i) (xf-point transform (v2-aref src i)))))
    ;; b2MakeSimplexFromCache
    (progn
      (b2-assert (<= cache-count 3))
      (setf count cache-count)
      (dotimes (i count)
        (let ((ia (aref ca i)) (ib (aref cb i)))
          (setf (si-a si i) ia
                (si-b si i) ib
                (sv-wa sf i) (v2-aref points-a ia)
                (sv-wb sf i) (v2-aref points-b ib)
                (sv-w sf i) (v2- (sv-wa sf i) (sv-wb sf i))
                ;; invalid
                (sv-a sf i) -1f0)))
      ;; If the cache is empty or invalid ...
      (when (= count 0)
        (setf (si-a si 0) 0
              (si-b si 0) 0
              (sv-wa sf 0) (v2-aref points-a 0)
              (sv-wb sf 0) (v2-aref points-b 0)
              (sv-w sf 0) (v2- (sv-wa sf 0) (sv-wb sf 0))
              (sv-a sf 0) 1f0
              count 1)))
    (let ((nx 0f0) (ny 0f0) (iteration 0))
      (declare (single-float nx ny) (fixnum iteration))
      (macrolet ((overlap ()
                   ;; Overlap: cache the simplex, distance zero, no normal.
                   `(progn
                      (let ((new-count (write-simplex-cache ca cb si count)))
                        (multiple-value-bind (ax ay bx by) (witness-points sf count)
                          (return-from %gjk (values ax ay bx by 0f0 0f0 0f0 0 new-count)))))))
        ;; Main iteration loop. All computations are done in frame A.
        (loop while (< iteration +gjk-max-iterations+)
              do (let ((save-count count))
                   (declare (fixnum save-count))
                   ;; Copy simplex so we can identify duplicates.
                   (dotimes (i save-count)
                     (setf (aref save i) (si-a si i)
                           (aref save (+ i 3)) (si-b si i)))
                   (multiple-value-bind (dx dy new-count)
                       (case count
                         (1 (values (- (aref sf 4)) (- (aref sf 5)) 1))
                         (2 (solve-simplex2 sf si))
                         (3 (solve-simplex3 sf si))
                         (t (values 0f0 0f0 count)))
                     (declare (single-float dx dy) (fixnum new-count))
                     (setf count new-count)
                     ;; If we have 3 points, then the origin is in the corresponding triangle.
                     (when (= count 3)
                       (overlap))
                     ;; Ensure the search direction is numerically fit.
                     (when (< (+ (* dx dx) (* dy dy))
                              #.(* 1000f0 least-positive-normalized-single-float))
                       ;; The origin is probably contained by a line segment or
                       ;; triangle. Thus the shapes are overlapped.
                       (overlap))
                     ;; Save the normal
                     (setf nx dx ny dy)
                     ;; Compute a tentative new simplex vertex using support points.
                     (let ((ia (find-support points-a count-a dx dy))
                           (ib (find-support points-b count-b (- dx) (- dy))))
                       (setf (si-a si count) ia
                             (sv-wa sf count) (v2-aref points-a ia)
                             (si-b si count) ib
                             (sv-wb sf count) (v2-aref points-b ib)
                             (sv-w sf count) (v2- (sv-wa sf count) (sv-wb sf count)))
                       ;; Iteration count is equated to the number of support point calls.
                       (incf iteration)
                       ;; Check for duplicate support points. This is the main termination criteria.
                       (when (loop for i of-type fixnum below save-count
                                     thereis (and (= ia (aref save i)) (= ib (aref save (+ i 3)))))
                         (return))
                       ;; New vertex is valid and needed.
                       (incf count))))))
      ;; Prepare output in frame A
      (multiple-value-bind (ax ay bx by) (witness-points sf count)
        (declare (single-float ax ay bx by))
        ;; Cache the simplex
        (let ((new-count (write-simplex-cache ca cb si count)))
          (vlet* (((normal v2) (with-arithmetic (:f32) (v2-normalize (v2 nx ny)))))
            (values ax ay bx by normal.x normal.y (v2-distance (v2 ax ay) (v2 bx by))
                    iteration new-count)))))))

(defun shape-distance (input cache output)
  "b2ComputeShapeDistance: closest points of the two proxies of the
DISTANCE-INPUT INPUT, in A's frame. CACHE (a SIMPLEX-CACHE, zero on the first
call) is read and updated. Fills and returns the DISTANCE-OUTPUT OUTPUT.
box2d's debug simplex array is not supported; SIMPLEX-COUNT is always 0."
  (declare #.*optimize-hot*)
  (declare (type distance-input input) (type simplex-cache cache) (type distance-output output))
  (multiple-value-bind (pax pay pbx pby nx ny distance iterations cache-count)
      (gjk (distance-input-proxy-a input) (distance-input-proxy-b input)
           (distance-input-transform input) (simplex-cache-count cache)
           (simplex-cache-index-a cache) (simplex-cache-index-b cache))
    (declare (single-float pax pay pbx pby nx ny distance) (fixnum iterations))
    (setf (simplex-cache-count cache) cache-count)
    ;; Apply radii if requested (box2d's early overlap returns skip this).
    (when (and (> iterations 0) (distance-input-use-radii input))
      (let ((radius-a (shape-proxy-radius (distance-input-proxy-a input)))
            (radius-b (shape-proxy-radius (distance-input-proxy-b input))))
        (setf distance (fmax 0f0 (- (- distance radius-a) radius-b)))
        ;; Keep closest points on perimeter even if overlapped, this way the points move smoothly.
        (setf (values pax pay) (v2-mul-add (v2 pax pay) radius-a (v2 nx ny))
              (values pbx pby) (v2-mul-sub (v2 pbx pby) radius-b (v2 nx ny)))))
    (setf (distance-output-point-a output) (v2 pax pay)
          (distance-output-point-b output) (v2 pbx pby)
          (distance-output-normal output) (v2 nx ny)
          (distance-output-distance output) distance
          (distance-output-iterations output) iterations
          (distance-output-simplex-count output) 0)
    output))

(defmacro with-local-simplex-cache ((count ca cb) &body body)
  "Bind COUNT, CA, CB to a zeroed b2SimplexCache (count and stack-allocated
index arrays) around BODY."
  `(let ((,count 0)
         (,ca (make-array 3 :element-type 'u8 :initial-element 0))
         (,cb (make-array 3 :element-type 'u8 :initial-element 0)))
     (declare (type u16 ,count) (dynamic-extent ,ca ,cb))
     ,@body))

;;; -------------------------------------------------------------- shape cast

(defun shape-cast (input output)
  "b2CastShape: linear cast of proxy B (moving by TRANSLATION-B) against proxy A
by conservative advancement, in A's frame. INPUT is a SHAPE-CAST-PAIR-INPUT;
fills and returns the CAST-OUTPUT OUTPUT."
  (declare #.*optimize-hot*)
  (declare (type shape-cast-pair-input input) (type cast-output output))
  (let* ((proxy-a (shape-cast-pair-input-proxy-a input))
         (proxy-b (shape-cast-pair-input-proxy-b input))
         (radius-a (shape-proxy-radius proxy-a))
         (radius-b (shape-proxy-radius proxy-b))
         (max-fraction (shape-cast-pair-input-max-fraction input))
         ;; Compute tolerance
         (linear-slop (linear-slop))
         (total-radius (+ radius-a radius-b))
         (target (fmax linear-slop (- total-radius linear-slop)))
         (tolerance (* 0.25f0 linear-slop))
         (fraction 0f0))
    (declare (single-float target fraction))
    (b2-assert (> target tolerance))
    (setf (cast-output-normal output) (v2 0f0 0f0)
          (cast-output-point output) (v2 0f0 0f0)
          (cast-output-fraction output) 0f0
          (cast-output-iterations output) 0
          (cast-output-hit output) nil)
    (with-local-simplex-cache (cache-count ca cb)
      (vlet* (((xf0 xf) (shape-cast-pair-input-transform input))
              ((delta2 v2) (shape-cast-pair-input-translation-b input))
              ;; The whole cast runs in frame A. Advance the relative pose of B
              ;; in float each iteration.
              ((transform xf) xf0))
        (dotimes (iteration 20)
          (incf (cast-output-iterations output))
          (multiple-value-bind (pax pay pbx pby nx ny distance iterations new-count)
              (gjk proxy-a proxy-b transform cache-count ca cb)
            (declare (single-float pax pay pbx pby nx ny distance) (ignore iterations))
            (setf cache-count new-count)
            (when (< distance (+ target tolerance))
              (cond ((/= iteration 0)
                     ;; Regular hit
                     (setf (cast-output-fraction output) fraction
                           (cast-output-point output) (v2-mul-add (v2 pax pay) radius-a (v2 nx ny))
                           (cast-output-normal output) (v2 nx ny)
                           (cast-output-hit output) t)
                     (return-from shape-cast output))
                    ((and (shape-cast-pair-input-can-encroach input)
                          (> distance (* 2f0 linear-slop)))
                     (setf target (- distance linear-slop)))
                    (t
                     ;; Initial overlap
                     (setf (cast-output-hit output) t)
                     ;; Compute a common point
                     (vlet* (((c1 v2) (v2-mul-add (v2 pax pay) radius-a (v2 nx ny)))
                             ((c2 v2) (v2-mul-add (v2 pbx pby) (- radius-b) (v2 nx ny))))
                       (setf (cast-output-point output) (v2-lerp c1 c2 0.5f0)))
                     (return-from shape-cast output))))
            ;; Check if shapes are approaching each other
            (let ((denominator (v2-dot delta2 (v2 nx ny))))
              (when (>= denominator 0f0)
                ;; Miss
                (return-from shape-cast output))
              ;; Advance sweep
              (setf fraction (+ fraction (/ (- target distance) denominator)))
              (when (>= fraction max-fraction)
                ;; Miss
                (return-from shape-cast output))
              (setf (values transform.px transform.py)
                    (v2-mul-add (v2 xf0.px xf0.py) fraction delta2)))))))
    ;; Failure!
    output))

;;; ---------------------------------------------------------- time of impact
;;;
;;; b2SeparationFunction is the values KIND (:points, :face-a or :face-b),
;;; LOCAL-POINT and AXIS; its proxies and sweeps are those of the TOI input.

(declaim (ftype (function (u16 cache-indices cache-indices shape-proxy sweep shape-proxy sweep single-float)
                          (values (member :points :face-a :face-b)
                                  single-float single-float single-float single-float &optional))
                make-separation-function))
(defun make-separation-function (count ia ib proxy-a sweep-a proxy-b sweep-b t1)
  "b2MakeSeparationFunction: COUNT, IA, IB are the simplex cache. Returns five
values kind local-point.x local-point.y axis.x axis.y."
  (declare #.*optimize-hot*)
  (declare (type u16 count) (type cache-indices ia ib) (type shape-proxy proxy-a proxy-b)
           (type sweep sweep-a sweep-b) (single-float t1))
  (let ((points-a (shape-proxy-points proxy-a))
        (points-b (shape-proxy-points proxy-b)))
    (b2-assert (< 0 count 3))
    (with-arithmetic (:f32)
      (vlet* (((xfa xf) (sweep-xf sweep-a t1))
              ((xfb xf) (sweep-xf sweep-b t1)))
        (cond
          ((= count 1)
           (vlet* (((local-point-a v2) (v2-aref points-a (aref ia 0)))
                   ((local-point-b v2) (v2-aref points-b (aref ib 0)))
                   ((point-a v2) (xf-point xfa local-point-a))
                   ((point-b v2) (xf-point xfb local-point-b))
                   ((axis v2) (v2-normalize (v2- point-b point-a))))
             (values :points 0f0 0f0 axis.x axis.y)))
          ((= (aref ia 0) (aref ia 1))
           ;; Two points on B and one on A.
           (vlet* (((local-point-b1 v2) (v2-aref points-b (aref ib 0)))
                   ((local-point-b2 v2) (v2-aref points-b (aref ib 1)))
                   ((axis v2) (v2-normalize (v2-cross-vs (v2- local-point-b2 local-point-b1) 1f0)))
                   ((normal v2) (rot-rotate (xf-q xfb) axis))
                   ((local-point v2) (v2 (* 0.5f0 (+ local-point-b1.x local-point-b2.x))
                                         (* 0.5f0 (+ local-point-b1.y local-point-b2.y))))
                   ((point-b v2) (xf-point xfb local-point))
                   ((local-point-a v2) (v2-aref points-a (aref ia 0)))
                   ((point-a v2) (xf-point xfa local-point-a))
                   (s (v2-dot (v2- point-a point-b) normal)))
             (if (< s 0f0)
                 (values :face-b local-point.x local-point.y (- axis.x) (- axis.y))
                 (values :face-b local-point.x local-point.y axis.x axis.y))))
          (t
           ;; Two points on A and one or two points on B.
           (vlet* (((local-point-a1 v2) (v2-aref points-a (aref ia 0)))
                   ((local-point-a2 v2) (v2-aref points-a (aref ia 1)))
                   ((axis v2) (v2-normalize (v2-cross-vs (v2- local-point-a2 local-point-a1) 1f0)))
                   ((normal v2) (rot-rotate (xf-q xfa) axis))
                   ((local-point v2) (v2 (* 0.5f0 (+ local-point-a1.x local-point-a2.x))
                                         (* 0.5f0 (+ local-point-a1.y local-point-a2.y))))
                   ((point-a v2) (xf-point xfa local-point))
                   ((local-point-b v2) (v2-aref points-b (aref ib 0)))
                   ((point-b v2) (xf-point xfb local-point-b))
                   (s (v2-dot (v2- point-b point-a) normal)))
             (if (< s 0f0)
                 (values :face-a local-point.x local-point.y (- axis.x) (- axis.y))
                 (values :face-a local-point.x local-point.y axis.x axis.y)))))))))

(declaim (ftype (function ((member :points :face-a :face-b) single-float single-float
                           single-float single-float shape-proxy sweep shape-proxy sweep single-float)
                          (values single-float fixnum fixnum &optional))
                %find-min-separation))
(defvfun find-min-separation (kind (local-point v2 single-float) (axis v2 single-float)
                                   proxy-a sweep-a proxy-b sweep-b tt)
  "b2FindMinSeparation: the separation at time TT along the separation function,
and the witness point indices: three values separation index-a index-b."
  (declare #.*optimize-hot*)
  (declare (type shape-proxy proxy-a proxy-b) (type sweep sweep-a sweep-b) (single-float tt))
  (let ((points-a (shape-proxy-points proxy-a))
        (points-b (shape-proxy-points proxy-b)))
    (vlet* (((xfa xf) (sweep-xf sweep-a tt))
            ((xfb xf) (sweep-xf sweep-b tt)))
      (ecase kind
        (:points
         (vlet* (((axis-a v2) (rot-inv-rotate (xf-q xfa) axis))
                 ((axis-b v2) (rot-inv-rotate (xf-q xfb) (v2-neg axis)))
                 (index-a (find-support points-a (shape-proxy-count proxy-a) axis-a.x axis-a.y))
                 (index-b (find-support points-b (shape-proxy-count proxy-b) axis-b.x axis-b.y))
                 ((point-a v2) (xf-point xfa (v2-aref points-a index-a)))
                 ((point-b v2) (xf-point xfb (v2-aref points-b index-b))))
           (values (v2-dot (v2- point-b point-a) axis) index-a index-b)))
        (:face-a
         (vlet* (((normal v2) (rot-rotate (xf-q xfa) axis))
                 ((point-a v2) (xf-point xfa local-point))
                 ((axis-b v2) (rot-inv-rotate (xf-q xfb) (v2-neg normal)))
                 (index-b (find-support points-b (shape-proxy-count proxy-b) axis-b.x axis-b.y))
                 ((point-b v2) (xf-point xfb (v2-aref points-b index-b))))
           (values (v2-dot (v2- point-b point-a) normal) -1 index-b)))
        (:face-b
         (vlet* (((normal v2) (rot-rotate (xf-q xfb) axis))
                 ((point-b v2) (xf-point xfb local-point))
                 ((axis-a v2) (rot-inv-rotate (xf-q xfa) (v2-neg normal)))
                 (index-a (find-support points-a (shape-proxy-count proxy-a) axis-a.x axis-a.y))
                 ((point-a v2) (xf-point xfa (v2-aref points-a index-a))))
           (values (v2-dot (v2- point-a point-b) normal) index-a -1)))))))

(declaim (ftype (function ((member :points :face-a :face-b) single-float single-float
                           single-float single-float shape-proxy sweep shape-proxy sweep
                           fixnum fixnum single-float)
                          (values single-float &optional))
                %evaluate-separation))
(defvfun evaluate-separation (kind (local-point v2 single-float) (axis v2 single-float)
                                   proxy-a sweep-a proxy-b sweep-b index-a index-b tt)
  "b2EvaluateSeparation: the separation at time TT of the witness points INDEX-A, INDEX-B."
  (declare #.*optimize-hot*)
  (declare (type shape-proxy proxy-a proxy-b) (type sweep sweep-a sweep-b)
           (fixnum index-a index-b) (single-float tt))
  (let ((points-a (shape-proxy-points proxy-a))
        (points-b (shape-proxy-points proxy-b)))
    (vlet* (((xfa xf) (sweep-xf sweep-a tt))
            ((xfb xf) (sweep-xf sweep-b tt)))
      (ecase kind
        (:points
         (vlet* (((point-a v2) (xf-point xfa (v2-aref points-a index-a)))
                 ((point-b v2) (xf-point xfb (v2-aref points-b index-b))))
           (v2-dot (v2- point-b point-a) axis)))
        (:face-a
         (vlet* (((normal v2) (rot-rotate (xf-q xfa) axis))
                 ((point-a v2) (xf-point xfa local-point))
                 ((point-b v2) (xf-point xfb (v2-aref points-b index-b))))
           (v2-dot (v2- point-b point-a) normal)))
        (:face-b
         (vlet* (((normal v2) (rot-rotate (xf-q xfb) axis))
                 ((point-b v2) (xf-point xfb local-point))
                 ((point-a v2) (xf-point xfa (v2-aref points-a index-a))))
           (v2-dot (v2- point-a point-b) normal)))))))

(defconstant +toi-max-iterations+ 20)

(defun time-of-impact (input output)
  "b2ComputeTimeOfImpact: upper bound on the time in [0, max-fraction] before the
proxies of the TOI-INPUT INPUT penetrate, by the local separating axis method.
Fills and returns the TOI-OUTPUT OUTPUT."
  (declare #.*optimize-hot*)
  (declare (type toi-input input) (type toi-output output))
  (let* ((proxy-a (toi-input-proxy-a input))
         (proxy-b (toi-input-proxy-b input))
         (sweep-a (toi-input-sweep-a input))
         (sweep-b (toi-input-sweep-b input))
         (radius-a (shape-proxy-radius proxy-a))
         (radius-b (shape-proxy-radius proxy-b))
         (t-max (toi-input-max-fraction input))
         ;; Setup target distance and tolerance
         (total-radius (+ radius-a radius-b))
         ;; The target is just touching so the solver can make the contact rigid.
         (target (fmax (linear-slop) total-radius))
         (tolerance (* 0.25f0 (linear-slop)))
         (t1 0f0)
         (distance-iterations 0))
    (declare (single-float t1) (fixnum distance-iterations))
    (b2-assert (> target tolerance))
    (setf (toi-output-state output) :unknown
          (toi-output-point output) (v2 0f0 0f0)
          (toi-output-normal output) (v2 0f0 0f0)
          (toi-output-fraction output) t-max)
    (with-local-simplex-cache (cache-count ca cb)
      ;; The outer loop progressively attempts to compute new separating axes.
      ;; This loop terminates when an axis is repeated (no progress is made).
      (loop
        ;; Get the distance between shapes. We can also use the results to get
        ;; a separating axis.
        (vlet* (((xfa xf) (sweep-xf sweep-a t1))
                ((xfb xf) (sweep-xf sweep-b t1)))
          (multiple-value-bind (pax pay pbx pby nx ny distance iterations new-count)
              (gjk proxy-a proxy-b (xf-inv-mul xfa xfb) cache-count ca cb)
            (declare (single-float pax pay pbx pby nx ny distance) (ignore iterations))
            (setf cache-count new-count)
            ;; The distance query runs in frame A, project the witness data back to world
            (vlet* (((world-normal v2) (rot-rotate (xf-q xfa) (v2 nx ny)))
                    ((world-point-a v2) (xf-point xfa (v2 pax pay)))
                    ((world-point-b v2) (xf-point xfa (v2 pbx pby))))
              (macrolet ((finish (state fraction)
                           ;; Averaged hit point
                           `(vlet* (((pa v2) (v2-mul-add world-point-a radius-a world-normal))
                                    ((pb v2) (v2-mul-add world-point-b (- radius-b) world-normal)))
                              (setf (toi-output-state output) ,state
                                    (toi-output-point output) (v2-lerp pa pb 0.5f0)
                                    (toi-output-normal output) world-normal
                                    (toi-output-fraction output) ,fraction))))
                (incf distance-iterations)
                ;; If the shapes are overlapped, we give up on continuous collision.
                (when (<= distance 0f0)
                  ;; Failure!
                  (setf (toi-output-state output) :overlapped
                        (toi-output-fraction output) 0f0)
                  (return))
                (when (<= distance (+ target tolerance))
                  ;; Success!
                  (finish :hit t1)
                  (return))
                ;; Initialize the separating axis.
                (multiple-value-bind (kind lpx lpy axx axy)
                    (make-separation-function cache-count ca cb proxy-a sweep-a proxy-b sweep-b t1)
                  (declare (single-float lpx lpy axx axy))
                  (let ((done nil) (t2 t-max) (push-back-iterations 0))
                    (declare (single-float t2) (fixnum push-back-iterations))
                    ;; Compute the TOI on the separating axis. We do this by
                    ;; successively resolving the deepest point. This loop is
                    ;; bounded by the number of vertices.
                    (loop
                      ;; Find the deepest point at t2. Store the witness point indices.
                      (multiple-value-bind (s2 index-a index-b)
                          (find-min-separation kind (v2 lpx lpy) (v2 axx axy)
                                               proxy-a sweep-a proxy-b sweep-b t2)
                        (declare (single-float s2) (fixnum index-a index-b))
                        ;; Is the final configuration separated?
                        (when (> s2 (+ target tolerance))
                          ;; Victory!
                          (setf (toi-output-state output) :separated
                                (toi-output-fraction output) t-max
                                done t)
                          (return))
                        ;; Has the separation reached tolerance?
                        (when (> s2 (- target tolerance))
                          ;; Advance the sweeps
                          (setf t1 t2)
                          (return))
                        ;; Compute the initial separation of the witness points.
                        (let ((s1 (evaluate-separation kind (v2 lpx lpy) (v2 axx axy)
                                                       proxy-a sweep-a proxy-b sweep-b
                                                       index-a index-b t1)))
                          (declare (single-float s1))
                          ;; Check for initial overlap. This might happen if the
                          ;; root finder runs out of iterations.
                          (when (< s1 (- target tolerance))
                            (setf (toi-output-state output) :failed
                                  (toi-output-fraction output) t1
                                  done t)
                            (return))
                          ;; Check for touching
                          (when (<= s1 (+ target tolerance))
                            ;; Success! t1 should hold the TOI (could be 0.0).
                            (finish :hit t1)
                            (setf done t)
                            (return))
                          ;; Compute 1D root of: f(x) - target = 0
                          (let ((root-iteration-count 0) (a1 t1) (a2 t2))
                            (declare (fixnum root-iteration-count) (single-float a1 a2))
                            (loop
                              ;; Use a mix of false position and bisection.
                              (let ((tt (if (oddp root-iteration-count)
                                            ;; False position to improve convergence.
                                            (+ a1 (/ (* (- target s1) (- a2 a1)) (- s2 s1)))
                                            ;; Bisection to guarantee progress.
                                            (* 0.5f0 (+ a1 a2)))))
                                (declare (single-float tt))
                                (incf root-iteration-count)
                                (let ((s (evaluate-separation kind (v2 lpx lpy) (v2 axx axy)
                                                              proxy-a sweep-a proxy-b sweep-b
                                                              index-a index-b tt)))
                                  (declare (single-float s))
                                  ;; Has the separation reached tolerance?
                                  (when (< (abs-float (- s target)) tolerance)
                                    ;; t2 holds a tentative value for t1
                                    (setf t2 tt)
                                    (return))
                                  ;; Ensure we continue to bracket the root.
                                  (if (> s target)
                                      (setf a1 tt s1 s)
                                      (setf a2 tt s2 s))
                                  (when (= root-iteration-count 50)
                                    (return))))))
                          (incf push-back-iterations)
                          (when (= push-back-iterations +max-polygon-vertices+)
                            (return)))))
                    (when done
                      (return))
                    (when (= distance-iterations +toi-max-iterations+)
                      ;; Root finder got stuck. Semi-victory.
                      (finish :failed t1)
                      (return))))))))))
    output))
