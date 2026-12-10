;;;; chain-builder.lisp -- merge polygons into chain loops (chain_builder.c)
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; COMPUTE-CHAINS welds the vertices of a set of polygons, splits T-junctions,
;;;; cancels shared (antiparallel) edges and walks the surviving outline into
;;;; loops. box2d's verstable hash maps (b2IndexMap) are only ever looked up by
;;;; key, never iterated, so EQL hash tables give the same results; everything
;;;; else (edge order, the insertion sort of splits, the loop walk) follows the
;;;; C control flow, so chains come out in C's order.
;;;;
;;;; This is not per-step code; it allocates freely, as box2d does.

(in-package #:loom-box2d/internal)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(compute-chains free-chains chain-status)))

(declaim #.*optimize-default*)

(deftype chain-status ()
  "b2ChainStatus: b2_chainStatusSuccess, b2_chainStatusCornerTouch, b2_chainStatusOverlap."
  '(member :success :corner-touch :overlap))

(define-b2-struct chain-data
  "b2ChainData: one chain loop. POINTS is a flat single-float array x0 y0 x1 y1
... of COUNT points (length 2 COUNT)."
  (points (make-array 0 :element-type 'single-float) :type (simple-array single-float (*)))
  (count 0 :type i32))

(define-b2-struct chain-result
  "b2ChainResult: CHAINS is a simple-vector of CHAIN-DATA (NIL when there are
none, as C's NULL), CHAIN-COUNT its length, STATUS a CHAIN-STATUS keyword."
  (chains nil :type (or null simple-vector))
  (chain-count 0 :type i32)
  (status :success :type chain-status))

;;; ------------------------------------------------------------ helpers

(defconstant +chain-builder-int-min+ (- (expt 2 31)))

(declaim (inline %chain-float-to-int))
(defun %chain-float-to-int (x)
  "C's (int) conversion of an already floored float, as x86-64 gcc does it:
out of range and NaN give INT_MIN."
  (declare (type single-float x))
  (if (and (>= x -2147483648f0) (< x 2147483648f0))
      (values (truncate x))
      +chain-builder-int-min+))

(declaim (inline %chain-floor))
(defun %chain-floor (x)
  "(int)floorf( x )"
  (declare (type single-float x))
  (if (and (>= x -2147483648f0) (< x 2147483648f0))
      (values (floor x))
      +chain-builder-int-min+))

(declaim (inline %chain-key))
(defun %chain-key (x y)
  "b2CellKey / b2EdgeKey: (uint64_t)(uint32_t)x << 32 | (uint64_t)(uint32_t)y"
  (logior (ash (ldb (byte 32 0) x) 32) (ldb (byte 32 0) y)))

(defmacro %chain-vertex (vertices i)
  `(v2-aref ,vertices ,i))

(defun %chain-distance-squared-to-segment (px py ax ay bx by)
  "b2DistanceSquaredToSegment (static inline)"
  (declare (type single-float px py ax ay bx by))
  (with-arithmetic (:f32)
    (vlet* (((d v2) (v2- (v2 bx by) (v2 ax ay)))
            (length-squared (v2-dot d d)))
      (if (= length-squared 0f0)
          (v2-distance-squared (v2 px py) (v2 ax ay))
          (let ((tt (clamp (/ (v2-dot (v2- (v2 px py) (v2 ax ay)) d) length-squared) 0f0 1f0)))
            (v2-distance-squared (v2 px py) (v2-mul-add (v2 ax ay) tt d)))))))

(defun %chain-cell-coordinate (x inverse-cell-size)
  "b2CellCoordinate (static inline)"
  (declare (type single-float x inverse-cell-size))
  (%chain-floor (* x inverse-cell-size)))

(defmacro %push-back (vector value)
  `(vector-push-extend ,value ,vector))

(defun %make-growable (element-type)
  (make-array 8 :element-type element-type :adjustable t :fill-pointer 0))

;;; ------------------------------------------------------------ welding

(defun %chain-weld-vertices (polygons polygon-count tolerance vertices remap cell-next)
  "b2WeldVertices (static): weld polygon vertices closer than TOLERANCE with a
spatial hash. Fills VERTICES (flat floats), REMAP and CELL-NEXT; returns the
welded vertex count."
  (declare (type simple-vector polygons) (type fixnum polygon-count)
           (type single-float tolerance) (type (simple-array single-float (*)) vertices)
           (type s32-array remap cell-next))
  (let ((cell-map (make-hash-table :test 'eql))
        (cell-size (* 2f0 tolerance))
        (tolerance-squared (* tolerance tolerance))
        (vertex-count 0)
        (input-index 0))
    (declare (type single-float cell-size tolerance-squared) (type fixnum vertex-count input-index))
    (dotimes (i polygon-count)
      (let ((polygon (svref polygons i)))
        (declare (type polygon polygon))
        (dotimes (j (polygon-count polygon))
          (vlet* (((p v2) (v2-aref (polygon-vertices polygon) j)))
            (let ((cell-x (%chain-floor (/ p.x cell-size)))
                  (cell-y (%chain-floor (/ p.y cell-size)))
                  (best-vertex +null-index+)
                  (best-distance-squared most-positive-single-float))
              (declare (type single-float best-distance-squared) (type fixnum best-vertex))
              (loop for dx from -1 to 1
                    do (loop for dy from -1 to 1
                             do (let ((head (gethash (%chain-key (+ cell-x dx) (+ cell-y dy)) cell-map)))
                                  (when head
                                    (loop for k of-type fixnum = head then (aref cell-next k)
                                          until (= k +null-index+)
                                          do (let ((distance-squared
                                                     (with-arithmetic (:f32)
                                                       (v2-distance-squared (%chain-vertex vertices k) p))))
                                               (when (< distance-squared best-distance-squared)
                                                 (setf best-vertex k
                                                       best-distance-squared distance-squared))))))))
              (when (or (= best-vertex +null-index+) (> best-distance-squared tolerance-squared))
                (setf best-vertex vertex-count)
                (incf vertex-count)
                (setf (%chain-vertex vertices best-vertex) p)
                (let* ((key (%chain-key cell-x cell-y))
                       (head (gethash key cell-map)))
                  (setf (aref cell-next best-vertex) (if head head +null-index+))
                  (setf (gethash key cell-map) best-vertex)))
              (setf (aref remap input-index) best-vertex)
              (incf input-index))))))
    vertex-count))

;;; ------------------------------------------------------------ T-junctions

(defun %chain-split-edges (polygons polygon-count vertices vertex-count remap tolerance edges)
  "b2SplitEdges (static): build the edges of every polygon, split at the
vertices of other edges lying on them (T-junctions). EDGES is an adjustable
fixnum vector receiving vertex1 vertex2 pairs."
  (declare (type simple-vector polygons) (type fixnum polygon-count vertex-count)
           (type (simple-array single-float (*)) vertices) (type s32-array remap)
           (type single-float tolerance))
  (let ((length-sum 0f0)
        (input-edge-count 0)
        (base 0))
    (declare (type single-float length-sum) (type fixnum input-edge-count base))
    ;; Count edges and compute total edge length, skipping vertices that got welded away.
    (dotimes (i polygon-count)
      (let ((count (polygon-count (svref polygons i))))
        (dotimes (j count)
          (let ((vertex1 (aref remap (+ base j)))
                (vertex2 (aref remap (+ base (if (< (+ j 1) count) (+ j 1) 0)))))
            (when (/= vertex1 vertex2)
              (setf length-sum (+ length-sum
                                  (with-arithmetic (:f32)
                                    (v2-distance (%chain-vertex vertices vertex1)
                                                 (%chain-vertex vertices vertex2)))))
              (incf input-edge-count))))
        (incf base count)))
    (when (= input-edge-count 0)
      (return-from %chain-split-edges nil))
    ;; Base the hash grid cell size on the average edge length.
    (let* ((cell-size (fmax (/ length-sum (float input-edge-count 1f0)) (* 4f0 tolerance)))
           (inverse-cell-size (/ 1f0 cell-size))
           (grid (make-hash-table :test 'eql))
           (grid-next (make-array vertex-count :element-type '(signed-byte 32) :initial-element 0))
           (tolerance-squared (* tolerance tolerance))
           (split-fractions (%make-growable 'single-float))
           (split-vertices (%make-growable 'fixnum)))
      (declare (type single-float cell-size inverse-cell-size tolerance-squared))
      ;; Put all vertices in a spatial grid, using a linked list of vertices per cell.
      (dotimes (i vertex-count)
        (vlet* (((v v2) (%chain-vertex vertices i)))
          (let* ((key (%chain-key (%chain-cell-coordinate v.x inverse-cell-size)
                                  (%chain-cell-coordinate v.y inverse-cell-size)))
                 (head (gethash key grid)))
            ;; Append linked list.
            (setf (aref grid-next i) (if head head +null-index+))
            ;; Overwrite linked list head.
            (setf (gethash key grid) i))))
      ;; Walk edges for each polygon on the grid.
      (setf base 0)
      (dotimes (i polygon-count)
        (let ((count (polygon-count (svref polygons i))))
          (dotimes (j count)
            (let ((vertex1 (aref remap (+ base j)))
                  (vertex2 (aref remap (+ base (if (< (+ j 1) count) (+ j 1) 0)))))
              (unless (= vertex1 vertex2)
                (vlet* (((p1 v2) (%chain-vertex vertices vertex1))
                        ((p2 v2) (%chain-vertex vertices vertex2)))
                  (setf (fill-pointer split-fractions) 0
                        (fill-pointer split-vertices) 0)
                  (flet ((test-split-vertex (vertex)
                           ;; b2TestSplitVertex
                           (unless (or (= vertex vertex1) (= vertex vertex2))
                             (with-arithmetic (:f32)
                               (vlet* (((p v2) (%chain-vertex vertices vertex))
                                       ((a v2) p1)
                                       ((d v2) (v2- p2 a))
                                       (dd (v2-dot d d))
                                       (fraction (v2-dot (v2- p a) d)))
                                 (unless (or (<= fraction 0f0) (<= dd fraction))
                                   (setf fraction (/ fraction dd))
                                   (unless (> (v2-distance-squared p (v2-mul-add a fraction d))
                                              tolerance-squared)
                                     (%push-back split-fractions fraction)
                                     (%push-back split-vertices vertex))))))))
                    ;; Walk the grid. First the column range. Then for each row use the
                    ;; range of cells the segment visits.
                    (let* ((min-x (fmin p1.x p2.x))
                           (max-x (fmax p1.x p2.x))
                           (dx (- p2.x p1.x))
                           (first-column (%chain-cell-coordinate (- min-x tolerance) inverse-cell-size))
                           (last-column (%chain-cell-coordinate (+ max-x tolerance) inverse-cell-size)))
                      (declare (type single-float min-x max-x dx))
                      (loop for column from first-column to last-column
                            do (let* ((xa (clamp (- (* (float column 1f0) cell-size) tolerance) min-x max-x))
                                      (xb (clamp (+ (* (float (+ column 1) 1f0) cell-size) tolerance)
                                                 min-x max-x))
                                      (ya p1.y)
                                      (yb p2.y))
                                 (declare (type single-float xa xb ya yb))
                                 (when (/= dx 0f0)
                                   (let ((ta (clamp (/ (- xa p1.x) dx) 0f0 1f0))
                                         (tb (clamp (/ (- xb p1.x) dx) 0f0 1f0)))
                                     (setf ya (+ p1.y (* ta (- p2.y p1.y)))
                                           yb (+ p1.y (* tb (- p2.y p1.y))))))
                                 (let ((first-row (%chain-cell-coordinate (- (fmin ya yb) tolerance)
                                                                          inverse-cell-size))
                                       (last-row (%chain-cell-coordinate (+ (fmax ya yb) tolerance)
                                                                         inverse-cell-size)))
                                   (loop for row from first-row to last-row
                                         do (let ((head (gethash (%chain-key column row) grid)))
                                              (when head
                                                ;; Walk the cell's linked list of vertices.
                                                (loop for k of-type fixnum = head then (aref grid-next k)
                                                      until (= k +null-index+)
                                                      do (test-split-vertex k))))))))))
                  ;; Sort the splits by fraction using insertion sort. If two splits have
                  ;; the same fraction then the lowest vertex index goes first.
                  (let ((split-count (fill-pointer split-fractions)))
                    (loop for k from 1 below split-count
                          do (let ((fraction (aref split-fractions k))
                                   (vertex (aref split-vertices k))
                                   (m k))
                               (loop while (and (> m 0)
                                                (or (> (aref split-fractions (- m 1)) fraction)
                                                    (and (= (aref split-fractions (- m 1)) fraction)
                                                         (> (aref split-vertices (- m 1)) vertex))))
                                     do (setf (aref split-fractions m) (aref split-fractions (- m 1))
                                              (aref split-vertices m) (aref split-vertices (- m 1)))
                                        (decf m))
                               (setf (aref split-fractions m) fraction
                                     (aref split-vertices m) vertex)))
                    ;; Build the sub-edges in order, between the original two end points.
                    (let ((previous vertex1))
                      (dotimes (k split-count)
                        (%push-back edges previous)
                        (%push-back edges (aref split-vertices k))
                        ;; This vertex already exists because it belongs to another edge.
                        (setf previous (aref split-vertices k)))
                      ;; The final segment.
                      (%push-back edges previous)
                      (%push-back edges vertex2)))))))
          (incf base count))))
    nil))

;;; ------------------------------------------------------------ cancelling

(defun %chain-cancel-edges (edges edge-count alive)
  "b2CancelEdges (static): cancel antiparallel edge pairs. EDGES holds
vertex1 vertex2 pairs; ALIVE (a simple-vector of booleans) is filled. Returns
true when an edge is duplicated (bad data)."
  (let ((has-duplicate nil)
        (edge-next (make-array edge-count :element-type 'fixnum :initial-element 0))
        (edge-map (make-hash-table :test 'eql)))
    (dotimes (i edge-count)
      (setf (svref alive i) t)
      (let* ((v1 (aref edges (* 2 i)))
             (v2 (aref edges (+ (* 2 i) 1)))
             (reverse-key (%chain-key v2 v1))
             (reverse (gethash reverse-key edge-map)))
        ;; Is the reverse in the map with a non-empty linked list?
        (if (and reverse (/= reverse +null-index+))
            ;; Pop the head off the linked list. This can make it null.
            (progn
              (setf (gethash reverse-key edge-map) (aref edge-next reverse))
              (setf (svref alive reverse) nil
                    (svref alive i) nil))
            ;; Look for existing edge in map.
            (let* ((key (%chain-key v1 v2))
                   (head (gethash key edge-map)))
              ;; If the edge already exists then append the duplicate list.
              (setf (aref edge-next i) (if head head +null-index+))
              ;; Insert or overwrite.
              (setf (gethash key edge-map) i)
              ;; Found an identical edge. Bad data.
              (setf has-duplicate (or has-duplicate (/= (aref edge-next i) +null-index+)))))))
    has-duplicate))

;;; ------------------------------------------------------------ collinear points

(defun %chain-remove-collinear-points (points count tolerance output)
  "b2RemoveCollinearPoints (static): copy the loop POINTS (COUNT points, flat
floats) into OUTPUT without points collinear within TOLERANCE. Returns the
output count."
  (declare (type (vector single-float) points output) (type fixnum count)
           (type single-float tolerance))
  (with-arithmetic (:f32)
    (let ((tolerance-squared (* tolerance tolerance))
          (start +null-index+))
      (dotimes (i count)
        (vlet* (((previous v2) (v2-aref points (if (> i 0) (- i 1) (- count 1))))
                ((next v2) (v2-aref points (if (< (+ i 1) count) (+ i 1) 0)))
                ((point v2) (v2-aref points i)))
          (when (> (%chain-distance-squared-to-segment point.x point.y previous.x previous.y
                                                       next.x next.y)
                   tolerance-squared)
            (setf start i)
            (return))))
      (when (= start +null-index+)
        (return-from %chain-remove-collinear-points 0))
      (let ((output-count 0)
            (has-cone nil)
            (reach-squared 0f0))
        (declare (type fixnum output-count) (type single-float reach-squared))
        (setf (v2-aref output output-count) (v2-aref points start))
        (incf output-count)
        (vlet* (((anchor v2) (v2-aref points start))
                ((left v2) (v2 0f0 0f0))
                ((right v2) (v2 0f0 0f0)))
          (loop for k from 1 below count
                do (vlet* (((point v2) (v2-aref points (mod (+ start k) count)))
                           ((next v2) (v2-aref points (mod (+ start k 1) count)))
                           ((offset v2) (v2- point anchor))
                           (distance-squared (v2-dot offset offset))
                           (cone-valid has-cone)
                           ((cone-left v2) left)
                           ((cone-right v2) right))
                     (when (> distance-squared tolerance-squared)
                       (vlet* ((distance (fsqrt distance-squared))
                               ((u v2) (v2-scale (/ 1f0 distance) offset))
                               (s (/ tolerance distance))
                               (c (fsqrt (- 1f0 (* s s))))
                               ((point-left v2) (v2 (- (* c u.x) (* s u.y)) (+ (* s u.x) (* c u.y))))
                               ((point-right v2) (v2 (+ (* c u.x) (* s u.y)) (- (* c u.y) (* s u.x)))))
                         (if (not cone-valid)
                             (setf cone-left point-left
                                   cone-right point-right
                                   cone-valid t)
                             (progn
                               (when (> (v2-cross point-left cone-left) 0f0)
                                 (setf cone-left point-left))
                               (when (> (v2-cross cone-right point-right) 0f0)
                                 (setf cone-right point-right))))))
                     (vlet* (((reach v2) (v2- next anchor))
                             (new-reach-squared (fmax reach-squared distance-squared))
                             (collinear (>= (v2-dot reach reach) new-reach-squared)))
                       (when (and collinear cone-valid)
                         (setf collinear (and (>= (v2-cross cone-right reach) 0f0)
                                              (>= (v2-cross reach cone-left) 0f0))))
                       (if collinear
                           (setf has-cone cone-valid
                                 left cone-left
                                 right cone-right
                                 reach-squared new-reach-squared)
                           (progn
                             (when (> (v2-distance-squared point (v2-aref output (- output-count 1)))
                                      tolerance-squared)
                               (setf (v2-aref output output-count) point)
                               (incf output-count))
                             (setf anchor point
                                   has-cone nil
                                   reach-squared 0f0)))))))
        (loop while (and (> output-count 1)
                         (<= (v2-distance-squared (v2-aref output (- output-count 1)) (v2-aref output 0))
                             tolerance-squared))
              do (decf output-count))
        output-count))))

;;; ------------------------------------------------------------ public

(defun compute-chains (polygons polygon-count weld-tolerance)
  "b2ComputeChains: merge the first POLYGON-COUNT polygons of POLYGONS (a
simple-vector of POLYGON, or NIL) into chain loops, welding vertices closer
than WELD-TOLERANCE (at least the linear slop). Returns a fresh CHAIN-RESULT
whose chains are in box2d's order."
  (declare (type (or null simple-vector) polygons) (type fixnum polygon-count)
           (type single-float weld-tolerance))
  (let ((result (make-chain-result :chains nil :chain-count 0 :status :success)))
    (when (or (null polygons) (<= polygon-count 0))
      (return-from compute-chains result))
    (unless (valid-float-p weld-tolerance)
      (b2-assert nil)
      (return-from compute-chains result))
    (let ((input-count 0))
      (declare (type fixnum input-count))
      (dotimes (i polygon-count)
        (let ((count (polygon-count (svref polygons i))))
          (b2-assert (<= 3 count +max-polygon-vertices+))
          (incf input-count count)))
      ;; Minimum weld tolerance is linear slop because that is what manifold code uses.
      (let* ((tolerance (fmax weld-tolerance (linear-slop)))
             ;; Weld vertices that overlap within tolerance.
             (vertices (make-array (* 2 input-count) :element-type 'single-float :initial-element 0f0))
             (vertex-map (make-array input-count :element-type '(signed-byte 32) :initial-element 0))
             (cell-next (make-array input-count :element-type '(signed-byte 32) :initial-element 0))
             (vertex-count (%chain-weld-vertices polygons polygon-count tolerance
                                                 vertices vertex-map cell-next))
             ;; Split t-junctions.
             (edges (make-array (* 2 input-count) :element-type 'fixnum
                                                  :adjustable t :fill-pointer 0)))
        (declare (type fixnum vertex-count))
        (%chain-split-edges polygons polygon-count vertices vertex-count vertex-map tolerance edges)
        ;; These edges now follow the winding for each polygon stacked together. Each
        ;; polygon's segments are split at the t-junctions.
        (let* ((edge-count (floor (fill-pointer edges) 2))
               ;; Cancel identical but antiparallel edges. This creates the outline.
               (alive (make-array edge-count :initial-element nil))
               (has-duplicate (%chain-cancel-edges edges edge-count alive))
               ;; Group the surviving edges by start vertex with a counting sort.
               (out-start (make-array (+ vertex-count 1) :element-type 'fixnum :initial-element 0))
               (out-edges (make-array edge-count :element-type 'fixnum :initial-element 0)))
          (flet ((edge-vertex1 (i) (aref edges (* 2 i)))
                 (edge-vertex2 (i) (aref edges (+ (* 2 i) 1))))
            (dotimes (i edge-count)
              ;; Not canceled?
              (when (svref alive i)
                (incf (aref out-start (+ (edge-vertex1 i) 1)))))
            ;; Prefix sum
            (dotimes (i vertex-count)
              (incf (aref out-start (+ i 1)) (aref out-start i)))
            ;; Fill in the outgoing edge list, a contiguous array of sub-arrays per vertex.
            (let ((fill (subseq out-start 0 vertex-count)))
              (dotimes (i edge-count)
                (when (svref alive i)
                  ;; Outgoing edge by vertex.
                  (setf (aref out-edges (aref fill (edge-vertex1 i))) i)
                  ;; Increment the cursor.
                  (incf (aref fill (edge-vertex1 i))))))
            ;; A vertex with multiple outgoing edges to different target vertices is a pinch.
            (let ((has-pinch nil))
              (loop for i from 0 below vertex-count
                    until has-pinch
                    do (let ((out-going-count (- (aref out-start (+ i 1)) (aref out-start i))))
                         (when (>= out-going-count 2)
                           (let ((target (edge-vertex2 (aref out-edges (aref out-start i)))))
                             (loop for j from (+ (aref out-start i) 1) below (aref out-start (+ i 1))
                                   do (when (/= (edge-vertex2 (aref out-edges j)) target)
                                        (setf has-pinch t)
                                        (return)))))))
              ;; Duplication is the more serious problem.
              (cond (has-duplicate (setf (chain-result-status result) :overlap))
                    (has-pinch (setf (chain-result-status result) :corner-touch))))
            ;; Build loops using the outgoing edge list. Account for pinches by choosing
            ;; the right-most turn.
            (let ((used (make-array edge-count :initial-element nil))
                  (loop-points (make-array 16 :element-type 'single-float
                                              :adjustable t :fill-pointer 0))
                  (reduced (make-array 16 :element-type 'single-float :adjustable t))
                  (chains '()))
              (dotimes (first-edge edge-count)
                (unless (or (not (svref alive first-edge)) (svref used first-edge))
                  ;; Build a loop starting from the current edge.
                  (setf (fill-pointer loop-points) 0)
                  (let ((edge-index first-edge)
                        (open-path nil))
                    (loop
                      (setf (svref used edge-index) t)
                      (let ((v1 (edge-vertex1 edge-index))
                            (v2 (edge-vertex2 edge-index)))
                        (vlet* (((p1 v2) (%chain-vertex vertices v1))
                                ((p2 v2) (%chain-vertex vertices v2))
                                ((direction v2) (with-arithmetic (:f32) (v2- p2 p1))))
                          (%push-back loop-points p1.x)
                          (%push-back loop-points p1.y)
                          ;; Take the sharpest right turn: the minimum signed angle from the
                          ;; incoming direction.
                          (let ((next-edge +null-index+)
                                (best-angle most-positive-single-float))
                            (declare (type single-float best-angle))
                            ;; Consider each outgoing edge for vertex2.
                            (loop for k from (aref out-start v2) below (aref out-start (+ v2 1))
                                  do (let ((candidate (aref out-edges k)))
                                       (unless (and (svref used candidate) (/= candidate first-edge))
                                         (vlet* (((p3 v2) (%chain-vertex vertices (edge-vertex2 candidate)))
                                                 ((candidate-direction v2)
                                                  (with-arithmetic (:f32) (v2- p3 p2)))
                                                 ;; Signed angle
                                                 (angle (with-arithmetic (:f32)
                                                          (atan2 (v2-cross direction candidate-direction)
                                                                 (v2-dot direction candidate-direction)))))
                                           (when (< angle best-angle)
                                             (setf next-edge candidate
                                                   best-angle angle))))))
                            (when (= next-edge +null-index+)
                              ;; If the next edge is null then there is an algorithmic failure.
                              (b2-assert nil)
                              (setf open-path t)
                              (return))
                            (when (= next-edge first-edge)
                              ;; The loop is closed.
                              (return))
                            (setf edge-index next-edge)))))
                    ;; Failure
                    (unless open-path
                      ;; The loop is ready. Now remove collinear points.
                      (let ((loop-count (floor (fill-pointer loop-points) 2)))
                        (when (< (length reduced) (length loop-points))
                          (setf reduced (adjust-array reduced (length loop-points))))
                        (let ((point-count (%chain-remove-collinear-points
                                            loop-points loop-count (linear-slop) reduced)))
                          (when (>= point-count 3)
                            ;; Publish the loop.
                            (push (make-chain-data :points (subseq reduced 0 (* 2 point-count))
                                                   :count point-count)
                                  chains))))))))
              ;; Finalize the result.
              (when chains
                (let ((vector (coerce (nreverse chains) 'simple-vector)))
                  (setf (chain-result-chains result) vector
                        (chain-result-chain-count result) (length vector))))))))
      result)))

(defun free-chains (result)
  "b2FreeChains: drop the chains of the CHAIN-RESULT RESULT (or NIL)."
  (when (or (null result) (null (chain-result-chains result)))
    (return-from free-chains nil))
  (setf (chain-result-chains result) nil
        (chain-result-chain-count result) 0)
  nil)
