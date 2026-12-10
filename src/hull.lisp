;;;; hull.lisp -- convex hull by quickhull (hull.c)
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.

(in-package #:loom-box2d/internal)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(compute-hull validate-hull)))

(declaim #.*optimize-default*)

(defun copy-points (from from-count to to-start)
  "Copy FROM-COUNT points of FROM into TO from point index TO-START; return
the index after the last one written."
  (declare (type point-array from to) (type fixnum from-count to-start))
  (dotimes (i from-count)
    (setf (v2-aref to (+ to-start i)) (v2-aref from i)))
  (+ to-start from-count))

(defvfun recurse-hull ((p1 v2 single-float) (p2 v2 single-float) ps count out)
  "b2RecurseHull: the hull points strictly right of P1 -> P2 among the COUNT
points of PS, written into OUT; returns their count."
  (declare (type point-array ps out) (type fixnum count))
  (when (= count 0)
    (return-from %recurse-hull 0))
  (with-arithmetic (:f32)
    ;; create an edge vector pointing from p1 to p2
    (vlet* (((e v2) (v2-normalize (v2- p2 p1))))
      ;; discard points left of e and find point furthest to the right of e
      (with-point-arrays (right-points)
        (let* ((right-count 0)
               (best-index 0)
               (best-distance (v2-cross (v2- (v2-aref ps best-index) p1) e)))
          (declare (type fixnum right-count best-index) (type single-float best-distance))
          (when (> best-distance 0f0)
            (setf (v2-aref right-points right-count) (v2-aref ps best-index))
            (incf right-count))
          (loop for i of-type fixnum from 1 below count
                do (let ((distance (v2-cross (v2- (v2-aref ps i) p1) e)))
                     (when (> distance best-distance)
                       (setf best-index i
                             best-distance distance))
                     (when (> distance 0f0)
                       (setf (v2-aref right-points right-count) (v2-aref ps i))
                       (incf right-count))))
          (when (< best-distance (* 2f0 (linear-slop)))
            (return-from %recurse-hull 0))
          (vlet* (((best-point v2) (v2-aref ps best-index)))
            (with-point-arrays (hull1 hull2)
              ;; hulls to the right of p1-bestPoint and of bestPoint-p2
              (let* ((count1 (%recurse-hull p1.x p1.y best-point.x best-point.y
                                            right-points right-count hull1))
                     (count2 (%recurse-hull best-point.x best-point.y p2.x p2.y
                                            right-points right-count hull2))
                     ;; stitch together hulls
                     (n (copy-points hull1 count1 out 0)))
                (declare (type fixnum count1 count2 n))
                (setf (v2-aref out n) best-point)
                (setf n (copy-points hull2 count2 out (+ n 1)))
                (b2-assert (< n +max-polygon-vertices+))
                n))))))))

(defun compute-hull (points count hull)
  "b2ComputeHull: the convex hull of the COUNT points in the flat array POINTS
(x0 y0 x1 y1 ...), written into HULL and returned. Points closer than linear
slop are welded and collinear points removed. HULL gets count 0 when COUNT is
outside [3, 8] or the points are degenerate."
  (declare (type (simple-array single-float (*)) points) (type i32 count) (type hull hull))
  (let ((out (hull-points hull)))
    (fill out 0f0)
    (setf (hull-count hull) 0)
    (when (or (< count 3) (> count +max-polygon-vertices+))
      ;; check your data
      (return-from compute-hull hull))
    (with-arithmetic (:f32)
      (with-point-arrays (ps right-points left-points hull1 hull2)
        (let* ((n 0)
               (linear-slop (linear-slop))
               (tol-sqr (* (* 0.25f0 linear-slop) linear-slop)))
          (declare (type fixnum n) (type single-float linear-slop tol-sqr))
          ;; Perform aggressive point welding. First point always remains.
          ;; Also compute the bounding box for later.
          (vlet* (((lower v2) (v2 +flt-max+ +flt-max+))
                  ((upper v2) (v2 (- +flt-max+) (- +flt-max+))))
            (dotimes (i count)
              (vlet* (((vi v2) (v2-aref points i)))
                (setf lower (v2-min lower vi)
                      upper (v2-max upper vi))
                (when (loop for j of-type fixnum below n
                            never (< (v2-distance-squared vi (v2-aref ps j)) tol-sqr))
                  (setf (v2-aref ps n) vi)
                  (incf n))))
            (when (< n 3)
              ;; all points very close together, check your data and check your scale
              (return-from compute-hull hull))
            ;; Find an extreme point as the first point on the hull
            (vlet* (((c v2) (aabb-center (aabb-from-bounds lower upper)))
                    (f1 0)
                    (dsq1 (v2-distance-squared c (v2-aref ps f1))))
              (declare (type fixnum f1) (type single-float dsq1))
              (loop for i of-type fixnum from 1 below n
                    do (let ((dsq (v2-distance-squared c (v2-aref ps i))))
                         (when (> dsq dsq1)
                           (setf f1 i
                                 dsq1 dsq))))
              ;; remove p1 from working set
              (vlet* (((p1 v2) (v2-aref ps f1)))
                (setf (v2-aref ps f1) (v2-aref ps (- n 1)))
                (decf n)
                (vlet* ((f2 0)
                        (dsq2 (v2-distance-squared p1 (v2-aref ps f2))))
                  (declare (type fixnum f2) (type single-float dsq2))
                  (loop for i of-type fixnum from 1 below n
                        do (let ((dsq (v2-distance-squared p1 (v2-aref ps i))))
                             (when (> dsq dsq2)
                               (setf f2 i
                                     dsq2 dsq))))
                  ;; remove p2 from working set
                  (vlet* (((p2 v2) (v2-aref ps f2)))
                    (setf (v2-aref ps f2) (v2-aref ps (- n 1)))
                    (decf n)
                    ;; split the points into points that are left and right of the line p1-p2.
                    (let ((right-count 0)
                          (left-count 0))
                      (declare (type fixnum right-count left-count))
                      (vlet* (((e v2) (v2-normalize (v2- p2 p1))))
                        (dotimes (i n)
                          (let ((d (v2-cross (v2- (v2-aref ps i) p1) e)))
                            ;; slop used here to skip points that are very close to the line p1-p2
                            (cond ((>= d (* 2f0 linear-slop))
                                   (setf (v2-aref right-points right-count) (v2-aref ps i))
                                   (incf right-count))
                                  ((<= d (* -2f0 linear-slop))
                                   (setf (v2-aref left-points left-count) (v2-aref ps i))
                                   (incf left-count))))))
                      ;; compute hulls on right and left
                      (let ((count1 (recurse-hull p1 p2 right-points right-count hull1))
                            (count2 (recurse-hull p2 p1 left-points left-count hull2))
                            (hull-count 0))
                        (declare (type fixnum count1 count2 hull-count))
                        (when (and (= count1 0) (= count2 0))
                          ;; all points collinear
                          (return-from compute-hull hull))
                        ;; stitch hulls together, preserving CCW winding order
                        (setf (v2-aref out 0) p1)
                        (setf hull-count (copy-points hull1 count1 out 1))
                        (setf (v2-aref out hull-count) p2)
                        (setf hull-count (copy-points hull2 count2 out (+ hull-count 1)))
                        (b2-assert (<= hull-count +max-polygon-vertices+))
                        ;; merge collinear
                        (loop with searching = t
                              while (and searching (> hull-count 2))
                              do (setf searching nil)
                                 (dotimes (i hull-count)
                                   (let ((i1 i)
                                         (i2 (mod (+ i 1) hull-count))
                                         (i3 (mod (+ i 2) hull-count)))
                                     (vlet* (((s1 v2) (v2-aref out i1))
                                             ((s2 v2) (v2-aref out i2))
                                             ((s3 v2) (v2-aref out i3))
                                             ;; unit edge vector for s1-s3
                                             ((r v2) (v2-normalize (v2- s3 s1)))
                                             (distance (v2-cross (v2- s2 s1) r)))
                                       (when (<= distance (* 2f0 linear-slop))
                                         ;; remove midpoint from hull
                                         (loop for j of-type fixnum from i2 below (- hull-count 1)
                                               do (setf (v2-aref out j) (v2-aref out (+ j 1))))
                                         (decf hull-count)
                                         ;; continue searching for collinear points
                                         (setf searching t)
                                         (return))))))
                        ;; all points collinear, shouldn't be reached since this was validated above
                        (setf (hull-count hull) (if (< hull-count 3) 0 hull-count))
                        hull))))))))))))

(defun validate-hull (hull)
  "b2ValidateHull: true if HULL is convex, counter-clockwise, with 3 to 8
points and no collinear points."
  (declare (type hull hull))
  (let ((count (hull-count hull))
        (ps (hull-points hull)))
    (when (or (< count 3) (< +max-polygon-vertices+ count))
      (return-from validate-hull nil))
    (with-arithmetic (:f32)
      ;; test that every point is behind every edge
      (dotimes (i count)
        (let* ((i1 i)
               (i2 (if (< i (- count 1)) (+ i1 1) 0)))
          (vlet* (((p v2) (v2-aref ps i1))
                  ((e v2) (v2-normalize (v2- (v2-aref ps i2) p))))
            (dotimes (j count)
              ;; skip points that subtend the current edge
              (unless (or (= j i1) (= j i2))
                (when (>= (v2-cross (v2- (v2-aref ps j) p) e) 0f0)
                  (return-from validate-hull nil)))))))
      ;; test for collinear points
      (let ((linear-slop (linear-slop)))
        (dotimes (i count)
          (let ((i1 i)
                (i2 (mod (+ i 1) count))
                (i3 (mod (+ i 2) count)))
            (vlet* (((p1 v2) (v2-aref ps i1))
                    ((p2 v2) (v2-aref ps i2))
                    ((p3 v2) (v2-aref ps i3))
                    ((e v2) (v2-normalize (v2- p3 p1))))
              (when (<= (v2-cross (v2- p2 p1) e) linear-slop)
                ;; p1-p2-p3 are collinear
                (return-from validate-hull nil)))))))
    t))
