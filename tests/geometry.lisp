;;;; tests for src/geometry.lisp

(in-package #:loom-box2d/test)

;;; ------------------------------------------------------- golden helpers
;;; (also used by tests/hull.lisp)

(defun golden-number (x)
  "A number read from a golden file; the symbols nan, +inf, -inf as floats."
  (if (symbolp x)
      (let ((name (symbol-name x)))
        (cond ((string= name "NAN") (f32-from-bits #x7fc00000))
              ((string= name "+INF") (f32-from-bits #x7f800000))
              ((string= name "-INF") (f32-from-bits #xff800000))
              (t (error "Not a number in a golden file: ~s" x))))
      x))

(defun float-array (list &optional (min-length 16))
  "A simple single-float array of the numbers in LIST, zero-padded to MIN-LENGTH."
  (let ((a (make-array (max min-length (length list)) :element-type 'single-float
                                                      :initial-element 0f0)))
    (loop for x in list for i from 0 do (setf (aref a i) (golden-number x)))
    a))

(defun hull-from-list (list &optional (hull (make-hull)))
  "LIST is (count x0 y0 ... x7 y7)."
  (setf (hull-count hull) (first list))
  (replace (hull-points hull) (float-array (rest list)))
  hull)

(defun hull-list (hull)
  (cons (hull-count hull) (coerce (hull-points hull) 'list)))

(defun polygon-from-list (list &optional (polygon (make-polygon)))
  "LIST is (count radius cx cy vertices[16] normals[16])."
  (destructuring-bind (count radius cx cy &rest arrays) list
    (setf (polygon-count polygon) count
          (polygon-radius polygon) radius
          (polygon-centroid polygon) (v2 cx cy))
    (replace (polygon-vertices polygon) (float-array (subseq arrays 0 16)))
    (replace (polygon-normals polygon) (float-array (subseq arrays 16 32)))
    polygon))

(defun polygon-list (polygon)
  (append (list (polygon-count polygon) (polygon-radius polygon))
          (multiple-value-list (polygon-centroid polygon))
          (coerce (polygon-vertices polygon) 'list)
          (coerce (polygon-normals polygon) 'list)))

(defun ray-from-list (list &optional (ray (make-ray-cast-input)))
  "LIST is (origin.x origin.y translation.x translation.y max-fraction)."
  (destructuring-bind (ox oy tx ty mf) (mapcar #'golden-number list)
    (setf (ray-cast-input-origin ray) (v2 ox oy)
          (ray-cast-input-translation ray) (v2 tx ty)
          (ray-cast-input-max-fraction ray) mf)
    ray))

(defun cast-output-list (o)
  "(hit fraction normal.x normal.y point.x point.y iterations), as printed by the C side."
  (append (list (cast-output-hit o) (cast-output-fraction o))
          (multiple-value-list (cast-output-normal o))
          (multiple-value-list (cast-output-point o))
          (list (cast-output-iterations o))))

(defun mass-list (m)
  (append (list (mass-data-mass m))
          (multiple-value-list (mass-data-center m))
          (list (mass-data-rotational-inertia m))))

(defmacro is-list= (expected form)
  "IS= on the elements of two lists."
  `(is= (values-list ,expected) (values-list ,form)))

(defun scratch-output ()
  "A cast output full of garbage, to check that every field is written."
  (let ((o (make-cast-output)))
    (setf (cast-output-normal o) (v2 7f0 7f0) (cast-output-point o) (v2 7f0 7f0)
          (cast-output-fraction o) 7f0 (cast-output-iterations o) 7 (cast-output-hit o) t)
    o))

(defun scratch-polygon ()
  "A polygon full of garbage, to check that every field is written."
  (let ((p (make-polygon)))
    (fill (polygon-vertices p) 9f0)
    (fill (polygon-normals p) 9f0)
    (setf (polygon-count p) 9 (polygon-radius p) 9f0 (polygon-centroid p) (v2 9f0 9f0))
    p))

;;; ---------------------------------------------------------- golden tests

(deftest geometry-golden
  (with-ieee-arithmetic ()
    (let ((hull (make-hull))
          (polygon (make-polygon))
          (ray (make-ray-cast-input))
          (mass (make-mass-data))
          (circle (make-circle))
          (capsule (make-capsule))
          (segment (make-segment))
          (seen (make-hash-table)))
      (dolist (form (read-golden "geometry"))
        (setf (gethash (first form) seen) t)
        (ecase (first form)
          (:make-polygon
           (destructuring-bind (h radius expected) (rest form)
             (is-list= expected
                       (polygon-list (make-polygon-from-hull (hull-from-list h hull) radius
                                                             (scratch-polygon))))))
          (:make-offset-polygon
           (destructuring-bind (h px py c s expected) (rest form)
             (is-list= expected
                       (polygon-list (make-offset-polygon (hull-from-list h hull) (v2 px py)
                                                          (rot c s) (scratch-polygon))))))
          (:make-offset-rounded-polygon
           (destructuring-bind (h px py c s radius expected) (rest form)
             (is-list= expected
                       (polygon-list (make-offset-rounded-polygon (hull-from-list h hull) (v2 px py)
                                                                  (rot c s) radius
                                                                  (scratch-polygon))))))
          (:make-box
           (destructuring-bind (hw hh expected) (rest form)
             (is-list= expected (polygon-list (make-box hw hh (scratch-polygon))))))
          (:make-square
           (destructuring-bind (hw expected) (rest form)
             (is-list= expected (polygon-list (make-square hw (scratch-polygon))))))
          (:make-rounded-box
           (destructuring-bind (hw hh r expected) (rest form)
             (is-list= expected (polygon-list (make-rounded-box hw hh r (scratch-polygon))))))
          (:make-offset-box
           (destructuring-bind (hw hh cx cy c s expected) (rest form)
             (is-list= expected (polygon-list (make-offset-box hw hh (v2 cx cy) (rot c s)
                                                               (scratch-polygon))))))
          (:make-offset-rounded-box
           (destructuring-bind (hw hh cx cy c s r expected) (rest form)
             (is-list= expected (polygon-list (make-offset-rounded-box hw hh (v2 cx cy) (rot c s) r
                                                                       (scratch-polygon))))))
          (:transform-polygon
           (destructuring-bind (p px py c s expected) (rest form)
             (polygon-from-list p polygon)
             (is-list= expected (polygon-list (transform-polygon (xf px py c s) polygon
                                                                 (scratch-polygon))))
             ;; in place
             (is-list= expected (polygon-list (transform-polygon (xf px py c s) polygon polygon)))))
          (:circle-mass
           (destructuring-bind (cx cy r density expected) (rest form)
             (setf (circle-center circle) (v2 cx cy) (circle-radius circle) r)
             (is-list= expected (mass-list (compute-circle-mass circle density mass)))))
          (:capsule-mass
           (destructuring-bind (x1 y1 x2 y2 r density expected) (rest form)
             (setf (capsule-center1 capsule) (v2 x1 y1) (capsule-center2 capsule) (v2 x2 y2)
                   (capsule-radius capsule) r)
             (is-list= expected (mass-list (compute-capsule-mass capsule density mass)))))
          (:polygon-mass
           (destructuring-bind (p density expected) (rest form)
             (is-list= expected (mass-list (compute-polygon-mass (polygon-from-list p polygon)
                                                                 density mass)))))
          (:circle-bounds
           (destructuring-bind (cx cy r (px py c s) extra bounds fat) (rest form)
             (setf (circle-center circle) (v2 cx cy) (circle-radius circle) r)
             (is-list= bounds (multiple-value-list (compute-circle-bounds circle (xf px py c s))))
             (is-list= fat (multiple-value-list
                            (compute-circle-fat-aabb circle (xf px py c s) extra)))))
          (:capsule-bounds
           (destructuring-bind (x1 y1 x2 y2 r (px py c s) extra bounds fat) (rest form)
             (setf (capsule-center1 capsule) (v2 x1 y1) (capsule-center2 capsule) (v2 x2 y2)
                   (capsule-radius capsule) r)
             (is-list= bounds (multiple-value-list (compute-capsule-bounds capsule (xf px py c s))))
             (is-list= fat (multiple-value-list
                            (compute-capsule-fat-aabb capsule (xf px py c s) extra)))))
          (:segment-bounds
           (destructuring-bind (x1 y1 x2 y2 (px py c s) extra bounds fat) (rest form)
             (setf (segment-point1 segment) (v2 x1 y1) (segment-point2 segment) (v2 x2 y2))
             (is-list= bounds (multiple-value-list (compute-segment-bounds segment (xf px py c s))))
             (is-list= fat (multiple-value-list
                            (compute-segment-fat-aabb segment (xf px py c s) extra)))))
          (:polygon-bounds
           (destructuring-bind (p (px py c s) extra bounds fat) (rest form)
             (polygon-from-list p polygon)
             (is-list= bounds (multiple-value-list (compute-polygon-bounds polygon (xf px py c s))))
             (is-list= fat (multiple-value-list
                            (compute-polygon-fat-aabb polygon (xf px py c s) extra)))))
          (:point-in-circle
           (destructuring-bind (cx cy r px py expected) (rest form)
             (setf (circle-center circle) (v2 cx cy) (circle-radius circle) r)
             (is= expected (point-in-circle circle (v2 px py)))))
          (:point-in-capsule
           (destructuring-bind (x1 y1 x2 y2 r px py expected) (rest form)
             (setf (capsule-center1 capsule) (v2 x1 y1) (capsule-center2 capsule) (v2 x2 y2)
                   (capsule-radius capsule) r)
             (is= expected (point-in-capsule capsule (v2 px py)))))
          (:cast-ray-circle
           (destructuring-bind (cx cy r ray-list expected) (rest form)
             (setf (circle-center circle) (v2 cx cy) (circle-radius circle) r)
             (is-list= expected (cast-output-list
                                 (cast-ray-circle circle (ray-from-list ray-list ray)
                                                  (scratch-output))))))
          (:cast-ray-capsule
           (destructuring-bind (x1 y1 x2 y2 r ray-list expected) (rest form)
             (setf (capsule-center1 capsule) (v2 x1 y1) (capsule-center2 capsule) (v2 x2 y2)
                   (capsule-radius capsule) r)
             (is-list= expected (cast-output-list
                                 (cast-ray-capsule capsule (ray-from-list ray-list ray)
                                                   (scratch-output))))))
          (:cast-ray-segment
           (destructuring-bind (x1 y1 x2 y2 one-sided ray-list expected) (rest form)
             (setf (segment-point1 segment) (v2 x1 y1) (segment-point2 segment) (v2 x2 y2))
             (is-list= expected (cast-output-list
                                 (cast-ray-segment segment (ray-from-list ray-list ray) one-sided
                                                   (scratch-output))))))
          (:cast-ray-polygon
           (destructuring-bind (p ray-list expected) (rest form)
             (is-list= expected (cast-output-list
                                 (cast-ray-polygon (polygon-from-list p polygon)
                                                   (ray-from-list ray-list ray)
                                                   (scratch-output))))))
          (:aabb-ray-cast
           (destructuring-bind ((lx ly ux uy) p1x p1y p2x p2y expected) (rest form)
             (is-list= expected (cast-output-list
                                 (aabb-ray-cast (aabb lx ly ux uy) (v2 p1x p1y) (v2 p2x p2y)
                                                (scratch-output))))))
          (:valid-ray
           (destructuring-bind (ray-list expected) (rest form)
             (is= expected (valid-ray-p (ray-from-list ray-list ray)))))))
      ;; every kind of case was there
      (is (= 24 (hash-table-count seen))))))

;;; Results that need distance.c (MAKE-PROXY, SHAPE-CAST, COMPUTE-SHAPE-DISTANCE).
;;; Skipped, with a message, until src/distance.lisp provides them.

(defun distance-functions-available-p ()
  (and (fboundp 'loom-box2d::make-proxy)
       (fboundp 'loom-box2d::shape-cast)
       (fboundp 'loom-box2d::shape-distance)))

(defun shape-cast-input-from-list (list &optional (input (make-shape-cast-input)))
  "LIST is (count radius points[16] translation.x translation.y max-fraction can-encroach)."
  (destructuring-bind (count radius &rest more) list
    (let ((proxy (shape-cast-input-proxy input)))
      (setf (shape-proxy-count proxy) count
            (shape-proxy-radius proxy) radius)
      (replace (shape-proxy-points proxy) (float-array (subseq more 0 16)))
      (destructuring-bind (tx ty mf encroach) (subseq more 16)
        (setf (shape-cast-input-translation input) (v2 tx ty)
              (shape-cast-input-max-fraction input) mf
              (shape-cast-input-can-encroach input) encroach)))
    input))

(deftest geometry-distance-golden
  (if (not (distance-functions-available-p))
      (format t "~&SKIP geometry-distance-golden: make-proxy / shape-cast / ~
                 shape-distance not defined yet (src/distance.lisp)~%")
      (with-ieee-arithmetic ()
        (let ((polygon (make-polygon))
              (ray (make-ray-cast-input))
              (input (make-shape-cast-input))
              (circle (make-circle))
              (capsule (make-capsule))
              (mover (make-capsule))
              (segment (make-segment))
              (seen (make-hash-table)))
          (flet ((set-capsule (c list)
                   (destructuring-bind (x1 y1 x2 y2 r) list
                     (setf (capsule-center1 c) (v2 x1 y1) (capsule-center2 c) (v2 x2 y2)
                           (capsule-radius c) r))
                   c)
                 (set-circle (list)
                   (destructuring-bind (x y r) list
                     (setf (circle-center circle) (v2 x y) (circle-radius circle) r))
                   circle)
                 (set-segment (list)
                   (destructuring-bind (x1 y1 x2 y2) list
                     (setf (segment-point1 segment) (v2 x1 y1) (segment-point2 segment) (v2 x2 y2)))
                   segment))
            (dolist (form (read-golden "geometry-distance"))
              (setf (gethash (first form) seen) t)
              (ecase (first form)
                (:point-in-polygon
                 (destructuring-bind (p px py expected) (rest form)
                   (is= expected (point-in-polygon (polygon-from-list p polygon) (v2 px py)))))
                (:cast-ray-polygon
                 (destructuring-bind (p ray-list expected) (rest form)
                   (is-list= expected (cast-output-list
                                       (cast-ray-polygon (polygon-from-list p polygon)
                                                         (ray-from-list ray-list ray)
                                                         (scratch-output))))))
                (:cast-shape-circle
                 (destructuring-bind (c in expected) (rest form)
                   (is-list= expected (cast-output-list
                                       (cast-shape-circle (set-circle c)
                                                          (shape-cast-input-from-list in input)
                                                          (scratch-output))))))
                (:cast-shape-capsule
                 (destructuring-bind (c in expected) (rest form)
                   (is-list= expected (cast-output-list
                                       (cast-shape-capsule (set-capsule capsule c)
                                                           (shape-cast-input-from-list in input)
                                                           (scratch-output))))))
                (:cast-shape-segment
                 (destructuring-bind (s in expected) (rest form)
                   (is-list= expected (cast-output-list
                                       (cast-shape-segment (set-segment s)
                                                           (shape-cast-input-from-list in input)
                                                           (scratch-output))))))
                (:cast-shape-polygon
                 (destructuring-bind (p in expected) (rest form)
                   (is-list= expected (cast-output-list
                                       (cast-shape-polygon (polygon-from-list p polygon)
                                                           (shape-cast-input-from-list in input)
                                                           (scratch-output))))))
                (:collide-mover-and-circle
                 (destructuring-bind (m c expected) (rest form)
                   (is-list= expected (multiple-value-list
                                       (collide-mover-and-circle (set-capsule mover m)
                                                                 (set-circle c))))))
                (:collide-mover-and-capsule
                 (destructuring-bind (m c expected) (rest form)
                   (is-list= expected (multiple-value-list
                                       (collide-mover-and-capsule (set-capsule mover m)
                                                                  (set-capsule capsule c))))))
                (:collide-mover-and-polygon
                 (destructuring-bind (m p expected) (rest form)
                   (is-list= expected (multiple-value-list
                                       (collide-mover-and-polygon (set-capsule mover m)
                                                                  (polygon-from-list p polygon))))))
                (:collide-mover-and-segment
                 (destructuring-bind (m s expected) (rest form)
                   (is-list= expected (multiple-value-list
                                       (collide-mover-and-segment (set-capsule mover m)
                                                                  (set-segment s)))))))))
          (is (= 10 (hash-table-count seen)))))))

;;; ------------------------------------------- box2d's test_shape.c, test_collision.c

(defconstant +eps+ 1.1920929f-7)

(defun small-p (x tol) (<= (- tol) x tol))

(deftest shape-mass-test
  ;; ShapeMassTest of test_shape.c
  (with-ieee-arithmetic ()
    (let ((circle (make-circle :radius 1f0))
          (capsule (make-capsule :radius 1f0))
          (box (make-box 1f0 1f0 (make-polygon)))
          (md (make-mass-data)))
      (setf (circle-center circle) (v2 1f0 0f0)
            (capsule-center1 capsule) (v2 -1f0 0f0)
            (capsule-center2 capsule) (v2 1f0 0f0))
      (compute-circle-mass circle 1f0 md)
      (is (small-p (- (mass-data-mass md) 3.14159265359f0) +eps+))
      (is= (values 1f0 0f0) (mass-data-center md))
      (is (small-p (- (mass-data-rotational-inertia md) (* 0.5f0 3.14159265359f0)) +eps+))
      ;; capsule mass between that of its convex hull and of its bounding box
      (let* ((radius 1f0) (length 2f0) (n 4)
             (cap (compute-capsule-mass capsule 1f0 (make-mass-data)))
             (upper (compute-polygon-mass (make-box (+ radius (* 0.5f0 length)) radius (make-polygon))
                                          1f0 (make-mass-data)))
             (points (make-array 16 :element-type 'single-float))
             (d (/ 3.14159265359f0 (- n 1f0))))
        (let ((angle (* -0.5f0 3.14159265359f0)))
          (dotimes (i n)
            (setf (v2-aref points i) (v2 (+ 1f0 (* radius (cos angle))) (* radius (sin angle))))
            (incf angle d)))
        (let ((angle (* 0.5f0 3.14159265359f0)))
          (loop for i from n below (* 2 n)
                do (setf (v2-aref points i) (v2 (+ -1f0 (* radius (cos angle))) (* radius (sin angle))))
                   (incf angle d)))
        (let* ((hull (compute-hull points (* 2 n) (make-hull)))
               (lower (compute-polygon-mass (make-polygon-from-hull hull 0f0 (make-polygon))
                                            1f0 (make-mass-data))))
          (is (< (mass-data-mass lower) (mass-data-mass cap) (mass-data-mass upper)))
          (is (< (mass-data-rotational-inertia lower) (mass-data-rotational-inertia cap)
                 (mass-data-rotational-inertia upper)))))
      (compute-polygon-mass box 1f0 md)
      (is (small-p (- (mass-data-mass md) 4f0) +eps+))
      (multiple-value-bind (x y) (mass-data-center md)
        (is (small-p x +eps+))
        (is (small-p y +eps+)))
      (is (small-p (- (mass-data-rotational-inertia md) (/ 8f0 3f0)) (* 2 +eps+)))
      (let ((m1 (compute-polygon-mass (make-box 0.25f0 0.5f0 (make-polygon)) 1f0 (make-mass-data)))
            (m2 (compute-polygon-mass (make-offset-box 0.25f0 0.5f0 (v2 0.4f0 -0.7f0) (rot 1f0 0f0)
                                                       (make-polygon))
                                      1f0 (make-mass-data))))
        (is (small-p (- (mass-data-mass m1) (mass-data-mass m2)) +eps+))
        (is (small-p (- (mass-data-rotational-inertia m1) (mass-data-rotational-inertia m2)) +eps+))
        (multiple-value-bind (x y) (mass-data-center m2)
          (is (small-p (- x 0.4f0) +eps+))
          (is (small-p (- y -0.7f0) +eps+)))))))

(deftest shape-aabb-test
  ;; ShapeAABBTest of test_shape.c and LargeWorldAABBTest of test_collision.c
  (let ((circle (make-circle :radius 1f0))
        (box (make-box 1f0 1f0 (make-polygon)))
        (segment (make-segment)))
    (setf (circle-center circle) (v2 1f0 0f0)
          (segment-point1 segment) (v2 0f0 1f0)
          (segment-point2 segment) (v2 0f0 -1f0))
    (vlet* (((id xf) (xf 0d0 0d0 1f0 0f0)))
      (is= (values 0f0 -1f0 2f0 1f0) (compute-circle-bounds circle id))
      (is= (values -1f0 -1f0 1f0 1f0) (compute-polygon-bounds box id))
      (is= (values 0f0 -1f0 0f0 1f0) (compute-segment-bounds segment id)))
    (let ((rounded (make-rounded-box 0.5f0 0.5f0 0.1f0 (make-polygon))))
      (multiple-value-bind (lx ly ux uy) (compute-polygon-bounds rounded (xf 0d0 0d0 1f0 0f0))
        (is (small-p (+ lx 0.6f0) +eps+))
        (is (small-p (+ ly 0.6f0) +eps+))
        (is (small-p (- ux 0.6f0) +eps+))
        (is (small-p (- uy 0.6f0) +eps+)))
      (let ((d 1d7))
        (multiple-value-bind (lx ly ux uy) (compute-polygon-bounds rounded (xf d d 1f0 0f0))
          (is (<= (float lx 1d0) (- d 0.6d0)))
          (is (<= (float ly 1d0) (- d 0.6d0)))
          (is (>= (float ux 1d0) (+ d 0.6d0)))
          (is (>= (float uy 1d0) (+ d 0.6d0))))
        (let ((extra 0.05f0))
          (multiple-value-bind (lx ly ux uy) (compute-polygon-fat-aabb rounded (xf d d 1f0 0f0) extra)
            (is (<= (float lx 1d0) (- d 0.6d0 extra)))
            (is (<= (float ly 1d0) (- d 0.6d0 extra)))
            (is (>= (float ux 1d0) (+ d 0.6d0 extra)))
            (is (>= (float uy 1d0) (+ d 0.6d0 extra)))))))))

(deftest point-in-shape-test
  ;; PointInShapeTest of test_shape.c (the polygon half needs distance.lisp)
  (let ((circle (make-circle :radius 1f0)))
    (setf (circle-center circle) (v2 1f0 0f0))
    (is (point-in-circle circle (v2 0.5f0 0.5f0)))
    (is (not (point-in-circle circle (v2 4f0 -4f0)))))
  (when (distance-functions-available-p)
    (let ((box (make-box 1f0 1f0 (make-polygon))))
      (is (point-in-polygon box (v2 0.5f0 0.5f0)))
      (is (not (point-in-polygon box (v2 4f0 -4f0)))))))

(deftest ray-cast-shape-test
  ;; RayCastShapeTest of test_shape.c
  (with-ieee-arithmetic ()
    (let ((input (make-ray-cast-input :max-fraction 1f0))
          (circle (make-circle :radius 1f0))
          (box (make-box 1f0 1f0 (make-polygon)))
          (segment (make-segment))
          (out (make-cast-output)))
      (setf (ray-cast-input-origin input) (v2 -4f0 0f0)
            (ray-cast-input-translation input) (v2 8f0 0f0)
            (circle-center circle) (v2 1f0 0f0)
            (segment-point1 segment) (v2 0f0 1f0)
            (segment-point2 segment) (v2 0f0 -1f0))
      (is (valid-ray-p input))
      (flet ((check (fraction)
               (is (cast-output-hit out))
               (multiple-value-bind (nx ny) (cast-output-normal out)
                 (is (small-p (+ nx 1f0) +eps+))
                 (is (small-p ny +eps+)))
               (is (small-p (- (cast-output-fraction out) fraction) +eps+))))
        (cast-ray-circle circle input out)
        (check 0.5f0)
        (cast-ray-polygon box input out)
        (check (/ 3f0 8f0))
        (cast-ray-segment segment input t out)
        (check 0.5f0)))))

(deftest aabb-ray-cast-test
  ;; AABBRayCastTest of test_collision.c
  (with-ieee-arithmetic ()
    (let ((out (make-cast-output)))
      (flet ((cast (x1 y1 x2 y2 &optional (lx -1f0) (ly -1f0) (ux 1f0) (uy 1f0))
               (aabb-ray-cast (aabb lx ly ux uy) (v2 x1 y1) (v2 x2 y2) out)))
        (macrolet ((hit (fraction nx ny &optional px py)
                     `(progn
                        (is (cast-output-hit out))
                        (is (small-p (- (cast-output-fraction out) ,fraction) +eps+))
                        (multiple-value-bind (x y) (cast-output-normal out)
                          (is (small-p (- x ,nx) +eps+))
                          (is (small-p (- y ,ny) +eps+)))
                        ,@(when px
                            `((multiple-value-bind (x y) (cast-output-point out)
                                (is (small-p (- x ,px) +eps+))
                                (is (small-p (- y ,py) +eps+))))))))
          (cast -3f0 0f0 3f0 0f0) (hit (/ 1f0 3f0) -1f0 0f0 -1f0 0f0)
          (cast 3f0 0f0 -3f0 0f0) (hit (/ 1f0 3f0) 1f0 0f0 1f0 0f0)
          (cast 0f0 -3f0 0f0 3f0) (hit (/ 1f0 3f0) 0f0 -1f0 0f0 -1f0)
          (cast 0f0 3f0 0f0 -3f0) (hit (/ 1f0 3f0) 0f0 1f0 0f0 1f0)
          (cast -3f0 2f0 3f0 2f0) (is (not (cast-output-hit out)))
          (cast 2f0 -3f0 2f0 3f0) (is (not (cast-output-hit out)))
          (cast 0f0 0f0 2f0 0f0) (is (not (cast-output-hit out)))
          (cast -2f0 -2f0 2f0 2f0)
          (is (cast-output-hit out))
          (is (small-p (- (cast-output-fraction out) 0.25f0) +eps+))
          (is (member (multiple-value-list (cast-output-normal out))
                      '((-1f0 0f0) (0f0 -1f0)) :test #'equal))
          (cast -2f0 1.5f0 2f0 1.5f0) (is (not (cast-output-hit out)))
          (cast -2f0 1f0 2f0 1f0) (hit 0.25f0 -1f0 0f0)
          (cast -3f0 0f0 -2.5f0 0f0) (is (not (cast-output-hit out)))
          (cast 0f0 0f0 0f0 0f0) (is (not (cast-output-hit out)))
          (cast -2f0 0f0 -1f0 0f0) (hit 1f0 -1f0 0f0)
          (cast 0f0 4f0 6f0 4f0 2f0 3f0 4f0 5f0) (hit (/ 1f0 3f0) -1f0 0f0 2f0 4f0))))))

(deftest polygon-construction
  (let ((p (make-box 2f0 1f0 (make-polygon))))
    (is= 4 (polygon-count p))
    (is= (values -2f0 -1f0) (v2-aref (polygon-vertices p) 0))
    (is= (values 0f0 0f0) (polygon-centroid p))
    ;; the centroid helper agrees with the polygon's
    (let* ((h (compute-hull (float-array '(0f0 0f0 3f0 0f0 3f0 1f0 0f0 2f0)) 4 (make-hull)))
           (q (make-polygon-from-hull h 0f0 (make-polygon))))
      (is= (polygon-centroid q) (compute-polygon-centroid (polygon-vertices q) 4)))))

(deftest geometry-no-consing
  ;; Construction, mass, bounds and the plain ray casts do not allocate.
  (with-ieee-arithmetic ()
    (let* ((hull (compute-hull (float-array '(0f0 0f0 3f0 0f0 3f0 1f0 0f0 2f0 1f0 1f0)) 5
                               (make-hull)))
           (polygon (make-polygon))
           (out (make-cast-output))
           (md (make-mass-data))
           (ray (make-ray-cast-input :max-fraction 1f0))
           (circle (make-circle :radius 0.5f0))
           (capsule (make-capsule :radius 0.25f0))
           (segment (make-segment)))
      (setf (ray-cast-input-origin ray) (v2 -4f0 0.5f0)
            (ray-cast-input-translation ray) (v2 8f0 0.1f0)
            (capsule-center2 capsule) (v2 1f0 0f0)
            (segment-point2 segment) (v2 0f0 1f0))
      (flet ((work ()
               (make-polygon-from-hull hull 0.1f0 polygon)
               (make-offset-box 1f0 2f0 (v2 1f0 2f0) (rot 0.6f0 0.8f0) polygon)
               (compute-polygon-mass polygon 1f0 md)
               (compute-capsule-mass capsule 2f0 md)
               (transform-polygon (xf 1f0 2f0 0.6f0 0.8f0) polygon polygon)
               (compute-polygon-bounds polygon (xf 1d0 2d0 0.6f0 0.8f0))
               (compute-capsule-fat-aabb capsule (xf 1d7 2d0 0.6f0 0.8f0) 0.1f0)
               (setf (polygon-radius polygon) 0f0)
               (cast-ray-polygon polygon ray out)
               (cast-ray-circle circle ray out)
               (cast-ray-capsule capsule ray out)
               (cast-ray-segment segment ray nil out)
               (aabb-ray-cast (aabb -1f0 -1f0 1f0 1f0) (v2 -2f0 0f0) (v2 2f0 0.5f0) out)
               (compute-hull (polygon-vertices polygon) 4 hull)))
        (work)
        (let ((before (sb-ext:get-bytes-consed)))
          (dotimes (i 100) (work))
          (is (= before (sb-ext:get-bytes-consed))))))))
