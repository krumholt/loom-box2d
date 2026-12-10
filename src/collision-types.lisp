;;;; collision-types.lisp -- the data types of collision.h
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; Vectors inside structs are stored inline (DEFVSTRUCT): (circle-center c)
;;;; is the two values x y and is SETF-able. Fixed arrays of b2Vec2 are flat
;;;; single-float arrays read with (v2-aref array i).

(in-package #:loom-box2d/internal)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (defun export-struct (name)
    "Export NAME and every symbol of this package starting with NAME- or MAKE-NAME / COPY-NAME."
    (let ((prefix (format nil "~a-" name))
          (extra (list (format nil "MAKE-~a" name) (format nil "COPY-~a" name)
                       (format nil "~a-P" name) (string name))))
      (do-symbols (s '#:loom-box2d/internal)
        (when (and (eq (symbol-package s) (find-package '#:loom-box2d/internal))
                   (or (member (symbol-name s) extra :test #'string=)
                       (and (> (length (symbol-name s)) (length prefix))
                            (string= prefix (symbol-name s) :end2 (length prefix))
                            (or (fboundp s) (macro-function s)))))
          (export s '#:loom-box2d/internal))))))

(defmacro define-b2-struct (name &rest slots)
  "DEFVSTRUCT NAME and export the type, constructor MAKE-NAME, COPY-NAME and all accessors."
  `(progn
     ;; inline constructor: lets SBCL stack-allocate DYNAMIC-EXTENT instances
     (declaim (inline ,(intern (format nil "MAKE-~a" name))))
     (defvstruct (,name (:constructor ,(intern (format nil "MAKE-~a" name))) (:copier nil))
       ,@slots)
     (eval-when (:compile-toplevel :load-toplevel :execute)
       (export-struct ',name))
     ',name))

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(define-b2-struct point-array make-point-array)))

(deftype point-array ()
  "B2_MAX_POLYGON_VERTICES b2Vec2s, flat: x0 y0 x1 y1 ..."
  `(simple-array single-float (,(* 2 +max-polygon-vertices+))))

(declaim (inline make-point-array))
(defun make-point-array ()
  (make-array (* 2 +max-polygon-vertices+) :element-type 'single-float :initial-element 0f0))

;;; ------------------------------------------------------------------ shapes

(define-b2-struct circle
  "b2Circle"
  (center v2)
  (radius 0f0 :type single-float))

(define-b2-struct capsule
  "b2Capsule"
  (center1 v2)
  (center2 v2)
  (radius 0f0 :type single-float))

(define-b2-struct polygon
  "b2Polygon"
  (vertices (make-point-array) :type point-array)
  (normals (make-point-array) :type point-array)
  (centroid v2)
  (radius 0f0 :type single-float)
  (count 0 :type i32))

(define-b2-struct segment
  "b2Segment"
  (point1 v2)
  (point2 v2))

(define-b2-struct chain-segment
  "b2ChainSegment. The b2Segment member is inlined as POINT1 / POINT2."
  (ghost1 v2)
  (point1 v2)
  (point2 v2)
  (ghost2 v2)
  (chain-id 0 :type i32))

(define-b2-struct hull
  "b2Hull"
  (points (make-point-array) :type point-array)
  (count 0 :type i32))

(define-b2-struct mass-data
  "b2MassData"
  (mass 0f0 :type single-float)
  (center v2)
  (rotational-inertia 0f0 :type single-float))

;;; ------------------------------------------------------- casts and queries

(define-b2-struct ray-cast-input
  "b2RayCastInput"
  (origin v2)
  (translation v2)
  (max-fraction 0f0 :type single-float))

(define-b2-struct shape-proxy
  "b2ShapeProxy"
  (points (make-point-array) :type point-array)
  (count 0 :type i32)
  (radius 0f0 :type single-float))

(define-b2-struct shape-cast-input
  "b2ShapeCastInput"
  (proxy (make-shape-proxy) :type shape-proxy)
  (translation v2)
  (max-fraction 0f0 :type single-float)
  (can-encroach nil :type boolean))

(define-b2-struct cast-output
  "b2CastOutput"
  (normal v2)
  (point v2)
  (fraction 0f0 :type single-float)
  (iterations 0 :type i32)
  (hit nil :type boolean))

(define-b2-struct world-cast-output
  "b2WorldCastOutput (double-precision build): POINT is a world position."
  (normal v2)
  (point v2 double-float)
  (fraction 0f0 :type single-float)
  (iterations 0 :type i32)
  (hit nil :type boolean))

;;; ---------------------------------------------------------------- distance

(define-b2-struct segment-distance-result
  "b2SegmentDistanceResult"
  (closest1 v2)
  (closest2 v2)
  (fraction1 0f0 :type single-float)
  (fraction2 0f0 :type single-float)
  (distance-squared 0f0 :type single-float))

(define-b2-struct simplex-cache
  "b2SimplexCache"
  (count 0 :type u16)
  (index-a (make-array 3 :element-type 'u8 :initial-element 0) :type (simple-array u8 (3)))
  (index-b (make-array 3 :element-type 'u8 :initial-element 0) :type (simple-array u8 (3))))

(define-b2-struct distance-input
  "b2DistanceInput"
  (proxy-a (make-shape-proxy) :type shape-proxy)
  (proxy-b (make-shape-proxy) :type shape-proxy)
  (transform xf)
  (use-radii nil :type boolean))

(define-b2-struct distance-output
  "b2DistanceOutput"
  (point-a v2)
  (point-b v2)
  (normal v2)
  (distance 0f0 :type single-float)
  (iterations 0 :type i32)
  (simplex-count 0 :type i32))

(define-b2-struct simplex-vertex
  "b2SimplexVertex"
  (wa v2)
  (wb v2)
  (w v2)
  (a 0f0 :type single-float)
  (index-a 0 :type i32)
  (index-b 0 :type i32))

(define-b2-struct simplex
  "b2Simplex"
  (v1 (make-simplex-vertex) :type simplex-vertex)
  (v2 (make-simplex-vertex) :type simplex-vertex)
  (v3 (make-simplex-vertex) :type simplex-vertex)
  (count 0 :type i32))

(define-b2-struct shape-cast-pair-input
  "b2ShapeCastPairInput"
  (proxy-a (make-shape-proxy) :type shape-proxy)
  (proxy-b (make-shape-proxy) :type shape-proxy)
  (transform xf)
  (translation-b v2)
  (max-fraction 0f0 :type single-float)
  (can-encroach nil :type boolean))

(define-b2-struct sweep
  "b2Sweep"
  (local-center v2)
  (c1 v2)
  (c2 v2)
  (q1 rot)
  (q2 rot))

(define-b2-struct toi-input
  "b2TOIInput"
  (proxy-a (make-shape-proxy) :type shape-proxy)
  (proxy-b (make-shape-proxy) :type shape-proxy)
  (sweep-a (make-sweep) :type sweep)
  (sweep-b (make-sweep) :type sweep)
  (max-fraction 0f0 :type single-float))

(deftype toi-state ()
  "b2TOIState"
  '(member :unknown :failed :overlapped :hit :separated))

(define-b2-struct toi-output
  "b2TOIOutput"
  (state :unknown :type toi-state)
  (point v2)
  (normal v2)
  (fraction 0f0 :type single-float))

;;; --------------------------------------------------------------- manifolds

(define-b2-struct manifold-point
  "b2ManifoldPoint"
  (anchor-a v2)
  (anchor-b v2)
  (separation 0f0 :type single-float)
  (normal-impulse 0f0 :type single-float)
  (tangent-impulse 0f0 :type single-float)
  (total-normal-impulse 0f0 :type single-float)
  (normal-velocity 0f0 :type single-float)
  (base-separation 0f0 :type single-float)
  (id 0 :type u16)
  (persisted nil :type boolean))

(define-b2-struct manifold
  "b2Manifold. POINT1 / POINT2 are points[0] / points[1]."
  (normal v2)
  (rolling-impulse 0f0 :type single-float)
  (point1 (make-manifold-point) :type manifold-point)
  (point2 (make-manifold-point) :type manifold-point)
  (point-count 0 :type i32))

(define-b2-struct local-manifold-point
  "b2LocalManifoldPoint"
  (point v2)
  (separation 0f0 :type single-float)
  (id 0 :type u16))

(define-b2-struct local-manifold
  "b2LocalManifold"
  (normal v2)
  (point1 (make-local-manifold-point) :type local-manifold-point)
  (point2 (make-local-manifold-point) :type local-manifold-point)
  (point-count 0 :type i32))

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(toi-state)))
