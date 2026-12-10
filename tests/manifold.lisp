;;;; tests for src/manifold.lisp

(in-package #:loom-box2d/test)

;;; ------------------------------------------------------------ golden helpers

(defun mfloat (x)
  "A manifold golden value as a single-float: manifold*.c prints NaNs as nan or
-nan after the sign bit, and infinities as golden.h does."
  (cond ((floatp x) x)
        ((not (symbolp x)) x)
        ((string= (symbol-name x) "+INF") sb-ext:single-float-positive-infinity)
        ((string= (symbol-name x) "-INF") sb-ext:single-float-negative-infinity)
        ((string= (symbol-name x) "-NAN") (f32-from-bits #xffc00000))
        ((string= (symbol-name x) "NAN") (f32-from-bits #x7fc00000))
        (t (error "unexpected golden value ~s" x))))

(defun flat-values (tree)
  "The leaves of TREE as multiple values, golden floats converted."
  (let ((out '()))
    (labels ((walk (x) (if (consp x) (mapc #'walk x) (push (mfloat x) out))))
      (walk tree))
    (values-list (nreverse out))))

(defun spec-circle (spec circle)
  (destructuring-bind (cx cy r) (mapcar #'mfloat spec)
    (setf (circle-center circle) (v2 cx cy)
          (circle-radius circle) r)
    circle))

(defun spec-capsule (spec capsule)
  (destructuring-bind (x1 y1 x2 y2 r) (mapcar #'mfloat spec)
    (setf (capsule-center1 capsule) (v2 x1 y1)
          (capsule-center2 capsule) (v2 x2 y2)
          (capsule-radius capsule) r)
    capsule))

(defun spec-segment (spec segment)
  (destructuring-bind (x1 y1 x2 y2) (mapcar #'mfloat spec)
    (setf (segment-point1 segment) (v2 x1 y1)
          (segment-point2 segment) (v2 x2 y2))
    segment))

(defun spec-chain-segment (spec segment)
  (destructuring-bind (g1x g1y x1 y1 x2 y2 g2x g2y) (mapcar #'mfloat spec)
    (setf (chain-segment-ghost1 segment) (v2 g1x g1y)
          (chain-segment-point1 segment) (v2 x1 y1)
          (chain-segment-point2 segment) (v2 x2 y2)
          (chain-segment-ghost2 segment) (v2 g2x g2y))
    segment))

(defun spec-polygon (spec polygon)
  "Fill POLYGON from (count radius cx cy (vertices...) (normals...))."
  (destructuring-bind (count radius cx cy vertices normals) spec
    (fill (polygon-vertices polygon) 0f0)
    (fill (polygon-normals polygon) 0f0)
    (replace (polygon-vertices polygon) (mapcar #'mfloat vertices))
    (replace (polygon-normals polygon) (mapcar #'mfloat normals))
    (setf (polygon-count polygon) count
          (polygon-radius polygon) (mfloat radius)
          (polygon-centroid polygon) (v2 (mfloat cx) (mfloat cy)))
    polygon))

(defun spec-cache (spec cache)
  "Fill the SIMPLEX-CACHE CACHE from (count a0 a1 a2 b0 b1 b2)."
  (destructuring-bind (count &rest indices) spec
    (setf (simplex-cache-count cache) count)
    (dotimes (i 3)
      (setf (aref (simplex-cache-index-a cache) i) (nth i indices)
            (aref (simplex-cache-index-b cache) i) (nth (+ i 3) indices)))
    cache))

(defun simplex-cache-list (cache)
  (list* (simplex-cache-count cache)
         (append (coerce (simplex-cache-index-a cache) 'list)
                 (coerce (simplex-cache-index-b cache) 'list))))

(defun manifold-values (m)
  "Every field of the LOCAL-MANIFOLD M, in the order manifold*.c prints them."
  (let ((p1 (local-manifold-point1 m)) (p2 (local-manifold-point2 m)))
    (multiple-value-call #'values
      (local-manifold-normal m) (local-manifold-point-count m)
      (local-manifold-point-point p1) (local-manifold-point-separation p1) (local-manifold-point-id p1)
      (local-manifold-point-point p2) (local-manifold-point-separation p2) (local-manifold-point-id p2))))

(defun scribble-manifold (m)
  "Fill M with garbage, so that a test sees every field the port fails to write."
  (setf (local-manifold-normal m) (v2 123f0 -456f0)
        (local-manifold-point-count m) 7)
  (dolist (p (list (local-manifold-point1 m) (local-manifold-point2 m)))
    (setf (local-manifold-point-point p) (v2 9f0 -9f0)
          (local-manifold-point-separation p) 99f0
          (local-manifold-point-id p) 4242))
  m)

(defvar *manifold-golden* (make-hash-table :test 'equal))

(defun manifold-golden (name)
  (or (gethash name *manifold-golden*)
      (setf (gethash name *manifold-golden*) (read-golden name))))

(defun manifold-records (name kind)
  (remove-if-not (lambda (form) (eq (first form) kind)) (manifold-golden name)))

(defmacro with-golden-xf ((xf-spec) &body body)
  "Bind PX PY C S from XF-SPEC around BODY."
  `(destructuring-bind (px py c s) (mapcar #'mfloat ,xf-spec)
     ,@body))

;;; ------------------------------------------------------------- golden tests

(defmacro define-pair-golden (name kind (make-a spec-a) (make-b spec-b) collide &optional (max-points 2))
  "A golden test of the two-shape COLLIDE (a defvfun taking A B XF MANIFOLD)
over the records KIND of manifold.sexp. The data must reach every point count
up to MAX-POINTS."
  `(deftest ,name
     (with-ieee-arithmetic ()
       (let ((a (,make-a)) (b (,make-b)) (m (make-local-manifold))
             (counts (make-array 3 :initial-element 0)))
         (dolist (r (manifold-records "manifold" ,kind))
           (destructuring-bind (sa sb xf expected) (rest r)
             (,spec-a sa a)
             (,spec-b sb b)
             (scribble-manifold m)
             (with-golden-xf (xf)
               (is= (flat-values expected)
                    (manifold-values (,collide a b (values px py c s) m))))
             (incf (aref counts (local-manifold-point-count m)))))
         ;; the data reaches every point count
         (is (every #'plusp (subseq counts 0 (1+ ,max-points))))))))

(define-pair-golden manifold-golden-circles :circles
  (make-circle spec-circle) (make-circle spec-circle) collide-circles 1)
(define-pair-golden manifold-golden-capsule-circle :capsule-circle
  (make-capsule spec-capsule) (make-circle spec-circle) collide-capsule-and-circle 1)
(define-pair-golden manifold-golden-segment-circle :segment-circle
  (make-segment spec-segment) (make-circle spec-circle) collide-segment-and-circle 1)
(define-pair-golden manifold-golden-polygon-circle :polygon-circle
  (make-polygon spec-polygon) (make-circle spec-circle) collide-polygon-and-circle 1)
(define-pair-golden manifold-golden-capsules :capsules
  (make-capsule spec-capsule) (make-capsule spec-capsule) collide-capsules)
(define-pair-golden manifold-golden-segment-capsule :segment-capsule
  (make-segment spec-segment) (make-capsule spec-capsule) collide-segment-and-capsule)
(define-pair-golden manifold-golden-polygon-capsule :polygon-capsule
  (make-polygon spec-polygon) (make-capsule spec-capsule) collide-polygon-and-capsule)
(define-pair-golden manifold-golden-polygons :polygons
  (make-polygon spec-polygon) (make-polygon spec-polygon) collide-polygons)
(define-pair-golden manifold-golden-segment-polygon :segment-polygon
  (make-segment spec-segment) (make-polygon spec-polygon) collide-segment-and-polygon)

(deftest manifold-golden-chain-circle
  (with-ieee-arithmetic ()
    (let ((a (make-chain-segment)) (b (make-circle)) (m (make-local-manifold))
          (counts (make-array 3 :initial-element 0)))
      (dolist (r (manifold-records "manifold-chain" :chain-circle))
        (destructuring-bind (sa sb xf expected) (rest r)
          (spec-chain-segment sa a)
          (spec-circle sb b)
          (scribble-manifold m)
          (with-golden-xf (xf)
            (is= (flat-values expected)
                 (manifold-values (collide-chain-segment-and-circle a b (values px py c s) m))))
          (incf (aref counts (local-manifold-point-count m)))))
      (is (every #'plusp (subseq counts 0 2))))))

(defmacro define-chain-golden (name kind (make-b spec-b) collide)
  "A golden test of the chain segment COLLIDE (a defvfun taking A B XF CACHE
MANIFOLD) over the records KIND of manifold-chain.sexp, checking the cache too."
  `(deftest ,name
     (with-ieee-arithmetic ()
       (let ((a (make-chain-segment)) (b (,make-b)) (m (make-local-manifold))
             (cache (make-simplex-cache))
             (counts (make-array 3 :initial-element 0)))
         (dolist (r (manifold-records "manifold-chain" ,kind))
           (destructuring-bind (sa sb xf cache-in expected cache-out) (rest r)
             (spec-chain-segment sa a)
             (,spec-b sb b)
             (spec-cache cache-in cache)
             (scribble-manifold m)
             (with-golden-xf (xf)
               (is= (flat-values expected)
                    (manifold-values (,collide a b (values px py c s) cache m))))
             (is (equal cache-out (simplex-cache-list cache)))
             (incf (aref counts (local-manifold-point-count m)))))
         (is (every #'plusp counts))))))

(define-chain-golden manifold-golden-chain-polygon :chain-polygon
  (make-polygon spec-polygon) collide-chain-segment-and-polygon)
(define-chain-golden manifold-golden-chain-capsule :chain-capsule
  (make-capsule spec-capsule) collide-chain-segment-and-capsule)

;;; ------------------------------------------------- box2d's own test cases

(deftest manifold-large-world
  ;; test_collision.c LargeWorldManifoldTest: the relative pose differences the
  ;; world positions in double, so a manifold far from the origin matches the
  ;; same manifold at the origin.
  (with-ieee-arithmetic ()
    (let ((box-a (make-box 0.5f0 0.5f0 (make-polygon)))
          (box-b (make-box 0.5f0 0.5f0 (make-polygon)))
          (m-origin (make-local-manifold))
          (m-large (make-local-manifold)))
      ;; Centers 0.9 apart so the boxes overlap by 0.1 along x
      (multiple-value-bind (bx by) (pos-offset (v2 0d0 0d0) (v2 0.9f0 0f0))
        (collide-polygons box-a box-b (wxf-inv-mul (xf 0d0 0d0 1f0 0f0) (xf bx by 1f0 0f0)) m-origin))
      (is (= 2 (local-manifold-point-count m-origin)))
      (is (< (abs (+ (local-manifold-point-separation (local-manifold-point1 m-origin)) 0.1f0)) 0.01f0))
      (is (< (abs (+ (local-manifold-point-separation (local-manifold-point2 m-origin)) 0.1f0)) 0.01f0))
      ;; Same relative configuration shifted far from the origin.
      (multiple-value-bind (basex basey) (pos-offset (v2 0d0 0d0) (v2 1.0f7 1.0f7))
        (multiple-value-bind (bx by) (pos-offset (v2 basex basey) (v2 0.9f0 0f0))
          (collide-polygons box-a box-b (wxf-inv-mul (xf basex basey 1f0 0f0) (xf bx by 1f0 0f0))
                            m-large)))
      (is (= (local-manifold-point-count m-origin) (local-manifold-point-count m-large)))
      (is~ (local-manifold-normal m-origin) (local-manifold-normal m-large) 1d-4)
      (loop for (po pl) in (list (list (local-manifold-point1 m-origin) (local-manifold-point1 m-large))
                                 (list (local-manifold-point2 m-origin) (local-manifold-point2 m-large)))
            do (is~ (local-manifold-point-separation po) (local-manifold-point-separation pl) 1d-4)
               (is~ (local-manifold-point-point po) (local-manifold-point-point pl) 1d-4)))))

(deftest manifold-chain-degenerate-ghosts
  ;; test_chain.c DegenerateGhostTest / CollideEnds: a ghost left on its endpoint
  ;; means no neighbor, so both ends act as convex corners. The ghosts are those
  ;; b2CreateChainSegmentShape makes of a segment (4,0)-(0,0) with ghosts on the
  ;; endpoints: point - rightPerp(normalize(p2 - p1)).
  (with-ieee-arithmetic ()
    (let ((segment (make-chain-segment))
          (circle (make-circle))
          (box (make-square 0.25f0 (make-polygon)))
          (cache (make-simplex-cache))
          (m (make-local-manifold)))
      (setf (chain-segment-ghost1 segment) (v2 4f0 -1f0)
            (chain-segment-point1 segment) (v2 4f0 0f0)
            (chain-segment-point2 segment) (v2 0f0 0f0)
            (chain-segment-ghost2 segment) (v2 0f0 -1f0)
            (circle-radius circle) 0.5f0)
      ;; a circle past either cap gets a contact
      (is (= 1 (local-manifold-point-count
                (collide-chain-segment-and-circle segment circle (xf 4.3f0 0.2f0 1f0 0f0) m))))
      (is (= 1 (local-manifold-point-count
                (collide-chain-segment-and-circle segment circle (xf -0.3f0 0.2f0 1f0 0f0) m))))
      ;; a box corner just past either end gets the diagonal vertex normal
      (collide-chain-segment-and-polygon segment box (xf 4.26f0 0.26f0 1f0 0f0) cache m)
      (is (> (local-manifold-point-count m) 0))
      (is (> (local-manifold-normal.x m) 0.5f0))
      (setf (simplex-cache-count cache) 0)
      (collide-chain-segment-and-polygon segment box (xf -0.26f0 0.26f0 1f0 0f0) cache m)
      (is (> (local-manifold-point-count m) 0))
      (is (< (local-manifold-normal.x m) -0.5f0)))))

;;; -------------------------------------------------------------- allocation

(deftest manifold-no-allocation
  (with-ieee-arithmetic ()
    (let ((box (make-box 0.5f0 0.5f0 (make-polygon)))
          (hexagon (make-polygon))
          (circle (make-circle :radius 0.25f0))
          (capsule (make-capsule :center1.x -0.5f0 :center2.x 0.5f0 :radius 0.1f0))
          (segment (make-segment :point1.x -1f0 :point2.x 1f0))
          (chain (make-chain-segment :ghost1.x 2f0 :point1.x 1f0 :point2.x -1f0 :ghost2.x -2f0))
          (cache (make-simplex-cache))
          (m (make-local-manifold)))
      (spec-polygon '(6 0.1 0.0 0.0 (0.5 0.0 0.25 0.433 -0.25 0.433 -0.5 0.0 -0.25 -0.433 0.25 -0.433)
                      (0.866 0.5 0.0 1.0 -0.866 0.5 -0.866 -0.5 0.0 -1.0 0.866 -0.5))
                    hexagon)
      (flet ((consed (thunk)
               (funcall thunk)
               (let ((before (sb-ext:get-bytes-consed)))
                 (funcall thunk)
                 (- (sb-ext:get-bytes-consed) before))))
        (is (= 0 (consed (lambda ()
                           (dotimes (i 100)
                             (collide-circles circle circle (xf 0.4f0 0.1f0 1f0 0f0) m)
                             (collide-capsule-and-circle capsule circle (xf 0.4f0 0.1f0 1f0 0f0) m)
                             (collide-segment-and-circle segment circle (xf 0.4f0 0.1f0 1f0 0f0) m)
                             (collide-polygon-and-circle box circle (xf 0.6f0 0.55f0 1f0 0f0) m)
                             (collide-capsules capsule capsule (xf 0.3f0 0.15f0 1f0 0f0) m)
                             (collide-segment-and-capsule segment capsule (xf 0.3f0 0.15f0 0.8f0 0.6f0) m)
                             (collide-polygon-and-capsule box capsule (xf 0.0f0 0.55f0 1f0 0f0) m)
                             (collide-polygons box box (xf 0.9f0 0.2f0 1f0 0f0) m)
                             (collide-polygons box box (xf 1.01f0 1.01f0 1f0 0f0) m)
                             (collide-polygons hexagon box (xf 0.9f0 0.2f0 0.8f0 0.6f0) m)
                             (collide-segment-and-polygon segment hexagon (xf 0.3f0 0.5f0 1f0 0f0) m)
                             (collide-chain-segment-and-circle chain circle (xf 0.3f0 0.2f0 1f0 0f0) m)
                             (collide-chain-segment-and-capsule chain capsule (xf 0.3f0 0.15f0 1f0 0f0)
                                                                cache m)
                             (collide-chain-segment-and-polygon chain hexagon (xf 0.3f0 0.5f0 1f0 0f0)
                                                                cache m)
                             (collide-chain-segment-and-polygon chain box (xf 1.26f0 0.26f0 1f0 0f0)
                                                                cache m)))))))
      ;; and the calls above did collide
      (is (= 2 (local-manifold-point-count
                (collide-polygons box box (xf 0.9f0 0.2f0 1f0 0f0) m)))))))
