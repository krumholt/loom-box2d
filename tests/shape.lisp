;;;; tests for src/shape.lisp
;;;;
;;;; shape-math        the float math on shapes built by hand (no world)
;;;; shape-world-math  the cores of the world-level float functions (wind,
;;;;                   buoyancy, closest point, ray cast, point test), fed with
;;;;                   body data read from a real box2d world
;;;; shape-world       bookkeeping through the public API

(in-package #:loom-box2d/test)

;;; ---------------------------------------------------------------- helpers

(defun shape-golden-value (x)
  "A golden form with numbers (including nan / +inf / -inf) and booleans."
  (cond ((consp x) (mapcar #'shape-golden-value x))
        ((member x '(t nil)) x)
        ((keywordp x) x)
        (t (golden-number x))))

(defun shape-from-list (list &optional (shape (make-shape)))
  "LIST is (type density local-centroid.x local-centroid.y geometry...), as
printed by tests/golden/shape-math.c."
  (destructuring-bind (type density lcx lcy &rest g) (shape-golden-value list)
    (let ((geometry
            (ecase type
              (#.+circle-shape+
               (destructuring-bind (cx cy r) g
                 (let ((c (make-circle)))
                   (setf (circle-center c) (v2 cx cy) (circle-radius c) r)
                   c)))
              (#.+capsule-shape+
               (destructuring-bind (x1 y1 x2 y2 r) g
                 (let ((c (make-capsule)))
                   (setf (capsule-center1 c) (v2 x1 y1) (capsule-center2 c) (v2 x2 y2)
                         (capsule-radius c) r)
                   c)))
              (#.+polygon-shape+ (polygon-from-list g))
              (#.+segment-shape+
               (destructuring-bind (x1 y1 x2 y2) g
                 (let ((s (make-segment)))
                   (setf (segment-point1 s) (v2 x1 y1) (segment-point2 s) (v2 x2 y2))
                   s)))
              (#.+chain-segment-shape+
               (destructuring-bind (g1x g1y x1 y1 x2 y2 g2x g2y chain-id) g
                 (let ((s (make-chain-segment)))
                   (setf (chain-segment-ghost1 s) (v2 g1x g1y)
                         (chain-segment-point1 s) (v2 x1 y1)
                         (chain-segment-point2 s) (v2 x2 y2)
                         (chain-segment-ghost2 s) (v2 g2x g2y)
                         (chain-segment-chain-id s) chain-id)
                   s))))))
      (set-shape-geometry shape type geometry)
      (setf (shape-density shape) density
            (shape-local-centroid shape) (v2 lcx lcy))
      shape)))

(defun proxy-from-list (count radius points &optional (proxy (make-shape-proxy)))
  (setf (shape-proxy-count proxy) count
        (shape-proxy-radius proxy) radius)
  (replace (shape-proxy-points proxy) (float-array points))
  proxy)

;;; ------------------------------------------------------------- shape-math

(deftest shape-math-golden
  (with-ieee-arithmetic ()
    (let ((seen (make-hash-table))
          (shape (make-shape))
          (proxy (make-shape-proxy))
          (ray (make-ray-cast-input))
          (cast-input (make-shape-cast-input))
          (mover (make-capsule))
          (forms (read-golden "shape-math")))
      (is (> (length forms) 1000))
      (dolist (form forms)
        (setf (gethash (first form) seen) t)
        (let ((s (shape-from-list (second form) shape))
              (args (shape-golden-value (cddr form))))
          (ecase (first form)
            (:props
             (destructuring-bind (cx cy margin perimeter mass mx my inertia) args
               (is= (values cx cy) (get-shape-centroid s))
               (is= margin (loom-box2d/internal::compute-shape-margin s))
               (is= perimeter (get-shape-perimeter s))
               (is= (values mass mx my inertia) (compute-shape-mass s))))
            (:extent
             (destructuring-bind (lx ly min-extent max-extent) args
               (is= (values min-extent max-extent) (compute-shape-extent s (v2 lx ly)))))
            (:projected
             (destructuring-bind (lx ly value) args
               (is= value (get-shape-projected-perimeter s (v2 lx ly)))))
            (:aabb
             (destructuring-bind (px py c sn extra lx ly ux uy flx fly fux fuy) args
               (is= (values lx ly ux uy) (compute-shape-aabb s (xf px py c sn)))
               (is= (values flx fly fux fuy) (compute-fat-shape-aabb s (xf px py c sn) extra))))
            (:proxy
             (destructuring-bind (count radius &rest points) args
               (fill (shape-proxy-points proxy) 9f0)
               (make-shape-distance-proxy s proxy)
               (is= count (shape-proxy-count proxy))
               (is= radius (shape-proxy-radius proxy))
               (is-list= points (coerce (subseq (shape-proxy-points proxy) 0 (* 2 count)) 'list))))
            (:ray
             (destructuring-bind (ox oy tx ty max-fraction px py c sn expected) args
               (setf (ray-cast-input-origin ray) (v2 ox oy)
                     (ray-cast-input-translation ray) (v2 tx ty)
                     (ray-cast-input-max-fraction ray) max-fraction)
               (is-list= expected
                         (cast-output-list (ray-cast-shape ray s (xf px py c sn) (scratch-output))))))
            (:shape-cast
             (destructuring-bind (count radius &rest rest) args
               (destructuring-bind (tx ty max-fraction can-encroach px py c sn expected)
                   (subseq rest 16)
                 (proxy-from-list count radius (subseq rest 0 16) (shape-cast-input-proxy cast-input))
                 (setf (shape-cast-input-translation cast-input) (v2 tx ty)
                       (shape-cast-input-max-fraction cast-input) max-fraction
                       (shape-cast-input-can-encroach cast-input) can-encroach)
                 (is-list= expected
                           (cast-output-list
                            (shape-cast-shape cast-input s (xf px py c sn) (scratch-output)))))))
            (:mover
             (destructuring-bind (x1 y1 x2 y2 r px py c sn nx ny offset ptx pty hit) args
               (setf (capsule-center1 mover) (v2 x1 y1) (capsule-center2 mover) (v2 x2 y2)
                     (capsule-radius mover) r)
               (is= (values nx ny offset ptx pty hit)
                    (collide-mover* mover s (xf px py c sn)))))
            (:submerged
             (destructuring-bind (nx ny offset mass mx my inertia) args
               (is= (values mass mx my inertia)
                    (ecase (shape-type s)
                      (#.+circle-shape+
                       (loom-box2d/internal::compute-submerged-circle (shape-circle s) (plane nx ny offset)))
                      (#.+capsule-shape+
                       (loom-box2d/internal::compute-submerged-capsule (shape-capsule s) (plane nx ny offset)))
                      (#.+polygon-shape+
                       (loom-box2d/internal::compute-submerged-rounded-polygon (shape-polygon s)
                                                              (plane nx ny offset)))))))
            (:fix-ghost
             (destructuring-bind (g1x g1y g2x g2y) args
               (let ((cs (copy-chain-segment-into (make-chain-segment) (shape-chain-segment s))))
                 (loom-box2d/internal::fix-ghost-vertices cs)
                 (is= (values g1x g1y g2x g2y)
                      (multiple-value-call #'values
                        (chain-segment-ghost1 cs) (chain-segment-ghost2 cs)))))))))
      (dolist (key '(:props :extent :projected :aabb :proxy :ray :shape-cast :mover
                     :submerged :fix-ghost))
        (is (gethash key seen))))))

(deftest shape-math-no-allocation
  ;; b2ComputeFatShapeAABB runs per step (finalize bodies, continuous): no consing.
  (let ((shapes (mapcar #'shape-from-list
                        '((0 1.0 0.0 0.0 0.5 0.25 1.0)
                          (1 1.0 0.0 0.0 -1.0 0.0 1.0 0.0 0.5)
                          (2 1.0 0.0 0.0 -1.0 0.0 1.0 2.0)
                          (4 1.0 0.0 0.0 -2.0 0.0 -1.0 0.0 1.0 0.0 2.0 0.0 -1))))
        (poly (make-shape)))
    (set-shape-geometry poly +polygon-shape+ (make-box 1f0 2f0 (make-polygon)))
    (push poly shapes)
    (with-ieee-arithmetic ()
      (dolist (s shapes)
        (compute-fat-shape-aabb s (xf 1d7 -2d6 0.6f0 0.8f0) 0.02f0)
        (is-non-consing (:name compute-fat-shape-aabb)
          (compute-fat-shape-aabb s (xf 1d7 -2d6 0.6f0 0.8f0) 0.02f0))))))

(deftest shape-validity-predicates
  (let ((c (make-circle)) (p (make-polygon)) (m (default-surface-material))
        (nan (f32-from-bits #x7fc00000)))
    (setf (circle-radius c) 1f0)
    (is (loom-box2d/internal::valid-circle-p c))
    (setf (circle-radius c) -1f0)
    (is (not (loom-box2d/internal::valid-circle-p c)))
    (setf (circle-radius c) nan)
    (is (not (loom-box2d/internal::valid-circle-p c)))
    (is (not (loom-box2d/internal::valid-polygon-p p)))          ; count 0
    (make-box 1f0 1f0 p)
    (is (loom-box2d/internal::valid-polygon-p p))
    (setf (polygon-radius p) -0.5f0)
    (is (not (loom-box2d/internal::valid-polygon-p p)))
    (is (loom-box2d/internal::valid-material-p m))
    (setf (surface-material-tangent-speed m) nan)
    (is (not (loom-box2d/internal::valid-material-p m)))))

;;; ------------------------------------------------------- shape-world-math

(deftest shape-world-math-golden
  ;; The world-free cores of b2Shape_ApplyWind / ApplyBuoyancy / GetClosestPoint /
  ;; CastRay / TestPoint against the C API run on a real world. The C side zeroes
  ;; the body force before each call, so the applied force is 0 + f.
  (with-ieee-arithmetic ()
    (let ((seen (make-hash-table))
          (shape (make-shape))
          (output (make-world-cast-output)))
      (dolist (form (read-golden "shape-world-math"))
        (setf (gethash (first form) seen) t)
        (let* ((s (shape-from-list (second form) shape))
               (type (shape-type s))
               (args (shape-golden-value (cddr form))))
          (ecase (first form)
            (:wind
             (destructuring-bind (qc qs lcx lcy vx vy w inv-mass inv-inertia inv-dt
                                  wx wy drag lift fx fy torque) args
               (if (or (= type +segment-shape+) (= inv-dt 0f0))
                   (is= (values 0f0 0f0 0f0) (values fx fy torque))
                   (multiple-value-bind (gx gy gt)
                       (loom-box2d/internal::shape-wind-force s (rot qc qs) (v2 lcx lcy) (v2 vx vy) w inv-mass
                                         inv-inertia inv-dt (v2 wx wy) drag lift)
                     (is= (values fx fy torque) (values (+ 0f0 gx) (+ 0f0 gy) (+ 0f0 gt)))))))
            (:buoyancy
             (destructuring-bind (px py qc qs lcx lcy vx vy w inv-mass inv-inertia inv-dt
                                  gx gy nx ny wpx wpy density wvx wvy linear-drag angular-drag
                                  fx fy torque) args
               (if (or (= type +segment-shape+) (= inv-dt 0f0))
                   (is= (values 0f0 0f0 0f0) (values fx fy torque))
                   (multiple-value-bind (mass cx cy inertia)
                       (loom-box2d/internal::shape-submerged-mass s (xf px py qc qs) (v2 nx ny) (v2 wpx wpy))
                     (if (<= mass 0f0)
                         (is= (values 0f0 0f0 0f0) (values fx fy torque))
                         (multiple-value-bind (bx by bt)
                             (loom-box2d/internal::buoyancy-force mass (v2 cx cy) inertia (rot qc qs) (v2 lcx lcy)
                                             (v2 vx vy) w inv-mass inv-inertia inv-dt (v2 gx gy)
                                             density (v2 wvx wvy) linear-drag angular-drag)
                           (is= (values fx fy torque)
                                (values (+ 0f0 bx) (+ 0f0 by) (+ 0f0 bt)))))))))
            (:closest
             (destructuring-bind (px py c sn tx ty rx ry) args
               (is= (values rx ry) (loom-box2d/internal::shape-closest-point s (xf px py c sn) (v2 tx ty)))))
            (:cast-ray
             (destructuring-bind (px py c sn ox oy tx ty nx ny ptx pty fraction iterations hit) args
               (loom-box2d/internal::shape-cast-ray-at s (xf px py c sn) (v2 ox oy) (v2 tx ty) output)
               (is= (values nx ny ptx pty fraction iterations hit)
                    (multiple-value-call #'values
                      (world-cast-output-normal output) (world-cast-output-point output)
                      (world-cast-output-fraction output) (world-cast-output-iterations output)
                      (world-cast-output-hit output)))))
            (:test-point
             (destructuring-bind (px py c sn x y inside) args
               (is= inside (loom-box2d/internal::shape-test-point-at s (xf px py c sn) (v2 x y))))))))
      (dolist (key '(:wind :buoyancy :closest :cast-ray :test-point))
        (is (gethash key seen))))))

;;; ------------------------------------------------------------ shape-world

(defmacro %api (name &rest args)
  "Call NAME, a function of another file, without a compile-time reference."
  `(funcall (find-symbol ,(symbol-name name) '#:loom-box2d/internal) ,@args))

(defun %id-list (index1 world0 generation) (list index1 world0 generation))
(defun %shape-id-list (id)
  (%id-list (shape-id-index1 id) (shape-id-world0 id) (shape-id-generation id)))
(defun %chain-id-list (id)
  (%id-list (chain-id-index1 id) (chain-id-world0 id) (chain-id-generation id)))

(defun %material-list (m)
  (list (surface-material-friction m) (surface-material-restitution m)
        (surface-material-rolling-resistance m) (surface-material-tangent-speed m)
        (%s64 (surface-material-user-material-id m)) (surface-material-custom-color m)))

(defun %s64 (u)
  "The uint64 U as shape-world.c prints it: cast to long long."
  (if (logbitp 63 u) (- u (expt 2 64)) u))

(defun %filter-list (f)
  (list (%s64 (filter-category-bits f)) (%s64 (filter-mask-bits f)) (filter-group-index f)))

(defun %short-polygon-list (p)
  "count radius centroid, then COUNT vertices and COUNT normals (shape-world.c)."
  (let* ((n (polygon-count p)) (l (polygon-list p))
         (normals (+ 4 (length (polygon-vertices p)))))
    (append (subseq l 0 4) (subseq l 4 (+ 4 (* 2 n)))
            (subseq l normals (+ normals (* 2 n))))))

(defun %chain-segment-list (cs)
  (multiple-value-call #'list
    (chain-segment-ghost1 cs) (chain-segment-point1 cs) (chain-segment-point2 cs)
    (chain-segment-ghost2 cs) (chain-segment-chain-id cs)))

(defun %geometry-list (s)
  (ecase (shape-type s)
    (#.+circle-shape+ (let ((c (shape-circle s)))
                        (multiple-value-call #'list (circle-center c) (circle-radius c))))
    (#.+capsule-shape+ (let ((c (shape-capsule s)))
                         (multiple-value-call #'list (capsule-center1 c) (capsule-center2 c)
                           (capsule-radius c))))
    (#.+polygon-shape+ (%short-polygon-list (shape-polygon s)))
    (#.+segment-shape+ (let ((g (shape-segment s)))
                         (multiple-value-call #'list (segment-point1 g) (segment-point2 g))))
    (#.+chain-segment-shape+ (%chain-segment-list (shape-chain-segment s)))))

(defun %pool-list (tag pool)
  (let ((free (id-pool-free-array pool)))
    (list* tag (id-pool-next-index pool)
           (loop for i below (int-array-count free) collect (int-array-ref free i)))))

(defun %shape-world-dump (world tag)
  (let* ((shapes (world-shapes world))
         (n (shape-array-count shapes)))
    (list :dump tag
          (list* :shapes n
                 (loop for i below n
                       for s = (shape-array-ref shapes i)
                       collect (if (= (shape-id s) -1)
                                   (list -1)
                                   (append
                                    (list (shape-id s) (shape-generation s) (shape-body-id s)
                                          (shape-prev-shape-id s) (shape-next-shape-id s)
                                          (shape-sensor-index s) (shape-type s) (shape-density s)
                                          (shape-aabb-margin s))
                                    (multiple-value-list (shape-aabb s))
                                    (multiple-value-list (shape-local-centroid s))
                                    (list (shape-proxy-key s))
                                    (%filter-list (shape-filter s))
                                    (%material-list (shape-material s))
                                    (list (shape-enable-sensor-events s)
                                          (shape-enable-contact-events s)
                                          (shape-enable-custom-filtering s)
                                          (shape-enable-hit-events s)
                                          (shape-enable-pre-solve-events s))
                                    (%geometry-list s)))))
          (list* :fat (aabb-array-count (world-fat-aabbs world))
                 (loop for i below (aabb-array-count (world-fat-aabbs world))
                       unless (= (shape-id (shape-array-ref shapes i)) -1)
                         append (multiple-value-list
                                 (aabb-array-ref (world-fat-aabbs world) i))))
          (%pool-list :shape-pool (world-shape-id-pool world))
          (%pool-list :chain-pool (world-chain-id-pool world))
          (let ((chains (world-chain-shapes world)))
            (list* :chains (chain-shape-array-count chains)
                   (loop for i below (chain-shape-array-count chains)
                         for c = (chain-shape-array-ref chains i)
                         collect (if (= (chain-shape-id c) -1)
                                     (list -1)
                                     (list* (chain-shape-id c) (chain-shape-generation c)
                                            (chain-shape-body-id c) (chain-shape-next-chain-id c)
                                            (chain-shape-segment-count c)
                                            (coerce (subseq (chain-shape-shape-indices c) 0
                                                            (chain-shape-segment-count c))
                                                    'list))))))
          (let ((bodies (world-bodies world)))
            (cons :bodies
                  (loop for i below (body-array-count bodies)
                        for b = (body-array-ref bodies i)
                        unless (= (body-id b) -1)
                          collect (let ((sim (%api get-body-sim world b)))
                                    (multiple-value-call #'list
                                      (body-id b) (body-head-shape-id b) (body-shape-count b)
                                      (body-head-chain-id b) (body-mass b) (body-inertia b)
                                      (body-sim-local-center sim) (body-sim-center sim))))))
          (let ((sensors (world-sensors world)))
            (list* :sensors (sensor-array-count sensors)
                   (loop for i below (sensor-array-count sensors)
                         collect (sensor-shape-id (sensor-array-ref sensors i))))))))

(defun %shape-world-getters (tag id)
  (let ((type (shape-get-type id))
        (body-id (shape-get-body id))
        (chain-id (shape-get-parent-chain id)))
    (append
     (list :get tag (%shape-id-list id) type
           (%id-list (body-id-index1 body-id) (body-id-world0 body-id) (body-id-generation body-id))
           (world-id-index1 (shape-get-world id))
           (shape-is-sensor id) (shape-get-density id) (shape-get-friction id)
           (shape-get-restitution id) (shape-get-user-material id))
     (multiple-value-list (shape-get-surface-material id))
     (multiple-value-bind (category mask group) (shape-get-filter id)
       (list (%s64 category) (%s64 mask) group))
     (list (shape-are-sensor-events-enabled id) (shape-are-contact-events-enabled id)
           (shape-are-pre-solve-events-enabled id) (shape-are-hit-events-enabled id)
           (%chain-id-list chain-id))
     (multiple-value-list (shape-get-bounds id))
     (multiple-value-list (shape-compute-mass-data id))
     (list (shape-get-contact-capacity id)
           (if (shape-is-sensor id) (shape-get-sensor-capacity id) -1))
     (ecase type
       (#.+circle-shape+ (multiple-value-list (shape-get-circle id)))
       (#.+capsule-shape+ (multiple-value-list (shape-get-capsule id)))
       (#.+segment-shape+ (multiple-value-list (shape-get-segment id)))
       (#.+polygon-shape+ (%short-polygon-list (shape-get-polygon id)))
       (#.+chain-segment-shape+ (%chain-segment-list (shape-get-chain-segment id)))))))

(defun %shape-world-contacts (tag id)
  (let* ((data (coerce (loop repeat 16 collect (make-contact-data)) 'simple-vector))
         (n (shape-get-contact-data id data 16)))
    (list* :contacts tag (%shape-id-list id) n
           (loop for i below n
                 for d = (svref data i)
                 collect (multiple-value-call #'list
                           (%shape-id-list (contact-data-shape-id-a d))
                           (%shape-id-list (contact-data-shape-id-b d))
                           (manifold-point-count (contact-data-manifold d))
                           (manifold-normal (contact-data-manifold d)))))))

(defun %shape-world-sensor-data (tag id)
  (let* ((ids (make-array 16 :initial-element 0))
         (n (shape-get-sensor-data id ids 16)))
    (list* :sensor-data tag (%shape-id-list id) n
           (loop for i below n collect (%shape-id-list (aref ids i))))))

(defun %material (friction &key (restitution 0f0) (rolling 0f0) (tangent 0f0) (user 0) (color 0))
  (let ((m (default-surface-material)))
    (setf (surface-material-friction m) friction
          (surface-material-restitution m) restitution
          (surface-material-rolling-resistance m) rolling
          (surface-material-tangent-speed m) tangent
          (surface-material-user-material-id m) user
          (surface-material-custom-color m) color)
    m))

(defun %circle (cx cy r)
  (let ((c (make-circle))) (setf (circle-center c) (v2 cx cy) (circle-radius c) r) c))
(defun %capsule (x1 y1 x2 y2 r)
  (let ((c (make-capsule)))
    (setf (capsule-center1 c) (v2 x1 y1) (capsule-center2 c) (v2 x2 y2) (capsule-radius c) r)
    c))
(defun %segment (x1 y1 x2 y2)
  (let ((s (make-segment))) (setf (segment-point1 s) (v2 x1 y1) (segment-point2 s) (v2 x2 y2)) s))

(defun %shape-world-run ()
  "Replay tests/golden/shape-world.c; returns the list of forms it prints."
  (let* ((out '())
         (world-id (%api create-world (default-world-def)))
         (world (%api get-world-from-id world-id)))
    (flet ((emit (form) (push form out))
           (body (type px py &optional (angle 0f0))
             (let ((bd (default-body-def)))
               (setf (body-def-type bd) type
                     (body-def-position bd) (v2 px py))
               (unless (= angle 0f0) (setf (body-def-rotation bd) (make-rot angle)))
               (%api create-body world-id bd))))
      (let* ((body-a (body +dynamic-body+ 1d0 2d0 0.3f0))
             (body-b (body +static-body+ 1d7 -3d6))
             (body-c (body +kinematic-body+ -5d0 0d0))
             (body-d (body +dynamic-body+ (+ 1d7 5d0) (+ -3d6 0.45d0)))
             (sd (default-shape-def))
             s0 s1 s2 s3 s4 s5 s6 s7 open-chain loop-chain cd)
        (setf (shape-def-density sd) 2f0
              (shape-def-material sd) (%material 0.3f0 :restitution 0.4f0 :rolling 0.05f0
                                                       :tangent 1f0 :user 7 :color #xff00ff)
              (filter-category-bits (shape-def-filter sd)) 2
              (filter-mask-bits (shape-def-filter sd)) #xffff
              (filter-group-index (shape-def-filter sd)) -1
              (shape-def-enable-hit-events sd) t)
        (setf s0 (create-circle-shape body-a sd (%circle 0.5f0 0.25f0 0.5f0)))
        (setf sd (default-shape-def)
              (shape-def-is-sensor sd) t (shape-def-enable-sensor-events sd) t)
        (setf s1 (create-capsule-shape body-a sd (%capsule -1f0 0f0 1f0 0.5f0 0.25f0)))
        (setf sd (default-shape-def)
              (shape-def-density sd) 0f0 (shape-def-enable-pre-solve-events sd) t)
        (setf s2 (create-polygon-shape body-a sd (make-box 0.5f0 0.75f0 (make-polygon))))
        (setf sd (default-shape-def)
              (shape-def-density sd) 3f0 (shape-def-update-body-mass sd) nil)
        (setf s3 (create-polygon-shape body-a sd (make-offset-rounded-box
                                                   0.4f0 0.3f0 (v2 1f0 -1f0) (make-rot 0.7f0)
                                                   0.1f0 (make-polygon))))
        (setf sd (default-shape-def)
              (shape-def-enable-contact-events sd) nil (shape-def-enable-sensor-events sd) t)
        (setf s4 (create-segment-shape body-b sd (%segment -3f0 -0.5f0 3f0 0.5f0)))
        (setf sd (default-shape-def)
              (shape-def-invoke-contact-creation sd) t (shape-def-enable-custom-filtering sd) t)
        (setf s5 (create-circle-shape body-c sd (%circle 0f0 0f0 0.75f0)))
        (setf sd (default-shape-def)
              (shape-def-invoke-contact-creation sd) t (shape-def-enable-sensor-events sd) t)
        (setf s6 (create-polygon-shape body-d sd (make-box 0.5f0 0.5f0 (make-polygon))))
        (setf sd (default-shape-def)
              (shape-def-is-sensor sd) t (shape-def-enable-sensor-events sd) t)
        (setf s7 (create-circle-shape body-b sd (%circle 5f0 0.5f0 1f0)))
        (let ((materials (coerce (loop for i below 5
                                       collect (%material (* 0.1f0 (float (1+ i) 1f0)) :user (1+ i)))
                                 'simple-vector)))
          (setf cd (default-chain-def))
          (setf (chain-def-points cd) (float-array '(0f0 0f0 2f0 1f0 4f0 1f0 6f0 0f0 8f0 0f0 10f0 1f0) 0)
                (chain-def-point-count cd) 6
                (chain-def-ghost1 cd) (v2 -2f0 -1f0)
                (chain-def-ghost2 cd) (v2 12f0 2f0)
                (chain-def-materials cd) materials
                (chain-def-material-count cd) 5
                (filter-category-bits (chain-def-filter cd)) 4)
          (setf open-chain (create-chain body-b cd))
          (setf cd (default-chain-def))
          (setf (chain-def-points cd) (float-array '(-2f0 -3f0 2f0 -3f0 2f0 -1f0 -2f0 -1f0) 0)
                (chain-def-point-count cd) 4
                (chain-def-is-loop cd) t
                (chain-def-materials cd) (subseq materials 2)
                (chain-def-material-count cd) 1
                (chain-def-enable-sensor-events cd) t)
          (setf loop-chain (create-chain body-b cd)))
        (emit (%shape-world-dump world :created))
        (let ((all (list s0 s1 s2 s3 s4 s5 s6 s7)))
          (dolist (id all) (emit (%shape-world-getters :created id)))
          (let* ((segs (make-array 8 :initial-element 0))
                 (n (chain-get-segments open-chain segs 8)))
            (emit (list* :chain :open (world-id-index1 (chain-get-world open-chain))
                         (chain-get-segment-count open-chain) n
                         (loop for i below n
                               append (cons (%shape-id-list (aref segs i))
                                            (multiple-value-list
                                             (chain-get-surface-material open-chain i))))))
            (emit (%shape-world-getters :segment (aref segs 0)))
            (emit (%shape-world-getters :segment (aref segs 4)))
            (setf n (chain-get-segments loop-chain segs 2))
            (emit (list* :chain :loop (chain-get-segment-count loop-chain) n
                         (loop for i below n collect (%shape-id-list (aref segs i)))))
            (emit (%shape-world-getters :loop-segment (aref segs 1))))
          ;; s3 has no updateBodyMass; box2d asserts a clean mass in the step
          (%api body-update-mass-from-shapes body-a)
          (%api world-step world-id (/ 1f0 60f0) 4)
          (emit (%shape-world-dump world :stepped))
          (emit (%shape-world-contacts :stepped s6))
          (emit (%shape-world-contacts :stepped s0))
          (emit (%shape-world-sensor-data :stepped s7))
          (emit (%shape-world-sensor-data :stepped s1))
          (emit (%shape-world-getters :stepped s6))
          ;; setters
          (shape-set-density s0 5f0 t)
          (shape-set-density s2 1.5f0 nil)
          (shape-set-density s3 3f0 t)
          (shape-set-friction s6 0.9f0)
          (shape-set-restitution s6 0.2f0)
          (shape-set-user-material s4 42)
          (let ((m (%material 0.75f0 :restitution 0.125f0 :rolling 0.5f0 :tangent -2f0
                                     :user 99 :color #x123456)))
            (shape-set-surface-material s5 m)
            (chain-set-surface-material open-chain m 2)
            (setf (surface-material-user-material-id m) 98)
            (chain-set-all-surface-materials loop-chain m))
          (let ((f (default-filter)))
            (setf (filter-category-bits f) 8 (filter-mask-bits f) #xff (filter-group-index f) 3)
            (shape-set-filter s6 f)
            (multiple-value-bind (cat mask group) (shape-get-filter s0)
              (setf (filter-category-bits f) cat (filter-mask-bits f) mask
                    (filter-group-index f) group))
            (shape-set-filter s0 f))
          (shape-set-sensor-events-enabled s0 t)
          (shape-set-contact-events-enabled s2 nil)
          (shape-set-pre-solve-events-enabled s6 t)
          (shape-set-hit-events-enabled s6 t)
          (emit (%shape-world-dump world :set-properties))
          (dolist (id all) (emit (%shape-world-getters :set-properties id)))
          (shape-set-circle s0 (%circle -0.25f0 0.5f0 0.3f0))
          (shape-set-capsule s2 (%capsule 0f0 -1f0 0f0 1f0 0.5f0))
          (shape-set-segment s5 (%segment -1f0 0f0 1f0 0.25f0))
          (shape-set-polygon s3 (make-offset-box 0.6f0 0.2f0 (v2 0.1f0 0.2f0) (make-rot -0.4f0)
                                                 (make-polygon)))
          (let ((cs (make-chain-segment)))
            (setf (chain-segment-ghost1 cs) (v2 -4f0 -0.5f0)
                  (chain-segment-point1 cs) (v2 -3f0 -0.5f0)
                  (chain-segment-point2 cs) (v2 3f0 0.5f0)
                  (chain-segment-ghost2 cs) (v2 4f0 0.5f0)
                  (chain-segment-chain-id cs) -1)
            (shape-set-chain-segment s4 cs))
          (emit (%shape-world-dump world :set-geometry))
          (dolist (id all) (emit (%shape-world-getters :set-geometry id)))
          (%api world-step world-id (/ 1f0 60f0) 4)
          (emit (%shape-world-dump world :stepped2))
          (destroy-shape s1 t)
          (destroy-shape s0 nil)
          (destroy-chain loop-chain)
          (emit (%shape-world-dump world :destroyed1))
          (let* ((s8 (create-circle-shape body-a (default-shape-def) (%circle 0f0 0f0 0.2f0)))
                 (again (progn (emit (%shape-world-getters :recreated s8))
                               (create-chain body-c cd))))
            (emit (list :chain :again (%chain-id-list again)))
            (emit (%shape-world-dump world :recreated))
            (destroy-chain open-chain)
            (destroy-shape s6 t)
            (destroy-shape s7 t)
            (destroy-shape s3 t)
            (destroy-chain again)
            (emit (%shape-world-dump world :destroyed2))))))
    (%api destroy-world world-id)
    (nreverse out)))

(deftest shape-world-golden
  (with-ieee-arithmetic ()
    (let ((expected (mapcar #'shape-golden-value (read-golden "shape-world")))
          (got (%shape-world-run)))
      (is= (length expected) (length got))
      (loop for e in expected
            for g in got
            do (incf *checks*)
               (unless (tree-equal e g :test #'same)
                 (report-failure 'shape-world-golden "~a~%     expected ~s~%     got      ~s"
                                 (%tree-difference e g) e g))))))

(defun %tree-difference (e g &optional (path '()))
  "A description of the first leaf where trees E and G differ (SAME on leaves)."
  (cond ((and (consp e) (consp g))
         (loop for i from 0
               for ee = e then (cdr ee) for gg = g then (cdr gg)
               while (or (consp ee) (consp gg))
               do (when (or (atom ee) (atom gg))
                    (return (format nil "at ~s: lengths differ" (reverse path))))
                  (let ((d (%tree-difference (car ee) (car gg) (cons i path))))
                    (when d (return d)))))
        ((and (atom e) (atom g) (same e g)) nil)
        (t (format nil "first difference at ~s: expected ~s, got ~s" (reverse path) e g))))
