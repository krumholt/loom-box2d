;;;; tests for src/world-query.lisp (golden: tests/golden/world-query.c)
;;;;
;;;; world-query.c builds static scenes through the public API (printed in the
;;;; layout of scenes.c, so tests/scenes.lisp's CREATE-SCENE-BODY rebuilds them)
;;;; and runs batteries of queries with callbacks of several behaviours,
;;;; recording every callback invocation. This file replays each query on the
;;;; same world and compares the invocation sequence and the results bit for
;;;; bit. Explosions are compared through the body velocities they produce.

(in-package #:loom-box2d/test)

(defparameter *world-query-functions*
  '(create-world destroy-world create-body create-polygon-shape create-circle-shape
    create-capsule-shape create-segment-shape create-chain
    body-get-linear-velocity body-get-angular-velocity body-is-awake))

(defun wq-gold-tree (form)
  "FORM with the golden symbols +inf -inf nan replaced by floats (chain ghosts
print as +inf)."
  (cond ((consp form) (cons (wq-gold-tree (car form)) (wq-gold-tree (cdr form))))
        ((and (symbolp form) (member (symbol-name form) '("+INF" "-INF" "NAN") :test #'string=))
         (gold form))
        (t form)))

(defun wq-filter (form)
  (destructuring-bind (category mask) form
    (make-query-filter :category-bits category :mask-bits mask)))

(defun wq-proxy (points radius)
  (let ((proxy (make-shape-proxy)))
    (loop for (x y) in points for i from 0
          do (setf (v2-aref (shape-proxy-points proxy) i) (values x y)))
    (setf (shape-proxy-count proxy) (length points)
          (shape-proxy-radius proxy) radius)
    proxy))

(defun wq-capsule (form)
  (destructuring-bind (x1 y1 x2 y2 radius) form
    (let ((c (make-capsule)))
      (setf (capsule-center1 c) (values x1 y1)
            (capsule-center2 c) (values x2 y2)
            (capsule-radius c) radius)
      c)))

(defun wq-overlap-fcn (behaviour hits)
  "The overlap callback of world-query.c; pushes shape ids onto the cons HITS."
  (let ((calls 0))
    (lambda (shape-id)
      (push shape-id (car hits))
      (incf calls)
      (case behaviour
        (1 nil)
        (2 (< calls 3))
        (t t)))))

(defun wq-cast-fcn (behaviour hits)
  (let ((calls 0))
    (lambda (shape-id px py nx ny fraction)
      (incf calls)
      (let ((result (case behaviour
                      (0 1f0)
                      (1 fraction)
                      (2 0f0)
                      (3 (if (oddp (shape-id-index1 shape-id)) -1f0 fraction))
                      (4 (if (>= calls 3) 0f0 1f0))
                      (5 0.5f0)
                      (t 2f0))))
        (push (list shape-id px py nx ny fraction result) (car hits))
        result))))

(defun wq-plane-fcn (behaviour hits)
  (lambda (shape-id plane-result)
    (let ((result (/= behaviour 1)))
      (push (append (list shape-id)
                    (multiple-value-list (plane-result-plane plane-result))
                    (multiple-value-list (plane-result-point plane-result))
                    (list (plane-result-hit plane-result) result))
            (car hits))
      result)))

(defun wq-run-query (world-id form body-ids)
  "Run the query FORM; returns (expected got) in comparable layouts."
  (let ((hits (list nil)))
    (flet ((stats (fn) (multiple-value-list (funcall fn))))
      (ecase (first form)
        (:overlap-aabb
         (destructuring-bind ((ox oy) (lx ly ux uy) filter behaviour ids stats) (rest form)
           (let ((got (stats (lambda ()
                               (world-overlap-aabb world-id (values ox oy) (values lx ly ux uy)
                                                   (wq-filter filter) (wq-overlap-fcn behaviour hits))))))
             (list (list ids stats) (list (reverse (car hits)) got)))))
        (:overlap-shape
         (destructuring-bind ((ox oy) points radius filter behaviour ids stats) (rest form)
           (let ((got (stats (lambda ()
                               (world-overlap-shape world-id (values ox oy) (wq-proxy points radius)
                                                    (wq-filter filter) (wq-overlap-fcn behaviour hits))))))
             (list (list ids stats) (list (reverse (car hits)) got)))))
        (:cast-ray
         (destructuring-bind ((ox oy) (tx ty) filter behaviour calls stats) (rest form)
           (let ((got (stats (lambda ()
                               (world-cast-ray world-id (values ox oy) (values tx ty) (wq-filter filter)
                                               (wq-cast-fcn behaviour hits))))))
             (list (list calls stats) (list (reverse (car hits)) got)))))
        (:cast-ray-closest
         (destructuring-bind ((ox oy) (tx ty) filter expected) (rest form)
           (let ((r (world-cast-ray-closest world-id (values ox oy) (values tx ty) (wq-filter filter)
                                            (make-ray-result))))
             (list expected
                   (append (list (ray-result-shape-id r))
                           (multiple-value-list (ray-result-point r))
                           (multiple-value-list (ray-result-normal r))
                           (list (ray-result-fraction r) (ray-result-node-visits r)
                                 (ray-result-leaf-visits r) (ray-result-hit r)))))))
        (:cast-shape
         (destructuring-bind ((ox oy) points radius (tx ty) filter behaviour calls stats) (rest form)
           (let ((got (stats (lambda ()
                               (world-cast-shape world-id (values ox oy) (wq-proxy points radius)
                                                 (values tx ty) (wq-filter filter)
                                                 (wq-cast-fcn behaviour hits))))))
             (list (list calls stats) (list (reverse (car hits)) got)))))
        (:cast-mover
         (destructuring-bind ((ox oy) capsule (tx ty) filter fraction) (rest form)
           (list fraction
                 (world-cast-mover world-id (values ox oy) (wq-capsule capsule) (values tx ty)
                                   (wq-filter filter)))))
        (:collide-mover
         (destructuring-bind ((ox oy) capsule filter behaviour planes) (rest form)
           (world-collide-mover world-id (values ox oy) (wq-capsule capsule) (wq-filter filter)
                                (wq-plane-fcn behaviour hits))
           (list planes (reverse (car hits)))))
        (:explode
         (destructuring-bind ((mask px py radius falloff impulse) bodies) (rest form)
           (let ((def (default-explosion-def)))
             (setf (explosion-def-mask-bits def) mask
                   (explosion-def-position def) (values px py)
                   (explosion-def-radius def) radius
                   (explosion-def-falloff def) falloff
                   (explosion-def-impulse-per-length def) impulse)
             (world-explode world-id def)
             (list bodies
                   (loop for id across body-ids
                         collect (append (multiple-value-list (call 'body-get-linear-velocity id))
                                         (list (call 'body-get-angular-velocity id)
                                               (and (call 'body-is-awake id) t))))))))))))

(defun wq-run-golden ()
  (let ((forms (read-golden "world-query"))
        (world-id nil)
        (body-ids nil)
        (scene nil)
        (counts (make-hash-table))
        (failures 0))
    (with-fresh-worlds
      (dolist (form forms)
        (case (first form)
          (:scene
           (setf scene (second form))
           (let ((plist (cddr form)))
             (setf world-id (create-world (scene-world-def (getf plist :world-def)))
                   body-ids (map 'vector (lambda (body) (create-scene-body world-id (wq-gold-tree body)))
                                 (getf plist :bodies)))))
          (:end
           (destroy-world world-id)
           (setf world-id nil))
          (t
           (incf (gethash (first form) counts 0))
           (incf *checks*)
           (destructuring-bind (expected got)
               (with-ieee-arithmetic () (wq-run-query world-id form body-ids))
             (unless (gold-same expected got)
               (incf failures)
               (when (<= failures 5)
                 (report-failure (first form) "scene ~s, ~a #~d~%     query    ~s~%     expected ~s~%     got      ~s"
                                 scene (first form) (gethash (first form) counts)
                                 (subseq form 0 (min (length form) 5)) expected got))))))))
    counts))

(deftest world-query-golden
  (let ((missing (missing-functions *world-query-functions*)))
    (if missing
        (format t "~&SKIP world-query-golden: not yet defined: ~{~(~a~)~^ ~}~%" missing)
        (let ((counts (wq-run-golden)))
          (dolist (kind '(:overlap-aabb :overlap-shape :cast-ray :cast-ray-closest :cast-shape
                          :cast-mover :collide-mover :explode))
            (is (> (gethash kind counts 0) 10)))))))

;;; ------------------------------------------------------------ allocation

(deftest world-query-no-allocation
  (let ((missing (missing-functions *world-query-functions*)))
    (if missing
        (format t "~&SKIP world-query-no-allocation: not yet defined: ~{~(~a~)~^ ~}~%" missing)
        (let* ((forms (read-golden "world-query"))
               (scene (find :scene forms :key #'first)))
          (with-fresh-worlds
            (let* ((plist (cddr scene))
                   (world-id (create-world (scene-world-def (getf plist :world-def))))
                   (filter (default-query-filter))
                   (proxy (wq-proxy '((0f0 0f0) (1f0 0.5f0) (0f0 1f0)) 0.25f0))
                   (mover (wq-capsule '(0f0 -0.5f0 0f0 0.5f0 0.6f0)))
                   (result (make-ray-result))
                   (def (default-explosion-def))
                   (count 0)
                   (overlap (lambda (id) (declare (ignore id)) (incf count) t))
                   (cast (lambda (id px py nx ny fraction)
                           (declare (ignore id px py nx ny)) (incf count) fraction))
                   (plane (lambda (id p) (declare (ignore id p)) (incf count) t)))
              (dolist (body (getf plist :bodies))
                (create-scene-body world-id (wq-gold-tree body)))
              (setf (explosion-def-radius def) 3f0
                    (explosion-def-falloff def) 1f0
                    (explosion-def-impulse-per-length def) 1f0)
              (flet ((run-all ()
                       (with-ieee-arithmetic ()
                         (dotimes (i 5)
                           (world-overlap-aabb world-id (values 0d0 5d0) (values -10f0 -10f0 10f0 10f0)
                                               filter overlap)
                           (world-overlap-shape world-id (values 0d0 5d0) proxy filter overlap)
                           (world-cast-ray world-id (values -15d0 6d0) (values 30f0 1f0) filter cast)
                           (world-cast-ray-closest world-id (values -15d0 6d0) (values 30f0 1f0) filter result)
                           (world-cast-shape world-id (values -15d0 6d0) proxy (values 30f0 -2f0) filter cast)
                           (world-cast-mover world-id (values -15d0 6d0) mover (values 30f0 -2f0) filter)
                           (world-collide-mover world-id (values 0d0 1d0) mover filter plane)
                           (world-explode world-id def)))))
                (run-all)
                (let ((before (sb-ext:get-bytes-consed)))
                  (run-all)
                  (is= 0 (- (sb-ext:get-bytes-consed) before))))
              (is (> count 0))
              (destroy-world world-id)))))))

;;; ------------------------------------------------------------ box2d's own tests

(defun wq-origin-queries (bx by)
  "test_large_world.c RunOriginQueries: every origin taking query against a unit
box on a body at BX BY. Returns a plist."
  (let* ((world-id (create-world (default-world-def)))
         (body-def (default-body-def))
         (shape-def (default-shape-def))
         (filter (default-query-filter))
         (overlap-count 0) (cast-fraction 1f0) (cast-x 0d0) (plane-count 0))
    (setf (body-def-position body-def) (values bx by))
    (call 'create-polygon-shape (call 'create-body world-id body-def) shape-def
          (make-offset-box 0.5f0 0.5f0 (values 0f0 0f0) (values 1f0 0f0) (make-polygon)))
    (world-overlap-shape world-id (values bx by) (wq-proxy '((0f0 0f0)) 0.1f0) filter
                         (lambda (id) (declare (ignore id)) (incf overlap-count) t))
    (world-cast-shape world-id (values bx by) (wq-proxy '((-5f0 0f0)) 0.1f0) (values 10f0 0f0) filter
                      (lambda (id px py nx ny fraction)
                        (declare (ignore id py nx ny))
                        (setf cast-x px cast-fraction fraction)
                        fraction))
    (let ((mover-fraction (world-cast-mover world-id (values bx by) (wq-capsule '(-5f0 -0.2f0 -5f0 0.2f0 0.3f0))
                                            (values 10f0 0f0) filter)))
      (world-collide-mover world-id (values bx by) (wq-capsule '(-0.9f0 -0.2f0 -0.9f0 0.2f0 0.5f0)) filter
                           (lambda (id p) (declare (ignore id p)) (incf plane-count) t))
      (let ((closest (world-cast-ray-closest world-id (values (- bx 5d0) by) (values 10f0 0f0) filter
                                             (make-ray-result))))
        (destroy-world world-id)
        (list :overlap-count overlap-count :cast-fraction cast-fraction
              :cast-rel (coerce (- cast-x bx) 'single-float)
              :mover-fraction mover-fraction :plane-count plane-count
              :ray-rel (coerce (- (ray-result-point closest) bx) 'single-float))))))

(deftest world-query-box2d-tests
  (let ((missing (missing-functions *world-query-functions*)))
    (if missing
        (format t "~&SKIP world-query-box2d-tests: not yet defined: ~{~(~a~)~^ ~}~%" missing)
        (with-fresh-worlds
          ;; test_large_world.c LargeWorldRayCastTest and LargeWorldOriginQueryTest
          (dolist (base '((0d0 0d0) (1d7 0d0) (1d7 -3d6)))
            (let ((r (wq-origin-queries (first base) (second base))))
              (is (= 1 (getf r :overlap-count)))
              (is (< (getf r :cast-fraction) 1f0))
              (is (< (abs (+ (getf r :cast-rel) 0.5f0)) 1f-3))
              (is (< (getf r :mover-fraction) 1f0))
              (is (>= (getf r :plane-count) 1))
              (is (< (abs (+ (getf r :ray-rel) 0.5f0)) 1f-4))))
          ;; test_chain.c MoverOneSidedTest: a chain segment is one-sided for the
          ;; mover, a plain segment two-sided.
          (let* ((world-id (create-world (default-world-def)))
                 (body-id (call 'create-body world-id (default-body-def)))
                 (chain-segment (make-chain-segment)))
            ;; Right to left so the collision side faces up
            (setf (chain-segment-ghost1 chain-segment) (values 5f0 0f0)
                  (chain-segment-point1 chain-segment) (values 4f0 0f0)
                  (chain-segment-point2 chain-segment) (values 0f0 0f0)
                  (chain-segment-ghost2 chain-segment) (values -1f0 0f0)
                  (chain-segment-chain-id chain-segment) -1)
            (call 'create-chain-segment-shape body-id (default-shape-def) chain-segment)
            (flet ((collide-at (y)
                     (let ((count 0) (ny 0f0))
                       (world-collide-mover world-id (values 0d0 0d0)
                                            (wq-capsule (list 1.5f0 y 2.5f0 y 0.3f0))
                                            (default-query-filter)
                                            (lambda (id p) (declare (ignore id))
                                              (incf count)
                                              (setf ny (nth-value 1 (plane-result-plane p)))
                                              t))
                       (values count ny))))
              (multiple-value-bind (count ny) (collide-at 0.2f0)
                (is (= count 1))
                (is (> ny 0.99f0)))
              (is (= 0 (collide-at -0.2f0)))
              (let ((plain-def (default-body-def))
                    (segment (make-segment)))
                (setf (body-def-position plain-def) (values 0d0 10d0)
                      (segment-point1 segment) (values 4f0 0f0)
                      (segment-point2 segment) (values 0f0 0f0))
                (call 'create-segment-shape (call 'create-body world-id plain-def) (default-shape-def) segment)
                (multiple-value-bind (count ny) (collide-at 9.8f0)
                  (is (= count 1))
                  (is (< ny -0.99f0)))))
            (destroy-world world-id))))))
