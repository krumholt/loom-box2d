;;;; tests for src/constraint-graph.lisp
;;;;
;;;; Uses the miniature worlds of tests/solver-set.lisp (MINI-*).

(in-package #:loom-box2d/test)

(defun graph-capacity-record (static-bodies dynamic-bodies contacts)
  (let ((graph (make-constraint-graph)) (cap (make-capacity)))
    (setf (capacity-static-body-count cap) static-bodies
          (capacity-dynamic-body-count cap) dynamic-bodies
          (capacity-contact-count cap) contacts)
    (create-graph graph cap)
    (flet ((each (fn) (loop for k below +graph-color-count+ collect (funcall fn (graph-color graph k)))))
      (list :capacity (list static-bodies dynamic-bodies contacts)
            (each (lambda (c) (contact-sim-array-capacity (graph-color-contact-sims c))))
            (each (lambda (c) (bit-set-block-capacity (graph-color-body-set c))))
            (each (lambda (c) (bit-set-block-count (graph-color-body-set c))))))))

(defun graph-golden-dump (w)
  "The (:graph ...) and (:locals ...) records of constraint-graph.c."
  (values
   (list :graph
         (loop for k below +graph-color-count+
               for color = (graph-color (world-constraint-graph w) k)
               collect (list k
                             (loop with sims = (graph-color-contact-sims color)
                                   for i below (contact-sim-array-count sims)
                                   for s = (contact-sim-array-ref sims i)
                                   collect (list (contact-sim-contact-id s)
                                                 (contact-sim-encoded-body-sim-a s)
                                                 (contact-sim-encoded-body-sim-b s)
                                                 (contact-sim-inv-mass-a s) (contact-sim-inv-i-a s)
                                                 (contact-sim-inv-mass-b s) (contact-sim-inv-i-b s)))
                             (dump-joint-sims (graph-color-joint-sims color))
                             (bit-set-block-count (graph-color-body-set color))
                             (dump-bit-words (graph-color-body-set color)))))
   (list :locals
         (loop for i below (contact-array-count (world-contacts w))
               for c = (mini-contact w i)
               unless (= (contact-contact-id c) +null-index+)
                 collect (list i (contact-color-index c) (contact-local-index c)))
         (loop for i below (joint-array-count (world-joints w))
               for j = (mini-joint w i)
               unless (= (joint-joint-id j) +null-index+)
                 collect (list i (joint-color-index j) (joint-local-index j))))))

(deftest constraint-graph-golden
  (let ((w nil) (pending-graph nil) (dumps 0))
    (dolist (record (read-golden "constraint-graph"))
      (destructuring-bind (kind &rest args) record
        (ecase kind
          (:capacity (is= record (apply #'graph-capacity-record (first args))))
          (:hex (is= (first args) (loop for k below +graph-color-count+ collect (get-graph-color k))))
          (:bodies
           (setf w (mini-world :static-bodies 4 :dynamic-bodies 20 :contacts 64))
           (loop for type in (first args)
                 for i from 0
                 for set-id = (if (= type +static-body+) +static-set+ +awake-set+)
                 for set = (mini-set w set-id)
                 do (let ((body (body-array-emplace (world-bodies w)))
                          (sim (body-sim-array-emplace (solver-set-body-sims set))))
                      (setf (body-type body) type
                            (body-id body) i
                            (body-set-index body) set-id
                            (body-local-index body) (- (body-sim-array-count (solver-set-body-sims set)) 1))
                      (reset-body-sim sim)
                      (setf (body-sim-body-id sim) i)
                      (unless (= type +static-body+)
                        (setf (body-sim-inv-mass sim)
                              (if (= type +dynamic-body+) (/ 1f0 (float (+ i 1) 1f0)) 0f0)
                              (body-sim-inv-inertia sim)
                              (if (= type +dynamic-body+) (/ 0.5f0 (float (+ i 1) 1f0)) 0f0))))))
          (:add-contact
           (destructuring-bind (id a b color local) args
             (is= id (alloc-id (world-contact-id-pool w)))
             (when (= id (contact-array-count (world-contacts w)))
               (contact-array-emplace (world-contacts w)))
             (let ((c (mini-contact w id))
                   (sim (make-contact-sim)))
               (setf (contact-edge-body-id c 0) a
                     (contact-edge-body-id c 1) b
                     (contact-contact-id c) id
                     (contact-flags c) +contact-touching-flag+
                     (contact-set-index c) +awake-set+
                     (contact-island-id c) +null-index+
                     (contact-island-index c) +null-index+)
               (setf (contact-sim-contact-id sim) id
                     (manifold-point-count (contact-sim-manifold sim)) 1
                     (contact-sim-sim-flags sim) +sim-touching-flag+
                     (contact-sim-friction sim) (float id 1f0)
                     (contact-sim-encoded-body-sim-a sim) 12345
                     (contact-sim-encoded-body-sim-b sim) 12345
                     (contact-sim-inv-mass-a sim) 9f0 (contact-sim-inv-i-a sim) 9f0
                     (contact-sim-inv-mass-b sim) 9f0 (contact-sim-inv-i-b sim) 9f0)
               (add-contact-to-graph w sim c)
               (is= (list color local) (list (contact-color-index c) (contact-local-index c)))
               (is= id (contact-sim-contact-id
                        (contact-sim-array-ref (graph-color-contact-sims
                                                (graph-color (world-constraint-graph w) color))
                                               local))))))
          (:add-joint
           (destructuring-bind (id a b color local) args
             (is= id (alloc-id (world-joint-id-pool w)))
             (when (= id (joint-array-count (world-joints w)))
               (joint-array-emplace (world-joints w)))
             (let ((j (mini-joint w id)))
               (setf (joint-edge-body-id j 0) a
                     (joint-edge-body-id j 1) b
                     (joint-joint-id j) id
                     (joint-type j) :revolute
                     (joint-set-index j) +awake-set+
                     (joint-island-id j) +null-index+
                     (joint-island-index j) +null-index+)
               (let ((js (create-joint-in-graph w j)))
                 (is= :revolute (joint-sim-type js))
                 (setf (joint-sim-joint-id js) id
                       (joint-sim-body-id-a js) a
                       (joint-sim-body-id-b js) b))
               (is= (list color local) (list (joint-color-index j) (joint-local-index j))))))
          (:remove-contact
           (let* ((id (first args)) (c (mini-contact w id)))
             (remove-contact-from-graph w (contact-edge-body-id c 0) (contact-edge-body-id c 1)
                                        (contact-color-index c) (contact-local-index c))
             (setf (contact-contact-id c) +null-index+
                   (contact-color-index c) +null-index+
                   (contact-local-index c) +null-index+)
             (free-id (world-contact-id-pool w) id)))
          (:remove-joint
           (let* ((id (first args)) (j (mini-joint w id)))
             (remove-joint-from-graph w (joint-edge-body-id j 0) (joint-edge-body-id j 1)
                                      (joint-color-index j) (joint-local-index j))
             (setf (joint-joint-id j) +null-index+
                   (joint-color-index j) +null-index+
                   (joint-local-index j) +null-index+)
             (free-id (world-joint-id-pool w) id)))
          (:graph
           (setf pending-graph (nth-value 0 (graph-golden-dump w)))
           (incf dumps)
           (unless (equal record pending-graph)
             (loom-box2d/test::report-failure 'constraint-graph-golden
                                              "graph dump ~d differs" dumps)
             (return-from constraint-graph-golden nil)))
          (:locals
           (is= record (nth-value 1 (graph-golden-dump w)))))))
    (is= 18 dumps)))

(deftest graph-color-assignment
  ;; dynamic-dynamic constraints fill colors from 0; constraints with a static
  ;; or kinematic body fill from color 22 down to 1; overflow when full
  (let ((w (mini-world)))
    (dotimes (i 4) (mini-create-body w i :type (case i (0 +static-body+) (3 +kinematic-body+)
                                                 (t +dynamic-body+))))
    (let ((graph (world-constraint-graph w)))
      (flet ((assign (a b)
               (loom-box2d/internal::assign-joint-color graph a b (body-type (mini-body w a))
                                               (body-type (mini-body w b)))))
        (is= 0 (assign 1 2))
        (is= 1 (assign 2 1))
        (is= 22 (assign 1 0))
        (is= 22 (assign 3 2))           ; kinematic A: colored like static, by B
        (is= 21 (assign 2 0))
        (is= 2 (assign 1 2))
        (loop repeat 17 do (assign 1 2))
        (is= +overflow-index+ (assign 1 2)) ; dynamic colors 0..19 all used
        (loop for k from 20 downto 1 do (assign 0 1))
        (is= +overflow-index+ (assign 0 1))
        (is= 0 (count-set-bits (graph-color-body-set (graph-color graph +overflow-index+))))))))

(deftest graph-contact-encodings
  ;; static bodies get the static encoding and zero mass; kinematic and
  ;; dynamic bodies their awake index and their sim's mass
  (let ((w (mini-world)))
    (mini-create-body w 0 :type +static-body+)
    (mini-create-body w 1 :type +dynamic-body+)
    (mini-create-body w 2 :type +kinematic-body+)
    (let ((c0 (mini-create-contact w 0 1))
          (c1 (mini-create-contact w 1 2)))
      (mini-begin-touch w c0)
      (mini-begin-touch w c1)
      (let* ((contact (mini-contact w c0))
             (sim (contact-sim-array-ref (graph-color-contact-sims
                                          (graph-color (world-constraint-graph w)
                                                       (contact-color-index contact)))
                                         (contact-local-index contact))))
        (is= 22 (contact-color-index contact))
        (is= -2 (contact-sim-encoded-body-sim-a sim))
        (is= 0 (contact-sim-encoded-body-sim-b sim))
        (is= 0f0 (contact-sim-inv-mass-a sim))
        (is= 0.5f0 (contact-sim-inv-mass-b sim)))
      (let* ((contact (mini-contact w c1))
             (sim (contact-sim-array-ref (graph-color-contact-sims
                                          (graph-color (world-constraint-graph w)
                                                       (contact-color-index contact)))
                                         (contact-local-index contact))))
        (is= 21 (contact-color-index contact))
        (is= 0 (contact-sim-encoded-body-sim-a sim))
        (is= 1 (contact-sim-encoded-body-sim-b sim))
        (is= 0f0 (contact-sim-inv-mass-b sim))))))

(deftest graph-destroy
  (let ((w (mini-world :contacts 1000)))
    (mini-create-body w 1 :type +dynamic-body+)
    (destroy-graph (world-constraint-graph w))
    (dotimes (k +graph-color-count+)
      (is= 0 (bit-set-block-count (graph-color-body-set (graph-color (world-constraint-graph w) k)))))))
