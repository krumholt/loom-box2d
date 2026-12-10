;;;; tests for src/contact-solver.lisp
;;;;
;;;; tests/golden/contact-solver.c builds miniature worlds by hand (awake body
;;;; states, static bodies, contact sims in the overflow color) and runs the
;;;; overflow solver stages, dumping the constraints, the body states and the
;;;; manifolds after every call. The scene inputs are printed in the golden file;
;;;; here the same world is built through the data-model API and every dump is
;;;; compared bit for bit.

(in-package #:loom-box2d/test)

(defun cs-build-scene (settings states contacts)
  "A world and step context as in contact-solver.c's runScene. Returns the step context."
  (destructuring-bind (warm propagate restitution-threshold hit-event-threshold contact-speed h inv-h
                       contact-softness static-softness hit-bit-count)
      settings
    (let* ((w (make-world))
           (ctx (make-step-context))
           (sets (world-solver-sets w)))
      (setf (world-enable-warm-starting w) warm
            (world-enable-restitution-propagation w) propagate
            (world-restitution-threshold w) restitution-threshold
            (world-hit-event-threshold w) hit-event-threshold
            (world-contact-speed w) contact-speed)
      (dotimes (k 3)
        (let ((set (solver-set-array-emplace sets)))
          (reset-solver-set set)
          (setf (solver-set-set-index set) k)))
      (let ((tc (task-context-array-emplace (world-task-contexts w))))
        (set-bit-count-and-clear (task-context-hit-event-bit-set tc) hit-bit-count)
        (setf (task-context-has-hit-events tc) nil))
      (setf (step-context-world ctx) w
            (step-context-graph ctx) (world-constraint-graph w)
            (step-context-h ctx) h
            (step-context-inv-h ctx) inv-h
            (step-context-contact-softness ctx) (values-list contact-softness)
            (step-context-static-softness ctx) (values-list static-softness))
      (let ((body-states (solver-set-body-states (solver-set-array-ref sets +awake-set+))))
        (dolist (s states)
          (destructuring-bind (vx vy av flags dpx dpy qc qs) s
            (let* ((i (body-state-array-emplace body-states))
                   (d (body-state-array-data body-states)))
              (setf (body-state-linear-velocity d i) (values vx vy)
                    (body-state-angular-velocity d i) av
                    (body-state-flags d i) flags
                    (body-state-delta-position d i) (values dpx dpy)
                    (body-state-delta-rotation d i) (values qc qs)))))
        (setf (step-context-states ctx) (body-state-array-data body-states)))
      ;; Bodies, only for the validation of the encoded body sim indices: body i
      ;; is awake state i, then come the static bodies (encoded -(local + 2)).
      (let ((static-count (loop for c in contacts
                                maximize (max 0 (- -1 (second c)) (- -1 (third c))))))
        (dotimes (i (+ (length states) static-count))
          (let ((body (body-array-emplace (world-bodies w)))
                (awake (< i (length states))))
            (setf (body-id body) i
                  (body-set-index body) (if awake +awake-set+ +static-set+)
                  (body-local-index body) (if awake i (- i (length states)))))))
      (flet ((body-of (encoded)
               (if (>= encoded 0) encoded (+ (length states) (- -2 encoded)))))
       (let ((color (graph-color (world-constraint-graph w) +overflow-index+)))
        (dolist (c contacts)
          (destructuring-bind (contact-id enc-a enc-b ma ia mb ib friction restitution
                               rolling-resistance tangent-speed sim-flags nx ny rolling-impulse points)
              c
            (let* ((sim (contact-sim-array-emplace (graph-color-contact-sims color)))
                   (m (contact-sim-manifold sim)))
              (setf (contact-sim-contact-id sim) contact-id
                    (contact-sim-encoded-body-sim-a sim) enc-a
                    (contact-sim-encoded-body-sim-b sim) enc-b
                    (contact-sim-body-id-a sim) (body-of enc-a)
                    (contact-sim-body-id-b sim) (body-of enc-b)
                    (contact-sim-inv-mass-a sim) ma
                    (contact-sim-inv-i-a sim) ia
                    (contact-sim-inv-mass-b sim) mb
                    (contact-sim-inv-i-b sim) ib
                    (contact-sim-friction sim) friction
                    (contact-sim-restitution sim) restitution
                    (contact-sim-rolling-resistance sim) rolling-resistance
                    (contact-sim-tangent-speed sim) tangent-speed
                    (contact-sim-sim-flags sim) sim-flags
                    (manifold-normal m) (values nx ny)
                    (manifold-rolling-impulse m) rolling-impulse
                    (manifold-point-count m) (length points))
              (loop for p in points
                    for j from 0
                    for mp = (if (= j 0) (manifold-point1 m) (manifold-point2 m))
                    do (destructuring-bind (ax ay bx by separation ni ti tni nv) p
                         (setf (manifold-point-anchor-a mp) (values ax ay)
                               (manifold-point-anchor-b mp) (values bx by)
                               (manifold-point-separation mp) separation
                               (manifold-point-normal-impulse mp) ni
                               (manifold-point-tangent-impulse mp) ti
                               (manifold-point-total-normal-impulse mp) tni
                               (manifold-point-normal-velocity mp) nv
                               (manifold-point-id mp) j))))))
        ;; solver.c sizes the step's overflow constraint array to the color's contact count
        (let ((constraints (step-context-overflow-contacts ctx)))
          (contact-constraint-array-resize constraints (length contacts))
          (setf (graph-color-overflow-constraints color) constraints))))
      ctx)))

(defun cs-integrate-positions (ctx)
  "contact-solver.c's integratePositions: dp += h v, dq = b2IntegrateRotation(dq, h w)
for dynamic states."
  (let* ((w (step-context-world ctx))
         (h (step-context-h ctx))
         (states (solver-set-body-states (solver-set-array-ref (world-solver-sets w) +awake-set+)))
         (d (body-state-array-data states)))
    (with-arithmetic (:f32)
      (dotimes (i (body-state-array-count states))
        (when (logtest (body-state-flags d i) +dynamic-flag+)
          (setf (body-state-delta-position d i)
                (v2-mul-add (body-state-delta-position d i) h (body-state-linear-velocity d i))
                (body-state-delta-rotation d i)
                (rot-integrate (body-state-delta-rotation d i) (* h (body-state-angular-velocity d i)))))))))

(defun cs-dump (ctx stage)
  "The (:dump ...) record of contact-solver.c."
  (let* ((w (step-context-world ctx))
         (color (graph-color (world-constraint-graph w) +overflow-index+))
         (tc (task-context-array-ref (world-task-contexts w) 0))
         (bits (task-context-hit-event-bit-set tc))
         (sims (graph-color-contact-sims color))
         (constraints (graph-color-overflow-constraints color))
         (states (solver-set-body-states (solver-set-array-ref (world-solver-sets w) +awake-set+)))
         (d (body-state-array-data states)))
    (list :dump stage
          (step-context-any-restitution ctx)
          (task-context-has-hit-events tc)
          (loop for k below (bit-set-block-count bits) collect (aref (bit-set-bits bits) k))
          (loop for i below (contact-sim-array-count sims)
                for c = (contact-constraint-array-ref constraints i)
                collect (append
                         (list (contact-constraint-index-a c) (contact-constraint-index-b c))
                         (multiple-value-list (contact-constraint-normal c))
                         (list (contact-constraint-inv-mass-a c) (contact-constraint-inv-mass-b c)
                               (contact-constraint-inv-i-a c) (contact-constraint-inv-i-b c)
                               (contact-constraint-friction c) (contact-constraint-restitution c)
                               (contact-constraint-tangent-speed c)
                               (contact-constraint-rolling-resistance c)
                               (contact-constraint-rolling-mass c) (contact-constraint-rolling-impulse c))
                         (multiple-value-list (contact-constraint-softness c))
                         (list (contact-constraint-point-count c)
                               (loop for j below (contact-constraint-point-count c)
                                     for cp = (contact-constraint-point-ref c j)
                                     collect (append
                                              (multiple-value-list (contact-constraint-point-anchor-a cp))
                                              (multiple-value-list (contact-constraint-point-anchor-b cp))
                                              (list (contact-constraint-point-base-separation cp)
                                                    (contact-constraint-point-relative-velocity cp)
                                                    (contact-constraint-point-normal-impulse cp)
                                                    (contact-constraint-point-tangent-impulse cp)
                                                    (contact-constraint-point-total-normal-impulse cp)
                                                    (contact-constraint-point-restitution-impulse cp)
                                                    (contact-constraint-point-normal-mass cp)
                                                    (contact-constraint-point-tangent-mass cp)))))))
          (loop for i below (body-state-array-count states)
                collect (multiple-value-bind (vx vy av f dpx dpy qc qs) (body-state-values d i)
                          (declare (ignore f))
                          (list vx vy av (body-state-flags d i) dpx dpy qc qs)))
          (loop for i below (contact-sim-array-count sims)
                for m = (contact-sim-manifold (contact-sim-array-ref sims i))
                collect (cons (manifold-rolling-impulse m)
                              (loop for j below (manifold-point-count m)
                                    for mp = (if (= j 0) (manifold-point1 m) (manifold-point2 m))
                                    collect (list (manifold-point-normal-impulse mp)
                                                  (manifold-point-tangent-impulse mp)
                                                  (manifold-point-total-normal-impulse mp)
                                                  (manifold-point-normal-velocity mp))))))))

(defun cs-compare-dump (expected got)
  "Compare two dump records part by part (one check per constraint, state and
manifold) so that a failure names the element."
  (destructuring-bind (e-kind e-stage e-any e-has e-bits e-constraints e-states e-manifolds) expected
    (destructuring-bind (g-kind g-stage g-any g-has g-bits g-constraints g-states g-manifolds) got
      (is= (values e-kind e-stage e-any e-has e-bits) (values g-kind g-stage g-any g-has g-bits))
      (is= (length e-constraints) (length g-constraints))
      (loop for e in e-constraints for g in g-constraints for i from 0
            do (is= (values e-stage :constraint i e) (values e-stage :constraint i g)))
      (is= (length e-states) (length g-states))
      (loop for e in e-states for g in g-states for i from 0
            do (is= (values e-stage :state i e) (values e-stage :state i g)))
      (is= (length e-manifolds) (length g-manifolds))
      (loop for e in e-manifolds for g in g-manifolds for i from 0
            do (is= (values e-stage :manifold i e) (values e-stage :manifold i g))))))

(defun cs-stage-function (stage)
  (ecase stage
    (:prepare #'prepare-contacts-overflow)
    (:warm-start #'warm-start-contacts-overflow)
    (:push #'push-contacts-overflow)
    (:relax #'solve-contacts-overflow)
    (:restitution #'apply-restitution-overflow)
    (:store #'store-impulses-overflow)))

(deftest contact-solver-overflow-golden
  (let ((ctx nil) (dumps 0) (scenes 0))
    (with-ieee-arithmetic ()
      (dolist (record (read-golden "contact-solver"))
        (ecase (first record)
          (:scene
           (destructuring-bind (id settings states contacts) (rest record)
             (declare (ignore id))
             (incf scenes)
             (setf ctx (cs-build-scene settings states contacts))))
          (:dump
           (let ((stage (second record)))
             ;; contact-solver.c integrates positions between push and relax
             (when (eq stage :relax) (cs-integrate-positions ctx))
             (funcall (cs-stage-function stage) ctx)
             (incf dumps)
             (cs-compare-dump record (cs-dump ctx stage)))))))
    (is= 4 scenes)
    (is= (* 4 16) dumps)))

(deftest contact-solver-overflow-coverage
  ;; The golden scenes take the branches they are meant to: hit events set,
  ;; restitution applied, rolling resistance active.
  (let ((records (read-golden "contact-solver")))
    (flet ((dumps (stage) (remove-if-not (lambda (r) (and (eq (first r) :dump) (eq (second r) stage)))
                                         records)))
      ;; hasHitEvents after store
      (is (some #'fourth (dumps :store)))
      ;; a restitution impulse
      (is (some (lambda (r) (some (lambda (c) (some (lambda (p) (/= 0f0 (nth 9 p))) (nth 18 c)))
                                  (sixth r)))
                (dumps :restitution)))
      ;; a rolling impulse after relax
      (is (some (lambda (r) (some (lambda (c) (/= 0f0 (nth 13 c))) (sixth r)))
                (dumps :relax))))))

(deftest contact-solver-overflow-no-consing
  ;; Once warmed up, the overflow stages allocate nothing.
  (let* ((scene (find :scene (read-golden "contact-solver") :key #'first))
         (ctx (destructuring-bind (id settings states contacts) (rest scene)
                (declare (ignore id))
                (cs-build-scene settings states contacts))))
    (with-ieee-arithmetic ()
      (flet ((run-all ()
               (prepare-contacts-overflow ctx)
               (warm-start-contacts-overflow ctx)
               (push-contacts-overflow ctx)
               (solve-contacts-overflow ctx)
               (apply-restitution-overflow ctx)
               (store-impulses-overflow ctx)))
        (run-all)
        (let ((before (sb-ext:get-bytes-consed)))
          (dotimes (k 10) (run-all))
          (is= 0 (- (sb-ext:get-bytes-consed) before)))))))
