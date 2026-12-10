;;;; tests for src/contact-solver-wide.lisp
;;;;
;;;; tests/golden/contact-solver-wide.c runs box2d's wide contact solver (the
;;;; 4-wide SSE2 and the 8-wide AVX2 instance) on a hand-built step and dumps the
;;;; wide constraints lane by lane, the body states and the manifolds after each
;;;; stage. Here the same step is rebuilt through the data model and run with
;;;; NAME/4, NAME/8 and the dispatcher NAME; every dump must match bit for bit.
;;;;
;;;; Signed zeros. Three bodies start at rest with -0 velocities, each in one
;;;; contact with normal (+0, -1); in scenario 1 (no warm starting) the stored
;;;; impulses become +-0, so the warm-start impulse is a signed zero whose sign
;;;; reaches the body velocity: this catches tangentY = -nx instead of box2d's
;;;; 0 - nx (they differ only for nx = +0).
;;;; Known unobservable: the operand order of the tangent cross products in
;;;; prepare. cross(t, r) is exactly -cross(r, t) in IEEE arithmetic (the
;;;; products commute, y - x = -(x - y), and equal products give +0 both ways),
;;;; and prepare only uses them squared, so the tangent mass is bit-identical
;;;; for all finite inputs. (The solve's tangent crosses are used linearly; a
;;;; swap there is caught.)

(in-package #:loom-box2d/test)

(defun %csw-f (bits) (f32-from-bits bits))

(defstruct (%csw-case (:conc-name %csw-))
  params        ; scenario -> params list
  states        ; list of 8n ints
  colors        ; list of (graph-color-index count contacts), contact = list of 40 ints
  dumps)        ; list of (width scenario stage ...)

(defun %csw-read ()
  (let ((c (make-%csw-case :params (make-hash-table))))
    (dolist (record (read-golden "contact-solver-wide") c)
      (ecase (first record)
        (:params (setf (gethash (second record) (%csw-params c)) (cddr record)))
        (:states (setf (%csw-states c) (cddr record)))
        (:color (destructuring-bind (ci count &rest ints) (rest record)
                  (setf (%csw-colors c)
                        (append (%csw-colors c)
                                (list (list ci count (loop repeat count
                                                           collect (loop repeat 40 collect (pop ints)))))))))
        (:dump (setf (%csw-dumps c) (append (%csw-dumps c) (list (rest record)))))))))

;;; ---------------------------------------------------------------- world

(defun %csw-make-world ()
  (let* ((world (make-world))
         (ctx (world-step-context world)))
    (setf (step-context-world ctx) world
          (step-context-graph ctx) (world-constraint-graph world))
    (task-context-array-resize-and-set-zero (world-task-contexts world) 1)
    world))

(defun %csw-body-for (world encoded)
  "The id of a body of WORLD whose b2EncodeBodySimIndex is ENCODED, made if needed."
  (let ((bodies (world-bodies world)))
    (or (loop for i below (body-array-count bodies)
              when (= encoded (encode-body-sim-index (body-array-ref bodies i))) return i)
        (let ((body (body-array-emplace bodies)))
          (multiple-value-bind (set local)
              (cond ((>= encoded 0) (values +awake-set+ encoded))
                    ((= encoded +null-index+) (values +disabled-set+ 0))
                    (t (values +static-set+ (- (+ encoded 2)))))
            (setf (body-set-index body) set (body-local-index body) local))
          (1- (body-array-count bodies))))))

(defun %csw-validation-bodies (world sim)
  "Debug builds only: the program has no bodies, but box2d's B2_ENABLE_VALIDATION
check in prepare looks up the contact's bodies and compares their encoded sim
index. Give SIM body ids of bodies that encode as its sim indices."
  (setf (contact-sim-body-id-a sim) (%csw-body-for world (contact-sim-encoded-body-sim-a sim))
        (contact-sim-body-id-b sim) (%csw-body-for world (contact-sim-encoded-body-sim-b sim))))

(defun %csw-fill-sim (sim ints)
  (macrolet ((f () `(%csw-f (pop ints))) (i () `(pop ints)))
    (setf (contact-sim-contact-id sim) (i)
          (contact-sim-encoded-body-sim-a sim) (i)
          (contact-sim-encoded-body-sim-b sim) (i)
          (contact-sim-sim-flags sim) (i)
          (contact-sim-inv-mass-a sim) (f)
          (contact-sim-inv-i-a sim) (f)
          (contact-sim-inv-mass-b sim) (f)
          (contact-sim-inv-i-b sim) (f)
          (contact-sim-friction sim) (f)
          (contact-sim-restitution sim) (f)
          (contact-sim-rolling-resistance sim) (f)
          (contact-sim-tangent-speed sim) (f))
    (let ((m (contact-sim-manifold sim)))
      (setf (manifold-normal m) (values (f) (f))
            (manifold-rolling-impulse m) (f)
            (manifold-point-count m) (i))
      (dolist (p (list (manifold-point1 m) (manifold-point2 m)))
        (setf (manifold-point-anchor-a p) (values (f) (f))
              (manifold-point-anchor-b p) (values (f) (f))
              (manifold-point-separation p) (f)
              (manifold-point-normal-impulse p) (f)
              (manifold-point-tangent-impulse p) (f)
              (manifold-point-total-normal-impulse p) (f)
              (manifold-point-normal-velocity p) (f)
              (manifold-point-base-separation p) (f)
              (manifold-point-id p) (i)
              (manifold-point-persisted p) (/= 0 (i)))))))

(defun %csw-setup (world case scenario lanes)
  "resetInputs + setScenario + setupStep of the C program (b2BeginSolve's part
for contacts). Returns the wide constraint count."
  (let* ((ctx (world-step-context world))
         (graph (world-constraint-graph world))
         (params (gethash scenario (%csw-params case)))
         (tc (task-context-array-ref (world-task-contexts world) 0)))
    (setf (world-simd-width world) lanes)
    (destructuring-bind (warm propagate speed rthreshold hthreshold inv-h cb cm ci sb sm si) params
      (setf (world-enable-warm-starting world) warm
            (world-enable-restitution-propagation world) propagate
            (world-contact-speed world) (%csw-f speed)
            (world-restitution-threshold world) (%csw-f rthreshold)
            (world-hit-event-threshold world) (%csw-f hthreshold)
            (step-context-inv-h ctx) (%csw-f inv-h)
            (step-context-contact-softness ctx) (values (%csw-f cb) (%csw-f cm) (%csw-f ci))
            (step-context-static-softness ctx) (values (%csw-f sb) (%csw-f sm) (%csw-f si))))
    ;; body states
    (let* ((ints (%csw-states case))
           (states (step-context-states ctx)))
      (unless (= (length states) (length ints))
        (setf states (make-array (length ints) :element-type 'single-float)
              (step-context-states ctx) states))
      (loop for k from 0 for x in ints do (setf (aref states k) (%csw-f x))))
    ;; contact sims in the colors
    (loop for (ci nil contacts) in (%csw-colors case)
          for sims = (graph-color-contact-sims (graph-color graph ci))
          do (contact-sim-array-clear sims)
             (dolist (ints contacts)
               (let ((sim (contact-sim-array-emplace sims)))
                 (%csw-fill-sim sim (copy-list ints))
                 (when (debug-build-p) (%csw-validation-bodies world sim)))))
    (set-bit-count-and-clear (task-context-hit-event-bit-set tc) 1024)
    (setf (task-context-has-hit-events tc) nil
          (step-context-any-restitution ctx) 0)
    ;; spans, color slices, tail block memset
    (let* ((total (loop for (nil n) in (%csw-colors case) sum (ceiling n lanes)))
           (spans (step-context-contact-prepare-spans ctx))
           (base 0))
      (ensure-wide-contact-capacity ctx total lanes)
      (let ((floats (step-context-wide-contact-constraints ctx))
            (indices (step-context-wide-contact-indices ctx)))
        ;; garbage, as in the C program, so anything prepare misses shows
        (fill floats (f32-from-bits #xA5A5A5A5)
              :start +wide-contact-base+
              :end (+ +wide-contact-base+ (* total lanes +wide-contact-field-count+)))
        (fill indices (- #xA5A5A5A5 (expt 2 32)) :end (* total 2 lanes))
        (loop for (ci n) in (%csw-colors case)
              for k from 0
              for color = (graph-color graph ci)
              for span = (svref spans k)
              do (setf (contact-span-start span) base
                       (contact-span-count span) n
                       (contact-span-contacts span) (graph-color-contact-sims color))
                 (if (= n 0)
                     (setf (graph-color-wide-constraint-start color) +null-index+
                           (graph-color-wide-constraint-count color) 0)
                     (let ((nw (ceiling n lanes)))
                       (setf (graph-color-wide-constraint-start color) base
                             (graph-color-wide-constraint-count color) nw)
                       (when (/= 0 (logand n (1- lanes)))
                         (clear-wide-contact-block floats indices (+ base nw -1) lanes))
                       (incf base nw))))
        (let ((sentinel (svref spans (length (%csw-colors case)))))
          (setf (contact-span-start sentinel) total
                (contact-span-count sentinel) 0
                (contact-span-contacts sentinel) nil)))
      total)))

;;; ---------------------------------------------------------------- stages

(defun %csw-run-flat (fn ctx block total store)
  "Prepare / store: blocks of 1, 2, 3, 1, ... wide constraints over the flat range."
  (let ((start 0) (k 0))
    (loop while (< start total) do
      (let ((n (min (+ 1 (mod k 3)) (- total start))))
        (setf (solver-block-start-index block) start
              (solver-block-count block) n
              (solver-block-color-index block) 0)
        (if store (funcall fn block ctx 0) (funcall fn block ctx))
        (incf start n)
        (incf k)))))

(defun %csw-run-colors (fn ctx block case)
  "A color stage: per color, blocks of 2, 1, 2, ... wide constraints."
  (loop for (ci) in (%csw-colors case)
        for count = (graph-color-wide-constraint-count (graph-color (step-context-graph ctx) ci))
        do (let ((start 0) (k 0))
             (loop while (< start count) do
               (let ((n (min (- 2 (mod k 2)) (- count start))))
                 (setf (solver-block-start-index block) start
                       (solver-block-count block) n
                       (solver-block-color-index block) ci)
                 (funcall fn block ctx)
                 (incf start n)
                 (incf k))))))

(defun %csw-functions (variant)
  "prepare warm-start push solve restitution store for VARIANT (:4 :8 :dispatch)."
  (ecase variant
    (:4 (list #'prepare-contacts-wide/4 #'warm-start-contacts-wide/4 #'push-contacts-wide/4
              #'solve-contacts-wide/4 #'apply-restitution-wide/4 #'store-impulses-wide/4))
    (:8 (list #'prepare-contacts-wide/8 #'warm-start-contacts-wide/8 #'push-contacts-wide/8
              #'solve-contacts-wide/8 #'apply-restitution-wide/8 #'store-impulses-wide/8))
    (:dispatch (list #'prepare-contacts-wide #'warm-start-contacts-wide #'push-contacts-wide
                     #'solve-contacts-wide #'apply-restitution-wide #'store-impulses-wide))))

(defun %csw-run-step (world case total fns block dump)
  "runScenario of the C program, calling DUMP with the stage keyword after each stage."
  (destructuring-bind (prepare warm push solve restitution store) fns
    (let ((ctx (world-step-context world)))
      (%csw-run-flat prepare ctx block total nil) (funcall dump :prepare)
      (%csw-run-colors warm ctx block case) (funcall dump :warm-start)
      (%csw-run-colors push ctx block case) (funcall dump :solve)
      (%csw-run-colors solve ctx block case) (funcall dump :relax)
      (%csw-run-colors push ctx block case) (funcall dump :solve)
      (%csw-run-colors solve ctx block case) (funcall dump :relax)
      (%csw-run-colors restitution ctx block case) (funcall dump :restitution)
      (%csw-run-flat store ctx block total t) (funcall dump :store))))

;;; ---------------------------------------------------------------- dumps

(defun %csw-dump (world case total lanes)
  "The (any-restitution has-hit-events hits lanes states manifolds) of a C dump."
  (let* ((ctx (world-step-context world))
         (tc (task-context-array-ref (world-task-contexts world) 0))
         (floats (step-context-wide-contact-constraints ctx))
         (indices (step-context-wide-contact-indices ctx))
         (states (step-context-states ctx)))
    (list (step-context-any-restitution ctx)
          (task-context-has-hit-events tc)
          (loop for i below 1024 when (get-bit (task-context-hit-event-bit-set tc) i) collect i)
          (loop for b below total
                for base = (+ +wide-contact-base+ (* b lanes +wide-contact-field-count+))
                nconc (loop for lane below lanes
                            nconc (list* (aref indices (+ (* b 2 lanes) lane))
                                         (aref indices (+ (* b 2 lanes) lanes lane))
                                         (loop for k below +wide-contact-field-count+
                                               collect (f32-bits (aref floats (+ base (* k lanes) lane)))))))
          (loop for x across states collect (f32-bits x))
          (loop for (ci) in (%csw-colors case)
                for sims = (graph-color-contact-sims (graph-color (step-context-graph ctx) ci))
                nconc (loop for i below (contact-sim-array-count sims)
                            for m = (contact-sim-manifold (contact-sim-array-ref sims i))
                            nconc (cons (f32-bits (manifold-rolling-impulse m))
                                        (loop for p in (list (manifold-point1 m) (manifold-point2 m))
                                              nconc (list (f32-bits (manifold-point-normal-impulse p))
                                                          (f32-bits (manifold-point-tangent-impulse p))
                                                          (f32-bits (manifold-point-total-normal-impulse p))
                                                          (f32-bits (manifold-point-normal-velocity p))))))))))

(defun %csw-first-difference (expected got)
  "NIL when equal, else a description of the first difference."
  (labels ((walk (e g path)
             (cond ((and (consp e) (consp g))
                    (loop for k from 0
                          for ee on e for gg on g
                          do (let ((d (walk (car ee) (car gg) (cons k path))))
                               (when d (return-from walk d))))
                    (unless (= (length e) (length g))
                      (list :length (reverse path) (length e) (length g))))
                   ((equal e g) nil)
                   (t (list :at (reverse path) :expected e :got g)))))
    (walk expected got '())))

(defun %csw-check (case variant lanes)
  "Run the step for both scenarios with VARIANT at LANES lanes and compare
every stage with the C dumps of that width."
  (let ((world (%csw-make-world))
        (block (make-solver-block :block-type +graph-contact-block+))
        (expected (remove lanes (%csw-dumps case) :key #'first :test-not #'=)))
    (dolist (scenario '(0 1))
      (let ((total (%csw-setup world case scenario lanes)))
        (%csw-run-step world case total (%csw-functions variant) block
                       (lambda (stage)
                         (let ((got (%csw-dump world case total lanes)))
                           (destructuring-bind (w s st &rest data) (pop expected)
                             (incf *checks*)
                             (if (not (and (= w lanes) (= s scenario) (eq st stage)))
                                 (report-failure (list variant lanes scenario stage) "dump order ~s" (list w s st))
                                 (let ((d (%csw-first-difference data got)))
                                   (when d
                                     (report-failure (list variant lanes scenario stage)
                                                     "differs from C: ~s" d))))))))))))

(defun %csw-avx2-p () (= 8 (get-simd-width)))

(deftest contact-solver-wide-golden-4
  (with-ieee-arithmetic ()
    (let ((case (%csw-read)))
      (%csw-check case :4 4)
      (%csw-check case :dispatch 4))))

(deftest contact-solver-wide-golden-8
  (if (not (%csw-avx2-p))
      (format t "~&SKIP contact-solver-wide-golden-8: no AVX2~%")
      (with-ieee-arithmetic ()
        (let ((case (%csw-read)))
          (%csw-check case :8 8)
          (%csw-check case :dispatch 8)))))

(defun %csw-lane-map (case lanes)
  "For each contact in color order, its (block . lane) at LANES lanes."
  (let ((base 0) (map '()))
    (loop for (nil n) in (%csw-colors case)
          do (dotimes (i n) (push (cons (+ base (floor i lanes)) (mod i lanes)) map))
             (incf base (ceiling n lanes)))
    (nreverse map)))

(defun %csw-contact-lanes (lane-data case lanes)
  "The indices and fields of every real contact's lane, in contact order,
without the relative velocities (fields 31, 32)."
  (let ((v (coerce lane-data 'vector)))
    (loop for (b . l) in (%csw-lane-map case lanes)
          for k = (* 37 (+ (* b lanes) l))
          collect (coerce (subseq v k (+ k 33)) 'list)
          collect (coerce (subseq v (+ k 35) (+ k 37)) 'list))))

(defun %csw-without-normal-velocities (manifold-data)
  "The manifold dump without the two normal velocities of each contact."
  (loop for x in manifold-data for k from 0
        unless (member (mod k 9) '(4 8)) collect x))

(deftest contact-solver-wide-widths-agree
  ;; box2d gives the same body velocities for every SIMD width: check it on
  ;; the C dumps (with the golden tests this then holds for NAME/4 against
  ;; NAME/8). Not width independent, in box2d itself: prepare samples the
  ;; relative normal velocity of a whole wide constraint when any of its lanes
  ;; has hit events or restitution, so which lanes get relativeVelocity and
  ;; manifold normalVelocity written (and so hit events computed from a stale
  ;; normalVelocity) depends on how contacts fall into blocks. The test data
  ;; has stale normal velocities on purpose; in a real step the narrow phase
  ;; zeroes them and restitution and hit events only read sampled lanes.
  (let* ((case (%csw-read))
         (d4 (remove 4 (%csw-dumps case) :key #'first :test-not #'=))
         (d8 (remove 8 (%csw-dumps case) :key #'first :test-not #'=)))
    (is (= (length d4) (length d8) 16))
    (loop for a in d4 for b in d8
          do (destructuring-bind (w4 s4 st4 r4 h4 hits4 lanes4 states4 m4) a
               (declare (ignore w4 h4 hits4))
               (destructuring-bind (w8 s8 st8 r8 h8 hits8 lanes8 states8 m8) b
                 (declare (ignore w8 h8 hits8))
                 (is (and (= s4 s8) (eq st4 st8)))
                 (is= (values r4 states4 (%csw-without-normal-velocities m4))
                      (values r8 states8 (%csw-without-normal-velocities m8)))
                 (is (equal (%csw-contact-lanes lanes4 case 4) (%csw-contact-lanes lanes8 case 8))))))))

(deftest contact-solver-wide-simd-width
  (let ((saved loom-box2d/internal::*simd-width*))
    (unwind-protect
         (progn
           (set-simd-width 0)
           (is (member (get-simd-width) '(4 8)))
           (is (eq (is-avx2-available) (= (get-simd-width) 8)))
           (set-simd-width 4)
           (is= 4 (get-simd-width))
           (set-simd-width 8)
           (is= (if (is-avx2-available) 8 4) (get-simd-width)))
      (setf loom-box2d/internal::*simd-width* saved)))
  (is= 592 (get-wide-contact-constraint-byte-count 4))
  (is= 1184 (get-wide-contact-constraint-byte-count 8)))

(deftest contact-solver-wide-no-allocation
  (with-ieee-arithmetic ()
    (let ((case (%csw-read))
          (dump (lambda (stage) (declare (ignore stage)))))
      (dolist (variant (if (%csw-avx2-p)
                           '((:4 . 4) (:8 . 8) (:dispatch . 8) (:dispatch . 4))
                           '((:4 . 4) (:dispatch . 4))))
        (destructuring-bind (v . lanes) variant
          (let* ((world (%csw-make-world))
                 (block (make-solver-block :block-type +graph-contact-block+))
                 (fns (%csw-functions v))
                 (total (%csw-setup world case 0 lanes)))
            (%csw-run-step world case total fns block dump)
            (%csw-setup world case 0 lanes)
            (let ((consed (measure-consing 2048 (lambda ()
                                                  (%csw-run-step world case total fns block dump)))))
              (incf *checks*)
              (unless (= consed 0)
                (report-failure (list :no-allocation v lanes) "consed ~d bytes" consed)))))))))
