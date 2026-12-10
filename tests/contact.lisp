;;;; tests for src/contact.lisp

(in-package #:loom-box2d/test)

;;; ------------------------------------------------------------ helpers

(defun contact-geometry (type spec)
  "A fresh geometry object of shape TYPE from a contact.c GEOMETRY spec (the
spec-* readers of tests/manifold.lisp)."
  (ecase type
    (#.+circle-shape+ (spec-circle spec (make-circle)))
    (#.+capsule-shape+ (spec-capsule spec (make-capsule)))
    (#.+segment-shape+ (spec-segment spec (make-segment)))
    (#.+polygon-shape+ (spec-polygon spec (make-polygon)))
    (#.+chain-segment-shape+ (spec-chain-segment spec (make-chain-segment)))))

(defun contact-shape (spec)
  "A SHAPE from (type id generation enable-hit enable-pre-solve (material) geometry)."
  (destructuring-bind (type id generation hit pre-solve (friction restitution rolling tangent user-id) geometry)
      spec
    (let* ((shape (make-shape))
           (material (shape-material shape)))
      (setf (shape-id shape) id
            (shape-generation shape) generation
            (shape-sensor-index shape) +null-index+
            (shape-enable-hit-events shape) hit
            (shape-enable-pre-solve-events shape) pre-solve
            (surface-material-friction material) (mfloat friction)
            (surface-material-restitution material) (mfloat restitution)
            (surface-material-rolling-resistance material) (mfloat rolling)
            (surface-material-tangent-speed material) (mfloat tangent)
            (surface-material-user-material-id material) user-id)
      (set-shape-geometry shape type (contact-geometry type geometry))
      shape)))

(defun manifold-point-list (p)
  (multiple-value-call #'list
    (manifold-point-anchor-a p) (manifold-point-anchor-b p) (manifold-point-separation p)
    (manifold-point-normal-impulse p) (manifold-point-tangent-impulse p)
    (manifold-point-total-normal-impulse p) (manifold-point-normal-velocity p)
    (manifold-point-base-separation p) (manifold-point-id p) (manifold-point-persisted p)))

(defun contact-manifold-list (m)
  (multiple-value-call #'list
    (manifold-normal m) (manifold-rolling-impulse m) (manifold-point-count m)
    (manifold-point-list (manifold-point1 m)) (manifold-point-list (manifold-point2 m))))

(defun golden-tree (tree)
  "TREE with golden floats converted."
  (cond ((consp tree) (mapcar #'golden-tree tree))
        ((member tree '(t nil)) tree)
        (t (mfloat tree))))

(defun seed-manifold (manifold seed)
  "Write the 11 seed values of contact.c into MANIFOLD."
  (destructuring-bind (ri &rest points) (mapcar #'mfloat seed)
    (setf (manifold-rolling-impulse manifold) ri)
    (loop for p in (list (manifold-point1 manifold) (manifold-point2 manifold))
          for k from 0
          do (destructuring-bind (n tt tn nv bs) (subseq points (* 5 k) (* 5 (1+ k)))
               (setf (manifold-point-normal-impulse p) n
                     (manifold-point-tangent-impulse p) tt
                     (manifold-point-total-normal-impulse p) tn
                     (manifold-point-normal-velocity p) nv
                     (manifold-point-base-separation p) bs)))))

(defvar *pre-solve-count* 0)
(defvar *pre-solve-last-a* 0)
(defvar *pre-solve-last-b* 0)

(defun golden-pre-solve (shape-id-a shape-id-b manifold)
  "contact.c's preSolve: every third call disables the contact, the call after
it drops a second point."
  (incf *pre-solve-count*)
  (setf *pre-solve-last-a* shape-id-a
        *pre-solve-last-b* shape-id-b)
  (cond ((= 0 (mod *pre-solve-count* 3))
         (setf (manifold-point-count manifold) 0))
        ((and (= 1 (mod *pre-solve-count* 3)) (= 2 (manifold-point-count manifold)))
         (setf (manifold-point-count manifold) 1))))

(defun golden-friction (friction-a id-a friction-b id-b)
  (declare (type single-float friction-a friction-b) (ignore id-b))
  (+ (+ (* friction-a 0.5f0) (* friction-b 0.25f0)) (* (coerce (mod id-a 7) 'single-float) 0.125f0)))

(defun golden-restitution (restitution-a id-a restitution-b id-b)
  (declare (type single-float restitution-a restitution-b) (ignore id-a))
  (+ (* restitution-a restitution-b) (coerce (logand id-b 3) 'single-float)))

(defun call-update-contact (world sim shape-a xf-a offset-a shape-b xf-b offset-b)
  (destructuring-bind (apx apy ac as) (mapcar #'mfloat xf-a)
    (destructuring-bind (bpx bpy bc bs) (mapcar #'mfloat xf-b)
      (destructuring-bind (oax oay) (mapcar #'mfloat offset-a)
        (destructuring-bind (obx oby) (mapcar #'mfloat offset-b)
          (update-contact world sim shape-a (values apx apy ac as) (values oax oay)
                          shape-b (values bpx bpy bc bs) (values obx oby)))))))

;;; ------------------------------------------------------------ golden: b2UpdateContact

(deftest contact-golden-can-collide
  (let ((expected (rest (find :can-collide (read-golden "contact") :key #'first))))
    (dotimes (a 5)
      (dotimes (b 5)
        (is= (nth (+ (* a 5) b) expected) (can-collide a b))))))

(deftest contact-golden-update
  (with-ieee-arithmetic ()
    (let ((world nil) (sim nil) (shape-a nil) (shape-b nil) (was-touching nil)
          (steps 0) (touching-steps 0) (begins 0) (ends 0) (persisted 0) (two-point 0)
          (pre-solve-disabled 0) (chain-touching 0) (rolling 0))
      (dolist (r (read-golden "contact"))
        (ecase (first r)
          (:can-collide)
          (:scenario
           (destructuring-bind (variant world-id (friction-cb restitution-cb pre-solve-cb) sim-flags sa sb)
               (rest r)
             (declare (ignore variant))
             (setf world (make-world)
                   (world-world-id world) world-id
                   (world-friction-callback world) (and friction-cb #'golden-friction)
                   (world-restitution-callback world) (and restitution-cb #'golden-restitution)
                   (world-pre-solve-fcn world) (and pre-solve-cb #'golden-pre-solve)
                   *pre-solve-count* 0 *pre-solve-last-a* 0 *pre-solve-last-b* 0
                   sim (make-contact-sim)
                   (contact-sim-sim-flags sim) sim-flags
                   shape-a (contact-shape sa)
                   shape-b (contact-shape sb)
                   was-touching nil)))
          (:step
           (destructuring-bind (xf-a xf-b offset-a offset-b seed expected) (rest r)
             (seed-manifold (contact-sim-manifold sim) seed)
             (let ((touching (call-update-contact world sim shape-a xf-a offset-a shape-b xf-b offset-b)))
               (destructuring-bind (e-touching e-flags e-friction e-restitution e-rolling e-tangent
                                    e-cache e-manifold e-count e-ids)
                   expected
                 (is= e-touching touching)
                 (is= e-flags (contact-sim-sim-flags sim))
                 (is= (mfloat e-friction) (contact-sim-friction sim))
                 (is= (mfloat e-restitution) (contact-sim-restitution sim))
                 (is= (mfloat e-rolling) (contact-sim-rolling-resistance sim))
                 (is= (mfloat e-tangent) (contact-sim-tangent-speed sim))
                 (is (equal e-cache (simplex-cache-list (contact-sim-cache sim))))
                 (is (equalp (golden-tree e-manifold) (contact-manifold-list (contact-sim-manifold sim))))
                 (is= e-count *pre-solve-count*)
                 (is (equal e-ids (list (shape-id-index1 *pre-solve-last-a*) (shape-id-world0 *pre-solve-last-a*)
                                        (shape-id-generation *pre-solve-last-a*)
                                        (shape-id-index1 *pre-solve-last-b*) (shape-id-world0 *pre-solve-last-b*)
                                        (shape-id-generation *pre-solve-last-b*))))
                 ;; coverage
                 (incf steps)
                 (when touching (incf touching-steps))
                 (when (and touching (not was-touching)) (incf begins))
                 (when (and was-touching (not touching)) (incf ends))
                 (when (and touching (= (shape-type shape-a) +chain-segment-shape+)) (incf chain-touching))
                 (when (= 2 (manifold-point-count (contact-sim-manifold sim))) (incf two-point))
                 (when (and touching (manifold-point-persisted (manifold-point1 (contact-sim-manifold sim))))
                   (incf persisted))
                 (when (/= 0 (contact-sim-rolling-resistance sim)) (incf rolling))
                 (when (and (not touching) (plusp (local-manifold-count-hint e-manifold)))
                   (incf pre-solve-disabled))
                 (setf was-touching touching)))))))
      (is (> steps 1000))
      (is (> touching-steps 300))
      (is (> begins 50))
      (is (> ends 50))
      (is (> persisted 100))
      (is (> two-point 50))
      (is (> chain-touching 20))
      (is (> rolling 20))
      (is (> pre-solve-disabled 5)))))

(defun local-manifold-count-hint (e-manifold)
  "0: a golden manifold whose stored point count is 0 but whose first point was
written, i.e. a contact the pre-solve callback disabled."
  (if (and (= 0 (fourth e-manifold))
           (/= 0 (mfloat (first (fifth e-manifold)))))
      1
      0))

(deftest contact-update-no-allocation
  (with-ieee-arithmetic ()
    (let ((world (make-world))
          (sim (make-contact-sim))
          (a (make-shape)) (b (make-shape)) (box (make-polygon)))
      (setf (shape-sensor-index a) +null-index+ (shape-sensor-index b) +null-index+)
      (set-shape-geometry a +polygon-shape+ (make-box 0.5f0 0.5f0 box))
      (set-shape-geometry b +polygon-shape+ (make-box 0.5f0 0.5f0 box))
      (setf (surface-material-rolling-resistance (shape-material a)) 0.1f0)
      (flet ((run (n)
               (dotimes (i n)
                 (update-contact world sim a (values 1d0 2d0 1f0 0f0) (values 0f0 0f0)
                                 b (values 1.1d0 2.9d0 0.9998f0 0.019998666f0) (values 0f0 0f0)))))
        (run 10)
        (let ((before (sb-ext:get-bytes-consed)))
          (run 1000)
          (is= 0 (- (sb-ext:get-bytes-consed) before))))
      (is= 2 (manifold-point-count (contact-sim-manifold sim)))
      (is (manifold-point-persisted (manifold-point1 (contact-sim-manifold sim)))))))

;;; ------------------------------------------------------------ create / destroy by hand

(defun hand-world (body-count)
  "A world with the four fixed solver sets and BODY-COUNT bodies, awake set,
no contacts (create-contact needs only these)."
  (let ((world (make-world)))
    (dotimes (i 4)
      (alloc-id (world-solver-set-id-pool world))
      (let ((set (solver-set-array-emplace (world-solver-sets world))))
        (reset-solver-set set)
        (setf (solver-set-set-index set) i)))
    (dotimes (i body-count)
      (alloc-id (world-body-id-pool world))
      (let ((body (body-array-emplace (world-bodies world))))
        (setf (body-id body) i
              (body-set-index body) +awake-set+
              (body-local-index body) i
              (body-head-contact-key body) +null-index+
              (body-contact-count body) 0
              (body-flags body) +body-enable-contact-recycling+)))
    world))

(defun hand-shape (id body-id type)
  (let ((shape (make-shape)) (box (make-polygon)) (circle (make-circle)))
    (setf (circle-radius circle) 0.5f0)
    (setf (shape-id shape) id
          (shape-body-id shape) body-id
          (shape-sensor-index shape) +null-index+
          (surface-material-friction (shape-material shape)) 0.6f0
          (surface-material-restitution (shape-material shape)) (* 0.1f0 id))
    (set-shape-geometry shape type (if (= type +polygon-shape+) (make-box 0.5f0 0.5f0 box) circle))
    shape))

(defun body-contact-keys (world body-id)
  "The contact keys of BODY-ID's contact list, walked through next keys."
  (let ((key (body-head-contact-key (body-array-ref (world-bodies world) body-id)))
        (keys '()))
    (loop until (= key +null-index+)
          do (push key keys)
             (setf key (contact-edge-next-key (contact-array-ref (world-contacts world) (ash key -1))
                                              (logand key 1))))
    (nreverse keys)))

(deftest contact-create-destroy-by-hand
  (let* ((world (hand-world 3))
         (s0 (hand-shape 0 0 +polygon-shape+))
         (s1 (hand-shape 1 1 +circle-shape+))
         (s2 (hand-shape 2 2 +polygon-shape+))
         (set (solver-set-array-ref (world-solver-sets world) +awake-set+))
         (pair-set (broad-phase-pair-set (world-broad-phase world))))
    (setf (shape-enable-contact-events s2) t
          (shape-enable-pre-solve-events s1) t)
    ;; polygon-circle is primary; circle-polygon flips to it
    (create-contact world s1 s0)             ; contact 0: A = s0, B = s1
    (create-contact world s0 s2)             ; contact 1
    (create-contact world s1 s2)             ; contact 2: A = s2, B = s1
    (is= 3 (contact-array-count (world-contacts world)))
    (is= 3 (contact-sim-array-count (solver-set-contact-sims set)))
    (let ((c0 (contact-array-ref (world-contacts world) 0))
          (c2 (contact-array-ref (world-contacts world) 2)))
      (is= 0 (contact-shape-id-a c0))
      (is= 1 (contact-shape-id-b c0))
      (is= 2 (contact-shape-id-a c2))
      (is= 1 (contact-shape-id-b c2))
      (is= 1 (contact-generation c0))
      (is= +awake-set+ (contact-set-index c2))
      (is= 2 (contact-local-index c2))
      (is= +null-index+ (contact-color-index c2))
      ;; recycling: both bodies allow it, but s1 wants pre-solve
      (is= 0 (contact-flags c0))
      (is= (logior +contact-recycle-flag+ +contact-enable-contact-events+)
           (contact-flags (contact-array-ref (world-contacts world) 1)))
      (let ((sim (get-contact-sim world c0)))
        (is= 0 (contact-sim-contact-id sim))
        (is= (logior +sim-enable-pre-solve-events+) (contact-sim-sim-flags sim))
        (is= (mix-friction 0.6f0 0.6f0) (contact-sim-friction sim))
        (is= (mix-restitution 0f0 0.1f0) (contact-sim-restitution sim))
        (is= 0 (encode-body-sim-index (body-array-ref (world-bodies world) 0)))
        (is= 1 (contact-sim-encoded-body-sim-b sim))))
    ;; body lists: newest first; keys are contact id * 2 + edge
    (is (equal '(2 0) (body-contact-keys world 0)))  ; contacts 1 (edge 0) and 0 (edge 0)
    (is (equal '(5 1) (body-contact-keys world 1)))  ; contacts 2 (edge 1) and 0 (edge 1)
    (is (equal '(4 3) (body-contact-keys world 2)))
    (is= 2 (body-contact-count (body-array-ref (world-bodies world) 1)))
    (is (contains-key pair-set (shape-pair-key 0 1)))
    (is (contains-key pair-set (shape-pair-key 1 2)))
    ;; segment-segment cannot collide: nothing happens
    (let ((seg-a (make-shape)) (seg-b (make-shape)))
      (set-shape-geometry seg-a +segment-shape+ (make-segment))
      (set-shape-geometry seg-b +segment-shape+ (make-segment))
      (create-contact world seg-a seg-b)
      (is= 3 (contact-array-count (world-contacts world))))
    ;; destroy contact 0 (non-touching): contact 2 moves into local index 0
    (destroy-contact world (contact-array-ref (world-contacts world) 0))
    (is= 2 (contact-sim-array-count (solver-set-contact-sims set)))
    (is= 0 (contact-local-index (contact-array-ref (world-contacts world) 2)))
    (is= 2 (contact-sim-contact-id (contact-sim-array-ref (solver-set-contact-sims set) 0)))
    (is= +null-index+ (contact-contact-id (contact-array-ref (world-contacts world) 0)))
    (is (equal '(2) (body-contact-keys world 0)))
    (is (equal '(5) (body-contact-keys world 1)))
    (is (not (contains-key pair-set (shape-pair-key 0 1))))
    ;; no end event: it was not touching
    (is= 0 (contact-end-touch-event-array-count (svref (world-contact-end-events world) 0)))
    ;; the id is reused, the generation advances
    (create-contact world s0 s1)
    (let ((c0 (contact-array-ref (world-contacts world) 0)))
      (is= 0 (contact-contact-id c0))
      (is= 2 (contact-generation c0))
      (is= 2 (contact-local-index c0)))
    (is= 3 (contact-array-count (world-contacts world)))
    (is (equal '(0 2) (body-contact-keys world 0)))
    ;; destroy the middle entry of body 2's list (contact 1)
    (destroy-contact world (contact-array-ref (world-contacts world) 1))
    (is (equal '(4) (body-contact-keys world 2)))
    (is (equal '(0) (body-contact-keys world 0)))))

;;; ------------------------------------------------------------ golden: whole scenes (integration)

(defparameter *contact-scene-functions*
  '(create-world create-body create-polygon-shape create-circle-shape create-capsule-shape
    world-step begin-solve destroy-body destroy-shape destroy-world get-world-from-id contact-is-valid
    get-world)
  "The functions of other files contact-golden-scene needs.")

(deftest contact-golden-scene
  (let ((missing (remove-if (lambda (s) (fboundp (find-symbol (string s) :loom-box2d)))
                            *contact-scene-functions*)))
    (when missing
      (format t "~&SKIP contact-golden-scene: not yet defined: ~(~{~a~^ ~}~)~%" missing)
      (return-from contact-golden-scene nil)))
  (flet ((f (name) (symbol-function (find-symbol (string name) :loom-box2d))))
    (with-ieee-arithmetic ()
      (let* ((world-id (funcall (f 'create-world) (default-world-def)))
             (world (funcall (f 'get-world-from-id) world-id))
             (shape-def (default-shape-def))
             (bodies (make-array 10))
             (shapes (make-array 10)))
        (let ((ground-def (default-body-def)) (box (make-polygon)))
          (setf (body-def-position ground-def) (values 0d0 -1d0)
                (shape-def-enable-contact-events shape-def) t)
          (funcall (f 'create-polygon-shape)
                   (funcall (f 'create-body) world-id ground-def) shape-def (make-box 20f0 1f0 box)))
        (dotimes (i 10)
          (let ((body-def (default-body-def)))
            (setf (body-def-type body-def) +dynamic-body+)
            (if (< i 6)
                (setf (body-def-position body-def) (values (* 0.1d0 i) (+ 1d0 (* 1.2d0 i))))
                (setf (body-def-position body-def) (values (+ 3d0 (* 0.05d0 i)) (+ 0.6d0 (* 1.1d0 (- i 6))))))
            (setf (svref bodies i) (funcall (f 'create-body) world-id body-def)
                  (shape-def-enable-contact-events shape-def) (/= (mod i 4) 3))
            (setf (svref shapes i)
                  (ecase (mod i 3)
                    (0 (funcall (f 'create-polygon-shape) (svref bodies i) shape-def
                                (make-box 0.5f0 0.5f0 (make-polygon))))
                    (1 (let ((circle (make-circle)))
                         (setf (circle-radius circle) 0.5f0)
                         (funcall (f 'create-circle-shape) (svref bodies i) shape-def circle)))
                    (2 (let ((capsule (make-capsule)))
                         (setf (capsule-center1 capsule) (values -0.3f0 0f0)
                               (capsule-center2 capsule) (values 0.3f0 0f0)
                               (capsule-radius capsule) 0.25f0)
                         (funcall (f 'create-capsule-shape) (svref bodies i) shape-def capsule)))))))
        (dolist (r (read-golden "contact-scene"))
          (destructuring-bind (k contacts body-lists begin end) (rest r)
            (when (= k 50) (funcall (f 'destroy-body) (svref bodies 2)))
            (when (= k 70) (funcall (f 'destroy-shape) (svref shapes 7) t))
            (funcall (f 'world-step) world-id (/ 1f0 60f0) 4)
            (is (equal contacts
                       (loop for i below (contact-array-count (world-contacts world))
                             for c = (contact-array-ref (world-contacts world) i)
                             collect (append
                                      (list (contact-contact-id c) (contact-generation c) (contact-set-index c)
                                            (contact-color-index c) (contact-local-index c)
                                            (contact-island-id c) (contact-island-index c)
                                            (contact-shape-id-a c) (contact-shape-id-b c) (contact-flags c))
                                      (loop for e below 2
                                            append (list (contact-edge-body-id c e) (contact-edge-prev-key c e)
                                                         (contact-edge-next-key c e)))
                                      (if (/= (contact-contact-id c) +null-index+)
                                          (let ((sim (get-contact-sim world c)))
                                            (list (manifold-point-count (contact-sim-manifold sim))
                                                  (contact-sim-sim-flags sim)))
                                          (list -1 -1))))))
            (is (equal body-lists
                       (loop for i below (body-array-count (world-bodies world))
                             for b = (body-array-ref (world-bodies world) i)
                             collect (list (body-head-contact-key b) (body-contact-count b)))))
            (let ((begins (world-contact-begin-events world))
                  (ends (svref (world-contact-end-events world)
                              ;; after a step the finished events are in the other buffer
                              (- 1 (world-end-event-array-index world)))))
              (is (equal begin
                         (loop for i below (contact-begin-touch-event-array-count begins)
                               for e = (contact-begin-touch-event-array-ref begins i)
                               for cid = (contact-begin-touch-event-contact-id e)
                               collect (list (shape-id-index1 (contact-begin-touch-event-shape-id-a e))
                                             (shape-id-index1 (contact-begin-touch-event-shape-id-b e))
                                             (contact-id-index1 cid) (contact-id-generation cid)
                                             (if (funcall (f 'contact-is-valid) cid)
                                                 (manifold-point-count (contact-data-manifold (contact-get-data cid)))
                                                 -1)))))
              (is (equal end
                         (loop for i below (contact-end-touch-event-array-count ends)
                               for e = (contact-end-touch-event-array-ref ends i)
                               for cid = (contact-end-touch-event-contact-id e)
                               collect (list (shape-id-index1 (contact-end-touch-event-shape-id-a e))
                                             (shape-id-index1 (contact-end-touch-event-shape-id-b e))
                                             (contact-id-index1 cid) (contact-id-generation cid))))))))
        (funcall (f 'destroy-world) world-id)))))
