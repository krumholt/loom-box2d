;;;; contact-solver.lisp -- the overflow (scalar) contact solver and the
;;;;   wide-width dispatchers (contact_solver.c, contact_solver.h)
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; The overflow constraints are the contacts of the overflow graph color
;;;; (+OVERFLOW-INDEX+): CONTACT-CONSTRAINT objects in the step context's
;;;; OVERFLOW-CONTACTS array, which the overflow color's OVERFLOW-CONSTRAINTS
;;;; slot points to (the caller sizes it). Constraint i belongs to contact sim i
;;;; of that color. Body velocities are read from and written to the awake
;;;; set's flat body states (DATA-MODEL.md 4.3). A constraint's INDEX-A /
;;;; INDEX-B are base-1 awake indices, 0 for a static body. As in box2d, a
;;;; static body reads a dummy state holding b2_identityBodyState (here an
;;;; 8-float array, **CS-DUMMY-STATE**, read through the same accessors as the
;;;; awake states, so the kernels have no branches on static bodies). It has no
;;;; flags and is never written, nor is a state without the dynamic flag
;;;; (kinematic bodies).
;;;;
;;;; The arithmetic follows the C expression by expression: b2MulAdd is
;;;; V2-MUL-ADD, b2MulSub V2-MUL-SUB, b2MulSV V2-SCALE, b2Cross V2-CROSS,
;;;; b2CrossSV V2-CROSS-SV, b2RotateVector ROT-ROTATE, b2RightPerp
;;;; V2-RIGHT-PERP, b2MaxFloat / b2MinFloat MAX-FLOAT / MIN-FLOAT, b2ClampFloat
;;;; CLAMP; chains like `mA + mB + iA * rnA * rnA` keep C's left-to-right
;;;; association.
;;;;
;;;; Speed (push and relax run every sub-step): their point loops are unrolled
;;;; for 1 and 2 points (%CS-PUSH-POINTS, %CS-SOLVE-POINTS), with C's arrays
;;;; rnA[2] ... as scalars and the k loops expanded into the same additions in
;;;; the same order. Following loom-math's "load late", body state fields and
;;;; constraint fields are read where they are used instead of being held in
;;;; locals across the point loops: nothing writes them in between, so the
;;;; values, and the results, are those of the C code.
;;;;
;;;; The b2*Contacts_Wide dispatchers of contact_solver.c are defined in
;;;; contact-solver-wide.lisp with the kernels they dispatch to.

(in-package #:loom-box2d/internal)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(prepare-contacts-overflow warm-start-contacts-overflow push-contacts-overflow
            solve-contacts-overflow apply-restitution-overflow store-impulses-overflow)))

(declaim #.*optimize-default*)

;;; contact_solver.h: the structs are in world-types.lisp (CONTACT-CONSTRAINT,
;;; CONTACT-CONSTRAINT-POINT), and so are B2_TOI_RIGID_SEPARATION and
;;; B2_TOI_RIGID_SEPARATION_LIMIT (TOI-RIGID-SEPARATION, TOI-RIGID-SEPARATION-LIMIT).

;;; ----------------------------------------------------------------------
;;; Shared pieces

(deftype %cs-state-index ()
  "A 0-based awake body state index, or -1 (B2_NULL_INDEX) for a static body."
  '(integer -1 #.(floor array-dimension-limit 8)))

(deftype %cs-state-offset ()
  "The float offset of a body state in its array."
  '(integer 0 #.(- array-dimension-limit 8)))

(declaim (type (f32-array 8) **cs-dummy-state**))
(sb-ext:define-load-time-global **cs-dummy-state**
    (make-array 8 :element-type 'single-float
                  :initial-contents (multiple-value-list (identity-body-state)))
  "dummyState = b2_identityBodyState: what a static body (index 0 of a
constraint) reads. Flags 0, so it is never written.")

(defmacro %cs-overflow-setup ((constraints count states world) context &body body)
  "Bind the overflow constraint array, the overflow color's contact count,
the awake set's body state data and the world, as the overflow stages do."
  (let ((ctx (gensym "CONTEXT")) (color (gensym "COLOR")))
    `(let* ((,ctx ,context)
            (,world (the world (step-context-world ,ctx)))
            (,color (graph-color (the constraint-graph (step-context-graph ,ctx)) +overflow-index+))
            (,constraints (the contact-constraint-array (graph-color-overflow-constraints ,color)))
            (,count (contact-sim-array-count (graph-color-contact-sims ,color)))
            (,states (body-state-array-data
                      (solver-set-body-states (solver-set-array-ref (world-solver-sets ,world) +awake-set+)))))
       (declare (type contact-constraint-array ,constraints) (type array-index ,count)
                (type f32-array ,states) (ignorable ,world))
       ,@body)))

(defmacro %cs-with-states ((constraint states) &body body)
  "b2BodyState* stateA = indexA == B2_NULL_INDEX ? &dummyState : states + indexA;
and the same for B: bind SA / OA and SB / OB, the float array and offset of
each body's state (the dummy state for a static body)."
  `(let* ((index-a (- (contact-constraint-index-a ,constraint) 1))
          (index-b (- (contact-constraint-index-b ,constraint) 1))
          (sa (if (= index-a +null-index+) **cs-dummy-state** ,states))
          (oa (if (= index-a +null-index+) 0 (* ,+body-state-stride+ index-a)))
          (sb (if (= index-b +null-index+) **cs-dummy-state** ,states))
          (ob (if (= index-b +null-index+) 0 (* ,+body-state-stride+ index-b))))
     (declare (type %cs-state-index index-a index-b) (type f32-array sa sb)
              (type %cs-state-offset oa ob))
     ,@body))

;;; Fields of the state at float offset O of the array S (SA OA or SB OB).
(defmacro %cs-v (s o) "state->linearVelocity" `(v2-ref ,s ,o))
(defmacro %cs-w (s o) "state->angularVelocity" `(aref ,s (+ ,o 2)))
(defmacro %cs-flags (s o) "state->flags" `(f32-bits (aref ,s (+ ,o 3))))
(defmacro %cs-dp (s o) "state->deltaPosition" `(v2-ref ,s (+ ,o 4)))
(defmacro %cs-dq (s o) "state->deltaRotation" `(rot-ref ,s (+ ,o 6)))

(defmacro %cs-current-separation (cp normal)
  "The current separation of constraint point CP (stateA / stateB are SA OA / SB OB):
cp->baseSeparation + b2Dot(ds, normal) with
ds = b2Add(dp, b2Sub(b2RotateVector(dqB, rB), b2RotateVector(dqA, rA))),
dp = b2Sub(stateB->deltaPosition, stateA->deltaPosition)."
  `(f+ (contact-constraint-point-base-separation ,cp)
       (v2-dot (v2+ (v2- (%cs-dp sb ob) (%cs-dp sa oa))
                    (v2- (rot-rotate (%cs-dq sb ob) (contact-constraint-point-anchor-b ,cp))
                         (rot-rotate (%cs-dq sa oa) (contact-constraint-point-anchor-a ,cp))))
               ,normal)))

(defmacro %cs-store-velocities (va wa vb wb)
  "if (stateA->flags & b2_dynamicFlag) { stateA->linearVelocity = vA;
stateA->angularVelocity = wA; } and the same for B. VA, VB are v2 forms. The new
values are computed before either state is written."
  `(vlet* (((va v2) ,va) (wa ,wa) ((vb v2) ,vb) (wb ,wb))
     (when (logtest (%cs-flags sa oa) +dynamic-flag+)
       (setf (%cs-v sa oa) va
             (%cs-w sa oa) wa))
     (when (logtest (%cs-flags sb ob) +dynamic-flag+)
       (setf (%cs-v sb ob) vb
             (%cs-w sb ob) wb))))

(eval-when (:compile-toplevel :load-toplevel :execute)
  (defun %cs-syms (name n)
    "NAME0 ... NAME{N-1}: the scalars standing for C's NAME[j]."
    (loop for j below n collect (intern (format nil "~a~d" name j) '#:loom-box2d/internal))))

;;; ----------------------------------------------------------------------
;;; Overflow stages

(defun prepare-contacts-overflow (context)
  "b2PrepareContacts_Overflow: fill the overflow constraints from the overflow
color's contact sims (masses, softness, anchors, base separation, effective
masses, warm-start impulses, relative normal velocity for restitution and hit
events). Sets the step context's ANY-RESTITUTION when a contact has restitution."
  (declare (type step-context context))
  (declare #.*optimize-hot*)
  (with-arithmetic (:f32)
    (let* ((world (the world (step-context-world context)))
           (color (graph-color (the constraint-graph (step-context-graph context)) +overflow-index+))
           (constraints (the contact-constraint-array (graph-color-overflow-constraints color)))
           (contact-sims (graph-color-contact-sims color))
           (contact-count (contact-sim-array-count contact-sims))
           (states (step-context-states context))
           (warm-start-scale (if (world-enable-warm-starting world) 1f0 0f0))
           (any-restitution nil)
           (toi-rigid-separation (toi-rigid-separation))
           (toi-rigid-separation-limit (toi-rigid-separation-limit)))
      (declare (type array-index contact-count) (type f32-array states)
               (type single-float warm-start-scale toi-rigid-separation toi-rigid-separation-limit))
      (dotimes (i contact-count)
        (let* ((contact-sim (contact-sim-array-ref contact-sims i))
               (manifold (contact-sim-manifold contact-sim))
               (point-count (manifold-point-count manifold))
               (index-a (decode-awake-index (contact-sim-encoded-body-sim-a contact-sim)))
               (index-b (decode-awake-index (contact-sim-encoded-body-sim-b contact-sim)))
               (constraint (contact-constraint-array-ref constraints i)))
          (declare (type %cs-state-index index-a index-b) (type (integer 0 2) point-count))
          (b2-assert (and (< 0 point-count) (<= point-count 2)))
          (b2-validate (= (contact-sim-encoded-body-sim-a contact-sim)
                          (encode-body-sim-index
                           (body-array-ref (world-bodies world) (contact-sim-body-id-a contact-sim)))))
          (b2-validate (= (contact-sim-encoded-body-sim-b contact-sim)
                          (encode-body-sim-index
                           (body-array-ref (world-bodies world) (contact-sim-body-id-b contact-sim)))))
          ;; 0 is null
          (setf (contact-constraint-index-a constraint) (+ index-a 1)
                (contact-constraint-index-b constraint) (+ index-b 1)
                (contact-constraint-normal constraint) (manifold-normal manifold)
                (contact-constraint-friction constraint) (contact-sim-friction contact-sim)
                (contact-constraint-restitution constraint) (contact-sim-restitution contact-sim)
                (contact-constraint-rolling-resistance constraint)
                (contact-sim-rolling-resistance contact-sim)
                (contact-constraint-rolling-impulse constraint)
                (f* warm-start-scale (manifold-rolling-impulse manifold))
                (contact-constraint-tangent-speed constraint) (contact-sim-tangent-speed contact-sim)
                (contact-constraint-point-count constraint) point-count)
          (let* ((have-restitution (> (contact-sim-restitution contact-sim) 0f0))
                 (hit-events (logtest (contact-sim-sim-flags contact-sim) +sim-enable-hit-event+))
                 (sample-velocity (or have-restitution hit-events))
                 (va.x 0f0) (va.y 0f0) (wa 0f0) (vb.x 0f0) (vb.y 0f0) (wb 0f0))
            (declare (type single-float va.x va.y wa vb.x vb.y wb))
            (setf any-restitution (or any-restitution have-restitution))
            (when sample-velocity
              (unless (= index-a +null-index+)
                (setf (values va.x va.y) (body-state-linear-velocity states index-a)
                      wa (body-state-angular-velocity states index-a)))
              (unless (= index-b +null-index+)
                (setf (values vb.x vb.y) (body-state-linear-velocity states index-b)
                      wb (body-state-angular-velocity states index-b))))
            (let ((ma (contact-sim-inv-mass-a contact-sim))
                  (ia (contact-sim-inv-i-a contact-sim))
                  (mb (contact-sim-inv-mass-b contact-sim))
                  (ib (contact-sim-inv-i-b contact-sim)))
              (if (or (= index-a +null-index+) (= index-b +null-index+))
                  (setf (contact-constraint-softness constraint) (step-context-static-softness context))
                  (setf (contact-constraint-softness constraint) (step-context-contact-softness context)))
              ;; copy mass into constraint to avoid cache misses during sub-stepping
              (setf (contact-constraint-inv-mass-a constraint) ma
                    (contact-constraint-inv-i-a constraint) ia
                    (contact-constraint-inv-mass-b constraint) mb
                    (contact-constraint-inv-i-b constraint) ib)
              (let ((k (f+ ia ib)))
                (setf (contact-constraint-rolling-mass constraint) (if (> k 0f0) (f/ 1f0 k) 0f0)))
              (vlet* (((normal v2) (contact-constraint-normal constraint))
                      ((tangent v2) (v2-right-perp normal))
                      ;; Separation tweak to make contacts more rigid after a TOI event.
                      (separation-floor
                       (if (logtest (contact-sim-sim-flags contact-sim) +sim-had-time-of-impact+)
                           toi-rigid-separation
                           (fneg +flt-max+))))
                (dotimes (j point-count)
                  (let ((mp (if (= j 0) (manifold-point1 manifold) (manifold-point2 manifold)))
                        (cp (contact-constraint-point-ref constraint j)))
                    (setf (contact-constraint-point-normal-impulse cp)
                          (f* warm-start-scale (manifold-point-normal-impulse mp))
                          (contact-constraint-point-tangent-impulse cp)
                          (f* warm-start-scale (manifold-point-tangent-impulse mp))
                          (contact-constraint-point-total-normal-impulse cp) 0f0
                          (contact-constraint-point-restitution-impulse cp) 0f0)
                    (vlet* (((ra v2) (manifold-point-anchor-a mp))
                            ((rb v2) (manifold-point-anchor-b mp)))
                      (setf (contact-constraint-point-anchor-a cp) ra
                            (contact-constraint-point-anchor-b cp) rb)
                      (let ((s (manifold-point-separation mp)))
                        (declare (type single-float s))
                        (when (> s toi-rigid-separation-limit)
                          (setf s (max-float s separation-floor)))
                        (setf (contact-constraint-point-base-separation cp)
                              (f- s (v2-dot (v2- rb ra) normal))))
                      (let* ((rna (v2-cross ra normal))
                             (rnb (v2-cross rb normal))
                             (k-normal (f+ (f+ (f+ ma mb) (f* (f* ia rna) rna)) (f* (f* ib rnb) rnb))))
                        (setf (contact-constraint-point-normal-mass cp)
                              (if (> k-normal 0f0) (f/ 1f0 k-normal) 0f0)))
                      (let* ((rta (v2-cross ra tangent))
                             (rtb (v2-cross rb tangent))
                             (k-tangent (f+ (f+ (f+ ma mb) (f* (f* ia rta) rta)) (f* (f* ib rtb) rtb))))
                        (setf (contact-constraint-point-tangent-mass cp)
                              (if (> k-tangent 0f0) (f/ 1f0 k-tangent) 0f0)))
                      ;; Only compute the normal velocity terms if needed.
                      (if sample-velocity
                          (let ((vn (v2-dot normal (v2- (v2+ (v2 vb.x vb.y) (v2-cross-sv wb rb))
                                                        (v2+ (v2 va.x va.y) (v2-cross-sv wa ra))))))
                            (setf (contact-constraint-point-relative-velocity cp) vn
                                  (manifold-point-normal-velocity mp) vn))
                          (setf (contact-constraint-point-relative-velocity cp) 0f0
                                (manifold-point-normal-velocity mp) 0f0))))))))))
      (when any-restitution
        ;; Check if set first? Store per task context and OR?
        (setf (step-context-any-restitution context) 1))))
  nil)


(defun warm-start-contacts-overflow (context)
  "b2WarmStartContacts_Overflow: apply the accumulated (warm-start) impulses of
the overflow constraints to the awake body velocities."
  (declare (type step-context context))
  (declare #.*optimize-hot*)
  (with-arithmetic (:f32)
    (%cs-overflow-setup (constraints contact-count states world) context
      (dotimes (i contact-count)
        (let ((constraint (contact-constraint-array-ref constraints i)))
          (%cs-with-states (constraint states)
            (vlet* (((va v2) (%cs-v sa oa))
                    (wa (%cs-w sa oa))
                    ((vb v2) (%cs-v sb ob))
                    (wb (%cs-w sb ob))
                    (ma (contact-constraint-inv-mass-a constraint))
                    (ia (contact-constraint-inv-i-a constraint))
                    (mb (contact-constraint-inv-mass-b constraint))
                    (ib (contact-constraint-inv-i-b constraint))
                    ((normal v2) (contact-constraint-normal constraint))
                    ((tangent v2) (v2-right-perp normal))
                    (point-count (contact-constraint-point-count constraint)))
              (declare (type single-float va.x va.y wa vb.x vb.y wb) (type (integer 0 2) point-count))
              (dotimes (j point-count)
                (let ((cp (contact-constraint-point-ref constraint j)))
                  ;; fixed anchors
                  (vlet* (((p v2) (v2+ (v2-scale (contact-constraint-point-normal-impulse cp) normal)
                                       (v2-scale (contact-constraint-point-tangent-impulse cp) tangent))))
                    (setf (contact-constraint-point-total-normal-impulse cp)
                          (f+ (contact-constraint-point-total-normal-impulse cp)
                              (contact-constraint-point-normal-impulse cp)))
                    (setf wa (f- wa (f* ia (v2-cross (contact-constraint-point-anchor-a cp) p)))
                          va (v2-mul-add va (fneg ma) p)
                          wb (f+ wb (f* ib (v2-cross (contact-constraint-point-anchor-b cp) p)))
                          vb (v2-mul-add vb mb p)))))
              (setf wa (f- wa (f* ia (contact-constraint-rolling-impulse constraint)))
                    wb (f+ wb (f* ib (contact-constraint-rolling-impulse constraint))))
              (%cs-store-velocities va wa vb wb))))))
    nil))

(defmacro %cs-push-points (n)
  "The point loop of b2PushContacts_Overflow for N points, then the velocity
update. Expands inside PUSH-CONTACTS-OVERFLOW."
  (let ((cp (%cs-syms "CP" n)) (rna (%cs-syms "RNA" n)) (rnb (%cs-syms "RNB" n))
        (imp (%cs-syms "IMPULSE" n)))
    `(let (,@(loop for j below n
                   collect `(,(nth j cp) ,(if (= j 0)
                                              '(contact-constraint-point1 constraint)
                                              '(contact-constraint-point2 constraint))))
           ,@(loop for j below n append `((,(nth j rna) 0f0) (,(nth j rnb) 0f0) (,(nth j imp) 0f0)))
           (normal-impulse 0f0)
           (angular-a 0f0)
           (angular-b 0f0))
       (declare (type single-float normal-impulse angular-a angular-b ,@rna ,@rnb ,@imp)
                (ignorable ,@imp))
       ,@(loop
           for j below n
           for cpj = (nth j cp) for rnaj = (nth j rna) for rnbj = (nth j rnb)
           collect
           `(let* (;; compute current separation
                   ;; this is subject to round-off error if the anchor is far from the body center of mass
                   (s (%cs-current-separation ,cpj (contact-constraint-normal constraint)))
                   (velocity-bias 0f0)
                   (mass-scale 0f0)
                   (impulse-scale 0f0))
              (declare (type single-float s velocity-bias mass-scale impulse-scale))
              (if (> s 0f0)
                  ;; speculative bias is positive
                  (setf velocity-bias (f* s inv-h)
                        mass-scale 1f0
                        impulse-scale 0f0)
                  ;; overlap bias is negative
                  (vlet* (((softness softness) (contact-constraint-softness constraint)))
                    (setf velocity-bias (max-float (f* (f* softness.mass-scale softness.bias-rate) s)
                                                   (fneg contact-speed))
                          mass-scale softness.mass-scale
                          impulse-scale softness.impulse-scale)))
              (setf ,rnaj (v2-cross (contact-constraint-point-anchor-a ,cpj) (contact-constraint-normal constraint))
                    ,rnbj (v2-cross (contact-constraint-point-anchor-b ,cpj) (contact-constraint-normal constraint)))
              ;; Relative normal velocity at contact.
              (let ((vn (f- (f+ vnc (f* (%cs-w sb ob) ,rnbj)) (f* (%cs-w sa oa) ,rnaj))))
                (declare (type single-float vn))
                ;; Point 2 only depends on the impulse from point 1.
                ,@(loop for k below j
                        collect `(setf vn (f+ vn (f* (f+ (f+ (f+ (contact-constraint-inv-mass-a constraint)
                                                                  (contact-constraint-inv-mass-b constraint))
                                                             (f* (f* (contact-constraint-inv-i-a constraint)
                                                                     ,(nth k rna))
                                                                 ,rnaj))
                                                         (f* (f* (contact-constraint-inv-i-b constraint)
                                                                 ,(nth k rnb))
                                                             ,rnbj))
                                                     ,(nth k imp)))))
                (let ((impulse (max-float
                                (f- (f* (fneg (contact-constraint-point-normal-mass ,cpj))
                                        (f+ (f* mass-scale vn) velocity-bias))
                                    (f* impulse-scale (contact-constraint-point-normal-impulse ,cpj)))
                                (fneg (contact-constraint-point-normal-impulse ,cpj)))))
                  (setf (contact-constraint-point-normal-impulse ,cpj)
                        (f+ (contact-constraint-point-normal-impulse ,cpj) impulse)
                        (contact-constraint-point-total-normal-impulse ,cpj)
                        (f+ (contact-constraint-point-total-normal-impulse ,cpj) impulse)
                        ,(nth j imp) impulse)
                  ;; These accumulators are not used until the loop is done.
                  (setf normal-impulse (f+ normal-impulse impulse)
                        angular-a (f+ angular-a (f* impulse ,rnaj))
                        angular-b (f+ angular-b (f* impulse ,rnbj)))))))
       (vlet* (((p v2) (v2-scale normal-impulse (contact-constraint-normal constraint))))
         (%cs-store-velocities
          (v2-mul-sub (%cs-v sa oa) (contact-constraint-inv-mass-a constraint) p)
          (f- (%cs-w sa oa) (f* (contact-constraint-inv-i-a constraint) angular-a))
          (v2-mul-add (%cs-v sb ob) (contact-constraint-inv-mass-b constraint) p)
          (f+ (%cs-w sb ob) (f* (contact-constraint-inv-i-b constraint) angular-b)))))))

(defun push-contacts-overflow (context)
  "b2PushContacts_Overflow: solve the non-penetration constraints with the soft
bias (no friction, no restitution): the useBias pass of a sub-step."
  (declare (type step-context context))
  (declare #.*optimize-hot*)
  (with-arithmetic (:f32)
    (%cs-overflow-setup (constraints contact-count states world) context
      (let ((inv-h (step-context-inv-h context))
            (contact-speed (world-contact-speed world)))
        (dotimes (i contact-count)
          (let ((constraint (contact-constraint-array-ref constraints i)))
            (%cs-with-states (constraint states)
              (let ((vnc (v2-dot (v2- (%cs-v sb ob) (%cs-v sa oa)) (contact-constraint-normal constraint))))
                (b2-assert (<= 1 (contact-constraint-point-count constraint) 2))
                (if (= (contact-constraint-point-count constraint) 1)
                    (%cs-push-points 1)
                    (%cs-push-points 2))))))))
    nil))

(defmacro %cs-solve-points (n)
  "The point loops of b2SolveContacts_Overflow for N points (normal, rolling
resistance, friction), then the velocity update. Expands inside
SOLVE-CONTACTS-OVERFLOW."
  (let ((cp (%cs-syms "CP" n))
        (rna (%cs-syms "RNA" n)) (rnb (%cs-syms "RNB" n))
        (rta (%cs-syms "RTA" n)) (rtb (%cs-syms "RTB" n))
        (ni (%cs-syms "NORMAL-IMPULSE" n)) (ti (%cs-syms "TANGENT-IMPULSE" n)))
    (flet ((each (fn) (loop for j below n append (funcall fn j))))
      `(let* (,@(each (lambda (j)
                        `((,(nth j cp) ,(if (= j 0)
                                            '(contact-constraint-point1 constraint)
                                            '(contact-constraint-point2 constraint))))))
              ;; Cache cross products
              ,@(each (lambda (j)
                        `((,(nth j rna) (v2-cross (contact-constraint-point-anchor-a ,(nth j cp)) normal))
                          (,(nth j rnb) (v2-cross (contact-constraint-point-anchor-b ,(nth j cp)) normal))
                          (,(nth j rta) (v2-cross (contact-constraint-point-anchor-a ,(nth j cp)) tangent))
                          (,(nth j rtb) (v2-cross (contact-constraint-point-anchor-b ,(nth j cp)) tangent)))))
              ,@(each (lambda (j) `((,(nth j ni) 0f0) (,(nth j ti) 0f0))))
              (total-normal-impulse 0f0)
              (rolling-impulse 0f0))
         (declare (type single-float total-normal-impulse rolling-impulse ,@ni ,@ti))
         ,@(each
            (lambda (j)
              (let ((cpj (nth j cp)) (rnaj (nth j rna)) (rnbj (nth j rnb)))
                `((let* (;; Compute current separation.
                         ;; This is subject to round-off error if the anchor is far from the body center of mass.
                         (s (%cs-current-separation ,cpj normal))
                         ;; Speculative bias, zero when overlapped.
                         (velocity-bias (if (> s 0f0) (f* s inv-h) 0f0))
                         ;; Relative normal velocity at contact.
                         (vn (f- (f+ vnc (f* (%cs-w sb ob) ,rnbj)) (f* (%cs-w sa oa) ,rnaj))))
                    (declare (type single-float s vn))
                    ;; This allows getting point 2 normal velocity with only one dependency.
                    ,@(loop for k below j
                            collect `(setf vn (f+ vn (f* (f+ (f+ (f+ ma mb) (f* (f* ia ,(nth k rna)) ,rnaj))
                                                             (f* (f* ib ,(nth k rnb)) ,rnbj))
                                                         ,(nth k ni)))))
                    (let ((impulse (max-float (f* (fneg (contact-constraint-point-normal-mass ,cpj))
                                                  (f+ vn velocity-bias))
                                              (fneg (contact-constraint-point-normal-impulse ,cpj)))))
                      (setf (contact-constraint-point-normal-impulse ,cpj)
                            (f+ (contact-constraint-point-normal-impulse ,cpj) impulse)
                            (contact-constraint-point-total-normal-impulse ,cpj)
                            (f+ (contact-constraint-point-total-normal-impulse ,cpj) impulse)
                            ,(nth j ni) impulse)
                      ;; This is used for rolling resistance
                      (setf total-normal-impulse
                            (f+ total-normal-impulse (contact-constraint-point-normal-impulse ,cpj)))))))))
         ;; Rolling resistance
         (let ((cdot (f- (%cs-w sb ob) (%cs-w sa oa))))
           (declare (type single-float cdot))
           ,@(each (lambda (j)
                     `((setf cdot (f+ cdot (f* (f+ (f* ia ,(nth j rna)) (f* ib ,(nth j rnb))) ,(nth j ni)))))))
           (let* ((lam (contact-constraint-rolling-impulse constraint))
                  (max-lam (f* (contact-constraint-rolling-resistance constraint) total-normal-impulse)))
             (setf (contact-constraint-rolling-impulse constraint)
                   (clamp (f- lam (f* (contact-constraint-rolling-mass constraint) cdot))
                          (fneg max-lam) max-lam))
             (setf rolling-impulse (f- (contact-constraint-rolling-impulse constraint) lam))))
         ;; Friction
         ,@(each
            (lambda (j)
              (let ((cpj (nth j cp)) (rtaj (nth j rta)) (rtbj (nth j rtb)))
                `((let ((vt (f+ (f- (f+ vtc (f* (%cs-w sb ob) ,rtbj)) (f* (%cs-w sa oa) ,rtaj))
                                (f* (f+ (f* ia ,rtaj) (f* ib ,rtbj)) rolling-impulse))))
                    (declare (type single-float vt))
                    ,@(loop for k below n
                            collect `(setf vt (f+ vt (f* (f+ (f* (f* ia ,rtaj) ,(nth k rna))
                                                             (f* (f* ib ,rtbj) ,(nth k rnb)))
                                                         ,(nth k ni)))))
                    ,@(loop for k below j
                            collect `(setf vt (f+ vt (f* (f+ (f+ (f+ ma mb) (f* (f* ia ,(nth k rta)) ,rtaj))
                                                             (f* (f* ib ,(nth k rtb)) ,rtbj))
                                                         ,(nth k ti)))))
                    ;; clamp the accumulated force
                    (let* ((max-friction (f* (contact-constraint-friction constraint)
                                             (contact-constraint-point-normal-impulse ,cpj)))
                           (impulse (clamp (f* (fneg (contact-constraint-point-tangent-mass ,cpj)) vt)
                                           (f- (fneg max-friction) (contact-constraint-point-tangent-impulse ,cpj))
                                           (f- max-friction (contact-constraint-point-tangent-impulse ,cpj)))))
                      (setf (contact-constraint-point-tangent-impulse ,cpj)
                            (f+ (contact-constraint-point-tangent-impulse ,cpj) impulse)
                            ,(nth j ti) impulse)))))))
         (let ((normal-impulse 0f0)
               (tangent-impulse 0f0)
               (angular-a rolling-impulse)
               (angular-b rolling-impulse))
           (declare (type single-float normal-impulse tangent-impulse angular-a angular-b))
           ,@(each (lambda (j)
                     `((setf normal-impulse (f+ normal-impulse ,(nth j ni))
                             tangent-impulse (f+ tangent-impulse ,(nth j ti))
                             angular-a (f+ angular-a (f+ (f* ,(nth j ni) ,(nth j rna)) (f* ,(nth j ti) ,(nth j rta))))
                             angular-b (f+ angular-b (f+ (f* ,(nth j ni) ,(nth j rnb)) (f* ,(nth j ti) ,(nth j rtb))))))))
           (vlet* (((p v2) (v2+ (v2-scale normal-impulse normal) (v2-scale tangent-impulse tangent))))
             (%cs-store-velocities (v2-mul-sub (%cs-v sa oa) ma p)
                                   (f- (%cs-w sa oa) (f* ia angular-a))
                                   (v2-mul-add (%cs-v sb ob) mb p)
                                   (f+ (%cs-w sb ob) (f* ib angular-b)))))))))

(defun solve-contacts-overflow (context)
  "b2SolveContacts_Overflow: solve the overflow contacts with friction and
rolling resistance and only the speculative bias (the relax pass)."
  (declare (type step-context context))
  (declare #.*optimize-hot*)
  (with-arithmetic (:f32)
    (%cs-overflow-setup (constraints contact-count states world) context
      (let ((inv-h (step-context-inv-h context)))
        (dotimes (i contact-count)
          (let* ((constraint (contact-constraint-array-ref constraints i))
                 (ma (contact-constraint-inv-mass-a constraint))
                 (ia (contact-constraint-inv-i-a constraint))
                 (mb (contact-constraint-inv-mass-b constraint))
                 (ib (contact-constraint-inv-i-b constraint)))
            (%cs-with-states (constraint states)
              (vlet* (((normal v2) (contact-constraint-normal constraint))
                      ((tangent v2) (v2-right-perp normal))
                      ((dv v2) (v2- (%cs-v sb ob) (%cs-v sa oa)))
                      (vnc (v2-dot dv normal))
                      ;; vt = dot(vrB - sB * tangent - (vrA + sA * tangent), tangent)
                      ;;    = dot(vrB - vrA, tangent) - (sA + sB)
                      (vtc (f- (v2-dot dv tangent) (contact-constraint-tangent-speed constraint))))
                (b2-assert (<= 1 (contact-constraint-point-count constraint) 2))
                (if (= (contact-constraint-point-count constraint) 1)
                    (%cs-solve-points 1)
                    (%cs-solve-points 2))))))))
    nil))

(defun apply-restitution-overflow (context)
  "b2ApplyRestitution_Overflow: Poisson kinetic restitution on the overflow
contacts whose relative approach speed exceeds the restitution threshold."
  (declare (type step-context context))
  (declare #.*optimize-hot*)
  (with-arithmetic (:f32)
    (%cs-overflow-setup (constraints contact-count states world) context
      (let ((threshold (world-restitution-threshold world))
            (inv-h (step-context-inv-h context))
            (propagate (world-enable-restitution-propagation world)))
        (dotimes (i contact-count)
          (let ((constraint (contact-constraint-array-ref constraints i)))
            (unless (and (not propagate) (= (contact-constraint-restitution constraint) 0f0))
              (%cs-with-states (constraint states)
                (vlet* ((ma (contact-constraint-inv-mass-a constraint))
                        (ia (contact-constraint-inv-i-a constraint))
                        (mb (contact-constraint-inv-mass-b constraint))
                        (ib (contact-constraint-inv-i-b constraint))
                        ((va v2) (%cs-v sa oa))
                        (wa (%cs-w sa oa))
                        ((vb v2) (%cs-v sb ob))
                        (wb (%cs-w sb ob))
                        ((normal v2) (contact-constraint-normal constraint))
                        (restitution (contact-constraint-restitution constraint))
                        (point-count (contact-constraint-point-count constraint)))
                  (declare (type single-float va.x va.y wa vb.x vb.y wb) (type (integer 0 2) point-count))
                  (dotimes (j point-count)
                    (let* ((cp (contact-constraint-point-ref constraint j))
                           ;; The total normal impulse is 0 for speculative points.
                           (compression-impulse (f- (contact-constraint-point-total-normal-impulse cp)
                                                    (contact-constraint-point-restitution-impulse cp)))
                           (armed (and (> restitution 0f0)
                                       (< (contact-constraint-point-relative-velocity cp) (fneg threshold))
                                       (> compression-impulse 0f0)))
                           (velocity-bias
                             (if armed
                                 (f* restitution (contact-constraint-point-relative-velocity cp))
                                 (let ((s (%cs-current-separation cp normal)))
                                   (if (> s 0f0) (f* s inv-h) 0f0))))
                           (vn (vlet* (((ra v2) (contact-constraint-point-anchor-a cp))
                                       ((rb v2) (contact-constraint-point-anchor-b cp)))
                                 (v2-dot (v2- (v2+ vb (v2-cross-sv wb rb))
                                              (v2+ va (v2-cross-sv wa ra)))
                                         normal)))
                           (impulse (f* (fneg (contact-constraint-point-normal-mass cp))
                                        (f+ vn velocity-bias)))
                           (new-impulse (max-float (f+ (contact-constraint-point-normal-impulse cp) impulse)
                                                   0f0)))
                      (declare (type single-float impulse))
                      (setf impulse (f- new-impulse (contact-constraint-point-normal-impulse cp)))
                      (let ((approach-impulse
                              (min-float (max-float (f* (fneg (contact-constraint-point-normal-mass cp)) vn)
                                                    0f0)
                                         (max-float impulse 0f0))))
                        (when armed
                          ;; Poisson kinetic restitution guarantees no energy gain.
                          (let ((allowance (f- (f* restitution (f+ compression-impulse approach-impulse))
                                               (contact-constraint-point-restitution-impulse cp))))
                            (setf impulse (min-float impulse (f+ approach-impulse (max-float allowance 0f0))))))
                        (setf (contact-constraint-point-normal-impulse cp)
                              (f+ (contact-constraint-point-normal-impulse cp) impulse)
                              (contact-constraint-point-restitution-impulse cp)
                              (f+ (contact-constraint-point-restitution-impulse cp)
                                  (f- impulse approach-impulse))
                              (contact-constraint-point-total-normal-impulse cp)
                              (f+ (contact-constraint-point-total-normal-impulse cp) impulse))
                        (vlet* (((p v2) (v2-scale impulse normal)))
                          (setf va (v2-mul-sub va ma p)
                                wa (f- wa (f* ia (v2-cross (contact-constraint-point-anchor-a cp) p)))
                                vb (v2-mul-add vb mb p)
                                wb (f+ wb (f* ib (v2-cross (contact-constraint-point-anchor-b cp) p))))))))
                  (%cs-store-velocities va wa vb wb))))))))
    nil))

(defun store-impulses-overflow (context)
  "b2StoreImpulses_Overflow: copy the overflow constraints' impulses back to
the contact sims' manifolds (for warm starting the next step) and flag hit
events in worker 0's task context."
  (declare (type step-context context))
  (declare #.*optimize-hot*)
  (with-arithmetic (:f32)
    (let* ((world (the world (step-context-world context)))
           (color (graph-color (the constraint-graph (step-context-graph context)) +overflow-index+))
           (constraints (the contact-constraint-array (graph-color-overflow-constraints color)))
           (contact-sims (graph-color-contact-sims color))
           (task-context (task-context-array-ref (world-task-contexts world) 0))
           (hit-event-bit-set (task-context-hit-event-bit-set task-context))
           (contact-count (contact-sim-array-count contact-sims))
           (neg-hit-threshold (fneg (world-hit-event-threshold world)))
           (has-hit-events (task-context-has-hit-events task-context)))
      (dotimes (i contact-count)
        (let* ((constraint (contact-constraint-array-ref constraints i))
               (contact-sim (contact-sim-array-ref contact-sims i))
               (manifold (contact-sim-manifold contact-sim))
               (point-count (manifold-point-count manifold)))
          (declare (type (integer 0 2) point-count))
          (dotimes (j point-count)
            (let ((mp (if (= j 0) (manifold-point1 manifold) (manifold-point2 manifold)))
                  (cp (contact-constraint-point-ref constraint j)))
              (setf (manifold-point-normal-impulse mp) (contact-constraint-point-normal-impulse cp)
                    (manifold-point-tangent-impulse mp) (contact-constraint-point-tangent-impulse cp)
                    (manifold-point-total-normal-impulse mp)
                    (contact-constraint-point-total-normal-impulse cp))))
          (when (logtest (contact-sim-sim-flags contact-sim) +sim-enable-hit-event+)
            (dotimes (j point-count)
              (let ((mp (if (= j 0) (manifold-point1 manifold) (manifold-point2 manifold))))
                ;; Need to check total impulse because the point may be speculative and not colliding
                (when (and (< (manifold-point-normal-velocity mp) neg-hit-threshold)
                           (> (manifold-point-total-normal-impulse mp) 0f0))
                  (set-bit hit-event-bit-set (contact-sim-contact-id contact-sim))
                  (setf has-hit-events t)
                  (return)))))
          (setf (manifold-rolling-impulse manifold) (contact-constraint-rolling-impulse constraint))))
      (setf (task-context-has-hit-events task-context) has-hit-events)))
  nil)

;;; ----------------------------------------------------------------------
;;; Wide dispatch: b2PrepareContacts_Wide ... b2StoreImpulses_Wide and
;;; b2GetWideContactConstraintByteCount (contact_solver.c) pick the W4 or W8
;;; kernel by the world's SIMD width. The kernels and this dispatch live
;;; together in contact-solver-wide.lisp (PREPARE-CONTACTS-WIDE etc.), so they
;;; are not defined here.
