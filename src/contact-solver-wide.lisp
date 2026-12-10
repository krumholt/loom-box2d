;;;; contact-solver-wide.lisp -- the wide (SIMD) contact solver
;;;;   (contact_solver_wide.inl as instantiated by contact_solver_w4.c and
;;;;   contact_solver_w8.c, the b2*_Wide dispatchers and
;;;;   b2GetWideContactConstraintByteCount of contact_solver.c, and the SIMD
;;;;   width selection of simd.c).
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; ONE SOURCE, TWO WIDTHS. Each stage is written once and compiled by
;;;; loom-math's DEFINE-WIDE-FUNCTION into NAME/8 (AVX2, 8 lanes: box2d's
;;;; b2*_WideW8) and NAME/4 (plain SSE, 4 lanes: b2*_WideW4). NAME itself is
;;;; box2d's b2*_Wide dispatcher: it selects the instance from the world's SIMD
;;;; width (WORLD-SIMD-WIDTH, set from GET-SIMD-WIDTH or the SSE2 fallback), as
;;;; contact_solver.c does, not from loom-math's *WIDE-LANES*, because the wide
;;;; constraint layout of a step depends on that width (b2BeginSolve).
;;;;
;;;; Storage (DATA-MODEL.md 4.10): one AoSoA float array of blocks of 35 fields
;;;; x lanes, block 0 at float offset 4, and a parallel int32 array of base-1
;;;; body indices (0 = static). Block numbers here are box2d's wide constraint
;;;; indices: global (as in prepare and store, which walk the contact prepare
;;;; spans) or, in the color stages, (graph-color-wide-constraint-start color)
;;;; + block start index (C: color->wideConstraints + startIndex).
;;;;
;;;; Bit-exact to box2d: b2MulAddW / b2MulSubW are unfused at this revision
;;;; (WMUL-ADD / WMUL-SUB); min, max, blend, compare and negation follow the
;;;; SSE / AVX intrinsics operand for operand (loom-math FMIN / FMAX / WBLEND /
;;;; W> / FNEG). The 8-wide AVX2 build computes b2MulAddW as mul(b, c) + a and
;;;; the 4-wide one as a + mul(b, c); IEEE addition is commutative, so both
;;;; equal WMUL-ADD (only the payload of a NaN + NaN sum could differ).
;;;;
;;;; 256-bit code and scalar floats do not mix (loom-math DESIGN.md): the
;;;; prepare stage fills each block's lanes with scalar stores from the contact
;;;; sims and only then runs its wide part, ending it with VZEROUPPER, before
;;;; the next block's scalar fill and the scalar write-back of normal
;;;; velocities. Run-time scalars a stage splats (inv_h, softness, ...) are
;;;; written into a small stack-allocated float vector first and broadcast from
;;;; memory inside the wide code. C's transposing manifold gathers (b2LoadU +
;;;; unpack / permute) are replaced by these scalar lane stores: they only move
;;;; bits, so results are identical.

(in-package #:loom-box2d)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(get-simd-width set-simd-width is-avx2-available
            get-wide-contact-constraint-byte-count
            prepare-contacts-wide prepare-contacts-wide/4 prepare-contacts-wide/8
            warm-start-contacts-wide warm-start-contacts-wide/4 warm-start-contacts-wide/8
            push-contacts-wide push-contacts-wide/4 push-contacts-wide/8
            solve-contacts-wide solve-contacts-wide/4 solve-contacts-wide/8
            apply-restitution-wide apply-restitution-wide/4 apply-restitution-wide/8
            store-impulses-wide store-impulses-wide/4 store-impulses-wide/8)))

(declaim #.*optimize-default*)

;;; ======================================================================
;;; SIMD width (simd.c)

(defvar *simd-width* 0
  "b2_simdWidth: 0 until detected or set, then 4 or 8. Global, as in box2d.")
(declaim (type (member 0 4 8) *simd-width*))

(defun %detect-simd-width* ()
  "b2DetectSIMDWidth: 8 when the CPU has AVX2 (box2d checks CPUID and XGETBV
itself; sb-simd does the same), else 4."
  (if (sb-simd-internals:instruction-set-available-p
       (sb-simd-internals:find-instruction-set :avx2))
      8 4))

(defun get-simd-width ()
  "b2GetSIMDWidth: the SIMD width new worlds use (4 or 8), detected on first use."
  (let ((width *simd-width*))
    (when (= width 0)
      (setf width (%detect-simd-width*)
            *simd-width* width))
    width))

(defun is-avx2-available ()
  "b2IsAVX2Available"
  (= (%detect-simd-width*) 8))

(defun set-simd-width (width)
  "b2SetSIMDWidth: force the width used by worlds created afterwards (0 resets
to detection). 8 falls back to 4 without AVX2."
  (declare (type (member 0 4 8) width))
  (b2-assert (member width '(0 4 8)))
  (when (and (= width 8) (/= (%detect-simd-width*) 8))
    (setf width 4))
  (setf *simd-width* width)
  (values))

(defun get-wide-contact-constraint-byte-count (simd-width)
  "b2GetWideContactConstraintByteCount: sizeof(b2ContactConstraintWide) for
SIMD-WIDTH lanes (35 floats and 2 int32 indices per lane)."
  (declare (type (member 4 8) simd-width))
  (* simd-width 4 (+ +wide-contact-field-count+ 2)))

;;; ======================================================================
;;; Local wide helpers

(eval-when (:compile-toplevel :load-toplevel :execute)
  (defun %csw-lanes (env)
    "The lane count of the wide context ENV (4 or 8)."
    (macroexpand-1 '(wlanes) env)))

(defmacro %csw-splat-aref (array index &environment env)
  "b2SplatW of ARRAY[INDEX] (an F32-ARRAY element) without mixing scalar and
256-bit code: a VBROADCASTSS from memory in the 8-wide context, a plain SSE
load and shuffle in the 4-wide one. COORDINATOR: belongs in loom-math (a
width-generic broadcast-aref; f32.4-broadcast-aref is VEX and so not usable on
the SSE2 path)."
  (ecase (%csw-lanes env)
    (8 `(f32.8-broadcast-aref ,array ,index))
    (4 `(sb-simd-sse:f32.4 (aref ,array ,index)))))

(defmacro %csw-clean-upper (&body body &environment env)
  "BODY, then VZEROUPPER in the 8-wide context (WITH-CLEAN-UPPER); just BODY in
the 4-wide (SSE) one, which must not execute VEX instructions. COORDINATOR:
belongs in loom-math (a width-generic WITH-CLEAN-UPPER)."
  (if (eql (%csw-lanes env) 8)
      `(with-clean-upper ,@body)
      `(progn ,@body)))

(defmacro %csw-lane (floats base field lane)
  "Lane LANE of wide constraint FIELD in the block at float index BASE: a scalar place."
  `(aref ,floats (+ ,base (* ,(wide-contact-field-index field) (wlanes)) ,lane)))

(defmacro %define-wide-contact-task (name lambda-list &body body)
  "DEFINE-WIDE-FUNCTION NAME (NAME/8 and NAME/4 from one BODY), except that the
dispatcher NAME selects the instance by the world's SIMD width, as box2d's
b2*_Wide functions do (contact_solver.c). LAMBDA-LIST must contain CONTEXT, the
step context. COORDINATOR: loom-math's DEFINE-WIDE-FUNCTION could take the
dispatch form as an option instead of this rewrite of its expansion."
  (assert (member 'context lambda-list))
  (let ((expansion (macroexpand-1 `(define-wide-function ,name ,lambda-list ,@body)))
        (n8 (intern (format nil "~a/8" name) (symbol-package name)))
        (n4 (intern (format nil "~a/4" name) (symbol-package name)))
        (doc (when (stringp (first body)) (list (first body)))))
    (destructuring-bind (progn def8 def4 dispatch) expansion
      (assert (and (eq progn 'progn)
                   (eq (second def8) n8) (eq (second def4) n4)
                   (eq (first dispatch) 'defun) (eq (second dispatch) name)))
      `(progn
         ,def8
         ,def4
         (defun ,name ,lambda-list ,@doc
           (if (= 8 (world-simd-width (step-context-world context)))
               (,n8 ,@lambda-list)
               (,n4 ,@lambda-list)))))))

(defvar *%csw-zeros* (make-array 8 :element-type 'single-float :initial-element 0f0)
  "Zeros for the VEX zero lanes of %CSW-GATHER-VELOCITIES (never written).")
(declaim (type (simple-array single-float (8)) *%csw-zeros*))

(defmacro %csw-gather-velocities (states indices offset &environment env)
  "WGATHER-VELOCITIES, except that in the 8-wide context the zero vector of a
null lane is a VEX load from a zero array. loom-math's 8-wide expansion uses
(sb-simd-avx:f32.4 0f0), which compiles to a legacy-SSE XORPS: executed with
dirty upper halves (inside the 256-bit kernel) it costs an SSE/AVX transition
for every static body lane (it made warm start 4x slower than C).
COORDINATOR: belongs in loom-math (fix WGATHER-VELOCITIES' :f32.8 zero)."
  (if (/= (%csw-lanes env) 8)
      `(wgather-velocities ,states ,indices ,offset)
      (let ((s (gensym "S")) (v (gensym "V")) (o (gensym "O")) (zs (gensym "ZEROS"))
            (is (loop for k below 8 collect (gensym "I")))
            (as (loop for k below 8 collect (gensym "A")))
            (bs (loop for k below 4 collect (gensym "B")))
            (ts (loop for k below 4 collect (gensym "T"))))
        `(let* ((,s (the f32-array ,states)) (,v (the s32-array ,indices)) (,o (the index ,offset))
                (,zs (load-time-value *%csw-zeros* t))
                ,@(loop for i in is for k from 0 collect `(,i (aref ,v (+ ,o ,k))))
                ,@(loop for i in is for a in as
                        collect `(,a (if (= ,i 0)
                                         (sb-simd-avx:f32.4-aref ,zs 0)
                                         (sb-simd-avx:f32.4-aref ,s (* 8 (- ,i 1))))))
                ,@(loop for b in bs for lo in (subseq as 0 4) for hi in (subseq as 4)
                        collect `(,b (sb-simd-avx:f32.8-insert-f32.4 (sb-simd-avx:f32.8! ,lo) ,hi 1)))
                (,(first ts) (sb-simd-avx:f32.8-unpacklo ,(first bs) ,(second bs)))
                (,(second ts) (sb-simd-avx:f32.8-unpackhi ,(first bs) ,(second bs)))
                (,(third ts) (sb-simd-avx:f32.8-unpacklo ,(third bs) ,(fourth bs)))
                (,(fourth ts) (sb-simd-avx:f32.8-unpackhi ,(third bs) ,(fourth bs))))
           (declare (type (simple-array single-float (8)) ,zs))
           (values (sb-simd-avx:f32.8-shuffle ,(first ts) ,(third ts) #x44)
                   (sb-simd-avx:f32.8-shuffle ,(first ts) ,(third ts) #xEE)
                   (sb-simd-avx:f32.8-shuffle ,(second ts) ,(fourth ts) #x44)
                   (sb-simd-avx:f32.8-shuffle ,(second ts) ,(fourth ts) #xEE))))))

(defmacro %csw-prefetch-bodies (states indices offset)
  "b2PrefetchBodies: prefetch the body states of the (WLANES) base-1 indices at
OFFSET. box2d prefetches states[-1] for a null index; that would be the array
header here, so it prefetches state 0 instead (a hint, no effect on results)."
  (let ((s (gensym "S")) (v (gensym "V")) (o (gensym "O")) (k (gensym "K")))
    `(let ((,s ,states) (,v ,indices) (,o ,offset))
       (declare (type f32-array ,s) (type s32-array ,v) (type index ,o))
       (dotimes (,k (wlanes))
         (prefetch ,s (* ,+body-state-stride+ (max 0 (- (aref ,v (+ ,o ,k)) 1))))))))

;;; ======================================================================
;;; Prepare

(%define-wide-contact-task prepare-contacts-wide (block context)
  "b2PrepareContacts_Wide (b2PrepareContacts_WideW4 / _WideW8): fill the wide
constraints [start, start + count) of the flat wide range from the contact sims
of the colors (through the step context's contact prepare spans), compute
effective masses, scale the warm-start impulses, and sample the relative
normal velocity (into the manifold points) where hit events or restitution
need it. Sets the step context's ANY-RESTITUTION. Padding lanes read box2d's
zero contact sim; their body indices stay as the tail-block memset left them."
  (declare (type solver-block block) (type step-context context) #.*optimize-hot*)
  (let* ((world (step-context-world context))
         (states (step-context-states context))
         (spans (step-context-contact-prepare-spans context))
         (floats (step-context-wide-contact-constraints context))
         (indices (step-context-wide-contact-indices context))
         (warm-starting (world-enable-warm-starting world))
         (any-restitution nil)
         (wide-index (solver-block-start-index block))
         (end-wide-index (+ wide-index (solver-block-count block)))
         (color-index 0)
         ;; [0, lanes): point counts; [lanes, 2 lanes): separation floors;
         ;; 2 lanes: B2_TOI_RIGID_SEPARATION_LIMIT
         (scratch (make-array #.(+ (* 2 8) 1) :element-type 'single-float))
         (toi-rigid-separation (* 0.01f0 (linear-slop))))
    (declare (type f32-array states floats scratch) (type s32-array indices)
             (type fixnum wide-index end-wide-index color-index)
             (dynamic-extent scratch))
    (setf (aref scratch (* 2 (wlanes))) (- (linear-slop)))
    ;; find the color of the start index (linear search, as box2d)
    (loop while (<= (contact-span-start (svref spans (1+ color-index))) wide-index)
          do (incf color-index))
    (loop while (< wide-index end-wide-index) do
      (let* ((span (svref spans color-index))
             (color-wide-start (contact-span-start span))
             (color-wide-end (min (contact-span-start (svref spans (1+ color-index))) end-wide-index))
             (color-contact-count (contact-span-count span))
             (sims (contact-span-contacts span)))
        (declare (type fixnum color-wide-start color-wide-end color-contact-count))
        (b2-validate (= (- (contact-span-start (svref spans (1+ color-index))) color-wide-start)
                        (if (> color-contact-count 0)
                            (1+ (floor (1- color-contact-count) (wlanes)))
                            0)))
        (loop while (< wide-index color-wide-end) do
          (let* ((base (wide-contact-block-base wide-index))
                 (ia (wide-contact-index-a wide-index))
                 (ib (wide-contact-index-b wide-index))
                 (first-contact (* (wlanes) (- wide-index color-wide-start)))
                 (hit-events 0)
                 (toi-flags 0))
            (declare (type index base ia ib) (type fixnum first-contact) (type u32 hit-events toi-flags))
            ;; Scalar pass: the lanes of this block (B2_GATHER_LANES and the
            ;; manifold point gathers), outside any 256-bit code.
            (dotimes (lane (wlanes))
              (let ((contact-index (+ first-contact lane)))
                (if (< contact-index color-contact-count)
                    (let* ((c (contact-sim-array-ref sims contact-index))
                           (m (contact-sim-manifold c))
                           (p1 (manifold-point1 m))
                           (p2 (manifold-point2 m))
                           (sim-flags (contact-sim-sim-flags c)))
                      ;; index base-1
                      (setf (aref indices (+ ia lane)) (1+ (decode-awake-index (contact-sim-encoded-body-sim-a c)))
                            (aref indices (+ ib lane)) (1+ (decode-awake-index (contact-sim-encoded-body-sim-b c))))
                      (setf hit-events (logior hit-events (logand sim-flags +sim-enable-hit-event+))
                            toi-flags (logior toi-flags (logand sim-flags +sim-had-time-of-impact+)))
                      (b2-validate
                       (let ((bodies (world-bodies world)))
                         (and (= (contact-sim-encoded-body-sim-a c)
                                 (encode-body-sim-index (body-array-ref bodies (contact-sim-body-id-a c))))
                              (= (contact-sim-encoded-body-sim-b c)
                                 (encode-body-sim-index (body-array-ref bodies (contact-sim-body-id-b c)))))))
                      (setf (%csw-lane floats base :inv-mass-a lane) (contact-sim-inv-mass-a c)
                            (%csw-lane floats base :inv-mass-b lane) (contact-sim-inv-mass-b c)
                            (%csw-lane floats base :inv-i-a lane) (contact-sim-inv-i-a c)
                            (%csw-lane floats base :inv-i-b lane) (contact-sim-inv-i-b c)
                            (%csw-lane floats base :normal-x lane) (manifold-normal.x m)
                            (%csw-lane floats base :normal-y lane) (manifold-normal.y m)
                            (%csw-lane floats base :friction lane) (contact-sim-friction c)
                            (%csw-lane floats base :tangent-speed lane) (contact-sim-tangent-speed c)
                            (%csw-lane floats base :rolling-resistance lane) (contact-sim-rolling-resistance c)
                            (%csw-lane floats base :rolling-impulse lane) (manifold-rolling-impulse m)
                            (%csw-lane floats base :restitution lane) (contact-sim-restitution c)
                            (%csw-lane floats base :anchor-a1-x lane) (manifold-point-anchor-a.x p1)
                            (%csw-lane floats base :anchor-a1-y lane) (manifold-point-anchor-a.y p1)
                            (%csw-lane floats base :anchor-b1-x lane) (manifold-point-anchor-b.x p1)
                            (%csw-lane floats base :anchor-b1-y lane) (manifold-point-anchor-b.y p1)
                            (%csw-lane floats base :base-separation1 lane) (manifold-point-separation p1)
                            (%csw-lane floats base :normal-impulse1 lane) (manifold-point-normal-impulse p1)
                            (%csw-lane floats base :tangent-impulse1 lane) (manifold-point-tangent-impulse p1)
                            (%csw-lane floats base :anchor-a2-x lane) (manifold-point-anchor-a.x p2)
                            (%csw-lane floats base :anchor-a2-y lane) (manifold-point-anchor-a.y p2)
                            (%csw-lane floats base :anchor-b2-x lane) (manifold-point-anchor-b.x p2)
                            (%csw-lane floats base :anchor-b2-y lane) (manifold-point-anchor-b.y p2)
                            (%csw-lane floats base :base-separation2 lane) (manifold-point-separation p2)
                            (%csw-lane floats base :normal-impulse2 lane) (manifold-point-normal-impulse p2)
                            (%csw-lane floats base :tangent-impulse2 lane) (manifold-point-tangent-impulse p2))
                      (setf (aref scratch lane) (float (manifold-point-count m) 1f0)
                            (aref scratch (+ (wlanes) lane))
                            (if (/= 0 (logand sim-flags +sim-had-time-of-impact+))
                                toi-rigid-separation
                                (- most-positive-single-float))))
                    ;; b2_zeroContactSim
                    (progn
                      (setf (%csw-lane floats base :inv-mass-a lane) 0f0
                            (%csw-lane floats base :inv-mass-b lane) 0f0
                            (%csw-lane floats base :inv-i-a lane) 0f0
                            (%csw-lane floats base :inv-i-b lane) 0f0
                            (%csw-lane floats base :normal-x lane) 0f0
                            (%csw-lane floats base :normal-y lane) 0f0
                            (%csw-lane floats base :friction lane) 0f0
                            (%csw-lane floats base :tangent-speed lane) 0f0
                            (%csw-lane floats base :rolling-resistance lane) 0f0
                            (%csw-lane floats base :rolling-impulse lane) 0f0
                            (%csw-lane floats base :restitution lane) 0f0
                            (%csw-lane floats base :anchor-a1-x lane) 0f0
                            (%csw-lane floats base :anchor-a1-y lane) 0f0
                            (%csw-lane floats base :anchor-b1-x lane) 0f0
                            (%csw-lane floats base :anchor-b1-y lane) 0f0
                            (%csw-lane floats base :base-separation1 lane) 0f0
                            (%csw-lane floats base :normal-impulse1 lane) 0f0
                            (%csw-lane floats base :tangent-impulse1 lane) 0f0
                            (%csw-lane floats base :anchor-a2-x lane) 0f0
                            (%csw-lane floats base :anchor-a2-y lane) 0f0
                            (%csw-lane floats base :anchor-b2-x lane) 0f0
                            (%csw-lane floats base :anchor-b2-y lane) 0f0
                            (%csw-lane floats base :base-separation2 lane) 0f0
                            (%csw-lane floats base :normal-impulse2 lane) 0f0
                            (%csw-lane floats base :tangent-impulse2 lane) 0f0)
                      (setf (aref scratch lane) 0f0
                            (aref scratch (+ (wlanes) lane)) (- most-positive-single-float))))))
            ;; Wide pass over the block. Returns whether the normal velocities
            ;; were sampled, and whether any lane has restitution.
            (multiple-value-bind (sampled have-restitution)
                (%csw-clean-upper
                  (let ((zero (wzero))
                        (one (fconst 1))
                        (warm-start-scale (if warm-starting (fconst 1) (fconst 0))))
                    (setf (wcref floats base :rolling-impulse)
                          (f* warm-start-scale (wcref floats base :rolling-impulse)))
                    (vlet* (((normal v2) (wcv2-ref floats base :normal-x))
                            ((tangent v2) (v2-right-perp normal))
                            (two-point-mask (w> (wref scratch 0) one)))
                      (macrolet ((prepare-point (a b sep ni ti tni rv ri nm tm)
                                   `(progn
                                      ;; Separation tweak to make contacts more rigid after a TOI event.
                                      (when (/= toi-flags 0)
                                        (let* ((separation (wcref floats base ,sep))
                                               (lift-mask (w> separation (%csw-splat-aref scratch (* 2 (wlanes))))))
                                          (setf (wcref floats base ,sep)
                                                (wblend separation
                                                        (fmax separation (wref scratch (wlanes)))
                                                        lift-mask))))
                                      (let ((offset (v2-dot (v2- (wcv2-ref floats base ,b) (wcv2-ref floats base ,a))
                                                            normal)))
                                        (setf (wcref floats base ,sep) (f- (wcref floats base ,sep) offset)))
                                      (setf (wcref floats base ,ni) (f* warm-start-scale (wcref floats base ,ni))
                                            (wcref floats base ,ti) (f* warm-start-scale (wcref floats base ,ti))
                                            (wcref floats base ,tni) zero
                                            (wcref floats base ,rv) zero
                                            (wcref floats base ,ri) zero)
                                      ;; Effective mass along normal.
                                      (let* ((rn-a (v2-cross (wcv2-ref floats base ,a) normal))
                                             (rn-b (v2-cross (wcv2-ref floats base ,b) normal))
                                             (k (f+ (wcref floats base :inv-mass-a) (wcref floats base :inv-mass-b)))
                                             (k (wmul-add k (wcref floats base :inv-i-a) (f* rn-a rn-a)))
                                             (k (wmul-add k (wcref floats base :inv-i-b) (f* rn-b rn-b))))
                                        (setf (wcref floats base ,nm) (wblend zero (f/ one k) (w> k zero))))
                                      ;; Effective mass along tangent.
                                      (let* ((rt-a (v2-cross (wcv2-ref floats base ,a) tangent))
                                             (rt-b (v2-cross (wcv2-ref floats base ,b) tangent))
                                             (k (f+ (wcref floats base :inv-mass-a) (wcref floats base :inv-mass-b)))
                                             (k (wmul-add k (wcref floats base :inv-i-a) (f* rt-a rt-a)))
                                             (k (wmul-add k (wcref floats base :inv-i-b) (f* rt-b rt-b))))
                                        (setf (wcref floats base ,tm) (wblend zero (f/ one k) (w> k zero))))))
                                 (relative-velocity (a b rv)
                                   `(vlet* (((ra v2) (wcv2-ref floats base ,a))
                                            ((rb v2) (wcv2-ref floats base ,b))
                                            (dvx (f- (f- bb.vx (f* bb.w rb.y)) (f- ba.vx (f* ba.w ra.y))))
                                            (dvy (f- (f+ bb.vy (f* bb.w rb.x)) (f+ ba.vy (f* ba.w ra.x)))))
                                      (setf (wcref floats base ,rv)
                                            (f+ (f* dvx (wcref floats base :normal-x))
                                                (f* dvy (wcref floats base :normal-y)))))))
                        (prepare-point :anchor-a1-x :anchor-b1-x :base-separation1 :normal-impulse1
                                       :tangent-impulse1 :total-normal-impulse1 :relative-velocity1
                                       :restitution-impulse1 :normal-mass1 :tangent-mass1)
                        (prepare-point :anchor-a2-x :anchor-b2-x :base-separation2 :normal-impulse2
                                       :tangent-impulse2 :total-normal-impulse2 :relative-velocity2
                                       :restitution-impulse2 :normal-mass2 :tangent-mass2)
                        ;; Zero effective mass on lanes that only have one point.
                        (setf (wcref floats base :normal-mass2)
                              (wblend zero (wcref floats base :normal-mass2) two-point-mask)
                              (wcref floats base :tangent-mass2)
                              (wblend zero (wcref floats base :tangent-mass2) two-point-mask))
                        ;; Only sample contact point normal velocity if needed.
                        (let ((have-restitution (wany-true-p (w> (wcref floats base :restitution) zero))))
                          (if (or (/= hit-events 0) have-restitution)
                              (vlet* (((ba body-velocity) (%csw-gather-velocities states indices ia))
                                      ((bb body-velocity) (%csw-gather-velocities states indices ib)))
                                (relative-velocity :anchor-a1-x :anchor-b1-x :relative-velocity1)
                                (relative-velocity :anchor-a2-x :anchor-b2-x :relative-velocity2)
                                (values t have-restitution))
                              (values nil have-restitution)))))))
              (when have-restitution
                (setf any-restitution t))
              ;; Scalar write-back of the sampled normal velocities. The
              ;; point-count checks keep box2d's zero contact sim untouched.
              (when sampled
                (dotimes (lane (wlanes))
                  (let ((contact-index (+ first-contact lane)))
                    (when (< contact-index color-contact-count)
                      (let* ((m (contact-sim-manifold (contact-sim-array-ref sims contact-index)))
                             (count (manifold-point-count m)))
                        (when (> count 0)
                          (setf (manifold-point-normal-velocity (manifold-point1 m))
                                (%csw-lane floats base :relative-velocity1 lane)))
                        (when (> count 1)
                          (setf (manifold-point-normal-velocity (manifold-point2 m))
                                (%csw-lane floats base :relative-velocity2 lane)))))))))
            (incf wide-index))))
      ;; advance to next color
      (incf color-index))
    (when any-restitution
      (setf (step-context-any-restitution context) 1))
    nil))

;;; ======================================================================
;;; Warm start

(%define-wide-contact-task warm-start-contacts-wide (block context)
  "b2WarmStartContacts_Wide (_WideW4 / _WideW8): apply the stored impulses of
the color's wide constraints [start, start + count) to the body velocities."
  (declare (type solver-block block) (type step-context context) #.*optimize-hot*)
  (let* ((states (step-context-states context))
         (floats (step-context-wide-contact-constraints context))
         (indices (step-context-wide-contact-indices context))
         (color (graph-color (step-context-graph context) (solver-block-color-index block)))
         (start (+ (graph-color-wide-constraint-start color) (solver-block-start-index block)))
         (end (+ start (solver-block-count block))))
    (declare (type f32-array states floats) (type s32-array indices) (type fixnum start end))
    (loop for i of-type fixnum from start below end do
      (let ((base (wide-contact-block-base i))
            (ia (wide-contact-index-a i))
            (ib (wide-contact-index-b i)))
        (declare (type index base ia ib))
        (when (< (+ i 1) end)
          (%csw-prefetch-bodies states indices (wide-contact-index-a (+ i 1)))
          (%csw-prefetch-bodies states indices (wide-contact-index-b (+ i 1))))
        ;; Warm starting only needs the velocities
        (vlet* (((ba body-velocity) (%csw-gather-velocities states indices ia))
                ((bb body-velocity) (%csw-gather-velocities states indices ib))
                (tangent-x (wcref floats base :normal-y))
                (tangent-y (f- (wzero) (wcref floats base :normal-x))))
          (macrolet ((warm-point (a b ni ti tni)
                       ;; fixed anchors
                       `(vlet* ((px (f+ (f* (wcref floats base ,ni) (wcref floats base :normal-x))
                                        (f* (wcref floats base ,ti) tangent-x)))
                                (py (f+ (f* (wcref floats base ,ni) (wcref floats base :normal-y))
                                        (f* (wcref floats base ,ti) tangent-y))))
                          (setf ba.w (wmul-sub ba.w (wcref floats base :inv-i-a)
                                               (v2-cross (wcv2-ref floats base ,a) (values px py)))
                                ba.vx (wmul-sub ba.vx (wcref floats base :inv-mass-a) px)
                                ba.vy (wmul-sub ba.vy (wcref floats base :inv-mass-a) py)
                                bb.w (wmul-add bb.w (wcref floats base :inv-i-b)
                                               (v2-cross (wcv2-ref floats base ,b) (values px py)))
                                bb.vx (wmul-add bb.vx (wcref floats base :inv-mass-b) px)
                                bb.vy (wmul-add bb.vy (wcref floats base :inv-mass-b) py))
                          (setf (wcref floats base ,tni)
                                (f+ (wcref floats base ,tni) (wcref floats base ,ni))))))
            (warm-point :anchor-a1-x :anchor-b1-x :normal-impulse1 :tangent-impulse1 :total-normal-impulse1)
            (warm-point :anchor-a2-x :anchor-b2-x :normal-impulse2 :tangent-impulse2 :total-normal-impulse2))
          (setf ba.w (wmul-sub ba.w (wcref floats base :inv-i-a) (wcref floats base :rolling-impulse))
                bb.w (wmul-add bb.w (wcref floats base :inv-i-b) (wcref floats base :rolling-impulse)))
          (wscatter-bodies states indices ia ba)
          (wscatter-bodies states indices ib bb))))
    nil))

;;; ======================================================================
;;; Solve with bias (push)

(%define-wide-contact-task push-contacts-wide (block context)
  "b2PushContacts_Wide (_WideW4 / _WideW8): the solve stage with bias (soft
contact, speculative bias, no friction) over the color's wide constraints
[start, start + count)."
  (declare (type solver-block block) (type step-context context) #.*optimize-hot*)
  (let* ((world (step-context-world context))
         (states (step-context-states context))
         (floats (step-context-wide-contact-constraints context))
         (indices (step-context-wide-contact-indices context))
         (color (graph-color (step-context-graph context) (solver-block-color-index block)))
         (start (+ (graph-color-wide-constraint-start color) (solver-block-start-index block)))
         (end (+ start (solver-block-count block)))
         ;; the scalars box2d splats: inv_h, -contactSpeed, then the dynamic and
         ;; static softness (bias rate is massScale * biasRate)
         (splats (make-array 8 :element-type 'single-float)))
    (declare (type f32-array states floats splats) (type s32-array indices) (type fixnum start end)
             (dynamic-extent splats))
    (vlet* (((cs softness) (step-context-contact-softness context))
            ((ss softness) (step-context-static-softness context)))
      (setf (aref splats 0) (step-context-inv-h context)
            (aref splats 1) (- (world-contact-speed world))
            (aref splats 2) (* cs.mass-scale cs.bias-rate)
            (aref splats 3) cs.mass-scale
            (aref splats 4) cs.impulse-scale
            (aref splats 5) (* ss.mass-scale ss.bias-rate)
            (aref splats 6) ss.mass-scale
            (aref splats 7) ss.impulse-scale))
    (loop for i of-type fixnum from start below end do
      (let ((base (wide-contact-block-base i))
            (ia (wide-contact-index-a i))
            (ib (wide-contact-index-b i)))
        (declare (type index base ia ib))
        (vlet* (((ba body-state) (wgather-bodies states indices ia))
                ((bb body-state) (wgather-bodies states indices ib))
                (zero (wzero))
                (soft-mask (wsoft-mask indices ia ib))
                (bias-rate (wblend (%csw-splat-aref splats 2) (%csw-splat-aref splats 5) soft-mask))
                (mass-scale (wblend (%csw-splat-aref splats 3) (%csw-splat-aref splats 6) soft-mask))
                (impulse-scale (wblend (%csw-splat-aref splats 4) (%csw-splat-aref splats 7) soft-mask))
                ((normal v2) (wcv2-ref floats base :normal-x))
                ((dp v2) (v2- (values bb.dpx bb.dpy) (values ba.dpx ba.dpy))))
          (macrolet ((bias (a b sep)
                       ;; velocity bias, mass scale, impulse scale of one point
                       `(vlet* (;; Moving anchors for current separation
                                ((rs-a v2) (rot-rotate (values ba.qc ba.qs) (wcv2-ref floats base ,a)))
                                ((rs-b v2) (rot-rotate (values bb.qc bb.qs) (wcv2-ref floats base ,b)))
                                ;; compute current separation
                                ((ds v2) (v2+ dp (v2- rs-b rs-a)))
                                (s (f+ (v2-dot normal ds) (wcref floats base ,sep)))
                                ;; Apply speculative bias if separation is greater than zero,
                                ;; otherwise apply soft constraint bias
                                (separated (w> s zero))
                                ;; Speculative bias - positive
                                (spec-bias (f* s (%csw-splat-aref splats 0)))
                                ;; Overlap bias - negative when overlapped
                                (overlap-bias (fmax (f* bias-rate s) (%csw-splat-aref splats 1))))
                          (values (wblend overlap-bias spec-bias separated)
                                  (wblend mass-scale (fconst 1) separated)
                                  (wblend impulse-scale zero separated)))))
            (multiple-value-bind (velocity-bias1 mass-scale1 impulse-scale1)
                (bias :anchor-a1-x :anchor-b1-x :base-separation1)
              (multiple-value-bind (velocity-bias2 mass-scale2 impulse-scale2)
                  (bias :anchor-a2-x :anchor-b2-x :base-separation2)
                (vlet* ((rn-a1 (v2-cross (wcv2-ref floats base :anchor-a1-x) normal))
                        (rn-b1 (v2-cross (wcv2-ref floats base :anchor-b1-x) normal))
                        (rn-a2 (v2-cross (wcv2-ref floats base :anchor-a2-x) normal))
                        (rn-b2 (v2-cross (wcv2-ref floats base :anchor-b2-x) normal))
                        (k21 (f+ (f+ (wcref floats base :inv-mass-a) (wcref floats base :inv-mass-b))
                                 (f+ (f* (f* (wcref floats base :inv-i-a) rn-a1) rn-a2)
                                     (f* (f* (wcref floats base :inv-i-b) rn-b1) rn-b2))))
                        (dn (v2-dot (v2- (values bb.vx bb.vy) (values ba.vx ba.vy)) normal))
                        (vn1 (f+ dn (f- (f* bb.w rn-b1) (f* ba.w rn-a1))))
                        (vn2 (f+ dn (f- (f* bb.w rn-b2) (f* ba.w rn-a2))))
                        (neg-impulse1 (f+ (f* (wcref floats base :normal-mass1)
                                              (f+ (f* mass-scale1 vn1) velocity-bias1))
                                          (f* impulse-scale1 (wcref floats base :normal-impulse1))))
                        (impulse1 (fmax (fneg neg-impulse1) (fneg (wcref floats base :normal-impulse1)))))
                  (setf (wcref floats base :normal-impulse1) (f+ (wcref floats base :normal-impulse1) impulse1)
                        (wcref floats base :total-normal-impulse1)
                        (f+ (wcref floats base :total-normal-impulse1) impulse1))
                  (setf vn2 (wmul-add vn2 k21 impulse1))
                  (vlet* ((neg-impulse2 (f+ (f* (wcref floats base :normal-mass2)
                                                (f+ (f* mass-scale2 vn2) velocity-bias2))
                                            (f* impulse-scale2 (wcref floats base :normal-impulse2))))
                          (impulse2 (fmax (fneg neg-impulse2) (fneg (wcref floats base :normal-impulse2)))))
                    (setf (wcref floats base :normal-impulse2) (f+ (wcref floats base :normal-impulse2) impulse2)
                          (wcref floats base :total-normal-impulse2)
                          (f+ (wcref floats base :total-normal-impulse2) impulse2))
                    (vlet* ((impulse (f+ impulse1 impulse2))
                            (px (f* impulse normal.x))
                            (py (f* impulse normal.y))
                            (angular-a (f+ (f* impulse1 rn-a1) (f* impulse2 rn-a2)))
                            (angular-b (f+ (f* impulse1 rn-b1) (f* impulse2 rn-b2))))
                      (setf ba.vx (wmul-sub ba.vx (wcref floats base :inv-mass-a) px)
                            ba.vy (wmul-sub ba.vy (wcref floats base :inv-mass-a) py)
                            ba.w (wmul-sub ba.w (wcref floats base :inv-i-a) angular-a)
                            bb.vx (wmul-add bb.vx (wcref floats base :inv-mass-b) px)
                            bb.vy (wmul-add bb.vy (wcref floats base :inv-mass-b) py)
                            bb.w (wmul-add bb.w (wcref floats base :inv-i-b) angular-b))))))))
          (wscatter-bodies states indices ia ba)
          (wscatter-bodies states indices ib bb))))
    nil))

;;; ======================================================================
;;; Solve without bias (relax): normal, friction, rolling resistance

(%define-wide-contact-task solve-contacts-wide (block context)
  "b2SolveContacts_Wide (_WideW4 / _WideW8): the relax stage, solving the
normal constraint (speculative bias only), friction and rolling resistance
over the color's wide constraints [start, start + count)."
  (declare (type solver-block block) (type step-context context) #.*optimize-hot*)
  (let* ((states (step-context-states context))
         (floats (step-context-wide-contact-constraints context))
         (indices (step-context-wide-contact-indices context))
         (color (graph-color (step-context-graph context) (solver-block-color-index block)))
         (start (+ (graph-color-wide-constraint-start color) (solver-block-start-index block)))
         (end (+ start (solver-block-count block)))
         (splats (make-array 1 :element-type 'single-float)))
    (declare (type f32-array states floats splats) (type s32-array indices) (type fixnum start end)
             (dynamic-extent splats))
    (setf (aref splats 0) (step-context-inv-h context))
    (loop for i of-type fixnum from start below end do
      (let ((base (wide-contact-block-base i))
            (ia (wide-contact-index-a i))
            (ib (wide-contact-index-b i)))
        (declare (type index base ia ib))
        (vlet* (((ba body-state) (wgather-bodies states indices ia))
                ((bb body-state) (wgather-bodies states indices ib))
                (zero (wzero))
                ((normal v2) (wcv2-ref floats base :normal-x))
                ((tangent v2) (v2-right-perp normal))
                ((dp v2) (v2- (values bb.dpx bb.dpy) (values ba.dpx ba.dpy))))
          (macrolet ((bias (a b sep)
                       `(vlet* (;; Moving anchors for current separation
                                ((rs-a v2) (rot-rotate (values ba.qc ba.qs) (wcv2-ref floats base ,a)))
                                ((rs-b v2) (rot-rotate (values bb.qc bb.qs) (wcv2-ref floats base ,b)))
                                ((ds v2) (v2+ dp (v2- rs-b rs-a)))
                                (s (f+ (v2-dot normal ds) (wcref floats base ,sep))))
                          ;; Speculative bias, positive if separated and zero if overlapped
                          (fmax zero (f* s (%csw-splat-aref splats 0))))))
            (vlet* ((velocity-bias1 (bias :anchor-a1-x :anchor-b1-x :base-separation1))
                    (velocity-bias2 (bias :anchor-a2-x :anchor-b2-x :base-separation2))
                    (rn-a1 (v2-cross (wcv2-ref floats base :anchor-a1-x) normal))
                    (rn-b1 (v2-cross (wcv2-ref floats base :anchor-b1-x) normal))
                    (rn-a2 (v2-cross (wcv2-ref floats base :anchor-a2-x) normal))
                    (rn-b2 (v2-cross (wcv2-ref floats base :anchor-b2-x) normal))
                    (rt-a1 (v2-cross (wcv2-ref floats base :anchor-a1-x) tangent))
                    (rt-b1 (v2-cross (wcv2-ref floats base :anchor-b1-x) tangent))
                    (rt-a2 (v2-cross (wcv2-ref floats base :anchor-a2-x) tangent))
                    (rt-b2 (v2-cross (wcv2-ref floats base :anchor-b2-x) tangent))
                    (wn-a1 (f* (wcref floats base :inv-i-a) rn-a1))
                    (wn-b1 (f* (wcref floats base :inv-i-b) rn-b1))
                    (wn-a2 (f* (wcref floats base :inv-i-a) rn-a2))
                    (wn-b2 (f* (wcref floats base :inv-i-b) rn-b2))
                    (wt-a1 (f* (wcref floats base :inv-i-a) rt-a1))
                    (wt-b1 (f* (wcref floats base :inv-i-b) rt-b1))
                    (inv-mass (f+ (wcref floats base :inv-mass-a) (wcref floats base :inv-mass-b)))
                    (k21 (f+ inv-mass (f+ (f* wn-a1 rn-a2) (f* wn-b1 rn-b2))))
                    (k31 (f+ (f* wn-a1 rt-a1) (f* wn-b1 rt-b1)))
                    (k32 (f+ (f* wn-a2 rt-a1) (f* wn-b2 rt-b1)))
                    (k41 (f+ (f* wn-a1 rt-a2) (f* wn-b1 rt-b2)))
                    (k42 (f+ (f* wn-a2 rt-a2) (f* wn-b2 rt-b2)))
                    (k43 (f+ inv-mass (f+ (f* wt-a1 rt-a2) (f* wt-b1 rt-b2))))
                    ((dv v2) (v2- (values bb.vx bb.vy) (values ba.vx ba.vy)))
                    (dn (v2-dot dv normal))
                    (dt (f- (v2-dot dv tangent) (wcref floats base :tangent-speed)))
                    (vn1 (f+ dn (f- (f* bb.w rn-b1) (f* ba.w rn-a1))))
                    (vn2 (f+ dn (f- (f* bb.w rn-b2) (f* ba.w rn-a2))))
                    (vt1 (f+ dt (f- (f* bb.w rt-b1) (f* ba.w rt-a1))))
                    (vt2 (f+ dt (f- (f* bb.w rt-b2) (f* ba.w rt-a2))))
                    (normal-impulse1 (fmax (fneg (f* (wcref floats base :normal-mass1) (f+ vn1 velocity-bias1)))
                                           (fneg (wcref floats base :normal-impulse1)))))
              (setf (wcref floats base :normal-impulse1) (f+ (wcref floats base :normal-impulse1) normal-impulse1)
                    (wcref floats base :total-normal-impulse1)
                    (f+ (wcref floats base :total-normal-impulse1) normal-impulse1))
              (setf vn2 (wmul-add vn2 k21 normal-impulse1))
              (vlet* ((normal-impulse2 (fmax (fneg (f* (wcref floats base :normal-mass2) (f+ vn2 velocity-bias2)))
                                             (fneg (wcref floats base :normal-impulse2)))))
                (setf (wcref floats base :normal-impulse2) (f+ (wcref floats base :normal-impulse2) normal-impulse2)
                      (wcref floats base :total-normal-impulse2)
                      (f+ (wcref floats base :total-normal-impulse2) normal-impulse2))
                (setf vt1 (wmul-add (wmul-add vt1 k31 normal-impulse1) k32 normal-impulse2)
                      vt2 (wmul-add (wmul-add vt2 k41 normal-impulse1) k42 normal-impulse2))
                (vlet* ((angular-a (f+ (f* normal-impulse1 rn-a1) (f* normal-impulse2 rn-a2)))
                        (angular-b (f+ (f* normal-impulse1 rn-b1) (f* normal-impulse2 rn-b2))))
                  ;; Rolling resistance
                  (unless (wall-zero-p (wcref floats base :rolling-resistance))
                    (vlet* ((relative-w (f- (f- ba.w bb.w)
                                            (f+ (f* (f+ wn-a1 wn-b1) normal-impulse1)
                                                (f* (f+ wn-a2 wn-b2) normal-impulse2))))
                            (k (f+ (wcref floats base :inv-i-a) (wcref floats base :inv-i-b)))
                            (mask (w> k zero))
                            (delta-lambda (wblend zero (f/ relative-w k) mask))
                            (lambda0 (wcref floats base :rolling-impulse))
                            (max-lambda (f* (wcref floats base :rolling-resistance)
                                            (f+ (wcref floats base :normal-impulse1)
                                                (wcref floats base :normal-impulse2)))))
                      (setf (wcref floats base :rolling-impulse) (wsym-clamp (f+ lambda0 delta-lambda) max-lambda))
                      (setf delta-lambda (f- (wcref floats base :rolling-impulse) lambda0))
                      (vlet* ((wt-a2 (f* (wcref floats base :inv-i-a) rt-a2))
                              (wt-b2 (f* (wcref floats base :inv-i-b) rt-b2)))
                        (setf vt1 (wmul-add vt1 (f+ wt-a1 wt-b1) delta-lambda)
                              vt2 (wmul-add vt2 (f+ wt-a2 wt-b2) delta-lambda)
                              angular-a (f+ angular-a delta-lambda)
                              angular-b (f+ angular-b delta-lambda)))))
                  (vlet* ((max-friction1 (f* (wcref floats base :friction) (wcref floats base :normal-impulse1)))
                          (tangent-impulse1 (fneg (f* (wcref floats base :tangent-mass1) vt1))))
                    (setf tangent-impulse1
                          (fmax (f- (fneg max-friction1) (wcref floats base :tangent-impulse1))
                                (fmin tangent-impulse1 (f- max-friction1 (wcref floats base :tangent-impulse1)))))
                    (setf (wcref floats base :tangent-impulse1)
                          (f+ (wcref floats base :tangent-impulse1) tangent-impulse1))
                    (setf vt2 (wmul-add vt2 k43 tangent-impulse1))
                    (vlet* ((max-friction2 (f* (wcref floats base :friction) (wcref floats base :normal-impulse2)))
                            (tangent-impulse2 (fneg (f* (wcref floats base :tangent-mass2) vt2))))
                      (setf tangent-impulse2
                            (fmax (f- (fneg max-friction2) (wcref floats base :tangent-impulse2))
                                  (fmin tangent-impulse2 (f- max-friction2 (wcref floats base :tangent-impulse2)))))
                      (setf (wcref floats base :tangent-impulse2)
                            (f+ (wcref floats base :tangent-impulse2) tangent-impulse2))
                      (setf angular-a (f+ angular-a (f+ (f* tangent-impulse1 rt-a1) (f* tangent-impulse2 rt-a2)))
                            angular-b (f+ angular-b (f+ (f* tangent-impulse1 rt-b1) (f* tangent-impulse2 rt-b2))))
                      (vlet* ((normal-impulse (f+ normal-impulse1 normal-impulse2))
                              (tangent-impulse (f+ tangent-impulse1 tangent-impulse2))
                              (px (f+ (f* normal-impulse normal.x) (f* tangent-impulse tangent.x)))
                              (py (f+ (f* normal-impulse normal.y) (f* tangent-impulse tangent.y))))
                        (setf ba.vx (wmul-sub ba.vx (wcref floats base :inv-mass-a) px)
                              ba.vy (wmul-sub ba.vy (wcref floats base :inv-mass-a) py)
                              ba.w (wmul-sub ba.w (wcref floats base :inv-i-a) angular-a)
                              bb.vx (wmul-add bb.vx (wcref floats base :inv-mass-b) px)
                              bb.vy (wmul-add bb.vy (wcref floats base :inv-mass-b) py)
                              bb.w (wmul-add bb.w (wcref floats base :inv-i-b) angular-b)))))))))
          (wscatter-bodies states indices ia ba)
          (wscatter-bodies states indices ib bb))))
    nil))

;;; ======================================================================
;;; Restitution

(%define-wide-contact-task apply-restitution-wide (block context)
  "b2ApplyRestitution_Wide (_WideW4 / _WideW8): the restitution stage over the
color's wide constraints [start, start + count). Without restitution
propagation, blocks whose lanes all have zero restitution are skipped."
  (declare (type solver-block block) (type step-context context) #.*optimize-hot*)
  (let* ((world (step-context-world context))
         (states (step-context-states context))
         (floats (step-context-wide-contact-constraints context))
         (indices (step-context-wide-contact-indices context))
         (color (graph-color (step-context-graph context) (solver-block-color-index block)))
         (start (+ (graph-color-wide-constraint-start color) (solver-block-start-index block)))
         (end (+ start (solver-block-count block)))
         (propagate (world-enable-restitution-propagation world))
         (splats (make-array 2 :element-type 'single-float)))
    (declare (type f32-array states floats splats) (type s32-array indices) (type fixnum start end)
             (dynamic-extent splats))
    (setf (aref splats 0) (step-context-inv-h context)
          (aref splats 1) (- (world-restitution-threshold world)))
    (loop for i of-type fixnum from start below end do
      (let ((base (wide-contact-block-base i))
            (ia (wide-contact-index-a i))
            (ib (wide-contact-index-b i)))
        (declare (type index base ia ib))
        (unless (and (not propagate) (wall-zero-p (wcref floats base :restitution)))
          (vlet* (((ba body-state) (wgather-bodies states indices ia))
                  ((bb body-state) (wgather-bodies states indices ib))
                  (zero (wzero))
                  (restitution-mask (w> (wcref floats base :restitution) zero))
                  ((dp v2) (v2- (values bb.dpx bb.dpy) (values ba.dpx ba.dpy))))
            (macrolet ((restitution-point (a b sep nm ni tni rv ri)
                         `(vlet* ((normal-mass (if propagate
                                                   (wcref floats base ,nm)
                                                   (wblend zero (wcref floats base ,nm) restitution-mask)))
                                  ((ra v2) (wcv2-ref floats base ,a))
                                  ((rb v2) (wcv2-ref floats base ,b))
                                  ((normal v2) (wcv2-ref floats base :normal-x))
                                  (compression-impulse (f- (wcref floats base ,tni) (wcref floats base ,ri)))
                                  (armed (wand (wand restitution-mask
                                                     (w< (wcref floats base ,rv) (%csw-splat-aref splats 1)))
                                               (w> compression-impulse zero)))
                                  ((rs-a v2) (rot-rotate (values ba.qc ba.qs) ra))
                                  ((rs-b v2) (rot-rotate (values bb.qc bb.qs) rb))
                                  ((ds v2) (v2+ dp (v2- rs-b rs-a)))
                                  (s (f+ (v2-dot normal ds) (wcref floats base ,sep)))
                                  (spec-bias (fmax zero (f* s (%csw-splat-aref splats 0))))
                                  (velocity-bias (wblend spec-bias
                                                         (f* (wcref floats base :restitution) (wcref floats base ,rv))
                                                         armed))
                                  (dvx (f- (f- bb.vx (f* bb.w rb.y)) (f- ba.vx (f* ba.w ra.y))))
                                  (dvy (f- (f+ bb.vy (f* bb.w rb.x)) (f+ ba.vy (f* ba.w ra.x))))
                                  (vn (f+ (f* dvx normal.x) (f* dvy normal.y)))
                                  (neg-impulse (f* normal-mass (f+ vn velocity-bias)))
                                  (new-impulse (fmax (f- (wcref floats base ,ni) neg-impulse) zero))
                                  (impulse (f- new-impulse (wcref floats base ,ni)))
                                  (approach-impulse (fmin (fmax (fneg (f* normal-mass vn)) zero)
                                                          (fmax impulse zero)))
                                  (allowance (f- (f* (wcref floats base :restitution)
                                                     (f+ compression-impulse approach-impulse))
                                                 (wcref floats base ,ri)))
                                  (max-impulse (f+ approach-impulse (fmax allowance zero))))
                            (setf impulse (wblend impulse (fmin impulse max-impulse) armed))
                            (setf (wcref floats base ,ni) (f+ (wcref floats base ,ni) impulse)
                                  (wcref floats base ,ri) (f+ (wcref floats base ,ri) (f- impulse approach-impulse))
                                  (wcref floats base ,tni) (f+ (wcref floats base ,tni) impulse))
                            (vlet* ((px (f* impulse normal.x))
                                    (py (f* impulse normal.y)))
                              (setf ba.vx (wmul-sub ba.vx (wcref floats base :inv-mass-a) px)
                                    ba.vy (wmul-sub ba.vy (wcref floats base :inv-mass-a) py)
                                    ba.w (wmul-sub ba.w (wcref floats base :inv-i-a)
                                                   (f- (f* ra.x py) (f* ra.y px)))
                                    bb.vx (wmul-add bb.vx (wcref floats base :inv-mass-b) px)
                                    bb.vy (wmul-add bb.vy (wcref floats base :inv-mass-b) py)
                                    bb.w (wmul-add bb.w (wcref floats base :inv-i-b)
                                                   (f- (f* rb.x py) (f* rb.y px))))))))
              (restitution-point :anchor-a1-x :anchor-b1-x :base-separation1 :normal-mass1 :normal-impulse1
                                 :total-normal-impulse1 :relative-velocity1 :restitution-impulse1)
              (restitution-point :anchor-a2-x :anchor-b2-x :base-separation2 :normal-mass2 :normal-impulse2
                                 :total-normal-impulse2 :relative-velocity2 :restitution-impulse2))
            (wscatter-bodies states indices ia ba)
            (wscatter-bodies states indices ib bb)))))
    nil))

;;; ======================================================================
;;; Store impulses

(%define-wide-contact-task store-impulses-wide (block context worker-index)
  "b2StoreImpulses_Wide (_WideW4 / _WideW8): copy the impulses of the wide
constraints [start, start + count) of the flat range back to the manifolds of
the colors' contact sims (through the contact prepare spans), and flag hit
events in the worker's task context. Scalar code only."
  (declare (type solver-block block) (type step-context context) (type fixnum worker-index)
           #.*optimize-hot*)
  (let* ((world (step-context-world context))
         (spans (step-context-contact-prepare-spans context))
         (floats (step-context-wide-contact-constraints context))
         (task-context (task-context-array-ref (world-task-contexts world) worker-index))
         (hit-event-bit-set (task-context-hit-event-bit-set task-context))
         (has-hit-events (task-context-has-hit-events task-context))
         (neg-hit-threshold (- (world-hit-event-threshold world)))
         (wide-index (solver-block-start-index block))
         (end-wide-index (+ wide-index (solver-block-count block)))
         (color-index 0))
    (declare (type f32-array floats) (type single-float neg-hit-threshold)
             (type fixnum wide-index end-wide-index color-index))
    ;; find color for start index
    (loop while (<= (contact-span-start (svref spans (1+ color-index))) wide-index)
          do (incf color-index))
    (loop while (< wide-index end-wide-index) do
      (let* ((span (svref spans color-index))
             (color-wide-end (min (contact-span-start (svref spans (1+ color-index))) end-wide-index))
             (color-wide-start (contact-span-start span))
             (color-contact-count (contact-span-count span))
             (sims (contact-span-contacts span)))
        (declare (type fixnum color-wide-end color-wide-start color-contact-count))
        (loop while (< wide-index color-wide-end) do
          (let ((base (wide-contact-block-base wide-index))
                (first-contact (* (wlanes) (- wide-index color-wide-start))))
            (declare (type index base) (type fixnum first-contact))
            (dotimes (lane (wlanes))
              (let ((contact-index (+ first-contact lane)))
                (when (>= contact-index color-contact-count)
                  (return))
                (let* ((contact-sim (contact-sim-array-ref sims contact-index))
                       (m (contact-sim-manifold contact-sim))
                       (p1 (manifold-point1 m))
                       (p2 (manifold-point2 m)))
                  (setf (manifold-rolling-impulse m) (%csw-lane floats base :rolling-impulse lane)
                        (manifold-point-normal-impulse p1) (%csw-lane floats base :normal-impulse1 lane)
                        (manifold-point-tangent-impulse p1) (%csw-lane floats base :tangent-impulse1 lane)
                        (manifold-point-total-normal-impulse p1) (%csw-lane floats base :total-normal-impulse1 lane)
                        (manifold-point-normal-impulse p2) (%csw-lane floats base :normal-impulse2 lane)
                        (manifold-point-tangent-impulse p2) (%csw-lane floats base :tangent-impulse2 lane)
                        (manifold-point-total-normal-impulse p2) (%csw-lane floats base :total-normal-impulse2 lane))
                  ;; Check for hit events to speed up serial processing later in the step
                  (when (/= 0 (logand (contact-sim-sim-flags contact-sim) +sim-enable-hit-event+))
                    (dotimes (k (manifold-point-count m))
                      (let ((mp (if (= k 0) p1 p2)))
                        ;; Need to check total impulse because the point may be speculative and not colliding
                        (when (and (< (manifold-point-normal-velocity mp) neg-hit-threshold)
                                   (> (manifold-point-total-normal-impulse mp) 0f0))
                          (set-bit hit-event-bit-set (contact-sim-contact-id contact-sim))
                          (setf has-hit-events t)
                          (return))))))))
            (incf wide-index))))
      ;; advance to next color
      (incf color-index))
    (setf (task-context-has-hit-events task-context) has-hit-events)
    nil))
