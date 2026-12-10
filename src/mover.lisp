;;;; mover.lisp -- the character mover plane solver (mover.c) and its public
;;;; types from collision.h (b2PlaneResult, b2CollisionPlane)
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; b2PlaneSolverResult (delta, iterationCount) is three scalars, so per the
;;;; cross-file contract SOLVE-PLANES returns it as three values and no struct
;;;; is defined for it. Arrays of b2CollisionPlane are simple-vectors of
;;;; COLLISION-PLANE objects.

(in-package #:loom-box2d/internal)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(solve-planes clip-vector collision-plane-vector
            set-plane-result copy-collision-plane-into copy-plane-result-into)))

(declaim #.*optimize-default*)

(define-b2-struct plane-result
  "b2PlaneResult: the collision plane between a mover and a shape, relative to
the query origin. PLANE is a loom-math plane value (nx ny offset); POINT the
collision point on the shape. HIT false means the plane should be ignored.
geometry.lisp's COLLIDE-MOVER-AND-* and shape.lisp's COLLIDE-MOVER* return
these six fields as values (nx ny offset px py hit); SET-PLANE-RESULT stores
them."
  (plane plane)
  (point v2)
  (hit nil :type boolean))

(define-b2-struct collision-plane
  "b2CollisionPlane: input of SOLVE-PLANES. PLANE (nx ny offset) is the
collision plane; PUSH-LIMIT bounds the accumulated push (FLT_MAX for a rigid
plane); PUSH is written by SOLVE-PLANES; CLIP-VELOCITY says whether
CLIP-VECTOR clips against this plane."
  (plane plane)
  (push-limit 0f0 :type single-float)
  (push 0f0 :type single-float)
  (clip-velocity nil :type boolean))

(define-copier copy-plane-result-into plane-result)
(define-copier copy-collision-plane-into collision-plane)

(deftype collision-plane-vector ()
  "An array of b2CollisionPlane: a simple-vector of COLLISION-PLANE objects."
  'simple-vector)

(defmacro set-plane-result (result form)
  "Store the six values of FORM (nx ny offset px py hit, the layout of
COLLIDE-MOVER*) into the PLANE-RESULT RESULT; returns RESULT."
  (let ((r (gensym "R")))
    `(let ((,r ,result))
       (multiple-value-bind (nx ny offset px py hit) ,form
         (setf (plane-result-plane ,r) (plane nx ny offset)
               (plane-result-point ,r) (v2 px py)
               (plane-result-hit ,r) (and hit t)))
       ,r)))

(defvfun solve-planes ((target-delta v2 single-float) planes count)
  "b2SolvePlanes: solve the position of a mover that satisfies the first COUNT
collision planes of PLANES (a simple-vector of COLLISION-PLANE), starting from
the desired translation TARGET-DELTA. Writes each plane's PUSH. Returns the
b2PlaneSolverResult as three values: delta x, delta y, iteration count."
  (declare (type simple-vector planes) (type i32 count))
  (with-arithmetic (:f32)
    (dotimes (i count)
      (setf (collision-plane-push (the collision-plane (svref planes i))) 0f0))
    (vlet* (((delta v2) target-delta)
            (tolerance (linear-slop)))
      (let ((iteration 0))
        (declare (type fixnum iteration))
        (loop while (< iteration 20)
              do (let ((total-push 0f0))
                   (declare (type single-float total-push))
                   (dotimes (plane-index count)
                     (let ((plane (svref planes plane-index)))
                       (declare (type collision-plane plane))
                       ;; Add slop to prevent jitter
                       (let* ((separation (+ (plane-separation (collision-plane-plane plane) delta)
                                             (linear-slop)))
                              (push-value (- separation))
                              ;; Clamp accumulated push
                              (accumulated-push (collision-plane-push plane)))
                         (declare (type single-float separation push-value accumulated-push))
                         (setf (collision-plane-push plane)
                               (clamp (+ (collision-plane-push plane) push-value)
                                      0f0 (collision-plane-push-limit plane)))
                         (setf push-value (- (collision-plane-push plane) accumulated-push))
                         (setf delta (v2-mul-add delta push-value
                                                 (plane-normal (collision-plane-plane plane))))
                         ;; Track maximum push for convergence
                         (setf total-push (+ total-push (abs-float push-value))))))
                   (when (< total-push tolerance)
                     (loop-finish)))
                 (incf iteration))
        (values delta.x delta.y iteration)))))

(defvfun clip-vector ((vector v2 single-float) planes count)
  "b2ClipVector: clip VECTOR against the first COUNT planes of PLANES (a
simple-vector of COLLISION-PLANE). Planes with zero push or CLIP-VELOCITY false
are skipped. Returns the clipped vector (two values)."
  (declare (type simple-vector planes) (type i32 count))
  (with-arithmetic (:f32)
    (vlet* (((v v2) vector))
      (dotimes (plane-index count)
        (let ((plane (svref planes plane-index)))
          (declare (type collision-plane plane))
          (unless (or (= (collision-plane-push plane) 0f0)
                      (not (collision-plane-clip-velocity plane)))
            (vlet* (((n v2) (plane-normal (collision-plane-plane plane))))
              (setf v (v2-mul-sub v (fmin 0f0 (v2-dot v n)) n))))))
      (values v.x v.y))))
