;;;; core.lisp -- constants, assertions and integer types (base.h, constants.h, core.h)
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.

(in-package #:loom-box2d/internal)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(i32 u8 u16 u32 u64 +null-index+ b2-assert b2-validate check-input
            +max-polygon-vertices+ +max-workers+ +max-tasks+ +graph-color-count+
            +max-worlds+ +max-restitution-iterations+
            huge linear-slop max-rotation speculative-distance contact-recycle-distance
            contact-recycle-cos-angle max-aabb-margin aabb-margin-fraction time-to-sleep
            *optimize-hot* *optimize-default*
            ;; base.h
            +version-major+ +version-minor+ +version-revision+ get-version
            is-double-precision yield +hash-init+ hash)))

(deftype i32 () '(signed-byte 32))
(deftype u8 () '(unsigned-byte 8))
(deftype u16 () '(unsigned-byte 16))
(deftype u32 () '(unsigned-byte 32))
(deftype u64 () '(unsigned-byte 64))

(defconstant +null-index+ -1 "B2_NULL_INDEX")

;;; Compilation policy. Use (declaim #.*optimize-default*) at the top of a file
;;; and (declare #.*optimize-hot*) inside functions that are hot and tested.
(eval-when (:compile-toplevel :load-toplevel :execute)
  (defparameter *optimize-default* '(optimize (speed 1) (safety 1) (debug 1)))
  (defparameter *optimize-hot* '(optimize (speed 3) (safety 0) (debug 0))))

;;; B2_ASSERT / B2_VALIDATE. Compiled in only when :LOOM-BOX2D-DEBUG is on
;;; *FEATURES* at compile time, as box2d compiles them out of release builds.
(defmacro b2-assert (condition)
  #+loom-box2d-debug `(assert ,condition)
  #-loom-box2d-debug (declare (ignore condition))
  #-loom-box2d-debug nil)

(defmacro b2-validate (condition)
  #+loom-box2d-debug `(assert ,condition)
  #-loom-box2d-debug (declare (ignore condition))
  #-loom-box2d-debug nil)

;;; B2_CHECK_INPUT / B2_CHECK_INPUT_RETURN (core.h): reject invalid input to an
;;; API function. C returns from the function; the port returns RESULT from
;;; BLOCK (usually the function's name). The B2_ASSERT fires in debug builds
;;; only; box2d also logs the condition, the port does not.
(defmacro check-input (block condition &optional result)
  `(unless ,condition
     (b2-assert ,condition)
     (return-from ,block ,result)))

;;; base.h: version, precision, b2Yield and b2Hash (core.c, timer.c). The C
;;; allocator, the assert and log callbacks and the timers are not ported.
(defconstant +version-major+ 3 "B2_VERSION_MAJOR")
(defconstant +version-minor+ 3 "B2_VERSION_MINOR")
(defconstant +version-revision+ 0 "B2_VERSION_REVISION")

(defun get-version ()
  "b2GetVersion: the b2Version as three values major, minor, revision."
  (values +version-major+ +version-minor+ +version-revision+))

(defun is-double-precision ()
  "b2IsDoublePrecision: true, as the port is box2d's BOX2D_DOUBLE_PRECISION build."
  t)

(defun yield ()
  "b2Yield: give up the rest of this thread's time slice (sched_yield). Returns NIL."
  (sb-thread:thread-yield)
  nil)

(defconstant +hash-init+ 5381 "B2_HASH_INIT")

(defun hash (hash data count)
  "b2Hash: djb2 of the first COUNT bytes of DATA (a vector of (unsigned-byte 8)),
starting from HASH (use +HASH-INIT+). A uint32."
  (declare (type u32 hash) (type (vector u8) data) (type (integer 0) count))
  (let ((result hash))
    (declare (type u32 result))
    (dotimes (i count result)
      (setf result (ldb (byte 32 0) (+ (ash result 5) result (aref data i)))))))

;;; constants.h
(defconstant +max-polygon-vertices+ 8 "B2_MAX_POLYGON_VERTICES")
(defconstant +max-workers+ 32 "B2_MAX_WORKERS")
(defconstant +max-tasks+ 256 "B2_MAX_TASKS")
(defconstant +graph-color-count+ 24 "B2_GRAPH_COLOR_COUNT")
(defconstant +max-worlds+ 128 "B2_MAX_WORLDS")
(defconstant +max-restitution-iterations+ 63 "B2_MAX_RESTITUTION_ITERATIONS")

;;; The constants below depend on b2_lengthUnitsPerMeter, which can be changed
;;; at run time, so they are inline functions of LOOM-MATH's
;;; *LENGTH-UNITS-PER-METER*, exactly as box2d's macros are. All single-float.
;;; The double-precision build is assumed (BOX2D_DOUBLE_PRECISION).
(declaim (inline huge linear-slop max-rotation speculative-distance contact-recycle-distance
                 contact-recycle-cos-angle max-aabb-margin aabb-margin-fraction time-to-sleep))
(defun huge () "B2_HUGE (double-precision build)"
  (* (* 100000.0f0 1000.0f0) (the single-float (length-units-per-meter))))
(defun linear-slop () "B2_LINEAR_SLOP"
  (* 0.005f0 (the single-float (length-units-per-meter))))
(defun max-rotation () "B2_MAX_ROTATION" (* 0.25f0 3.14159265359f0))
(defun speculative-distance () "B2_SPECULATIVE_DISTANCE" (* 4.0f0 (linear-slop)))
(defun contact-recycle-distance () "B2_CONTACT_RECYCLE_DISTANCE" (* 10.0f0 (linear-slop)))
(defun contact-recycle-cos-angle () "B2_CONTACT_RECYCLE_COS_ANGLE" 0.98f0)
(defun max-aabb-margin () "B2_MAX_AABB_MARGIN"
  (* 0.05f0 (the single-float (length-units-per-meter))))
(defun aabb-margin-fraction () "B2_AABB_MARGIN_FRACTION" 0.125f0)
(defun time-to-sleep () "B2_TIME_TO_SLEEP" 0.5f0)
