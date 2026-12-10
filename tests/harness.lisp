;;;; harness.lisp -- a minimal test harness (no dependencies).
;;;;
;;;;   (deftest name  body...)      define a test
;;;;   (is form)                    FORM must be true
;;;;   (is= expected form)          EQUAL on the lists of values of both forms,
;;;;                                floats compared bit-for-bit
;;;;   (is~ expected form [eps])    values equal within relative/absolute EPS
;;;;   (is-non-consing () body...)  BODY conses nothing (measured over many runs)
;;;;   (run)                        run everything, exit code via RUN-AND-EXIT;
;;;;                                each test runs on a fresh world registry
;;;;
;;;; IS= and IS~ compare *all* values, so (is= (values 4.0 6.0) (v2+ a b)) works.

(defpackage #:loom-box2d/test
  (:use #:cl #:loom-math #:loom-box2d)
  (:export #:deftest #:is #:is= #:is~ #:run #:run-and-exit #:read-golden
           #:measure-consing #:is-non-consing #:with-fresh-worlds))

(in-package #:loom-box2d/test)

(defvar *tests* '())
(defvar *failures* 0)
(defvar *checks* 0)
(defvar *current* nil)

(defmacro deftest (name &body body)
  `(progn (defun ,name () ,@body)
          (pushnew ',name *tests*)
          ',name))

(defun report-failure (form control &rest args)
  (incf *failures*)
  (format t "~&FAIL ~a: ~s~%     ~?~%" *current* form control args))

(defmacro is (form)
  `(progn (incf *checks*)
          (unless ,form (report-failure ',form "is false"))))

(defun same (a b)
  (cond ((and (floatp a) (floatp b))
         (and (eq (type-of a) (type-of b))
              (or (= a b) (and (/= a a) (/= b b)))
              (= (float-sign a) (float-sign b))))
        (t (equal a b))))

(defmacro is= (expected form)
  `(let ((e (multiple-value-list ,expected)) (g (multiple-value-list ,form)))
     (incf *checks*)
     (unless (and (= (length e) (length g)) (every #'same e g))
       (report-failure ',form "expected ~s~%     got      ~s" e g))))

(defun close-enough (a b eps)
  (if (and (realp a) (realp b))
      (<= (abs (- a b)) (* eps (max 1 (abs a) (abs b))))
      (equal a b)))

(defmacro is~ (expected form &optional (eps 1d-5))
  `(let ((e (multiple-value-list ,expected)) (g (multiple-value-list ,form)))
     (incf *checks*)
     (unless (and (= (length e) (length g)) (every (lambda (a b) (close-enough a b ,eps)) e g))
       (report-failure ',form "expected ~s~%     got      ~s  (eps ~a)" e g ,eps))))

(defun measure-consing (iterations thunk)
  "Bytes consed by ITERATIONS calls of THUNK, after one warm-up call.
SB-EXT:GET-BYTES-CONSED only advances when a thread's allocation region (32 KB)
is closed, so measuring one call hides an allocation of a few bytes most of
the time and reports a whole region now and then: measure enough calls that a
16-byte allocation per call fills several regions (the default of IS-NON-CONSING)."
  (funcall thunk)
  (let ((before (sb-ext:get-bytes-consed)))
    (dotimes (i iterations) (funcall thunk))
    (- (sb-ext:get-bytes-consed) before)))

(defmacro is-non-consing ((&key (iterations 8192) (name nil)) &body body)
  "BODY (run ITERATIONS + 1 times) conses nothing at all."
  `(let ((bytes (measure-consing ,iterations (lambda () ,@body))))
     (incf *checks*)
     (unless (zerop bytes)
       (report-failure ',(or name (first body)) "consed ~d bytes in ~d runs" bytes ,iterations))))

(defun read-golden (name)
  "Read tests/golden/NAME.sexp (reference values generated from C) as a list of forms."
  (let ((path (asdf:system-relative-pathname :loom-box2d (format nil "tests/golden/~a.sexp" name)))
        (*read-default-float-format* 'single-float))
    (with-open-file (in path)
      (loop for form = (read in nil in) until (eq form in) collect form))))

(defmacro with-fresh-worlds (&body body)
  "Run BODY on an empty world registry (box2d's b2_worlds), as a golden C
program starts: the first world created gets index 0, generation 0. Worlds a
test leaves behind (also on error) cannot leak into later tests."
  `(let ((*worlds* (make-array +max-worlds+ :initial-element nil)))
     ,@body))

(defun run ()
  (setf *failures* 0 *checks* 0)
  (dolist (test (reverse *tests*))
    (let ((*current* test))
      (handler-case (with-fresh-worlds (funcall test))
        (error (e) (report-failure test "signalled ~a" e)))))
  (format t "~&~d tests, ~d checks, ~d failures~%" (length *tests*) *checks* *failures*)
  (zerop *failures*))

(defun run-and-exit ()
  (sb-ext:exit :code (if (run) 0 1)))
