;;;; harness.lisp -- a minimal test harness (no dependencies).
;;;;
;;;;   (deftest name  body...)      define a test
;;;;   (is form)                    FORM must be true
;;;;   (is= expected form)          EQUAL on the lists of values of both forms,
;;;;                                floats compared bit-for-bit
;;;;   (is~ expected form [eps])    values equal within relative/absolute EPS
;;;;   (run)                        run everything, exit code via RUN-AND-EXIT
;;;;
;;;; IS= and IS~ compare *all* values, so (is= (values 4.0 6.0) (v2+ a b)) works.

(defpackage #:loom-box2d/test
  (:use #:cl #:loom-math #:loom-box2d)
  (:export #:deftest #:is #:is= #:is~ #:run #:run-and-exit #:read-golden))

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

(defun read-golden (name)
  "Read tests/golden/NAME.sexp (reference values generated from C) as a list of forms."
  (let ((path (asdf:system-relative-pathname :loom-box2d (format nil "tests/golden/~a.sexp" name)))
        (*read-default-float-format* 'single-float))
    (with-open-file (in path)
      (loop for form = (read in nil in) until (eq form in) collect form))))

(defun run ()
  (setf *failures* 0 *checks* 0)
  (dolist (test (reverse *tests*))
    (let ((*current* test))
      (handler-case (funcall test)
        (error (e) (report-failure test "signalled ~a" e)))))
  (format t "~&~d tests, ~d checks, ~d failures~%" (length *tests*) *checks* *failures*)
  (zerop *failures*))

(defun run-and-exit ()
  (sb-ext:exit :code (if (run) 0 1)))
