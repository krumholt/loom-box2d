;; Files export their own symbols, so when this file is loaded again in a
;; running image the package already exports more than is listed here. SBCL
;; warns about that, which would make reloading the system fail.
(eval-when (:compile-toplevel :load-toplevel :execute)
  (handler-bind ((warning #'muffle-warning))
    (defpackage #:loom-box2d/internal
      (:use #:cl #:loom-math)
      (:documentation "The implementation of loom-box2d, a port of box2d v3. See PORTING.md.
    Each source file exports its own symbols from this package, internals included;
    they may change at any time. The public API is the package LOOM-BOX2D
    (nickname B2), defined in src/api.lisp."))))
