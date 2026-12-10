;;;; tests for src/broad-phase.lisp

(in-package #:loom-box2d/test)

;;; ------------------------------------------------------------ helpers

(defun bp-world ()
  "A bare world for broad-phase tests: a fresh broad-phase, one worker context
and the serial task fallback."
  (let ((w (make-world)))
    (create-broad-phase (world-broad-phase w) (make-capacity))
    (task-context-array-emplace (world-task-contexts w))
    (setf (world-enqueue-task-fcn w) #'loom-box2d/internal::%default-add-task-fcn
          (world-finish-task-fcn w) #'loom-box2d/internal::%default-finish-task-fcn
          (world-step-driver w) (loom-box2d/internal::%make-driver-for w)
          (step-context-world (world-step-context w)) w)
    w))

(defun bp-staged (world function)
  "Call FUNCTION (BEGIN-PAIRS or STAGE-SELF-PAIRS) on WORLD and run the tasks it
staged, as the step driver does; returns FUNCTION's value."
  (let ((driver (loom-box2d/internal::%driver world)))
    (loom-box2d/internal::reset-task-batch (world-step-context world))
    (setf (loom-box2d/internal::step-driver-use-finish driver) t)
    (prog1 (funcall function world)
      (when (> (loom-box2d/internal::step-driver-batch-task-count driver) 0)
        (loom-box2d/internal::run-task-batch world driver)))))

(defun bp-pair-keys (world)
  "Worker 0's pair keys as a list."
  (let ((keys (task-context-pair-keys (task-context-array-ref (world-task-contexts world) 0))))
    (coerce (subseq (u64-array-data keys) 0 (u64-array-count keys)) 'list)))

(defun bp-op (form)
  "The operator of a golden form as a keyword (golden symbols are read in any package)."
  (intern (symbol-name (first form)) :keyword))

(defun check-list (label expected got)
  "Compare two lists, reporting the length and the first difference only."
  (incf *checks*)
  (unless (equal expected got)
    (let ((i (or (mismatch expected got) 0)))
      (report-failure label "lists differ (lengths ~d/~d) at ~d: expected ~s got ~s"
                      (length expected) (length got) i (nth i expected) (nth i got)))))

;;; ------------------------------------------------------------ proxy keys, sort

(deftest broad-phase-proxy-keys
  (dolist (form (read-golden "broad-phase"))
    (when (eq (bp-op form) :key)
      (destructuring-bind (id type => key ktype kid) (rest form)
        (declare (ignore =>))
        (is= key (make-proxy-key id type))
        (is= ktype (proxy-type key))
        (is= kid (proxy-id key))))))

(deftest broad-phase-radix-sort
  (dolist (form (read-golden "broad-phase"))
    (when (eq (bp-op form) :radix)
      (destructuring-bind (keys => sorted) (rest form)
        (declare (ignore =>))
        (let* ((n (length keys))
               (a (make-array n :element-type '(unsigned-byte 64) :initial-contents keys))
               (temp (make-array n :element-type '(unsigned-byte 64) :initial-element 0)))
          (radix-sort-keys a temp n)
          (check-list 'radix-sort-keys sorted (coerce a 'list))
          ;; and as END-PAIRS uses it: scratch in the tail of the same array
          (let ((b (make-array (* 2 n) :element-type '(unsigned-byte 64) :initial-element 0)))
            (replace b keys)
            (loom-box2d/internal::%radix-sort-keys b 0 b n n)
            (check-list '%radix-sort-keys sorted (coerce (subseq b 0 n) 'list))))))))

;;; ------------------------------------------------------------ pair finding

(defun bp-replay-pairs (world expected)
  "Run BEGIN-PAIRS / STAGE-SELF-PAIRS / the sorting half of END-PAIRS with the
filtering replaced by accept-all and compare with a golden (pairs ...) form."
  (let* ((bp (world-broad-phase world))
         (cc (broad-phase-cross-context bp))
         (loom-box2d/internal::*candidate-filter* (constantly t))
         (need (bp-staged world #'begin-pairs)))
    (is= (first expected) need)
    (when need
      (destructuring-bind (siblings static-count seeds cross all sorted) (rest expected)
        (check-list 'moved-siblings siblings
                    (coerce (subseq (broad-phase-moved-siblings bp) 0 (cross-context-dynamic-move-count cc))
                            'list))
        (is= static-count (cross-context-static-seed-count cc))
        (check-list 'seeds seeds
                    (let ((s (cross-context-seeds cc)))
                      (loop for i below (cross-context-cross-move-count cc)
                            collect (list (aref s (* 2 i)) (aref s (+ (* 2 i) 1))))))
        (check-list 'cross-pairs cross (bp-pair-keys world))
        (bp-staged world #'stage-self-pairs)
        (check-list 'self-pairs all (bp-pair-keys world))
        (loom-box2d/internal::%end-pairs-sort world)
        (check-list 'sorted-pairs sorted (bp-pair-keys world))
        ;; the deferred task of b2EndPairs
        (loom-box2d/internal::%update-trees-task world)
        ;; validation passes after the rebuild
        (validate-broadphase bp)))))

(deftest broad-phase-pairs-golden
  (let ((world nil) (pairs 0))
    (dolist (form (read-golden "broad-phase"))
      (let ((bp (and world (world-broad-phase world))))
        (case (bp-op form)
          (:scene (setf world (bp-world)))
          (:create
           (destructuring-bind (type lx ly ux uy cat shape force => key) (rest form)
             (declare (ignore =>))
             (is= key (broad-phase-create-proxy bp type (aabb lx ly ux uy) cat shape force))))
          (:move
           (destructuring-bind (key lx ly ux uy) (rest form)
             (broad-phase-move-proxy bp key (aabb lx ly ux uy))))
          (:enlarge
           (destructuring-bind (key lx ly ux uy) (rest form)
             (broad-phase-mark-proxy-moved bp key (aabb lx ly ux uy))))
          (:mark (broad-phase-mark-proxy-moved-serial bp (second form)))
          (:destroy (broad-phase-destroy-proxy bp (second form)))
          (:add-pair (add-key (broad-phase-pair-set bp) (second form)))
          (:remove-pair (remove-key (broad-phase-pair-set bp) (second form)))
          (:pairs (incf pairs) (bp-replay-pairs world (rest form))))))
    (is (> pairs 20))))

(deftest broad-phase-no-allocation
  ;; A warmed-up pair update (moves, begin, self, sort) does not allocate.
  (let* ((world (bp-world))
         (bp (world-broad-phase world))
         (keys (make-array 0 :adjustable t :fill-pointer t))
         (loom-box2d/internal::*candidate-filter* (constantly t)))
    (let ((seed 7))
      (flet ((rnd () (setf seed (mod (+ (* seed 1664525) 1013904223) (expt 2 32)))
                     (/ (float (ash seed -8) 1f0) 16777216f0)))
        (dotimes (i 300)
          (let ((x (* 30f0 (rnd))) (y (* 30f0 (rnd))))
            (vector-push-extend (broad-phase-create-proxy bp (if (< i 40) +static-body+ +dynamic-body+)
                                                          (aabb x y (+ x 1.5f0) (+ y 1.5f0)) 1 i nil)
                                keys)))))
    (flet ((cycle ()
             (let ((seed 99))
               (loop for i from 40 below 300
                     do (setf seed (mod (+ (* seed 1664525) 1013904223) (expt 2 32)))
                        (let ((x (* 30f0 (/ (float (ash seed -8) 1f0) 16777216f0))))
                          (broad-phase-move-proxy bp (aref keys i) (aabb x x (+ x 1.5f0) (+ x 1.2f0))))))
             (clear-set (broad-phase-pair-set bp))
             (when (bp-staged world #'begin-pairs)
               (bp-staged world #'stage-self-pairs)
               (loom-box2d/internal::%end-pairs-sort world)
               (loom-box2d/internal::%update-trees-task world))))
      (dotimes (i 4) (cycle))
      (is-non-consing (:iterations 4096 :name cycle) (cycle))
      (is (> (length (bp-pair-keys world)) 100)))))
