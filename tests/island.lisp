;;;; tests for src/island.lisp
;;;;
;;;; Uses the miniature worlds of tests/solver-set.lisp (MINI-*).

(in-package #:loom-box2d/test)

(deftest island-golden-replay
  ;; tests/golden/island.c: link/unlink contacts and joints, split; no sleep.
  (is (> (replay-sets-golden "island") 300)))

(defun island-bodies-list (w island-id)
  (let ((b (island-bodies (mini-island w island-id))))
    (loop for i below (int-array-count b) collect (int-array-ref b i))))

(deftest island-create-destroy
  (let ((w (mini-world)))
    (let ((a (create-island w +awake-set+))
          (b (create-island w +awake-set+))
          (c (create-island w +awake-set+)))
      (is= '(0 1 2) (mapcar #'island-island-id (list a b c)))
      (is= '(0 1 2) (mapcar #'island-local-index (list a b c)))
      (setf (world-split-island-id w) 0)
      (destroy-island w 0)
      (is= +null-index+ (world-split-island-id w))
      ;; island 2 (the last) moved into slot 0 of the awake set's island sims
      (is= '(2 1) (awake-island-ids w))
      (is= 0 (island-local-index c))
      (is= +null-index+ (island-set-index a))
      (is= +null-index+ (island-island-id a))
      ;; the id is reused, the object too
      (let ((d (create-island w +awake-set+)))
        (is (eq d a))
        (is= 0 (island-island-id d))
        (is= 2 (island-local-index d))
        (is= 0 (int-array-count (island-bodies d))))
      (destroy-island w 0)              ; the last one: no move
      (is= '(2 1) (awake-island-ids w)))))

(deftest island-link-merge-keeps-bigger
  (let ((w (mini-world)))
    (dotimes (i 6) (mini-create-body w i :type (if (= i 0) +static-body+ +dynamic-body+)))
    ;; {1 2 3} by contacts, then {4 5} by a joint, then join 4 to 2
    (mini-begin-touch w (mini-create-contact w 1 2))
    (mini-begin-touch w (mini-create-contact w 3 2))
    (is= '(1 2 3) (island-bodies-list w (body-island-id (mini-body w 1))))
    (mini-create-joint w 4 5)
    (is= '(4 5) (island-bodies-list w (body-island-id (mini-body w 4))))
    (let ((big (body-island-id (mini-body w 1))))
      (mini-begin-touch w (mini-create-contact w 4 2))
      ;; the 3-body island survives, the 2-body one is appended in order
      (is= big (body-island-id (mini-body w 4)))
      (is= '(1 2 3 4 5) (island-bodies-list w big))
      (is= 3 (contact-link-array-count (island-contacts (mini-island w big))))
      (is= 1 (joint-link-array-count (island-joints (mini-island w big))))
      (is= 0 (joint-island-index (mini-joint w 0)))
      (is= 2 (contact-island-index (mini-contact w 2)))
      ;; a static contact only joins the island of its dynamic body
      (mini-begin-touch w (mini-create-contact w 0 5))
      (is= big (contact-island-id (mini-contact w 3)))
      (is= +null-index+ (body-island-id (mini-body w 0)))
      (validate-island w big)
      (is= 1 (length (awake-island-ids w))))))

(deftest island-unlink-and-split
  (let ((w (mini-world)))
    (dotimes (i 7) (mini-create-body w i :type (if (= i 0) +static-body+ +dynamic-body+)))
    ;; chain 1-2-3-4 by contacts, 4-5 by joint, 6 touches static 0 and 5
    (let ((c12 (mini-create-contact w 1 2))
          (c23 (mini-create-contact w 2 3))
          (c34 (mini-create-contact w 3 4))
          (c56 (mini-create-contact w 5 6))
          (c06 (mini-create-contact w 0 6)))
      (dolist (c (list c12 c23 c34 c56 c06)) (mini-begin-touch w c))
      (mini-create-joint w 4 5)
      (let ((island-id (body-island-id (mini-body w 1))))
        (is= 6 (length (island-bodies-list w island-id)))
        ;; break 2-3: two components {1 2} and {3 4 5 6}
        (mini-end-touch w c23)
        (is= 1 (island-constraint-remove-count (mini-island w island-id)))
        (is= +null-index+ (contact-island-id (mini-contact w c23)))
        (setf (world-split-island-id w) island-id)
        (split-island-task w)
        (is= +null-index+ (world-split-island-id w))
        (is= +null-index+ (island-set-index (mini-island w island-id)))
        (let ((a (body-island-id (mini-body w 1)))
              (b (body-island-id (mini-body w 3))))
          (is (/= a b))
          (is= (body-island-id (mini-body w 2)) a)
          (dolist (i '(4 5 6)) (is= b (body-island-id (mini-body w i))))
          ;; new islands in order of first body; bodies in base order
          (is= (sort (list a b) #'<) (sort (awake-island-ids w) #'<))
          (is= 1 (contact-link-array-count (island-contacts (mini-island w a))))
          (is= 3 (contact-link-array-count (island-contacts (mini-island w b))))
          (is= 1 (joint-link-array-count (island-joints (mini-island w b))))
          (is= 0 (island-constraint-remove-count (mini-island w b)))
          (validate-island w a)
          (validate-island w b)
          ;; unlinking a joint of a still connected island: no split
          (unlink-joint w (mini-joint w 0))
          (unlink-joint w (mini-joint w 0)) ; second call: not in an island, no-op
          (is= 1 (island-constraint-remove-count (mini-island w b)))
          (is= +null-index+ (joint-island-id (mini-joint w 0))))))))

(deftest island-split-connected-resets-count
  (let ((w (mini-world)))
    (dotimes (i 3) (mini-create-body w i :type +dynamic-body+))
    (let ((c01 (mini-create-contact w 0 1))
          (c12 (mini-create-contact w 1 2))
          (c02 (mini-create-contact w 0 2)))
      (dolist (c (list c01 c12 c02)) (mini-begin-touch w c))
      (let ((island-id (body-island-id (mini-body w 0))))
        (mini-end-touch w c01)
        (split-island w island-id)
        (is= island-id (body-island-id (mini-body w 0)))
        (is= 0 (island-constraint-remove-count (mini-island w island-id)))
        (is= 1 (length (awake-island-ids w)))))))

(deftest island-validate-catches-corruption
  (let ((w (mini-world)))
    (dotimes (i 3) (mini-create-body w i :type +dynamic-body+))
    (mini-begin-touch w (mini-create-contact w 0 1))
    (let ((island-id (body-island-id (mini-body w 0))))
      (validate-island w island-id)
      (validate-island w +null-index+)
      (setf (body-island-index (mini-body w 1)) 0)
      (is (handler-case (progn (validate-island w island-id) nil) (error () t)))
      (setf (body-island-index (mini-body w 1)) 1)
      (setf (contact-island-index (mini-contact w 0)) 5)
      (is (handler-case (progn (validate-island w island-id) nil) (error () t))))))

(deftest island-split-union-find-helpers
  (let ((parents (make-array 6 :element-type '(signed-byte 32) :initial-contents '(0 1 2 3 4 5)))
        (ranks (make-array 6 :element-type '(signed-byte 32) :initial-element 0))
        (cc (make-array 6 :element-type '(signed-byte 32) :initial-contents '(1 1 0 0 2 0)))
        (jc (make-array 6 :element-type '(signed-byte 32) :initial-element 0)))
    (loom-box2d/internal::island-union parents ranks 0 1 cc jc) ; equal ranks: 1 under 0
    (is= '(0 0 1) (list (aref parents 1) (aref ranks 1) (aref ranks 0)))
    (is= 2 (aref cc 0))
    (loom-box2d/internal::island-union parents ranks 2 1 cc jc) ; rank 0 < 1: 2 under 0
    (is= 0 (aref parents 2))
    (loom-box2d/internal::island-union parents ranks 3 4 cc jc)
    (loom-box2d/internal::island-union parents ranks 4 2 cc jc) ; equal ranks 1: 0 under 3
    (is= 3 (loom-box2d/internal::island-find-parent parents 1))
    (is= 4 (aref cc 3))
    (loom-box2d/internal::island-union parents ranks 1 2 cc jc) ; same root: nothing
    (is= 4 (aref cc 3))))
