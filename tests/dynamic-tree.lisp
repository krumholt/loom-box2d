;;;; tests for src/dynamic-tree.lisp

(in-package #:loom-box2d/test)

;;; ------------------------------------------------------------ helpers

(defun gold (x)
  "A golden value: the symbols +inf -inf nan become single-floats."
  (if (symbolp x)
      (let ((name (symbol-name x)))
        (cond ((string= name "+INF") sb-ext:single-float-positive-infinity)
              ((string= name "-INF") sb-ext:single-float-negative-infinity)
              ((string= name "NAN") (sb-kernel:make-single-float #x7FC00000))
              (t x)))
      x))

(defun gold-same (expected got)
  "Structural equality of a golden form and a Lisp result; floats bit-exact."
  (cond ((and (consp expected) (consp got))
         (and (gold-same (car expected) (car got)) (gold-same (cdr expected) (cdr got))))
        ((or (consp expected) (consp got)) nil)
        (t (same (gold expected) got))))

(defmacro is-gold (expected form)
  `(let ((e ,expected) (g ,form))
     (incf *checks*)
     (unless (gold-same e g)
       (report-failure ',form "expected ~s~%     got      ~s" e g))))

(defun tree-state (tree)
  "The tree in the golden (state ...) layout."
  (list (tree-node-end tree) (tree-node-capacity tree) (tree-pair-free-list tree)
        (tree-proxy-count tree) (tree-proxy-capacity tree) (tree-proxy-free-list tree)
        (tree-dfs-ordered tree) (tree-rebuild-capacity tree) (and (tree-swap-aabbs tree) t)
        (loop for i below (tree-node-end tree)
              collect (append (multiple-value-list (aabb-aref (tree-aabbs tree) i))
                              (list (aref (tree-flags tree) i) (aref (tree-heights tree) i)
                                    (aref (tree-parents tree) i))))
        (loop for i below (tree-proxy-capacity tree)
              collect (list (aref (tree-proxy-user-data tree) i) (aref (tree-proxy-category-bits tree) i)
                            (aref (tree-proxy-nodes tree) i) (aref (tree-proxy-next tree) i)))))

(defun tree-info (tree)
  (append (list (dynamic-tree-get-height tree) (dynamic-tree-get-area-ratio tree))
          (multiple-value-list (dynamic-tree-get-root-bounds tree))
          (list (dynamic-tree-get-proxy-count tree) (has-tree-moved tree) (needs-rebuild tree))))

(defun make-ray (ox oy tx ty max-fraction)
  (let ((r (make-ray-cast-input :max-fraction max-fraction)))
    (setf (ray-cast-input-origin r) (v2 ox oy)
          (ray-cast-input-translation r) (v2 tx ty))
    r))

(defun make-box-cast (lx ly ux uy tx ty max-fraction)
  (let ((b (make-box-cast-input :max-fraction max-fraction)))
    (setf (box-cast-input-box b) (aabb lx ly ux uy)
          (box-cast-input-translation b) (v2 tx ty))
    b))

(defun replay-callback (expected-visits check-input)
  "A cast callback that records (id user input-max returned) and returns the
value box2d's callback returned at the same visit. Returns the callback and a
function giving the recorded visits."
  (let ((visits '()) (pending expected-visits))
    (values (lambda (input id user-data)
              (funcall check-input input)
              (let* ((next (pop pending))
                     (ret (if next (gold (fourth next)) -1f0))
                     (in-max (if (ray-cast-input-p input)
                                 (ray-cast-input-max-fraction input)
                                 (box-cast-input-max-fraction input))))
                (push (list id user-data in-max ret) visits)
                ret))
            (lambda () (reverse visits)))))

(defun replay-golden (name)
  "Run every operation of golden file NAME against the port, comparing results."
  (let ((tree nil) (line 0))
    (dolist (form (read-golden name))
      (incf line)
      (let ((op (symbol-name (first form))) (args (rest form)))
        (progn
          (cond
            ((string= op "TREE") (setf tree (create-dynamic-tree (first args))))
            ((string= op "CREATE")
             (destructuring-bind (lx ly ux uy cat user moved arrow id) args
               (declare (ignore arrow))
               (is= id (create-tree-proxy-internal tree (values lx ly ux uy) cat user moved))))
            ((string= op "DESTROY") (destroy-tree-proxy tree (first args)))
            ((string= op "MOVE")
             (destructuring-bind (id lx ly ux uy moved) args
               (dynamic-tree-move-proxy-internal tree id (values lx ly ux uy) moved)))
            ((string= op "ENLARGE")
             (destructuring-bind (id lx ly ux uy) args
               (dynamic-tree-enlarge-proxy tree id (values lx ly ux uy))))
            ((string= op "MARK")
             (destructuring-bind (id lx ly ux uy) args
               (dynamic-tree-mark-proxy-moved tree id (values lx ly ux uy))))
            ((string= op "MARK-SERIAL") (dynamic-tree-mark-proxy-moved-serial tree (first args)))
            ((string= op "REFIT") (dynamic-tree-refit tree))
            ((string= op "CLEAR-MOVED") (dynamic-tree-clear-moved tree))
            ((string= op "SET-CAT") (dynamic-tree-set-category-bits tree (first args) (second args)))
            ((string= op "REBUILD")
             (is= (third args) (dynamic-tree-rebuild tree (first args))))
            ((string= op "GATHER")
             (let* ((ids (make-array (tree-proxy-capacity tree) :element-type '(signed-byte 32)))
                    (n (dynamic-tree-gather-moved-proxies tree ids)))
               (is-gold (second args) (coerce (subseq ids 0 n) 'list))))
            ((string= op "STATE")
             (is-gold args (tree-state tree))
             (dynamic-tree-validate tree))
            ((string= op "INFO") (is-gold args (tree-info tree)))
            ((string= op "PROXY")
             (let ((id (first args)))
               (is-gold (rest args) (list* (dynamic-tree-get-user-data tree id)
                                           (dynamic-tree-get-category-bits tree id)
                                           (multiple-value-list (dynamic-tree-get-proxy-bounds tree id))))))
            ((string= op "QUERY")
             (destructuring-bind (all lx ly ux uy mask stop arrow visits nv lv) args
               (declare (ignore arrow))
               (let* ((got '()) (n 0)
                      (callback (lambda (id user-data)
                                  (push (list id user-data) got)
                                  (/= (incf n) stop))))
                 (multiple-value-bind (node-visits leaf-visits)
                     (if all
                         (dynamic-tree-overlap-aabb-all tree (values lx ly ux uy) callback)
                         (dynamic-tree-overlap-aabb tree (values lx ly ux uy) mask callback))
                   (is-gold (list line visits nv lv) (list line (reverse got) node-visits leaf-visits))))))
            ((string= op "RAY")
             (destructuring-bind (ox oy tx ty max-fraction mask mode arrow visits nv lv) args
               (declare (ignore mode arrow))
               (multiple-value-bind (callback recorded)
                   (replay-callback visits
                                    (lambda (input)
                                      (is= (values ox oy tx ty)
                                           (multiple-value-call #'values
                                             (ray-cast-input-origin input)
                                             (ray-cast-input-translation input)))))
                 (multiple-value-bind (node-visits leaf-visits)
                     (dynamic-tree-cast-ray tree (make-ray ox oy tx ty max-fraction) mask callback)
                   (is-gold (list line visits nv lv)
                            (list line (funcall recorded) node-visits leaf-visits))))))
            ((string= op "BOX")
             (destructuring-bind (lx ly ux uy tx ty max-fraction mask mode arrow visits nv lv) args
               (declare (ignore mode arrow))
               (multiple-value-bind (callback recorded)
                   (replay-callback visits
                                    (lambda (input)
                                      (is= (values lx ly ux uy tx ty)
                                           (multiple-value-call #'values
                                             (box-cast-input-box input)
                                             (box-cast-input-translation input)))))
                 (multiple-value-bind (node-visits leaf-visits)
                     (dynamic-tree-cast-box tree (make-box-cast lx ly ux uy tx ty max-fraction)
                                            mask callback)
                   (is-gold (list line visits nv lv)
                            (list line (funcall recorded) node-visits leaf-visits))))))
            (t (error "unknown golden op ~s" op))))))
    line))

(deftest dynamic-tree-golden
  (is (> (replay-golden "dynamic-tree") 2000)))

;;; ------------------------------------------------------------ test_dynamic_tree.c

(defvar *tree-random* 12345)

(defun tree-random-float (lower upper)
  "RandomTreeFloat"
  (setf *tree-random* (ldb (byte 32 0) (+ (* 1664525 *tree-random*) 1013904223)))
  (+ lower (* (- upper lower) (* (float (ash *tree-random* -8) 1f0) (/ 1f0 16777216f0)))))

(defun random-tree-box (max-half-extent)
  "RandomTreeBox: four values."
  (let* ((x (tree-random-float -50f0 50f0)) (y (tree-random-float -50f0 50f0))
         (hx (tree-random-float 0.25f0 max-half-extent)) (hy (tree-random-float 0.25f0 max-half-extent)))
    (values (- x hx) (- y hy) (+ x hx) (+ y hy))))

(defun compare-query (tree proxy-ids lx ly ux uy)
  "CompareQuery: the tree's hits equal the brute-force overlaps, each once."
  (let ((hits (make-hash-table)) (bad nil))
    (dynamic-tree-overlap-aabb tree (values lx ly ux uy) #xFFFFFFFFFFFFFFFF
                               (lambda (id user-data)
                                 (declare (ignore user-data))
                                 (when (gethash id hits) (setf bad t))
                                 (setf (gethash id hits) t)))
    (and (not bad)
         (loop for id in proxy-ids
               always (eq (gethash id hits)
                          (aabb-overlaps-p (dynamic-tree-get-proxy-bounds tree id) (aabb lx ly ux uy))))
         (= (hash-table-count hits)
            (count-if (lambda (id) (aabb-overlaps-p (dynamic-tree-get-proxy-bounds tree id)
                                                    (aabb lx ly ux uy)))
                      proxy-ids)))))

(defun check-marks (tree index marked)
  "CheckMarks: a node is marked exactly when a leaf below it is. Returns
(values ok marked-below)."
  (let* ((flags (aref (tree-flags tree) index)) (m (moved-flag-p flags)))
    (if (leaf-flag-p flags)
        (values (eq m (gethash (flag-index flags) marked nil)) m)
        (multiple-value-bind (ok1 b1) (check-marks tree (flag-index flags) marked)
          (multiple-value-bind (ok2 b2) (check-marks tree (+ 1 (flag-index flags)) marked)
            (values (and ok1 ok2 (eq m (or b1 b2))) m))))))

(defun check-bounds (tree index)
  "CheckBounds: every internal node holds exactly the union of its children."
  (let ((flags (aref (tree-flags tree) index)) (a (tree-aabbs tree)))
    (or (leaf-flag-p flags)
        (let ((pair (flag-index flags)))
          (and (check-bounds tree pair) (check-bounds tree (+ pair 1))
               (equal (multiple-value-list (aabb-union (aabb-aref a pair) (aabb-aref a (+ pair 1))))
                      (multiple-value-list (aabb-aref a index))))))))

(deftest tree-create-destroy
  (let ((tree (create-dynamic-tree 16)))
    (create-tree-proxy-internal tree (aabb -1f0 -1f0 2f0 2f0) 1 0 nil)
    (is (= 2 (tree-node-end tree)))
    (is (= 1 (tree-proxy-count tree)))
    (destroy-dynamic-tree tree)
    (is (= 0 (tree-node-end tree)))
    (is (= 0 (tree-proxy-count tree)))))

(deftest tree-multiple-proxies
  (let* ((tree (create-dynamic-tree 16))
         (id1 (create-tree-proxy tree (aabb -5f0 -1f0 -3f0 1f0) 1 42))
         (id2 (create-tree-proxy tree (aabb -1f0 -1f0 1f0 1f0) 2 43))
         (id3 (create-tree-proxy tree (aabb 3f0 -1f0 5f0 1f0) 4 44)))
    (is (= 3 (dynamic-tree-get-proxy-count tree)))
    (is (equal '(42 43 44) (mapcar (lambda (id) (dynamic-tree-get-user-data tree id)) (list id1 id2 id3))))
    (is (equal '(1 2 4) (mapcar (lambda (id) (dynamic-tree-get-category-bits tree id)) (list id1 id2 id3))))
    ;; TreeQueryTest
    (let ((found '()))
      (multiple-value-bind (nodes leaves)
          (dynamic-tree-overlap-aabb tree (aabb -2f0 -2f0 2f0 2f0) #xFFFFFFFF
                                     (lambda (id user-data) (declare (ignore user-data)) (push id found) t))
        (declare (ignore nodes))
        (is (equal (list id2) found))
        (is (>= leaves 1))))
    (let ((found '()))
      (dynamic-tree-overlap-aabb-all tree (aabb -2f0 -2f0 2f0 2f0)
                                     (lambda (id user-data) (declare (ignore user-data)) (push id found) t))
      (is (equal (list id2) found)))))

(deftest tree-move-and-enlarge
  (let* ((tree (create-dynamic-tree 16))
         (id (create-tree-proxy tree (aabb 0f0 0f0 1f0 1f0) 1 100)))
    (dynamic-tree-move-proxy tree id (aabb 10f0 10f0 11f0 11f0))
    (is= (aabb 10f0 10f0 11f0 11f0) (dynamic-tree-get-proxy-bounds tree id))
    (dynamic-tree-enlarge-proxy tree id (aabb 9.5f0 9.5f0 11.5f0 11.5f0))
    (is= (aabb 9.5f0 9.5f0 11.5f0 11.5f0) (dynamic-tree-get-proxy-bounds tree id))))

(deftest tree-rebuild-and-heights
  (let ((tree (create-dynamic-tree 16)))
    (dotimes (i 12)
      (let ((x (* i 2f0)))
        (create-tree-proxy tree (aabb (- x 0.5f0) -0.5f0 (+ x 0.5f0) 0.5f0) #xFF i)))
    (is (= 12 (dynamic-tree-rebuild tree t)))
    (is (> (dynamic-tree-get-byte-count tree) 0))
    (is (> (dynamic-tree-get-height tree) 0)))
  ;; TreeRowHeightTest
  (let ((tree (create-dynamic-tree 16)))
    (dotimes (i 200)
      (let ((x (float i 1f0))) (create-tree-proxy tree (aabb x 0f0 (+ x 1f0) 1f0) 1 i)))
    (dynamic-tree-validate tree)
    (is (< (dynamic-tree-get-height tree) (* 2 (log 200f0 2)))))
  ;; TreeGridHeightTest and TreeGridMovementTest
  (let ((tree (create-dynamic-tree 16)) (ids '()) (min-height (log 400f0 2)))
    (dotimes (i 20)
      (dotimes (j 20)
        (let ((x (float i 1f0)) (y (float j 1f0)))
          (push (create-tree-proxy tree (aabb x y (+ x 1f0) (+ y 1f0)) 1 i) ids))))
    (setf ids (nreverse ids))
    (dynamic-tree-validate tree)
    (is (< (dynamic-tree-get-height tree) (* 2 min-height)))
    (dolist (id ids)
      (multiple-value-bind (lx ly ux uy) (dynamic-tree-get-proxy-bounds tree id)
        (dynamic-tree-move-proxy tree id (aabb (+ lx 10f0) (+ ly 20f0) (+ ux 10f0) (+ uy 20f0)))))
    (dynamic-tree-validate tree)
    (is (< (dynamic-tree-get-height tree) (* 3 min-height)))
    (dynamic-tree-rebuild tree t)
    (dynamic-tree-validate tree)
    (is (< (dynamic-tree-get-height tree) (* 2 min-height)))))

(deftest tree-query-brute-force
  (let ((*tree-random* 12345) (tree (create-dynamic-tree 200)) (ids '()))
    (dotimes (i 200)
      (push (create-tree-proxy tree (random-tree-box 2f0) 1 i) ids))
    (dynamic-tree-validate tree)
    (dotimes (i 32)
      (is (multiple-value-call #'compare-query tree ids (random-tree-box 8f0))))
    (is (= 200 (dynamic-tree-rebuild tree t)))
    (dynamic-tree-validate tree)
    (dotimes (i 32)
      (is (multiple-value-call #'compare-query tree ids (random-tree-box 8f0))))
    (loop for id in ids for i from 0
          when (evenp i) do (dynamic-tree-move-proxy tree id (random-tree-box 2f0)))
    (dynamic-tree-validate tree)
    (dotimes (i 32)
      (is (multiple-value-call #'compare-query tree ids (random-tree-box 8f0))))))

(deftest tree-mark-and-refit
  (let ((*tree-random* 12345) (tree (create-dynamic-tree 200)) (ids '()) (marked (make-hash-table)))
    (dotimes (i 200)
      (push (create-tree-proxy tree (random-tree-box 2f0) 1 i) ids))
    (setf ids (nreverse ids))
    (is (= 200 (dynamic-tree-rebuild tree t)))
    (is (tree-dfs-ordered tree))
    (is (= 400 (tree-node-end tree)))
    (is (not (has-tree-moved tree)))
    (loop for id in ids for i from 0
          when (zerop (mod i 3))
            do (multiple-value-bind (lx ly ux uy) (dynamic-tree-get-proxy-bounds tree id)
                 (dynamic-tree-mark-proxy-moved tree id (aabb (- lx 0.5f0) (- ly 0.5f0)
                                                              (+ ux 0.5f0) (+ uy 0.5f0)))
                 (setf (gethash id marked) t)))
    (multiple-value-bind (ok below) (check-marks tree +root-node+ marked)
      (is ok) (is below))
    (is (has-tree-moved tree))
    (dynamic-tree-refit tree)
    (dynamic-tree-validate tree)
    (is (check-bounds tree +root-node+))
    (is (check-marks tree +root-node+ marked))
    (dotimes (i 16)
      (is (multiple-value-call #'compare-query tree ids (random-tree-box 8f0))))
    (is (> (dynamic-tree-rebuild tree nil) 0))
    (is (not (has-tree-moved tree)))
    (multiple-value-bind (ok below) (check-marks tree +root-node+ (make-hash-table))
      (is ok) (is (not below)))
    (is (tree-dfs-ordered tree))
    (is (check-bounds tree +root-node+))
    (dynamic-tree-validate-no-moved tree)))

(deftest tree-dfs-order
  ;; A box around everything makes the root the best sibling: the order is
  ;; lost with nothing marked, and the rebuild runs for the order alone.
  (let ((*tree-random* 12345) (tree (create-dynamic-tree 200)))
    (dotimes (i 50) (create-tree-proxy tree (random-tree-box 2f0) 1 i))
    (is (= 50 (dynamic-tree-rebuild tree t)))
    (is (tree-dfs-ordered tree))
    (is (= 100 (tree-node-end tree)))
    (is (= +null-index+ (tree-pair-free-list tree)))
    (create-tree-proxy tree (aabb -100f0 -100f0 100f0 100f0) 1 50)
    (is (not (tree-dfs-ordered tree)))
    (is (not (has-tree-moved tree)))
    (is (needs-rebuild tree))
    (dynamic-tree-validate tree)
    (is (> (dynamic-tree-rebuild tree nil) 0))
    (is (tree-dfs-ordered tree))
    (is (= 102 (tree-node-end tree)))
    (dynamic-tree-validate tree)))

(deftest tree-validate-detects-damage
  (let ((tree (create-dynamic-tree 16)))
    (dotimes (i 8) (create-tree-proxy tree (aabb (float i 1f0) 0f0 (+ i 1f0) 1f0) 1 i))
    (dynamic-tree-validate tree)
    (incf (aref (tree-heights tree) +root-node+))
    (is (handler-case (progn (dynamic-tree-validate tree) nil)
          (error () t)))))

;;; ------------------------------------------------------------ allocation

(deftest tree-queries-do-not-allocate
  (let ((*tree-random* 777) (tree (create-dynamic-tree 1000)) (hits 0))
    (declare (fixnum hits))
    (dotimes (i 1000) (create-tree-proxy tree (random-tree-box 2f0) 1 i))
    (dynamic-tree-rebuild tree t)
    (let* ((query (lambda (id user-data) (declare (ignore id user-data)) (incf hits) t))
           (cast (lambda (input id user-data) (declare (ignore input id user-data)) (incf hits) 0.5f0))
           (ray (make-ray -60f0 -3f0 120f0 7f0 1f0))
           (box (make-box-cast -61f0 -4f0 -59f0 -2f0 120f0 7f0 1f0))
           ;; the mask read from a raw u64 slot, as callers do (a filter): all
           ;; bits set is a bignum, which passing to a full call would cons
           (filter (default-query-filter)))
      (flet ((run ()
               (dotimes (i 50)
                 (dynamic-tree-overlap-aabb tree (aabb -20f0 -20f0 20f0 20f0)
                                            (query-filter-mask-bits filter) query)
                 (dynamic-tree-overlap-aabb-all tree (aabb -20f0 -20f0 20f0 20f0) query)
                 (dynamic-tree-cast-ray tree ray (query-filter-mask-bits filter) cast)
                 (dynamic-tree-cast-box tree box (query-filter-mask-bits filter) cast))))
        (is-non-consing (:iterations 256 :name run) (run))
        (is (> hits 0))))
    ;; refit and a partial rebuild that fits the existing scratch arrays
    (multiple-value-bind (lx ly ux uy) (dynamic-tree-get-proxy-bounds tree 5)
      (dynamic-tree-mark-proxy-moved tree 5 (aabb (- lx 1f0) (- ly 1f0) (+ ux 1f0) (+ uy 1f0))))
    (is-non-consing (:iterations 2048 :name refit-and-rebuild)
      (dynamic-tree-refit tree)
      (dynamic-tree-rebuild tree nil)
      (dynamic-tree-rebuild tree t))))
