;;;; tests for src/distance.lisp

(in-package #:loom-box2d/test)

;;; ------------------------------------------------------------ golden helpers

(defun golden-float (x)
  "A golden value as a single-float (golden.h prints non-finite values as symbols)."
  (cond ((floatp x) x)
        ((string= (symbol-name x) "+INF") sb-ext:single-float-positive-infinity)
        ((string= (symbol-name x) "-INF") sb-ext:single-float-negative-infinity)
        (t (f32-from-bits #x7fc00000))))

(defun golden-floats (list)
  (make-array (length list) :element-type 'single-float
                            :initial-contents (mapcar #'golden-float list)))

(defun golden-proxy (spec proxy)
  "Fill PROXY from (count radius (x0 y0 ...))."
  (destructuring-bind (count radius points) spec
    (make-proxy (golden-floats points) count radius proxy)))

(defun golden-cache (spec cache)
  "Fill the SIMPLEX-CACHE CACHE from (count a0 a1 a2 b0 b1 b2)."
  (destructuring-bind (count &rest indices) spec
    (setf (simplex-cache-count cache) count)
    (dotimes (i 3)
      (setf (aref (simplex-cache-index-a cache) i) (nth i indices)
            (aref (simplex-cache-index-b cache) i) (nth (+ i 3) indices)))
    cache))

(defun cache-list (cache)
  (list* (simplex-cache-count cache)
         (append (coerce (simplex-cache-index-a cache) 'list)
                 (coerce (simplex-cache-index-b cache) 'list))))

(defun golden-sweep (spec sweep)
  (destructuring-bind (lcx lcy c1x c1y c2x c2y q1c q1s q2c q2s) (mapcar #'golden-float spec)
    (setf (sweep-local-center sweep) (v2 lcx lcy)
          (sweep-c1 sweep) (v2 c1x c1y)
          (sweep-c2 sweep) (v2 c2x c2y)
          (sweep-q1 sweep) (rot q1c q1s)
          (sweep-q2 sweep) (rot q2c q2s))
    sweep))

(defun golden-records (kind)
  (remove-if-not (lambda (form) (eq (first form) kind)) (read-golden "distance")))

(defun values-of (list)
  "The golden values LIST as multiple values, non-finite floats converted."
  (values-list (mapcar (lambda (x)
                         (if (and (symbolp x) (not (member x '(t nil)))) (golden-float x) x))
                       list)))

(defparameter +toi-states+ #(:unknown :failed :overlapped :hit :separated))

;;; ------------------------------------------------------------- golden tests

(deftest distance-golden-sweep-transform
  (with-ieee-arithmetic ()
    (let ((sweep (make-sweep)))
      (dolist (r (golden-records :sweep))
        (destructuring-bind (spec time expected) (rest r)
          (golden-sweep spec sweep)
          (is= (values-of expected) (get-sweep-transform sweep (golden-float time))))))))

(deftest distance-golden-segment
  (with-ieee-arithmetic ()
    (let ((result (make-segment-distance-result)))
      (dolist (r (golden-records :segment))
        (destructuring-bind (in expected) (rest r)
          (destructuring-bind (p1x p1y q1x q1y p2x p2y q2x q2y) (mapcar #'golden-float in)
            (is= (values-of expected)
                 (segment-distance (v2 p1x p1y) (v2 q1x q1y) (v2 p2x p2y) (v2 q2x q2y)))
            (compute-segment-distance p1x p1y q1x q1y p2x p2y q2x q2y result)
            (is= (values-of expected)
                 (multiple-value-call #'values
                   (segment-distance-result-closest1 result)
                   (segment-distance-result-closest2 result)
                   (segment-distance-result-fraction1 result)
                   (segment-distance-result-fraction2 result)
                   (segment-distance-result-distance-squared result)))))))))

(deftest distance-golden-offset-proxy
  (let ((in (make-shape-proxy)) (out (make-shape-proxy)))
    (dolist (r (golden-records :offset-proxy))
      (destructuring-bind (spec (px py c s) (count radius points)) (rest r)
        (golden-proxy spec in)
        (make-offset-proxy (shape-proxy-points in) (shape-proxy-count in) (shape-proxy-radius in)
                           (v2 px py) (rot c s) out)
        (is (= count (shape-proxy-count out)))
        (is= radius (shape-proxy-radius out))
        (is= (values-of points)
             (values-list (coerce (subseq (shape-proxy-points out) 0 (* 2 count)) 'list)))))))

(deftest distance-golden-shape-distance
  (with-ieee-arithmetic ()
    (let ((input (make-distance-input)) (cache (make-simplex-cache)) (output (make-distance-output))
          (iterations (make-hash-table)))
      (dolist (r (golden-records :distance))
        (destructuring-bind (pa pb (px py c s) use-radii cache-in expected cache-out) (rest r)
          (golden-proxy pa (distance-input-proxy-a input))
          (golden-proxy pb (distance-input-proxy-b input))
          (setf (distance-input-transform input) (values px py c s)
                (distance-input-use-radii input) use-radii)
          (golden-cache cache-in cache)
          (shape-distance input cache output)
          (incf (gethash (distance-output-iterations output) iterations 0))
          (is= (values-of expected)
               (multiple-value-call #'values
                 (distance-output-point-a output) (distance-output-point-b output)
                 (distance-output-normal output) (distance-output-distance output)
                 (distance-output-iterations output) (distance-output-simplex-count output)))
          (is (equal cache-out (cache-list cache)))))
      ;; the data reaches the early overlap returns and long iterations
      (is (gethash 0 iterations))
      (is (gethash 3 iterations)))))

(deftest distance-golden-shape-cast
  (with-ieee-arithmetic ()
    (let ((input (make-shape-cast-pair-input)) (output (make-cast-output))
          (hits 0) (misses 0))
      (dolist (r (golden-records :cast))
        (destructuring-bind (pa pb (px py c s) (tx ty) max-fraction can-encroach expected) (rest r)
          (golden-proxy pa (shape-cast-pair-input-proxy-a input))
          (golden-proxy pb (shape-cast-pair-input-proxy-b input))
          (setf (shape-cast-pair-input-transform input) (values px py c s)
                (shape-cast-pair-input-translation-b input) (values tx ty)
                (shape-cast-pair-input-max-fraction input) max-fraction
                (shape-cast-pair-input-can-encroach input) can-encroach)
          (shape-cast input output)
          (if (cast-output-hit output) (incf hits) (incf misses))
          (is= (values-of expected)
               (multiple-value-call #'values
                 (cast-output-normal output) (cast-output-point output)
                 (cast-output-fraction output) (cast-output-iterations output)
                 (cast-output-hit output)))))
      (is (> hits 50))
      (is (> misses 50)))))

(deftest distance-golden-time-of-impact
  (with-ieee-arithmetic ()
    (let ((input (make-toi-input)) (output (make-toi-output)) (states '()))
      (dolist (r (golden-records :toi))
        (destructuring-bind (pa pb sa sb max-fraction (state . expected)) (rest r)
          (golden-proxy pa (toi-input-proxy-a input))
          (golden-proxy pb (toi-input-proxy-b input))
          (golden-sweep sa (toi-input-sweep-a input))
          (golden-sweep sb (toi-input-sweep-b input))
          (setf (toi-input-max-fraction input) max-fraction)
          (time-of-impact input output)
          (pushnew (toi-output-state output) states)
          (is= (multiple-value-call #'values (aref +toi-states+ state) (values-of expected))
               (multiple-value-call #'values
                 (toi-output-state output) (toi-output-point output)
                 (toi-output-normal output) (toi-output-fraction output)))))
      ;; every reachable state is covered
      (dolist (state '(:failed :overlapped :hit :separated))
        (is (member state states))))))

;;; ------------------------------------------------- box2d's test_distance.c

(defconstant +flt-epsilon+ 1.1920929f-7)

(defun make-test-proxy (points radius)
  (make-proxy (golden-floats points) (floor (length points) 2) radius (make-shape-proxy)))

(defun ensure-small (value tolerance) (<= (abs value) tolerance))

(deftest box2d-segment-distance-test
  (multiple-value-bind (c1x c1y c2x c2y f1 f2 dsq)
      (segment-distance (v2 -1f0 -1f0) (v2 -1f0 1f0) (v2 2f0 0f0) (v2 1f0 0f0))
    (is (ensure-small (- f1 0.5f0) +flt-epsilon+))
    (is (ensure-small (- f2 1.0f0) +flt-epsilon+))
    (is (ensure-small (+ c1x 1.0f0) +flt-epsilon+))
    (is (ensure-small c1y +flt-epsilon+))
    (is (ensure-small (- c2x 1.0f0) +flt-epsilon+))
    (is (ensure-small c2y +flt-epsilon+))
    (is (ensure-small (- dsq 4.0f0) +flt-epsilon+))))

(defparameter *box-points* '(-1f0 -1f0 1f0 -1f0 1f0 1f0 -1f0 1f0))
(defparameter *segment-points* '(2f0 -1f0 2f0 1f0))

(deftest box2d-shape-distance-test
  (let ((input (make-distance-input :proxy-a (make-test-proxy *box-points* 0f0)
                                    :proxy-b (make-test-proxy *segment-points* 0f0)))
        (output (make-distance-output)))
    (setf (distance-input-transform input) (values 0f0 0f0 1f0 0f0))
    (shape-distance input (make-simplex-cache) output)
    (is (ensure-small (- (distance-output-distance output) 1f0) +flt-epsilon+))))

(deftest box2d-shape-cast-test
  (let ((input (make-shape-cast-pair-input :proxy-a (make-test-proxy *box-points* 0f0)
                                           :proxy-b (make-test-proxy *segment-points* 0f0)
                                           :max-fraction 1f0))
        (output (make-cast-output)))
    (setf (shape-cast-pair-input-transform input) (values 0f0 0f0 1f0 0f0)
          (shape-cast-pair-input-translation-b input) (v2 -2f0 0f0))
    (with-ieee-arithmetic () (shape-cast input output))
    (is (cast-output-hit output))
    (is (ensure-small (- (cast-output-fraction output) 0.5f0) 0.005f0))))

(deftest box2d-shape-distance-short-edge-test
  (let* ((h 0.0016f0)
         (input (make-distance-input
                 :proxy-a (make-test-proxy (list -0.5f0 (- h) 0.5f0 (- h) 0.5f0 h -0.5f0 h) 0f0)
                 :proxy-b (make-test-proxy (list (+ 0.5f0 (linear-slop)) 0f0) 0f0)))
         (output (make-distance-output)))
    (setf (distance-input-transform input) (values 0f0 0f0 1f0 0f0))
    (with-ieee-arithmetic () (shape-distance input (make-simplex-cache) output))
    (is (> (distance-output-distance output) 0f0))
    (is (v2-normalized-p (distance-output-normal output)))
    (is (ensure-small (- (distance-output-distance output) (linear-slop)) 1f-6))))

(deftest box2d-time-of-impact-test
  (let ((input (make-toi-input :proxy-a (make-test-proxy *box-points* 0f0)
                               :proxy-b (make-test-proxy *segment-points* 0f0)
                               :max-fraction 1f0))
        (output (make-toi-output)))
    (dolist (sweep (list (toi-input-sweep-a input) (toi-input-sweep-b input)))
      (setf (sweep-q1 sweep) (rot 1f0 0f0) (sweep-q2 sweep) (rot 1f0 0f0)))
    (setf (sweep-c2 (toi-input-sweep-b input)) (v2 -2f0 0f0))
    (with-ieee-arithmetic () (time-of-impact input output))
    (is (eq :hit (toi-output-state output)))
    (is (ensure-small (- (toi-output-fraction output) 0.5f0) 0.005f0))))

;;; --------------------------------------------------------------- allocation

(deftest distance-no-allocation
  (let* ((din (make-distance-input :proxy-a (make-test-proxy *box-points* 0.1f0)
                                   :proxy-b (make-test-proxy '(0f0 0f0 1f0 0.5f0 0.3f0 1f0) 0.1f0)
                                   :use-radii t))
         (cache (make-simplex-cache))
         (dout (make-distance-output))
         (cin (make-shape-cast-pair-input :proxy-a (make-test-proxy *box-points* 0.1f0)
                                          :proxy-b (make-test-proxy *segment-points* 0.05f0)
                                          :max-fraction 1f0 :can-encroach t))
         (cout (make-cast-output))
         (tin (make-toi-input :proxy-a (make-test-proxy *box-points* 0f0)
                              :proxy-b (make-test-proxy *segment-points* 0f0)
                              :max-fraction 1f0))
         (tout (make-toi-output))
         (sum 0f0))
    (declare (single-float sum))
    (setf (distance-input-transform din) (values 3f0 0.5f0 0.8f0 0.6f0)
          (shape-cast-pair-input-transform cin) (values 3f0 0.5f0 1f0 0f0)
          (shape-cast-pair-input-translation-b cin) (values -5f0 0f0))
    (dolist (sweep (list (toi-input-sweep-a tin) (toi-input-sweep-b tin)))
      (setf (sweep-q1 sweep) (rot 1f0 0f0) (sweep-q2 sweep) (rot 0.8f0 0.6f0)))
    (setf (sweep-c1 (toi-input-sweep-b tin)) (v2 3f0 0.2f0)
          (sweep-c2 (toi-input-sweep-b tin)) (v2 -2f0 0f0))
    (flet ((run ()
             (with-ieee-arithmetic ()
               (dotimes (i 1000)
                 (setf (simplex-cache-count cache) 0)
                 (shape-distance din cache dout)
                 (shape-distance din cache dout)
                 (shape-cast cin cout)
                 (time-of-impact tin tout)
                 (setf (sweep-c1 (toi-input-sweep-a tin)) (v2 0f0 (* 1f-6 i)))
                 (incf sum (nth-value 6 (segment-distance (v2 0f0 0f0) (v2 1f0 (* 1f-3 i))
                                                          (v2 2f0 0f0) (v2 3f0 1f0))))
                 (incf sum (nth-value 0 (get-sweep-transform (toi-input-sweep-b tin) 0.5f0)))))))
      (run)
      (let ((before (sb-ext:get-bytes-consed)))
        (run)
        (is (= 0 (- (sb-ext:get-bytes-consed) before)))))
    (is (eq :hit (toi-output-state tout)))
    (is (cast-output-hit cout))))
