;;;; tests for src/chain-builder.lisp (golden: tests/golden/chain-builder.c)

(in-package #:loom-box2d/test)

(defun chain-builder-polygons (forms)
  "A simple-vector of POLYGON from golden vertex lists (only vertices and count
are read by COMPUTE-CHAINS)."
  (coerce (loop for vertices in forms
                collect (let ((p (make-polygon)))
                          (loop for (x y) in vertices for i from 0
                                do (setf (v2-aref (polygon-vertices p) i) (values x y)))
                          (setf (polygon-count p) (length vertices))
                          p))
          'simple-vector))

(defun chain-builder-result-form (result)
  "The CHAIN-RESULT in the golden layout: status number and point lists."
  (list (ecase (chain-result-status result) (:success 0) (:corner-touch 1) (:overlap 2))
        (loop for chain across (or (chain-result-chains result) #())
              collect (loop for i below (chain-data-count chain)
                            collect (multiple-value-list (v2-aref (chain-data-points chain) i))))))

(deftest chain-builder-golden
  (let ((cases 0))
    (dolist (form (read-golden "chain-builder"))
      (destructuring-bind (name tolerance polygons status chains) (rest form)
        (let* ((p (chain-builder-polygons polygons))
               (result (compute-chains (if (zerop (length p)) nil p) (length p) tolerance)))
          (incf cases)
          (incf *checks*)
          (unless (gold-same (list status chains) (chain-builder-result-form result))
            (report-failure name "case ~d (~a, tolerance ~a): expected ~s~%     got      ~s"
                            cases name tolerance (list status chains)
                            (chain-builder-result-form result)))
          (is (= (chain-result-chain-count result) (length chains)))
          (free-chains result)
          (is (and (null (chain-result-chains result)) (= 0 (chain-result-chain-count result)))))))
    (is (> cases 150))))

(defun %chain-loop-area (chain)
  (let ((area 0f0) (count (chain-data-count chain)) (points (chain-data-points chain)))
    (dotimes (i count area)
      (multiple-value-bind (x1 y1) (v2-aref points i)
        (multiple-value-bind (x2 y2) (v2-aref points (if (< (1+ i) count) (1+ i) 0))
          (incf area (* 0.5f0 (- (* x1 y2) (* y1 x2)))))))))

(defun %chain-box (hx hy x y)
  (make-offset-box hx hy (values x y) (values 1f0 0f0) (make-polygon)))

(deftest chain-builder-box2d-tests
  ;; box2d test/test_chain.c ComputeChainsTest (without creating the chains)
  (let ((slop (linear-slop)))
    (let ((r (compute-chains (vector (%chain-box 0.5f0 0.5f0 -1f-4 -1f-4)
                                     (%chain-box 0.5f0 0.5f0 1f0 0f0)
                                     (%chain-box 0.5f0 0.5f0 2.0001f0 1f-4))
                             3 slop)))
      (is (eq :success (chain-result-status r)))
      (is (= 1 (chain-result-chain-count r)))
      (is (= 4 (chain-data-count (svref (chain-result-chains r) 0))))
      (is (< (abs (- (%chain-loop-area (svref (chain-result-chains r) 0)) 3f0)) 0.01f0)))
    (let ((r (compute-chains (vector (%chain-box 0.5f0 0.5f0 0.5f0 0.5f0)
                                     (%chain-box 0.5f0 0.5f0 1.5f0 1.5f0))
                             2 slop)))
      (is (eq :corner-touch (chain-result-status r)))
      (is (= 1 (chain-result-chain-count r)))
      (is (= 8 (chain-data-count (svref (chain-result-chains r) 0)))))
    (let ((r (compute-chains (vector (%chain-box 0.5f0 0.5f0 0f0 0f0) (%chain-box 0.5f0 0.5f0 0f0 0f0))
                             2 slop)))
      (is (eq :overlap (chain-result-status r))))
    (let ((r (compute-chains nil 0 slop)))
      (is (and (null (chain-result-chains r)) (= 0 (chain-result-chain-count r))
               (eq :success (chain-result-status r)))))))
