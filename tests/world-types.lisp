;;;; tests for src/world-types.lisp

(in-package #:loom-box2d/test)

(defmacro %both-widths (&body body)
  "BODY in the 8-wide and in the 4-wide context."
  `(progn (with-arithmetic (:f32.8) ,@body)
          (with-arithmetic (:f32.4) ,@body)))

(defun %bits (x) (sb-kernel:single-float-bits x))

(defun %bytes-consed (thunk)
  (let ((before (sb-ext:get-bytes-consed)))
    (funcall thunk)
    (- (sb-ext:get-bytes-consed) before)))

;;; ------------------------------------------------------------ body states

(defun %fill-states (n)
  "A body-state-array of N states with distinct values; flags include NaN
patterns and the dynamic bit on even bodies."
  (let ((a (make-body-state-array)))
    (dotimes (i n a)
      (let ((f (float i 1f0)))
        (body-state-array-push a (values (+ f 0.5f0) (- f) (* f 3f0) 0f0
                                         (+ f 0.25f0) (* f 7f0) (cos f) (sin f)))
        (setf (body-state-flags (body-state-array-data a) i)
              (logior (if (evenp i) +dynamic-flag+ 0) (if (zerop (mod i 3)) #x7f800001 #x00010000)
                      i))))))

(deftest body-state-accessors
  (let* ((a (%fill-states 5)) (s (body-state-array-data a)))
    (is= 5 (body-state-array-count a))
    (is= (values 2.5f0 -2f0) (body-state-linear-velocity s 2))
    (is= 6f0 (body-state-angular-velocity s 2))
    (is= (values 2.25f0 14f0) (body-state-delta-position s 2))
    (is= (values (cos 2f0) (sin 2f0)) (body-state-delta-rotation s 2))
    (is= (logior +dynamic-flag+ #x00010000 2) (body-state-flags s 2))
    (is= (logior +dynamic-flag+ #x7f800001 0) (body-state-flags s 0))
    ;; raw layout: 8 floats per body, loom-math's body-state order
    (is= 8 +body-state-stride+)
    (is= 2.5f0 (aref s 16))
    (is= (logior +dynamic-flag+ #x00010000 2) (%bits (aref s 19)))
    ;; whole-state read / write and VLET*
    (setf (body-state-values s 1) (identity-body-state))
    (is= (values 0f0 0f0 0f0 0f0 0f0 0f0 1f0 0f0) (body-state-values s 1))
    (vlet* (((b body-state) (body-state-values s 3)))
      (is= 3.5f0 b.vx)
      (is= (body-state-flags s 3) (%bits b.flags)))
    (setf (body-state-linear-velocity s 4) (values 9f0 8f0)
          (body-state-angular-velocity s 4) 7f0
          (body-state-delta-rotation s 4) (values 1f0 0f0))
    (is= (values 9f0 8f0 7f0) (values (aref s 32) (aref s 33) (aref s 34)))
    ;; remove-swap moves the last state (all 8 floats, flag bits intact) into the hole
    (let ((last-flags (body-state-flags s 4)))
      (is= 4 (body-state-array-remove-swap a 0))
      (is= 4 (body-state-array-count a))
      (is= (values 9f0 8f0) (body-state-linear-velocity s 0))
      (is= last-flags (body-state-flags s 0)))))

(deftest body-state-gather
  ;; what is stored with the accessors is what loom-math's wide gather reads
  (let* ((n 12) (a (%fill-states n)) (s (body-state-array-data a))
         (idx (make-array 16 :element-type '(signed-byte 32))))
    ;; base-1 indices, 0 = static
    (dotimes (k 16) (setf (aref idx k) (if (= 0 (mod k 5)) 0 (1+ (mod (* 7 k) n)))))
    (%both-widths
      (let ((l (wlanes)))
        (loop for o from 0 below 16 by l
              do (let ((out (make-array (* 8 l) :element-type 'single-float)))
                   (multiple-value-bind (vx vy w fl dpx dpy qc qs) (wgather-bodies s idx o)
                     (setf (wref out 0 0) vx (wref out 0 1) vy (wref out 0 2) w (wref out 0 3) fl
                           (wref out 0 4) dpx (wref out 0 5) dpy (wref out 0 6) qc (wref out 0 7) qs))
                   (dotimes (lane l)
                     (let ((i (aref idx (+ o lane))))
                       (is= (if (= i 0)
                                (values-list (mapcar #'%bits '(0f0 0f0 0f0 0f0 0f0 0f0 1f0 0f0)))
                                (values-list (mapcar #'%bits (multiple-value-list
                                                              (body-state-values s (1- i))))))
                            (values-list (loop for f below 8
                                               collect (%bits (aref out (+ (* f l) lane))))))))))))))

;;; ------------------------------------------------------------ copiers

(defun %manifold-with (k)
  (let ((m (make-manifold)))
    (setf (manifold-point-count m) 2
          (manifold-rolling-impulse m) (* k 1f0)
          (manifold-point-separation (manifold-point1 m)) (* k 2f0)
          (manifold-point-id (manifold-point2 m)) k)
    m))

(deftest copier-contact-sim
  (let ((src (make-contact-sim :contact-id 7 :friction 0.5f0 :sim-flags +sim-touching-flag+))
        (dst (make-contact-sim)))
    (copy-manifold-into (contact-sim-manifold src) (%manifold-with 3))
    (setf (aref (simplex-cache-index-a (contact-sim-cache src)) 1) 2
          (simplex-cache-count (contact-sim-cache src)) 2
          (contact-sim-cached-relative-pose src) (values 1f0 2f0 0f0 1f0))
    (let ((dst-manifold (contact-sim-manifold dst)) (dst-cache (contact-sim-cache dst)))
      (copy-contact-sim-into dst src)
      ;; embedded structs are copied into dst's own objects
      (is (eq dst-manifold (contact-sim-manifold dst)))
      (is (eq dst-cache (contact-sim-cache dst))))
    (is (not (eq (manifold-point1 (contact-sim-manifold dst)) (manifold-point1 (contact-sim-manifold src)))))
    ;; mutate the source deeply: the copy keeps the old values
    (setf (contact-sim-contact-id src) 0
          (contact-sim-cached-relative-pose src) (values 0f0 0f0 1f0 0f0)
          (manifold-point-separation (manifold-point1 (contact-sim-manifold src))) 99f0
          (manifold-point-id (manifold-point2 (contact-sim-manifold src))) 99
          (manifold-point-count (contact-sim-manifold src)) 0
          (aref (simplex-cache-index-a (contact-sim-cache src)) 1) 0)
    (is= 7 (contact-sim-contact-id dst))
    (is= 0.5f0 (contact-sim-friction dst))
    (is= +sim-touching-flag+ (contact-sim-sim-flags dst))
    (is= (values 1f0 2f0 0f0 1f0) (contact-sim-cached-relative-pose dst))
    (is= 2 (manifold-point-count (contact-sim-manifold dst)))
    (is= 6f0 (manifold-point-separation (manifold-point1 (contact-sim-manifold dst))))
    (is= 3 (manifold-point-id (manifold-point2 (contact-sim-manifold dst))))
    (is= 2 (aref (simplex-cache-index-a (contact-sim-cache dst)) 1))
    ;; reset
    (reset-manifold (contact-sim-manifold dst))
    (is= 0 (manifold-point-count (contact-sim-manifold dst)))
    (is= 0f0 (manifold-point-separation (manifold-point1 (contact-sim-manifold dst))))))

(deftest copier-body-sim
  (let ((src (make-body-sim :body-id 4 :flags (logior +is-bullet+ +dynamic-flag+) :inv-mass 2f0))
        (dst (make-body-sim)))
    (setf (body-sim-transform src) (values 1d300 -2d0 0.6f0 0.8f0)
          (body-sim-center src) (values 1d0 2d0))
    (copy-body-sim-into dst src)
    (setf (body-sim-transform src) (values 0d0 0d0 1f0 0f0) (body-sim-body-id src) 0)
    (is= (values 1d300 -2d0 0.6f0 0.8f0) (body-sim-transform dst))
    (is= (values 1d0 2d0) (body-sim-center dst))
    (is= 4 (body-sim-body-id dst))
    (is= 2f0 (body-sim-inv-mass dst))
    (reset-body-sim dst)
    (is= (values 0d0 0d0 0f0 0f0) (body-sim-transform dst))
    (is= 0 (body-sim-flags dst))))

(deftest copier-joint-sim
  (let ((src (make-joint-sim)) (dst (make-joint-sim)))
    (reset-joint-sim src :revolute)
    (setf (joint-sim-joint-id src) 3
          (joint-sim-local-frame-a src) (values 1f0 2f0 0f0 1f0)
          (revolute-joint-lower-angle (joint-sim-revolute-joint src)) -1f0
          (revolute-joint-spring-softness (joint-sim-revolute-joint src)) (softness 1f0 2f0 3f0)
          (revolute-joint-enable-limit (joint-sim-revolute-joint src)) t)
    (copy-joint-sim-into dst src)
    (is (eq :revolute (joint-sim-type dst)))
    (is (not (eq (joint-sim-revolute-joint dst) (joint-sim-revolute-joint src))))
    (setf (revolute-joint-lower-angle (joint-sim-revolute-joint src)) 5f0
          (joint-sim-local-frame-a src) (values 0f0 0f0 1f0 0f0))
    (is= 3 (joint-sim-joint-id dst))
    (is= (values 1f0 2f0 0f0 1f0) (joint-sim-local-frame-a dst))
    (is= -1f0 (revolute-joint-lower-angle (joint-sim-revolute-joint dst)))
    (is= (values 1f0 2f0 3f0) (revolute-joint-spring-softness (joint-sim-revolute-joint dst)))
    (is (revolute-joint-enable-limit (joint-sim-revolute-joint dst)))
    ;; reset = memset 0 + type
    (reset-joint-sim dst :revolute)
    (is= 0 (joint-sim-joint-id dst))
    (is= 0f0 (revolute-joint-lower-angle (joint-sim-revolute-joint dst)))
    (is (not (revolute-joint-enable-limit (joint-sim-revolute-joint dst))))
    ;; filter joints have no member
    (reset-joint-sim src :filter)
    (copy-joint-sim-into dst src)
    (is (eq :filter (joint-sim-type dst)))
    ;; motion lock: the bool[2] array is copied element-wise
    (reset-joint-sim src :motion-lock)
    (setf (aref (motion-lock-joint-lock-linear (joint-sim-motion-lock-joint src)) 1) 1)
    (copy-joint-sim-into dst src)
    (setf (aref (motion-lock-joint-lock-linear (joint-sim-motion-lock-joint src)) 1) 0)
    (is= 1 (aref (motion-lock-joint-lock-linear (joint-sim-motion-lock-joint dst)) 1))))

(deftest copier-shape-and-others
  ;; shape: material, filter and geometry deep
  (let ((src (make-shape :id 2)) (dst (make-shape)))
    (set-shape-geometry src +circle-shape+ (make-circle :radius 0.5f0))
    (setf (surface-material-friction (shape-material src)) 0.3f0
          (filter-group-index (shape-filter src)) -2)
    (copy-shape-into dst src)
    (setf (circle-radius (shape-circle src)) 9f0
          (surface-material-friction (shape-material src)) 9f0
          (filter-group-index (shape-filter src)) 9)
    (is= +circle-shape+ (shape-type dst))
    (is= 0.5f0 (circle-radius (shape-circle dst)))
    (is= 0.5f0 (get-shape-radius dst))
    (is= 0.3f0 (surface-material-friction (shape-material dst)))
    (is= -2 (filter-group-index (shape-filter dst)))
    ;; changing the type replaces the geometry object
    (set-shape-geometry src +polygon-shape+ (make-box 1f0 1f0 (make-polygon)))
    (copy-shape-into dst src)
    (is= +polygon-shape+ (shape-type dst))
    (is= 4 (polygon-count (shape-polygon dst))))
  ;; contact / joint edges: int32[6] copied element-wise
  (let ((src (make-contact)) (dst (make-contact)))
    (setf (contact-edge-body-id src 1) 5 (contact-edge-next-key src 0) 9 (contact-flags src) 3)
    (copy-contact-into dst src)
    (setf (contact-edge-body-id src 1) 0 (contact-edge-next-key src 0) 0)
    (is= 5 (contact-edge-body-id dst 1))
    (is= 9 (contact-edge-next-key dst 0))
    (is= 3 (contact-flags dst)))
  (let ((j (make-joint)))
    (setf (joint-edge-prev-key j 1) 11)
    (is= 11 (aref (joint-edges j) 4)))
  ;; contact constraint: points deep
  (let ((src (make-contact-constraint :index-a 3)) (dst (make-contact-constraint)))
    (setf (contact-constraint-point-normal-impulse (contact-constraint-point-ref src 1)) 4f0)
    (copy-contact-constraint-into dst src)
    (setf (contact-constraint-point-normal-impulse (contact-constraint-point-ref src 1)) 0f0)
    (is= 4f0 (contact-constraint-point-normal-impulse (contact-constraint-point-ref dst 1)))
    (is= 3 (contact-constraint-index-a dst)))
  ;; island and solver set: arrays are shared, as C's memcpy shares the pointers
  (let ((src (make-island :island-id 4)) (dst (make-island)))
    (int-array-push (island-bodies src) 7)
    (copy-island-into dst src)
    (is (eq (island-bodies src) (island-bodies dst)))
    (is= 4 (island-island-id dst))
    (reset-island src)
    (is= 0 (int-array-count (island-bodies src)))
    (is= 0 (island-island-id src)))
  (let ((src (make-solver-set :set-index 5)) (dst (make-solver-set)))
    (copy-solver-set-into dst src)
    (is (eq (solver-set-body-sims src) (solver-set-body-sims dst)))
    (is= 5 (solver-set-set-index dst))
    (body-sim-array-emplace (solver-set-body-sims src))
    (reset-solver-set src)
    (is= 0 (body-sim-array-count (solver-set-body-sims src)))
    (is= 0 (solver-set-set-index src))))

;;; ------------------------------------------------------------ moves between arrays

(defmacro %move-all (copier array-type src dst)
  "Move every element of SRC to DST the box2d way: emplace + copy, remove-swap."
  (flet ((op (name) (intern (format nil "~a-~a" array-type name) '#:loom-box2d/internal)))
    `(loop while (> (,(op "COUNT") ,src) 0)
           do (let ((i (1- (,(op "COUNT") ,src))))
                (,copier (,(op "EMPLACE") ,dst) (,(op "REF") ,src i))
                (,(op "REMOVE-SWAP") ,src i)))))

(defun %move-body-sims (a b n)
  (declare (type body-sim-array a b) (type fixnum n))
  (dotimes (k n) (%move-all copy-body-sim-into body-sim-array a b) (%move-all copy-body-sim-into body-sim-array b a)))
(defun %move-contact-sims (a b n)
  (declare (type contact-sim-array a b) (type fixnum n))
  (dotimes (k n) (%move-all copy-contact-sim-into contact-sim-array a b) (%move-all copy-contact-sim-into contact-sim-array b a)))
(defun %move-joint-sims (a b n)
  (declare (type joint-sim-array a b) (type fixnum n))
  (dotimes (k n) (%move-all copy-joint-sim-into joint-sim-array a b) (%move-all copy-joint-sim-into joint-sim-array b a)))
(defun %move-constraints (a b n)
  (declare (type contact-constraint-array a b) (type fixnum n))
  (dotimes (k n)
    (%move-all copy-contact-constraint-into contact-constraint-array a b)
    (%move-all copy-contact-constraint-into contact-constraint-array b a)))

(defun %move-flat (n a b sa sb la lb ia ib)
  "Flat arrays: push the value of the source element, then remove-swap."
  (declare (type fixnum n) (type body-state-array a b) (type contact-link-array la lb)
           (type int-array ia ib) (type sensor-hit-array sa sb))
  (macrolet ((move (src dst type ref)
               (flet ((op (name) (intern (format nil "~a-~a" type name) '#:loom-box2d/internal)))
                 `(loop while (> (,(op "COUNT") ,src) 0)
                        do (let ((i (1- (,(op "COUNT") ,src))))
                             (,(op "PUSH") ,dst (,ref (,(op "DATA") ,src) i))
                             (,(op "REMOVE-SWAP") ,src i))))))
    (dotimes (k n)
      (move a b body-state-array body-state-values)
      (move b a body-state-array body-state-values)
      (move la lb contact-link-array contact-link-aref)
      (move lb la contact-link-array contact-link-aref)
      (move sa sb sensor-hit-array sensor-hit-aref)
      (move sb sa sensor-hit-array sensor-hit-aref)
      (move ia ib int-array aref)
      (move ib ia int-array aref))))

(deftest moves-do-not-allocate
  (let ((n 40))
    ;; object arrays: elements with distinct contents, moved back and forth
    (let ((a (make-body-sim-array)) (b (make-body-sim-array)))
      (dotimes (i n) (setf (body-sim-body-id (body-sim-array-emplace a)) i
                           (body-sim-center (body-sim-array-ref a i)) (values (float i 1d0) 1d0)))
      (%move-body-sims a b 1)
      (is= 0 (%bytes-consed (lambda () (%move-body-sims a b 10))))
      (is= n (body-sim-array-count a))
      (is= (loop for i below n collect i)
           (sort (loop for i below n collect (body-sim-body-id (body-sim-array-ref a i))) #'<))
      (let ((s (find 7 (subseq (body-sim-array-data a) 0 n) :key #'body-sim-body-id)))
        (is= (values 7d0 1d0) (body-sim-center s))))
    (let ((a (make-contact-sim-array)) (b (make-contact-sim-array)))
      (dotimes (i n)
        (let ((c (contact-sim-array-emplace a)))
          (setf (contact-sim-contact-id c) i)
          (copy-manifold-into (contact-sim-manifold c) (%manifold-with i))))
      (%move-contact-sims a b 1)
      (is= 0 (%bytes-consed (lambda () (%move-contact-sims a b 10))))
      (let ((c (find 5 (subseq (contact-sim-array-data a) 0 n) :key #'contact-sim-contact-id)))
        (is= 5 (manifold-point-id (manifold-point2 (contact-sim-manifold c))))
        (is= 10f0 (manifold-point-separation (manifold-point1 (contact-sim-manifold c))))))
    (let ((a (make-joint-sim-array)) (b (make-joint-sim-array))
          (types #(:distance :revolute :prismatic :weld :wheel :motor :mover :pogo :motion-lock :filter)))
      (dotimes (i n)
        (let ((j (joint-sim-array-emplace a)))
          (reset-joint-sim j (aref types (mod i 10)))
          (setf (joint-sim-joint-id j) i)))
      ;; the first round creates each slot's union members; after that no allocation
      (%move-joint-sims a b 3)
      (is= 0 (%bytes-consed (lambda () (%move-joint-sims a b 10))))
      (dotimes (i n)
        (let ((j (joint-sim-array-ref a i)))
          (is (eq (joint-sim-type j) (aref types (mod (joint-sim-joint-id j) 10)))))))
    (let ((a (make-contact-constraint-array)) (b (make-contact-constraint-array)))
      (dotimes (i n) (setf (contact-constraint-index-a (contact-constraint-array-emplace a)) i))
      (%move-constraints a b 1)
      (is= 0 (%bytes-consed (lambda () (%move-constraints a b 10)))))
    ;; flat arrays
    (let ((a (%fill-states n)) (b (make-body-state-array))
          (sa (make-sensor-hit-array)) (sb (make-sensor-hit-array))
          (la (make-contact-link-array)) (lb (make-contact-link-array))
          (ia (make-int-array)) (ib (make-int-array)))
      (dotimes (i n)
        (contact-link-array-push la (values i (+ i 100) (+ i 200)))
        (sensor-hit-array-push sa (values i (- i)))
        (int-array-push ia i))
      (%move-flat 1 a b sa sb la lb ia ib)
      (is= 0 (%bytes-consed (lambda () (%move-flat 10 a b sa sb la lb ia ib))))
      (is= n (body-state-array-count a))
      (is= n (contact-link-array-count la))
      (let ((d (contact-link-array-data la)))
        (dotimes (i n)
          (is= (values (+ (contact-link-contact-id d i) 100) (+ (contact-link-contact-id d i) 200))
               (values (contact-link-body-id-a d i) (contact-link-body-id-b d i)))))
      (let ((d (sensor-hit-array-data sa)))
        (is= (- (sensor-hit-sensor-id d 3)) (sensor-hit-visitor-id d 3)))
      ;; flags survive moves bit for bit
      (let ((d (body-state-array-data a)))
        (dotimes (i n)
          (let ((vx (body-state-angular-velocity d i)))
            (is= (body-state-flags d i)
                 (let ((orig (round vx 3f0)))
                   (logior (if (evenp orig) +dynamic-flag+ 0)
                           (if (zerop (mod orig 3)) #x7f800001 #x00010000) orig)))))))))

;;; ------------------------------------------------------------ wide constraints

(defun %wide-roundtrip (floats indices)
  (declare (type f32-array floats) (type s32-array indices))
  (%both-widths
    (let ((base (wide-contact-block-base 2)))
      (setf (wcref floats base :friction) (wsplat 0.25f0)
            (wcv2-ref floats base :normal-x) (values (wsplat 1f0) (wsplat 2f0))
            (wcref floats base +wc-restitution-impulse2+) (wsplat 7f0))
      (setf (aref indices (+ (wide-contact-index-b 2) 1)) 42)))
  nil)

(deftest wide-contact-layout
  (is= 35 +wide-contact-field-count+)
  (is= 0 +wc-inv-mass-a+)
  (is= 4 +wc-normal-x+)
  (is= 25 +wc-friction+)
  (is= 34 +wc-restitution-impulse2+)
  (let ((ctx (make-step-context)))
    (ensure-wide-contact-capacity ctx 4 8)
    (let ((floats (step-context-wide-contact-constraints ctx))
          (indices (step-context-wide-contact-indices ctx)))
      (is (>= (length floats) (+ 4 32768)))
      (is (>= (length indices) 64))
      (%wide-roundtrip floats indices)
      ;; 4-wide block 2 starts at 4 + 2*35*4; 8-wide at 4 + 2*35*8
      (dolist (l '(4 8))
        (let ((base (+ 4 (* 2 35 l))))
          (dotimes (k l)
            (is= 0.25f0 (aref floats (+ base (* 25 l) k)))
            (is= 1f0 (aref floats (+ base (* 4 l) k)))
            (is= 2f0 (aref floats (+ base (* 5 l) k)))
            (is= 7f0 (aref floats (+ base (* 34 l) k))))
          (is= 42 (aref indices (+ (* 2 2 l) l 1)))))
      (clear-wide-contact-block floats indices 2 8)
      (is= 0f0 (aref floats (+ 4 (* 2 35 8) (* 25 8))))
      (is= 0 (aref indices (+ (* 2 2 8) 8 1)))
      (let ((old floats))
        (ensure-wide-contact-capacity ctx 4 8)
        (is (eq old (step-context-wide-contact-constraints ctx)))))))

;;; ------------------------------------------------------------ helpers and the world

(deftest world-type-helpers
  (is= (make-proxy-key 5 +dynamic-body+) (+ 20 2))
  (is= +dynamic-body+ (proxy-type (make-proxy-key 5 +dynamic-body+)))
  (is= 5 (proxy-id (make-proxy-key 5 +dynamic-body+)))
  (let ((b (make-body :set-index +awake-set+ :local-index 3)))
    (is= 3 (encode-body-sim-index b))
    (setf (body-set-index b) +static-set+)
    (is= -5 (encode-body-sim-index b))
    (is (static-sim-index-p -5))
    (is= -1 (decode-awake-index -5))
    (setf (body-set-index b) +first-sleeping-set+)
    (is= -1 (encode-body-sim-index b)))
  (is= 23 +overflow-index+)
  (is= 20 +dynamic-color-count+)
  (is= (logior +is-speed-capped+ +had-time-of-impact+) +body-transient-flags+)
  (let ((s (make-body-sim)) (sweep (make-sweep)))
    (setf (body-sim-center0 s) (values 10d0 20d0)
          (body-sim-center s) (values 11d0 22d0)
          (body-sim-local-center s) (values 0.5f0 0f0)
          (body-sim-rotation0 s) (values 1f0 0f0)
          (body-sim-transform s) (values 0d0 0d0 0.6f0 0.8f0))
    (make-relative-sweep s 10d0 20d0 sweep)
    (is= (values 0f0 0f0) (sweep-c1 sweep))
    (is= (values 1f0 2f0) (sweep-c2 sweep))
    (is= (values 0.6f0 0.8f0) (sweep-q2 sweep))
    (is= (values 0.5f0 0f0) (sweep-local-center sweep))))

(deftest default-world
  (let ((w (make-world)))
    (is (typep w 'world))
    (is= 3 (length (broad-phase-trees (world-broad-phase w))))
    (is (typep (broad-phase-tree (world-broad-phase w) +kinematic-body+) 'dynamic-tree))
    (is= +graph-color-count+ (length (constraint-graph-colors (world-constraint-graph w))))
    (is (typep (graph-color (world-constraint-graph w) +overflow-index+) 'graph-color))
    (is= 0 (solver-set-array-count (world-solver-sets w)))
    (is (typep (world-step-context w) 'step-context))
    (is= 2 (length (world-contact-end-events w)))
    (is= (+ +graph-color-count+ 2) (length (step-context-collide-spans (world-step-context w))))
    (is= +null-index+ (world-split-island-id w))
    (is= 128 (length *worlds*))
    ;; the four fixed solver sets, as b2CreateWorld makes them
    (dotimes (i 4)
      (let ((id (alloc-id (world-solver-set-id-pool w))))
        (setf (solver-set-set-index (solver-set-array-emplace (world-solver-sets w))) id)))
    (is= +awake-set+ (solver-set-set-index (solver-set-array-ref (world-solver-sets w) +awake-set+)))))
