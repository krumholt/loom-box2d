;;;; sensor.lisp -- sensor overlaps and events (sensor.c, sensor.h)
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; Each sensor keeps two overlap lists (OVERLAPS1 the previous step's,
;;;; OVERLAPS2 this step's) of visitors (shape id, generation), sorted by
;;;; shape id. BEGIN-SENSORS stages the overlap task over all sensors (a
;;;; parallel-for on the world's workers), which flags the sensors whose list
;;;; changed in the worker's event bits; END-SENSORS ORs them and walks the
;;;; flagged sensors in index order and merges the two lists into begin and end
;;;; touch events. Continuous sensor hits (solver.c) are appended to a sensor's
;;;; HITS and folded into its next overlap list here.
;;;;
;;;; The overlap list is sorted with a port of box2d's qsort.h (Alexey
;;;; Tourbin's quicksort with insertion sort below 16 elements), comparing shape
;;;; ids only. Equal shape ids can occur (a continuous hit that is also found
;;;; by the query); the duplicates are then removed keeping the first, so the
;;;; order of equal keys matters and the port follows qsort.h step for step
;;;; rather than using CL:SORT.

(in-package #:loom-box2d/internal)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(begin-sensors end-sensors destroy-sensor)))

(declaim #.*optimize-default*)

;;; ------------------------------------------------------------ qsort.h

(defmacro %qsort (n less swap)
  "QSORT(N, LESS, SWAP) of box2d's qsort.h: sort indices [0, N) with the
comparison (LESS i j) and exchange (SWAP i j), where LESS and SWAP name local
functions or macros. The same sequence of comparisons and swaps as the C macro."
  (let ((l (gensym "L")) (r (gensym "R")) (sp (gensym "SP")) (st (gensym "ST"))
        (i (gensym "I")) (j (gensym "J")) (m (gensym "M")) (count (gensym "N")))
    (flet ((sort3 (a1 a2 a3)
             ;; Q_SORT3
             `(if (,less ,a2 ,a1)
                  (if (,less ,a3 ,a2)
                      (,swap ,a1 ,a3)
                      (progn (,swap ,a1 ,a2)
                             (when (,less ,a3 ,a2) (,swap ,a2 ,a3))))
                  (when (,less ,a3 ,a2)
                    (,swap ,a2 ,a3)
                    (when (,less ,a2 ,a1) (,swap ,a1 ,a2)))))
           (subfiles (l1 r1 l2 r2)
             ;; Q_SUBFILES: the first subfile is not smaller than the second
             `(if (= ,l2 ,r2)
                  (setf ,l ,l1 ,r ,r1)
                  (progn (setf (aref ,st (* 2 ,sp)) ,l1
                               (aref ,st (+ (* 2 ,sp) 1)) ,r1)
                         (incf ,sp)
                         (setf ,l ,l2 ,r ,r2)))))
      `(let ((,count ,n))
         (declare (type array-index ,count))
         (when (> ,count 1)
           (let ((,l 0) (,r (- ,count 1)) (,sp 0)
                 (,st (make-array 64 :element-type 'fixnum)))
             (declare (type fixnum ,l ,r) (type (integer 0 32) ,sp) (dynamic-extent ,st))
             (progn
               (loop
                 (if (>= (+ (- ,r ,l) 1) 16)
                     (let ((,i 0) (,j 0))
                       (declare (type fixnum ,i ,j))
                       ;; Q_PARTITION
                       (let ((,m (+ ,l (ash (- ,r ,l) -1))))
                         (declare (type fixnum ,m))
                         ,(sort3 `(+ ,l 1) m r)
                         (,swap ,l ,m))
                       (setf ,i (+ ,l 1) ,j ,r)
                       (loop
                         (loop (incf ,i) (unless (,less ,i ,l) (return)))
                         (loop (decf ,j) (unless (,less ,l ,j) (return)))
                         (when (>= ,i ,j) (return))
                         (,swap ,i ,j))
                       (setf ,i (+ ,j 1))
                       (,swap ,l ,j)
                       (decf ,j)
                       (if (>= (- ,j ,l) (- ,r ,i))
                           ,(subfiles l j i r)
                           ,(subfiles i r l j)))
                     (progn
                       ;; Q_INSERTION_SORT
                       (loop for ,i of-type fixnum from (+ ,l 1) to ,r
                             do (loop for ,j of-type fixnum downfrom ,i
                                      while (and (> ,j ,l) (,less ,j (- ,j 1)))
                                      do (,swap ,j (- ,j 1))))
                       (when (= ,sp 0) (return))
                       (decf ,sp)
                       (setf ,l (aref ,st (* 2 ,sp))
                             ,r (aref ,st (+ (* 2 ,sp) 1)))))))))))))

(defun %sort-visitors (visitors)
  "Sort the visitor array VISITORS by shape id (sensor.c's QSORT with LESS on shapeId)."
  (declare (type visitor-array visitors))
  (let ((data (visitor-array-data visitors)))
    (macrolet ((less (i j) `(< (aref data (* 2 ,i)) (aref data (* 2 ,j))))
               (swap (i j) `(let ((a (* 2 ,i)) (b (* 2 ,j)))
                              (rotatef (aref data a) (aref data b))
                              (rotatef (aref data (+ a 1)) (aref data (+ b 1))))))
      (%qsort (visitor-array-count visitors) less swap)))
  nil)

;;; ------------------------------------------------------------ overlap task

(defun %sensor-task (start-index end-index thread-index world)
  "b2SensorTask with b2SensorQueryCallback: recompute the overlaps of sensors
[START-INDEX, END-INDEX) and flag those that changed in the worker's event bits."
  (declare (type array-index start-index end-index thread-index) (type world world))
  (b2-assert (< start-index end-index))
  (let* ((task-context (sensor-task-context-array-ref (world-sensor-task-contexts world) thread-index))
         (event-bits (sensor-task-context-event-bits task-context))
         (trees (broad-phase-trees (world-broad-phase world)))
         (sensors (world-sensors world))
         (shapes (world-shapes world))
         (bodies (world-bodies world))
         (world0 (world-world-id world))
         ;; Scratch of the query callback, reused for every candidate.
         (input (make-distance-input))
         (cache (make-simplex-cache))
         (output (make-distance-output)))
    (declare (dynamic-extent input cache output))
    (loop for sensor-index of-type array-index from start-index below end-index
          do (let* ((sensor (sensor-array-ref sensors sensor-index))
                    (sensor-shape (shape-array-ref shapes (sensor-shape-id sensor))))
               ;; Swap overlap arrays
               (rotatef (sensor-overlaps1 sensor) (sensor-overlaps2 sensor))
               (visitor-array-clear (sensor-overlaps2 sensor))
               ;; Append sensor hits
               (let ((hits (sensor-hits sensor))
                     (overlaps2 (sensor-overlaps2 sensor)))
                 (dotimes (i (visitor-array-count hits))
                   (visitor-array-push overlaps2 (visitor-aref (visitor-array-data hits) i)))
                 ;; Clear the hits
                 (visitor-array-clear hits))
               (let ((body (body-array-ref bodies (shape-body-id sensor-shape))))
                 (if (or (= (body-set-index body) +disabled-set+)
                         (not (shape-enable-sensor-events sensor-shape)))
                     (when (/= (visitor-array-count (sensor-overlaps1 sensor)) 0)
                       ;; This sensor is dropping all overlaps because it has been disabled.
                       (set-bit event-bits sensor-index))
                     (multiple-value-bind (tpx tpy tc ts) (get-body-transform-quick world body)
                       (let ((sensor-shape-id (shape-id sensor-shape)))
                         (flet ((query-callback (proxy-id user-data)
                                  ;; b2SensorQueryCallback
                                  (declare (ignore proxy-id) (type u64 user-data))
                                  (let ((shape-id (%shape-index user-data)))
                                    (when (= shape-id sensor-shape-id)
                                      (return-from query-callback t))
                                    (let ((other-shape (shape-array-ref shapes shape-id)))
                                      ;; Are sensor events enabled on the other shape?
                                      (unless (shape-enable-sensor-events other-shape)
                                        (return-from query-callback t))
                                      ;; Skip shapes on the same body
                                      (when (= (shape-body-id other-shape) (shape-body-id sensor-shape))
                                        (return-from query-callback t))
                                      ;; Check filter
                                      (unless (should-filters-collide (shape-filter sensor-shape)
                                                                      (shape-filter other-shape))
                                        (return-from query-callback t))
                                      ;; Custom user filter
                                      (when (and (or (shape-enable-custom-filtering sensor-shape)
                                                     (shape-enable-custom-filtering other-shape))
                                                 (world-custom-filter-fcn world))
                                        (unless (funcall (the function (world-custom-filter-fcn world))
                                                         (make-shape-id (+ sensor-shape-id 1) world0
                                                                        (shape-generation sensor-shape))
                                                         (make-shape-id (+ shape-id 1) world0
                                                                        (shape-generation other-shape)))
                                          (return-from query-callback t)))
                                      ;; The relative pose is differenced in double so sensor
                                      ;; overlap stays exact far from the origin
                                      (multiple-value-bind (opx opy oc os)
                                          (get-body-transform world (shape-body-id other-shape))
                                        (make-shape-distance-proxy sensor-shape (distance-input-proxy-a input))
                                        (make-shape-distance-proxy other-shape (distance-input-proxy-b input))
                                        (setf (distance-input-transform input)
                                              (wxf-inv-mul (values tpx tpy tc ts) (values opx opy oc os))
                                              (distance-input-use-radii input) t))
                                      ;; b2SimplexCache cache = { 0 }
                                      (setf (simplex-cache-count cache) 0)
                                      (fill (simplex-cache-index-a cache) 0)
                                      (fill (simplex-cache-index-b cache) 0)
                                      (shape-distance input cache output)
                                      (when (< (distance-output-distance output) (* 10.0f0 +flt-epsilon+))
                                        ;; Record the overlap
                                        (visitor-array-push (sensor-overlaps2 sensor)
                                                            (values shape-id (shape-generation other-shape))))
                                      t))))
                           (declare (dynamic-extent #'query-callback))
                           (b2-assert (= (shape-sensor-index sensor-shape) sensor-index))
                           (vlet* (((query-bounds aabb) (shape-aabb sensor-shape)))
                             (let ((mask-bits (filter-mask-bits (shape-filter sensor-shape))))
                               ;; Query all trees
                               (dynamic-tree-overlap-aabb (svref trees 0) query-bounds mask-bits #'query-callback)
                               (dynamic-tree-overlap-aabb (svref trees 1) query-bounds mask-bits #'query-callback)
                               (dynamic-tree-overlap-aabb (svref trees 2) query-bounds mask-bits
                                                          #'query-callback)))))
                       ;; Sort the overlaps to enable finding begin and end events.
                       (let* ((overlaps2 (sensor-overlaps2 sensor))
                              (data (visitor-array-data overlaps2))
                              (overlap-count (visitor-array-count overlaps2))
                              (unique-count 0))
                         (declare (type array-index unique-count))
                         (%sort-visitors overlaps2)
                         ;; Remove duplicates from overlaps2 (sorted). Duplicates are
                         ;; possible due to the hit events appended earlier.
                         (dotimes (i overlap-count)
                           (when (or (= unique-count 0)
                                     (/= (visitor-shape-id data i) (visitor-shape-id data (- unique-count 1))))
                             (setf (visitor-aref data unique-count) (visitor-aref data i))
                             (incf unique-count)))
                         (setf (visitor-array-count overlaps2) unique-count))
                       (let ((count1 (visitor-array-count (sensor-overlaps1 sensor)))
                             (count2 (visitor-array-count (sensor-overlaps2 sensor))))
                         (if (/= count1 count2)
                             ;; something changed
                             (set-bit event-bits sensor-index)
                             (let ((d1 (visitor-array-data (sensor-overlaps1 sensor)))
                                   (d2 (visitor-array-data (sensor-overlaps2 sensor))))
                               (dotimes (i count1)
                                 (when (or (/= (visitor-shape-id d1 i) (visitor-shape-id d2 i))
                                           (/= (visitor-generation d1 i) (visitor-generation d2 i)))
                                   ;; something changed
                                   (set-bit event-bits sensor-index)
                                   (return)))))))))))
    nil))

;;; ------------------------------------------------------------ begin / end

(defun begin-sensors (world)
  "b2BeginSensors: stage the recomputation of all sensor overlaps."
  (declare (type world world))
  (let ((sensor-count (sensor-array-count (world-sensors world))))
    (when (= sensor-count 0)
      (return-from begin-sensors nil))
    (b2-assert (> (world-worker-count world) 0))
    (dotimes (i (world-worker-count world))
      (set-bit-count-and-clear
       (sensor-task-context-event-bits (sensor-task-context-array-ref (world-sensor-task-contexts world) i))
       sensor-count))
    ;; Parallel-for sensors overlaps
    (let ((min-range 16)
          (callback (or (world-sensor-callback world)
                        (setf (world-sensor-callback world)
                              (lambda (start end worker-index)
                                (%sensor-task start end worker-index world))))))
      (stage-parallel-for world :sensors callback sensor-count min-range))
    nil))

(defun end-sensors (world)
  "b2EndSensors: publish the begin and end touch events of the sensors whose
overlaps changed, in sensor index order."
  (declare (type world world))
  (let ((sensor-count (sensor-array-count (world-sensors world))))
    (when (= sensor-count 0)
      (return-from end-sensors nil))
    (let* ((contexts (world-sensor-task-contexts world))
           (bit-set (sensor-task-context-event-bits (sensor-task-context-array-ref contexts 0)))
           (sensors (world-sensors world))
           (shapes (world-shapes world))
           (world0 (world-world-id world))
           (begin-events (world-sensor-begin-events world))
           (end-events (svref (world-sensor-end-events world) (world-end-event-array-index world))))
      (declare (type sensor-end-touch-event-array end-events))
      (loop for i from 1 below (world-worker-count world)
            do (in-place-union bit-set (sensor-task-context-event-bits (sensor-task-context-array-ref contexts i))))
      ;; Iterate sensors bits and publish events
      (do-set-bits (sensor-index bit-set)
        (let* ((sensor (sensor-array-ref sensors sensor-index))
               (sensor-shape (shape-array-ref shapes (sensor-shape-id sensor)))
               (sensor-id (make-shape-id (+ (sensor-shape-id sensor) 1) world0 (shape-generation sensor-shape)))
               (count1 (visitor-array-count (sensor-overlaps1 sensor)))
               (count2 (visitor-array-count (sensor-overlaps2 sensor)))
               (refs1 (visitor-array-data (sensor-overlaps1 sensor)))
               (refs2 (visitor-array-data (sensor-overlaps2 sensor)))
               (index1 0) (index2 0))
          (declare (type array-index index1 index2))
          (macrolet ((end-event (refs index)
                       `(let ((event (sensor-end-touch-event-array-emplace end-events)))
                          (setf (sensor-end-touch-event-sensor-shape-id event) sensor-id
                                (sensor-end-touch-event-visitor-shape-id event)
                                (make-shape-id (+ (visitor-shape-id ,refs ,index) 1) world0
                                               (visitor-generation ,refs ,index)))))
                     (begin-event (refs index)
                       `(let ((event (sensor-begin-touch-event-array-emplace begin-events)))
                          (setf (sensor-begin-touch-event-sensor-shape-id event) sensor-id
                                (sensor-begin-touch-event-visitor-shape-id event)
                                (make-shape-id (+ (visitor-shape-id ,refs ,index) 1) world0
                                               (visitor-generation ,refs ,index))))))
            ;; overlaps1 can have overlaps that end
            ;; overlaps2 can have overlaps that begin
            (loop while (and (< index1 count1) (< index2 count2))
                  do (let ((s1 (visitor-shape-id refs1 index1))
                           (s2 (visitor-shape-id refs2 index2)))
                       (cond ((= s1 s2)
                              (let ((g1 (visitor-generation refs1 index1))
                                    (g2 (visitor-generation refs2 index2)))
                                (cond ((< g1 g2)
                                       ;; end
                                       (end-event refs1 index1)
                                       (incf index1))
                                      ((> g1 g2)
                                       ;; begin
                                       (begin-event refs2 index2)
                                       (incf index2))
                                      (t
                                       ;; persisted
                                       (incf index1)
                                       (incf index2)))))
                             ((< s1 s2)
                              ;; end
                              (end-event refs1 index1)
                              (incf index1))
                             (t
                              ;; begin
                              (begin-event refs2 index2)
                              (incf index2)))))
            (loop while (< index1 count1)
                  do (end-event refs1 index1)
                     (incf index1))
            (loop while (< index2 count2)
                  do (begin-event refs2 index2)
                     (incf index2)))))
      nil)))

(defun destroy-sensor (world sensor-shape)
  "b2DestroySensor: end events for the sensor's current overlaps, then remove
the sensor (remove-swap, fixing the moved sensor's shape). The removed sensor
object keeps its (cleared) arrays for reuse."
  (declare (type world world) (type shape sensor-shape))
  (let* ((sensors (world-sensors world))
         (sensor-index (shape-sensor-index sensor-shape))
         (sensor (sensor-array-ref sensors sensor-index))
         (end-events (svref (world-sensor-end-events world) (world-end-event-array-index world)))
         (world0 (world-world-id world))
         (overlaps2 (sensor-overlaps2 sensor))
         (data (visitor-array-data overlaps2)))
    (declare (type sensor-end-touch-event-array end-events))
    (dotimes (i (visitor-array-count overlaps2))
      (let ((event (sensor-end-touch-event-array-emplace end-events)))
        (setf (sensor-end-touch-event-sensor-shape-id event)
              (make-shape-id (+ (shape-id sensor-shape) 1) world0 (shape-generation sensor-shape))
              (sensor-end-touch-event-visitor-shape-id event)
              (make-shape-id (+ (visitor-shape-id data i) 1) world0 (visitor-generation data i)))))
    ;; Destroy sensor (box2d frees the arrays)
    (visitor-array-clear (sensor-hits sensor))
    (visitor-array-clear (sensor-overlaps1 sensor))
    (visitor-array-clear (sensor-overlaps2 sensor))
    (let ((moved-index (sensor-array-remove-swap sensors sensor-index)))
      (when (/= moved-index +null-index+)
        ;; Fixup moved sensor
        (let* ((moved-sensor (sensor-array-ref sensors sensor-index))
               (other-sensor-shape (shape-array-ref (world-shapes world) (sensor-shape-id moved-sensor))))
          (setf (shape-sensor-index other-sensor-shape) sensor-index))))
    nil))
