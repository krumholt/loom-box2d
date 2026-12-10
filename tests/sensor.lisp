;;;; tests for src/sensor.lisp

(in-package #:loom-box2d/test)

;;; ------------------------------------------------------------ helpers

(defun visitors-list (array)
  (let ((data (visitor-array-data array)))
    (loop for i below (visitor-array-count array)
          collect (list (visitor-shape-id data i) (visitor-generation data i)))))

(defun fill-visitors (array visitors)
  (visitor-array-clear array)
  (loop for (shape-id generation) in visitors
        do (visitor-array-push array (values shape-id generation)))
  array)

(defun event-list (array count-fn ref-fn sensor-fn visitor-fn)
  (loop for i below (funcall count-fn array)
        collect (let ((e (funcall ref-fn array i)))
                  (list (funcall sensor-fn e) (funcall visitor-fn e)))))

(defun begin-event-list (world)
  (let ((a (world-sensor-begin-events world)))
    (event-list a #'sensor-begin-touch-event-array-count
                (lambda (a i) (sensor-begin-touch-event-array-ref a i))
                #'sensor-begin-touch-event-sensor-shape-id #'sensor-begin-touch-event-visitor-shape-id)))

(defun end-event-list (world index)
  (let ((a (svref (world-sensor-end-events world) index)))
    (event-list a #'sensor-end-touch-event-array-count
                (lambda (a i) (sensor-end-touch-event-array-ref a i))
                #'sensor-end-touch-event-sensor-shape-id #'sensor-end-touch-event-visitor-shape-id)))

(defun sensor-test-world ()
  "A world with 8 shapes (shape i has generation i + 1) and two sensors: sensor 0
on shape 1, sensor 1 on shape 3."
  (let ((w (make-world)))
    (setf (world-world-id w) 3)
    (dotimes (i 8)
      (let ((s (shape-array-emplace (world-shapes w))))
        (setf (shape-id s) i (shape-generation s) (+ i 1) (shape-sensor-index s) +null-index+)))
    (loop for shape-id in '(1 3)
          for index from 0
          do (let ((sensor (sensor-array-emplace (world-sensors w))))
               (setf (sensor-shape-id sensor) shape-id)
               (visitor-array-clear (sensor-hits sensor))
               (visitor-array-clear (sensor-overlaps1 sensor))
               (visitor-array-clear (sensor-overlaps2 sensor))
               (setf (shape-sensor-index (shape-array-ref (world-shapes w) shape-id)) index)))
    (sensor-task-context-array-emplace (world-sensor-task-contexts w))
    (set-bit-count-and-clear (sensor-task-context-event-bits
                              (sensor-task-context-array-ref (world-sensor-task-contexts w) 0))
                             2)
    w))

;;; ------------------------------------------------------------ qsort.h

(deftest sensor-qsort-golden
  (let ((n 0))
    (dolist (form (read-golden "sensor"))
      (when (string= (symbol-name (first form)) "QSORT")
        (destructuring-bind (input => sorted) (rest form)
          (declare (ignore =>))
          (incf n)
          (let ((a (fill-visitors (make-visitor-array) input)))
            (loom-box2d::%sort-visitors a)
            (is (equal sorted (visitors-list a)))))))
    (is= 10 n)))

;;; ------------------------------------------------------------ events by hand

(deftest sensor-end-sensors-events
  (let* ((w (sensor-test-world))
         (sensors (world-sensors w))
         (s0 (sensor-array-ref sensors 0))
         (s1 (sensor-array-ref sensors 1))
         (bits (sensor-task-context-event-bits (sensor-task-context-array-ref (world-sensor-task-contexts w) 0)))
         (sensor0-id (make-shape-id 2 3 2)))
    (fill-visitors (sensor-overlaps1 s0) '((2 1) (4 1) (5 3)))
    (fill-visitors (sensor-overlaps2 s0) '((2 1) (4 2) (6 1)))
    ;; sensor 1 changed but its bit is not set: no events
    (fill-visitors (sensor-overlaps2 s1) '((0 7)))
    (set-bit bits 0)
    (end-sensors w)
    (is (equal (list (list sensor0-id (make-shape-id 5 3 2)) (list sensor0-id (make-shape-id 7 3 1)))
               (begin-event-list w)))
    (is (equal (list (list sensor0-id (make-shape-id 5 3 1)) (list sensor0-id (make-shape-id 6 3 3)))
               (end-event-list w 0)))
    (is (null (end-event-list w 1)))
    ;; now sensor 1 (sensor shape 3, generation 4): one begin
    (sensor-begin-touch-event-array-clear (world-sensor-begin-events w))
    (set-bit-count-and-clear bits 2)
    (set-bit bits 1)
    (setf (world-end-event-array-index w) 1)
    (end-sensors w)
    (is (equal (list (list (make-shape-id 4 3 4) (make-shape-id 1 3 7))) (begin-event-list w)))
    (is (null (end-event-list w 1)))
    ;; no sensors: nothing happens
    (let ((empty (make-world)))
      (end-sensors empty)
      (begin-sensors empty)
      (is (null (begin-event-list empty))))))

(deftest sensor-destroy
  (let* ((w (sensor-test-world))
         (sensors (world-sensors w))
         (s0 (sensor-array-ref sensors 0))
         (s1 (sensor-array-ref sensors 1)))
    (fill-visitors (sensor-overlaps1 s0) '((2 1)))
    (fill-visitors (sensor-overlaps2 s0) '((4 2) (6 1)))
    (fill-visitors (sensor-hits s0) '((7 5)))
    (fill-visitors (sensor-overlaps2 s1) '((0 9)))
    (destroy-sensor w (shape-array-ref (world-shapes w) 1))
    ;; end events for overlaps2 only, in the current end event array
    (is (equal (list (list (make-shape-id 2 3 2) (make-shape-id 5 3 2))
                     (list (make-shape-id 2 3 2) (make-shape-id 7 3 1)))
               (end-event-list w 0)))
    ;; sensor 1 moved into slot 0 and its shape points at it
    (is= 1 (sensor-array-count sensors))
    (is= 3 (sensor-shape-id (sensor-array-ref sensors 0)))
    (is (equal '((0 9)) (visitors-list (sensor-overlaps2 (sensor-array-ref sensors 0)))))
    (is= 0 (shape-sensor-index (shape-array-ref (world-shapes w) 3)))
    ;; the removed sensor's arrays are kept, cleared
    (is (null (visitors-list (sensor-hits s0))))
    (is (null (visitors-list (sensor-overlaps2 s0))))
    ;; destroying the last sensor: no fix-up
    (destroy-sensor w (shape-array-ref (world-shapes w) 3))
    (is= 0 (sensor-array-count sensors))
    (is= 3 (length (end-event-list w 0)))))

;;; ------------------------------------------------------------ whole world

(defparameter *sensor-scene-functions*
  '(loom-box2d::create-world loom-box2d::destroy-world loom-box2d::create-body
    loom-box2d::create-polygon-shape loom-box2d::create-circle-shape loom-box2d::destroy-shape
    loom-box2d::body-disable loom-box2d::body-enable loom-box2d::world-step loom-box2d::begin-solve
    ;; called by the broad-phase and the sensors
    loom-box2d::create-contact loom-box2d::can-collide loom-box2d::should-bodies-collide
    loom-box2d::get-body-transform loom-box2d::get-body-transform-quick
    loom-box2d::make-shape-distance-proxy))

(defun sensor-scene ()
  "The scene of tests/golden/sensor.c (sensorScene). Returns per step the list
(contacts begin-events end-events) in the golden layout."
  (let* ((world-id (loom-box2d::create-world (default-world-def)))
         (world (svref *worlds* (1- (world-id-index1 world-id))))
         (results '()))
    (labels ((body (type x y vx vy bullet)
               (let ((bd (default-body-def)))
                 (setf (body-def-type bd) type
                       (body-def-position bd) (values (float x 1d0) (float y 1d0))
                       (body-def-linear-velocity bd) (values vx vy)
                       (body-def-is-bullet bd) bullet)
                 (loom-box2d::create-body world-id bd)))
             (shape-def (sensor events)
               (let ((sd (default-shape-def)))
                 (setf (shape-def-is-sensor sd) sensor
                       (shape-def-enable-sensor-events sd) events)
                 sd))
             (box (body-id hw hh sensor events)
               (let ((poly (make-polygon)))
                 (make-box hw hh poly)
                 (loom-box2d::create-polygon-shape body-id (shape-def sensor events) poly)))
             (circle (body-id radius sensor events)
               (loom-box2d::create-circle-shape body-id (shape-def sensor events) (make-circle :radius radius)))
             (id-list (id) (list (shape-id-index1 id) (shape-id-generation id)))
             (dump ()
               (let ((contacts (world-contacts world))
                     (end (svref (world-sensor-end-events world) (- 1 (world-end-event-array-index world)))))
                 (list (loop for i below (contact-array-count contacts)
                             for c = (contact-array-ref contacts i)
                             unless (= (contact-contact-id c) +null-index+)
                               collect (list (contact-contact-id c) (contact-shape-id-a c) (contact-shape-id-b c)))
                       (loop for i below (sensor-begin-touch-event-array-count (world-sensor-begin-events world))
                             for e = (sensor-begin-touch-event-array-ref (world-sensor-begin-events world) i)
                             collect (append (id-list (sensor-begin-touch-event-sensor-shape-id e))
                                             (id-list (sensor-begin-touch-event-visitor-shape-id e))))
                       (loop for i below (sensor-end-touch-event-array-count end)
                             for e = (sensor-end-touch-event-array-ref end i)
                             collect (append (id-list (sensor-end-touch-event-sensor-shape-id e))
                                             (id-list (sensor-end-touch-event-visitor-shape-id e))))))))
      (box (body +static-body+ 0 -1 0f0 0f0 nil) 40f0 1f0 nil t)
      (box (body +static-body+ -4 3 0f0 0f0 nil) 3f0 3f0 t t)
      (box (body +kinematic-body+ -12 1 6f0 0f0 nil) 1f0 1f0 t t)
      (let ((carrier (body +dynamic-body+ 4 6 0f0 0f0 nil))
            (visitors (make-array 12)))
        (circle carrier 2f0 t t)
        (box carrier 0.5f0 0.5f0 nil t)
        (box (body +static-body+ 8 2 0f0 0f0 nil) 2f0 2f0 t nil)
        (box (body +static-body+ 20 6 0f0 0f0 nil) 0.05f0 4f0 t t)
        (dotimes (i 12)
          (let ((b (body +dynamic-body+ (+ -8d0 (* 1.5d0 i)) (+ 4d0 (* 0.7d0 (mod i 3))) 0f0 0f0 nil)))
            (setf (svref visitors i)
                  (if (evenp i)
                      (box b 0.4f0 0.4f0 nil (/= i 4))
                      (circle b 0.4f0 nil t)))))
        (circle (body +dynamic-body+ 14 6 300f0 0f0 t) 0.1f0 nil t)
        (dotimes (step 90)
          (case step
            (30 (loom-box2d::destroy-shape (svref visitors 2) t))
            (45 (loom-box2d::body-disable carrier))
            (60 (loom-box2d::body-enable carrier)))
          (loom-box2d::world-step world-id (/ 1f0 60f0) 4)
          (push (dump) results))))
    (loom-box2d::destroy-world world-id)
    (nreverse results)))

(deftest sensor-world-golden
  (let ((missing (remove-if #'fboundp *sensor-scene-functions*)))
    (if missing
        (format t "~&SKIP sensor-world-golden: not defined yet: ~{~(~a~)~^ ~}~%" missing)
        (let ((golden (remove-if-not (lambda (f) (member (symbol-name (first f)) '("STEP" "SENSOR-EVENTS")
                                                         :test #'string=))
                                     (read-golden "sensor")))
              (got (sensor-scene)))
          (loop for (contacts begins ends) in got
                for step from 0
                do (let ((step-form (pop golden)) (events-form (pop golden)))
                     (is (equal (cons step contacts) (rest step-form)))
                     (is (equal (list step (cons 'begin begins) (cons 'end ends))
                                (subst-if 'begin (lambda (x) (and (symbolp x) (string= (symbol-name x) "BEGIN")))
                                          (subst-if 'end (lambda (x) (and (symbolp x) (string= (symbol-name x) "END")))
                                                    (rest events-form)))))))))))
