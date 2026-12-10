;;;; containers.lisp -- growable arrays, id pool, bit set, hash set
;;;;   (container.h, id_pool.{h,c}, bitset.{h,c}, table.{h,c})
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; ------------------------------------------------------------------------
;;;; GROWABLE ARRAYS (b2Array(T), the b2Array_* macros)
;;;;
;;;; (define-array-type NAME ...) defines a struct NAME with two slots,
;;;; DATA (a typed simple-array whose length is the capacity) and COUNT, and a
;;;; set of inline functions named NAME-<op>. Capacities follow container.h
;;;; exactly (push/emplace grow 0 -> 8 -> 2x, reserve sets the capacity to N,
;;;; grow to max(2 * capacity, N)), so capacities match box2d's.
;;;;
;;;; There are three kinds of array, chosen by the options:
;;;;
;;;;   value arrays   (:element-type i32)               b2Array(int), b2Array(uint64_t)
;;;;       DATA is (simple-array ELEMENT-TYPE (*)). Elements are values.
;;;;   flat arrays    (:element-type single-float :value-type aabb)
;;;;                                                    b2Array(b2AABB), b2Array(b2Vec2)
;;;;       DATA is a flat float array holding one VALUE-TYPE (v2, aabb, ...)
;;;;       per element, read with loom-math's storage accessors:
;;;;       (NAME-ref a i) expands to (aabb-aref (NAME-data a) i), SETF-able.
;;;;   object arrays  (:element-type body-sim :constructor make-body-sim
;;;;                   [:copier copy-body-sim-into])   b2Array(b2BodySim) etc.
;;;;       DATA is a simple-vector of struct objects.
;;;;
;;;; Generated operations (every kind unless noted):
;;;;
;;;;   (make-NAME &optional capacity)   b2Array_CreateN (capacity 0: b2Array_Create)
;;;;   (NAME-count a)  SETF-able        a.count
;;;;   (NAME-data a)                    a.data (elements [0, count) are live)
;;;;   (NAME-capacity a)                a.capacity
;;;;   (NAME-ref a i)  SETF-able        *b2Array_Get(a, i), no bounds check
;;;;   (NAME-push a value)              b2Array_Push (object arrays: only with :copier;
;;;;                                    flat arrays: a macro, VALUE is a composite form)
;;;;   (NAME-emplace a)                 b2Array_Emplace: object arrays return the
;;;;                                    element object, value/flat arrays its index
;;;;   (NAME-pop a)                     b2Array_Pop: value arrays return the value,
;;;;                                    object arrays the object, flat arrays the index
;;;;   (NAME-remove-swap a i)           b2Array_RemoveSwap: the index of the element
;;;;                                    that moved into I (the old last index), or -1
;;;;   (NAME-reserve a n)               b2Array_Reserve
;;;;   (NAME-grow a n)                  b2Array_Grow
;;;;   (NAME-resize a n)                b2Array_Resize
;;;;   (NAME-resize-and-set-zero a n)   b2Array_ResizeAndSetZero
;;;;   (NAME-clear a)                   b2Array_Clear
;;;;
;;;; Predefined: INT-ARRAY (i32), U64-ARRAY (u64), V2-ARRAY, AABB-ARRAY.
;;;;
;;;; "BY VALUE" SEMANTICS OF OBJECT ARRAYS. In C an array of structs owns its
;;;; elements' storage; Lisp stores references. The mapping used throughout
;;;; the port is:
;;;;
;;;;  1. An object array OWNS one distinct object per slot of its capacity.
;;;;     Every slot of DATA, below and above COUNT, always holds an object:
;;;;     growing the array calls the :constructor for the new slots (as C's
;;;;     realloc provides the new storage). So after RESERVE (or once warmed
;;;;     up), EMPLACE / PUSH never allocate.
;;;;  2. EMPLACE returns the (reused) object of slot COUNT and increments
;;;;     COUNT. Like C's emplace, its contents are stale: the caller must set
;;;;     every field or copy into it. `*b2Array_Emplace(a) = *src` is
;;;;     (copy-foo-into (foo-array-emplace a) src); `= (b2Foo){0}` is a reset.
;;;;  3. REMOVE-SWAP swaps the objects at I and at the last index, then
;;;;     decrements COUNT. Contents-wise this is exactly C's memcpy of the last
;;;;     element over I; the removed object is parked above COUNT and reused by
;;;;     the next EMPLACE. POP returns the object it removed, which stays valid
;;;;     only until the next EMPLACE / PUSH.
;;;;  4. Struct assignment and memcpy between arrays (solver sets moving
;;;;     bodies, contacts and joints) are explicit copies into an emplaced
;;;;     object, with a copier made by DEFINE-STRUCT-COPIER: scalar and
;;;;     composite slots are copied, fixed-size numeric array slots (polygon
;;;;     vertices, manifold points) are copied element-wise (C embeds them),
;;;;     and every other reference slot (e.g. an embedded b2Array, which in C
;;;;     is a header holding a pointer) is copied as a reference, i.e. shared
;;;;     exactly as C's shallow memcpy shares the pointer.
;;;;  5. Element references are like C element pointers: do not hold one
;;;;     across an EMPLACE / PUSH / REMOVE-SWAP / POP on the same array.
;;;;     Re-fetch with NAME-ref after any of them, as box2d does
;;;;     (`movedSim = Get(a, localIndex)` after RemoveSwap). Unlike C, a
;;;;     reference obtained before a REMOVE-SWAP keeps pointing at the
;;;;     removed contents, not at the element that moved into its index.
;;;;  6. Never store the same object in two slots (SETF of NAME-ref breaks
;;;;     rule 1 if you do). Prefer EMPLACE + copy.
;;;;  7. RESIZE-AND-SET-ZERO on an object array puts freshly constructed
;;;;     objects (C's zeroed structs) in slots [0, n); it allocates, as box2d
;;;;     uses it only at world creation.
;;;;
;;;; ------------------------------------------------------------------------
;;;; ID POOL, BIT SET, HASH SET: the same algorithms as box2d, so ids,
;;;; capacities, iteration order and slot layout are identical (tested against
;;;; the C code by tests/golden/containers.c).

(in-package #:loom-box2d/internal)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(array-index define-array-type define-struct-copier
            ;; id pool
            id-pool id-pool-p create-id-pool alloc-id free-id get-id-count get-id-capacity
            id-pool-free-array id-pool-next-index id-free-p validate-free-id validate-used-id
            ;; bit set
            bit-set bit-set-p bit-set-bits bit-set-block-count bit-set-block-capacity
            create-bit-set set-bit set-bit-grow clear-bit get-bit set-bit-count-and-clear
            grow-bit-set in-place-union count-set-bits do-set-bits
            ;; hash set
            shape-pair-key key-hash
            hash-set hash-set-p hash-set-items create-set clear-set add-key remove-key
            contains-key contains-hashed-key get-set-count get-set-capacity)))

(declaim #.*optimize-default*)

(deftype array-index ()
  "A count, capacity or index of a container (a box2d int that is never negative)."
  '(integer 0 #x7fffffff))

;;; Policy of the generated array operations: tiny inline functions used in
;;; hot loops. Argument types are still checked (cheap, and elided when the
;;; caller's types are known) but array bounds are not; index preconditions
;;; are B2-ASSERTs, as in C.
(eval-when (:compile-toplevel :load-toplevel :execute)
  (defparameter *optimize-array*
    '(optimize (speed 3) (safety 1) (debug 0) (sb-c::insert-array-bounds-checks 0))))

;;; ------------------------------------------------------------------------
;;; define-array-type

(eval-when (:compile-toplevel :load-toplevel :execute)
  (defun %sym (fmt name &rest args)
    "Intern the name made by FMT from NAME and ARGS in the package of NAME."
    (intern (apply #'format nil fmt name args) (symbol-package name))))

(defmacro define-array-type (name &key (element-type t) value-type constructor copier
                                       documentation)
  "Define a growable array type NAME (box2d's b2Array(T)) and its operations
NAME-<op>, all exported. See the header of src/containers.lisp for the three
kinds (value, flat, object), the operations and the by-value conventions of
object arrays.

ELEMENT-TYPE  the element type (value and object arrays) or float type (flat arrays)
VALUE-TYPE    a loom-math value type (v2, aabb, ...): makes a flat array
CONSTRUCTOR   a function of no arguments returning a fresh element: makes an object array
COPIER        (COPIER dst src) copies one element into another; gives an object
              array a by-value NAME-push"
  (let* ((objectp (and constructor t))
         (stride (if value-type (length (value-type-fields value-type)) 1))
         (accessor (when value-type (%sym "~a-AREF" value-type)))
         (data-type (if objectp 'simple-vector `(simple-array ,element-type (*))))
         (empty (if objectp '(vector) `(make-array 0 :element-type ',element-type)))
         (zero (unless objectp (coerce 0 element-type)))
         (make (%sym "MAKE-~a" name)) (%make (%sym "%MAKE-~a" name))
         (data (%sym "~a-DATA" name)) (count (%sym "~a-COUNT" name))
         (capacity (%sym "~a-CAPACITY" name)) (ref (%sym "~a-REF" name))
         (push (%sym "~a-PUSH" name))
         (emplace (%sym "~a-EMPLACE" name)) (pop (%sym "~a-POP" name))
         (remove-swap (%sym "~a-REMOVE-SWAP" name)) (reserve (%sym "~a-RESERVE" name))
         (grow (%sym "~a-GROW" name)) (resize (%sym "~a-RESIZE" name))
         (resize-zero (%sym "~a-RESIZE-AND-SET-ZERO" name)) (clear (%sym "~a-CLEAR" name))
         (realloc (%sym "%~a-REALLOC" name)) (predicate (%sym "~a-P" name))
         (exports (list name predicate make data count capacity ref emplace pop remove-swap
                        reserve grow resize resize-zero clear)))
    (when (or (not objectp) copier) (push push exports))
    `(progn
       (eval-when (:compile-toplevel :load-toplevel :execute)
         (export ',exports ,(package-name (symbol-package name))))
       (defstruct (,name (:constructor ,%make (data)) (:copier nil) (:predicate ,predicate))
         ,@(when documentation (list documentation))
         (data ,empty :type ,data-type)
         (count 0 :type array-index))

       ,@(when objectp `((declaim (ftype function ,constructor))))

       (defun ,realloc (data new-capacity)
         "Return a copy of DATA with room for NEW-CAPACITY elements (b2GrowAlloc)."
         (declare (type ,data-type data) (type array-index new-capacity))
         ,(if objectp
              `(let ((new (make-array new-capacity)))
                 (replace new data)
                 (loop for i from (length data) below new-capacity
                       do (setf (svref new i) (,constructor)))
                 new)
              `(let ((new (make-array (* ,stride new-capacity) :element-type ',element-type
                                                                :initial-element ,zero)))
                 (replace new data)
                 new)))

       (declaim (inline ,make ,capacity ,emplace ,pop ,remove-swap ,reserve ,grow ,resize
                        ,clear ,@(unless value-type (list ref))
                        ,@(when (and (not value-type) (or (not objectp) copier)) (list push))))

       (defun ,make (&optional (capacity 0))
         ,(format nil "b2Array_CreateN: an empty ~(~a~) with room for CAPACITY elements." name)
         (declare (type array-index capacity))
         (,%make (,realloc ,empty capacity)))

       (defun ,capacity (a)
         "a.capacity"
         (declare (type ,name a) #.*optimize-array*)
         ,(if (= stride 1)
              `(length (,data a))
              `(values (truncate (length (,data a)) ,stride))))

       (defun ,reserve (a n)
         "b2Array_Reserve: make the capacity at least N (exactly N if it grows)."
         (declare (type ,name a) (type array-index n) #.*optimize-array*)
         (when (< (,capacity a) n)
           (setf (,data a) (,realloc (,data a) n)))
         a)

       (defun ,grow (a n)
         "b2Array_Grow: make the capacity at least N, at least doubling it if it grows."
         (declare (type ,name a) (type array-index n) #.*optimize-array*)
         (let ((cap (,capacity a)))
           (when (< cap n)
             (,reserve a (if (> (* 2 cap) n) (* 2 cap) n))))
         a)

       (defun ,resize (a n)
         "b2Array_Resize: set the count to N, reserving room; new elements are unspecified."
         (declare (type ,name a) (type array-index n) #.*optimize-array*)
         (,reserve a n)
         (setf (,count a) n)
         a)

       (defun ,resize-zero (a n)
         ,(if objectp
              "b2Array_ResizeAndSetZero: set the count to N; elements [0, N) are fresh objects."
              "b2Array_ResizeAndSetZero: set the count to N; elements [0, N) are zero.")
         (declare (type ,name a) (type array-index n))
         (,reserve a n)
         ,(if objectp
              `(let ((data (,data a)))
                 (dotimes (i n) (setf (svref data i) (,constructor))))
              `(fill (,data a) ,zero :end (* ,stride n)))
         (setf (,count a) n)
         a)

       (defun ,clear (a)
         "b2Array_Clear"
         (declare (type ,name a) #.*optimize-array*)
         (setf (,count a) 0)
         a)

       (defun ,emplace (a)
         ,(if objectp
              "b2Array_Emplace: append an element and return its object (contents stale)."
              "b2Array_Emplace: append an element (contents unspecified) and return its index.")
         (declare (type ,name a) #.*optimize-array*)
         (let ((n (,count a)) (cap (,capacity a)))
           (when (>= n cap)
             (setf (,data a) (,realloc (,data a) (if (= cap 0) 8 (* 2 cap)))))
           (setf (,count a) (+ n 1))
           ,(if objectp `(the ,element-type (svref (,data a) n)) 'n)))

       (defun ,pop (a)
         ,(cond (objectp "b2Array_Pop: remove the last element and return its object (valid until the next emplace).")
                (value-type "b2Array_Pop: remove the last element and return its index (its data is still there).")
                (t "b2Array_Pop: remove the last element and return it."))
         (declare (type ,name a) #.*optimize-array*
                  (sb-ext:muffle-conditions sb-ext:compiler-note))
         (b2-assert (> (,count a) 0))
         (let ((n (- (,count a) 1)))
           (setf (,count a) n)
           ,(cond (objectp `(the ,element-type (svref (,data a) n)))
                  (value-type 'n)
                  (t `(aref (,data a) n)))))

       (defun ,remove-swap (a index)
         "b2Array_RemoveSwap: move the last element into INDEX. Returns the old index
of the moved element, or -1 (B2_NULL_INDEX) if INDEX was the last one."
         (declare (type ,name a) (type array-index index) #.*optimize-array*)
         (b2-assert (< index (,count a)))
         (let ((last (- (,count a) 1)) (data (,data a)))
           (setf (,count a) last)
           (cond ((/= index last)
                  ,(cond (objectp `(rotatef (svref data index) (svref data last)))
                         ((= stride 1) `(setf (aref data index) (aref data last)))
                         (t `(let ((d (* ,stride index)) (s (* ,stride last)))
                               ,@(loop for k below stride
                                       collect `(setf (aref data (+ d ,k)) (aref data (+ s ,k)))))))
                  last)
                 (t +null-index+))))

       ,@(cond
           (value-type
            `((defmacro ,ref (a i)
                ,(format nil "*b2Array_Get(a, i): element I of a ~(~a~) as ~(~a~) values. SETF-able."
                         name value-type)
                `(,',accessor (,',data ,a) ,i))
              (defmacro ,push (a value)
                ,(format nil "b2Array_Push: append VALUE (a ~(~a~) form). Returns its index."
                         value-type)
                (let ((v (gensym "V")) (arr (gensym "A")) (i (gensym "I")))
                  `(let ((,arr ,a))
                     (vlet* (((,v ,',value-type) ,value))
                       (let ((,i (,',emplace ,arr)))
                         (setf (,',accessor (,',data ,arr) ,i) ,v)
                         ,i)))))))
           (objectp
            `((defun ,ref (a i)
                "*b2Array_Get(a, i): element object I (no bounds check)."
                (declare (type ,name a) (type array-index i) #.*optimize-array*)
                (b2-assert (< i (,count a)))
                (the ,element-type (svref (,data a) i)))
              (defun (setf ,ref) (value a i)
                (declare (type ,name a) (type array-index i) (type ,element-type value)
                         #.*optimize-array*)
                (setf (svref (,data a) i) value))
              ,@(when copier
                  `((declaim (ftype function ,copier))
                    (defun ,push (a value)
                      "b2Array_Push: append a copy of VALUE (by value). Returns the array's object."
                      (declare (type ,name a) (type ,element-type value) #.*optimize-array*)
                      (let ((object (,emplace a)))
                        (,copier object value)
                        object))))))
           (t
            `((defun ,ref (a i)
                "*b2Array_Get(a, i): element I (no bounds check)."
                (declare (type ,name a) (type array-index i) #.*optimize-array*
                         (sb-ext:muffle-conditions sb-ext:compiler-note))
                (b2-assert (< i (,count a)))
                (aref (,data a) i))
              (declaim (inline (setf ,ref)))
              (defun (setf ,ref) (value a i)
                (declare (type ,name a) (type array-index i) (type ,element-type value)
                         #.*optimize-array*)
                (setf (aref (,data a) i) value))
              (defun ,push (a value)
                "b2Array_Push: append VALUE."
                (declare (type ,name a) (type ,element-type value) #.*optimize-array*)
                (let ((n (,count a)) (cap (,capacity a)))
                  (when (>= n cap)
                    (setf (,data a) (,realloc (,data a) (if (= cap 0) 8 (* 2 cap)))))
                  (setf (aref (,data a) n) value)
                  (setf (,count a) (+ n 1))
                  value)))))
       ',name)))

(define-array-type int-array :element-type i32 :documentation "b2Array(int)")
(define-array-type u64-array :element-type u64 :documentation "b2Array(uint64_t)")
(define-array-type v2-array :element-type single-float :value-type v2
  :documentation "b2Array(b2Vec2), flat: x0 y0 x1 y1 ...")
(define-array-type aabb-array :element-type single-float :value-type aabb
  :documentation "b2Array(b2AABB), flat: lx0 ly0 ux0 uy0 ...")

;;; ------------------------------------------------------------------------
;;; define-struct-copier

(eval-when (:compile-toplevel :load-toplevel :execute)
  (defun %fixed-numeric-array-type-p (type)
    (let ((type (sb-ext:typexpand type)))
      (and (consp type) (eq (first type) 'simple-array)
           (not (member (second type) '(t *)))
           (consp (third type)) (= 1 (length (third type))) (integerp (first (third type)))))))

(defmacro define-struct-copier (name type)
  "Define (NAME dst src): copy every slot of structure SRC into DST (both of
TYPE) and return DST -- C's `*dst = *src` for a struct stored by value.
Fixed-size numeric array slots (C arrays embedded in the struct) are copied
element-wise; every other slot is assigned, so reference slots are shared,
like the pointers a C memcpy copies. TYPE must be known at compile time
(defined earlier in the file or in an earlier file)."
  (let ((dd (sb-kernel:find-defstruct-description type)))
    `(progn
       (declaim (inline ,name))
       (defun ,name (dst src)
         ,(format nil "*dst = *src for ~(~a~)." type)
         (declare (type ,type dst src))
         ,@(loop for dsd in (sb-kernel:dd-slots dd)
                 for accessor = (sb-kernel:dsd-accessor-name dsd)
                 collect (cond ((%fixed-numeric-array-type-p (sb-kernel:dsd-type dsd))
                                `(replace (,accessor dst) (,accessor src)))
                               ((sb-kernel:dsd-read-only dsd)
                                (error "DEFINE-STRUCT-COPIER: slot ~a of ~a is read-only"
                                       (sb-kernel:dsd-name dsd) type))
                               (t `(setf (,accessor dst) (,accessor src)))))
         dst))))

;;; ------------------------------------------------------------------------
;;; id pool (id_pool.h, id_pool.c)

(defstruct (id-pool (:constructor %make-id-pool) (:copier nil))
  "b2IdPool"
  (free-array (make-int-array 0) :type int-array)
  (next-index 0 :type array-index))

(defun create-id-pool ()
  "b2CreateIdPool"
  (%make-id-pool :free-array (make-int-array 32)))

(declaim (inline alloc-id free-id get-id-count get-id-capacity))
(defun alloc-id (pool)
  "b2AllocId: the most recently freed id, else the next new one."
  (declare (type id-pool pool) #.*optimize-hot*)
  (let ((free (id-pool-free-array pool)))
    (if (> (int-array-count free) 0)
        (int-array-pop free)
        (let ((id (id-pool-next-index pool)))
          (setf (id-pool-next-index pool) (+ id 1))
          id))))

(defun free-id (pool id)
  "b2FreeId"
  (declare (type id-pool pool) (type array-index id) #.*optimize-hot*)
  (b2-assert (> (id-pool-next-index pool) 0))
  (b2-assert (< id (id-pool-next-index pool)))
  (int-array-push (id-pool-free-array pool) id)
  nil)

(defun get-id-count (pool)
  "b2GetIdCount: the number of ids in use."
  (declare (type id-pool pool))
  (- (id-pool-next-index pool) (int-array-count (id-pool-free-array pool))))

(defun get-id-capacity (pool)
  "b2GetIdCapacity: one more than the largest id ever allocated."
  (declare (type id-pool pool))
  (id-pool-next-index pool))

(defun id-free-p (pool id)
  "True if ID is on POOL's free list (the test behind b2ValidateFreeId)."
  (declare (type id-pool pool))
  (let ((free (id-pool-free-array pool)))
    (dotimes (i (int-array-count free) nil)
      (when (= (int-array-ref free i) id) (return t)))))

(defun validate-free-id (pool id)
  "b2ValidateFreeId: assert ID is free. Checked only with :loom-box2d-debug."
  (declare (ignorable pool id))
  (b2-validate (id-free-p pool id))
  nil)

(defun validate-used-id (pool id)
  "b2ValidateUsedId: assert ID is not free. Checked only with :loom-box2d-debug."
  (declare (ignorable pool id))
  (b2-validate (not (id-free-p pool id)))
  nil)

;;; ------------------------------------------------------------------------
;;; bit set (bitset.h, bitset.c)

(deftype bit-words () '(simple-array u64 (*)))

(defstruct (bit-set (:constructor %make-bit-set (bits)) (:copier nil))
  "b2BitSet. The block capacity is the length of BITS."
  (bits (make-array 0 :element-type 'u64) :type bit-words)
  (block-count 0 :type u32))

(declaim (inline bit-set-block-capacity))
(defun bit-set-block-capacity (bit-set)
  "bitSet->blockCapacity"
  (declare (type bit-set bit-set))
  (length (bit-set-bits bit-set)))

(defun %make-bit-words (block-capacity)
  (make-array block-capacity :element-type 'u64 :initial-element 0))

(defun create-bit-set (bit-capacity)
  "b2CreateBitSet: room for BIT-CAPACITY bits, block count 0."
  (declare (type u32 bit-capacity))
  (%make-bit-set (%make-bit-words (floor (+ bit-capacity 63) 64))))

(defun set-bit-count-and-clear (bit-set bit-count)
  "b2SetBitCountAndClear: set the block count for BIT-COUNT bits and clear those
blocks, reallocating with 50% slack if the capacity is too small."
  (declare (type bit-set bit-set) (type u32 bit-count) #.*optimize-hot*)
  (let ((block-count (floor (+ bit-count 63) 64)))
    (when (< (bit-set-block-capacity bit-set) block-count)
      (let ((new-bit-capacity (ldb (byte 32 0) (+ bit-count (ash bit-count -1)))))
        (setf (bit-set-bits bit-set) (%make-bit-words (floor (+ new-bit-capacity 63) 64)))))
    (setf (bit-set-block-count bit-set) block-count)
    (fill (bit-set-bits bit-set) 0 :end block-count)
    bit-set))

(defun grow-bit-set (bit-set block-count)
  "b2GrowBitSet: set the block count to BLOCK-COUNT (larger than the current
one), reallocating with 50% slack if needed. New blocks are zero."
  (declare (type bit-set bit-set) (type u32 block-count))
  (b2-assert (> block-count (bit-set-block-count bit-set)))
  (when (> block-count (bit-set-block-capacity bit-set))
    (let ((new (%make-bit-words (+ block-count (floor block-count 2)))))
      (replace new (bit-set-bits bit-set))
      (setf (bit-set-bits bit-set) new)))
  (setf (bit-set-block-count bit-set) block-count)
  bit-set)

(declaim (inline set-bit set-bit-grow clear-bit get-bit))
(defun set-bit (bit-set bit-index)
  "b2SetBit"
  (declare (type bit-set bit-set) (type u32 bit-index) #.*optimize-hot*)
  (let ((block (ash bit-index -6)) (bits (bit-set-bits bit-set)))
    (b2-assert (< block (bit-set-block-count bit-set)))
    (setf (aref bits block)
          (logior (aref bits block) (ldb (byte 64 0) (ash 1 (logand bit-index 63)))))
    nil))

(defun set-bit-grow (bit-set bit-index)
  "b2SetBitGrow: set a bit, first growing the block count to include it if needed."
  (declare (type bit-set bit-set) (type u32 bit-index) #.*optimize-hot*)
  (let ((block (ash bit-index -6)))
    (when (>= block (bit-set-block-count bit-set))
      (grow-bit-set bit-set (+ block 1)))
    (let ((bits (bit-set-bits bit-set)))
      (setf (aref bits block)
            (logior (aref bits block) (ldb (byte 64 0) (ash 1 (logand bit-index 63))))))
    nil))

(defun clear-bit (bit-set bit-index)
  "b2ClearBit: no-op beyond the block count."
  (declare (type bit-set bit-set) (type u32 bit-index) #.*optimize-hot*)
  (let ((block (ash bit-index -6)) (bits (bit-set-bits bit-set)))
    (when (< block (bit-set-block-count bit-set))
      (setf (aref bits block)
            (logandc2 (aref bits block) (ldb (byte 64 0) (ash 1 (logand bit-index 63))))))
    nil))

(defun get-bit (bit-set bit-index)
  "b2GetBit: false beyond the block count."
  (declare (type bit-set bit-set) (type u32 bit-index) #.*optimize-hot*)
  (let ((block (ash bit-index -6)))
    (and (< block (bit-set-block-count bit-set))
         (logbitp (logand bit-index 63) (aref (bit-set-bits bit-set) block)))))

(defun in-place-union (set-a set-b)
  "b2InPlaceUnion: SET-A |= SET-B (equal block counts)."
  (declare (type bit-set set-a set-b) #.*optimize-hot*)
  (b2-assert (= (bit-set-block-count set-a) (bit-set-block-count set-b)))
  (let ((a (bit-set-bits set-a)) (b (bit-set-bits set-b)))
    (dotimes (i (bit-set-block-count set-a))
      (setf (aref a i) (logior (aref a i) (aref b i)))))
  set-a)

(defun count-set-bits (bit-set)
  "b2CountSetBits"
  (declare (type bit-set bit-set) #.*optimize-hot*)
  (let ((n 0) (bits (bit-set-bits bit-set)))
    (declare (type array-index n))
    (dotimes (i (bit-set-block-count bit-set) n)
      (incf n (popcount64 (aref bits i))))))

(defmacro do-set-bits ((index bit-set &optional result) &body body)
  "Run BODY with INDEX bound to each set bit of BIT-SET below its block count,
in increasing order: box2d's loop over blocks with b2CTZ64 and
word &= word - 1. Each block is read once, before its bits are visited."
  (let ((bits (gensym "BITS")) (k (gensym "K")) (word (gensym "WORD")))
    `(let ((,bits (bit-set-bits ,bit-set)))
       (dotimes (,k (bit-set-block-count ,bit-set) ,result)
         (let ((,word (aref ,bits ,k)))
           (declare (type u64 ,word))
           (loop until (= ,word 0)
                 do (let ((,index (+ (* 64 ,k) (ctz64 ,word))))
                      (declare (type array-index ,index))
                      ,@body)
                    (setf ,word (logand ,word (- ,word 1)))))))))

;;; ------------------------------------------------------------------------
;;; hash set of u64 keys (table.h, table.c). Key 0 marks an empty slot.

(declaim (inline shape-pair-key key-hash))
(defun shape-pair-key (k1 k2)
  "B2_SHAPE_PAIR_KEY: the smaller id in the high 32 bits, the larger in the low."
  (declare (type i32 k1 k2))
  (if (< k1 k2)
      (logior (ldb (byte 64 0) (ash k1 32)) (ldb (byte 64 0) k2))
      (logior (ldb (byte 64 0) (ash k2 32)) (ldb (byte 64 0) k1))))

(defun key-hash (key)
  "b2KeyHash: the murmur3 64-bit finalizer."
  (declare (type u64 key) #.*optimize-hot*
           (sb-ext:muffle-conditions sb-ext:compiler-note))
  (let ((h key))
    (declare (type u64 h))
    (setf h (logxor h (ash h -33)))
    (setf h (ldb (byte 64 0) (* h #xff51afd7ed558ccd)))
    (setf h (logxor h (ash h -33)))
    (setf h (ldb (byte 64 0) (* h #xc4ceb9fe1a85ec53)))
    (setf h (logxor h (ash h -33)))
    h))

(deftype set-items () '(simple-array u64 (*)))

(defstruct (hash-set (:constructor %make-hash-set (items)) (:copier nil))
  "b2HashSet: open addressing, linear probing, power-of-2 capacity (the length of ITEMS)."
  (items (make-array 16 :element-type 'u64 :initial-element 0) :type set-items)
  (count 0 :type u32))

(defun create-set (capacity)
  "b2CreateSet: capacity rounded up to a power of 2, at least 16."
  (declare (type (integer * #.(ash 1 30)) capacity))
  (%make-hash-set (make-array (if (> capacity 16) (round-up-power-of-2 capacity) 16)
                              :element-type 'u64 :initial-element 0)))

(declaim (inline get-set-count get-set-capacity %find-slot %add-key-have-capacity
                 contains-key contains-hashed-key))
(defun get-set-count (set)
  "b2GetSetCount"
  (declare (type hash-set set))
  (hash-set-count set))

(defun get-set-capacity (set)
  "b2GetSetCapacity"
  (declare (type hash-set set))
  (length (hash-set-items set)))

(defun clear-set (set)
  "b2ClearSet"
  (declare (type hash-set set))
  (setf (hash-set-count set) 0)
  (fill (hash-set-items set) 0)
  set)

(defun %find-slot (items key hash)
  "b2FindSlot: the slot holding KEY, or the empty slot where the probe stops."
  (declare (type set-items items) (type u64 key hash) #.*optimize-hot*)
  (let* ((mask (- (length items) 1))
         (index (logand hash mask)))
    (declare (type array-index mask index))
    (loop (let ((k (aref items index)))
            (when (or (= k 0) (= k key)) (return index)))
          (setf index (logand (+ index 1) mask)))))

(defun %add-key-have-capacity (set key hash)
  "b2AddKeyHaveCapacity"
  (declare (type hash-set set) (type u64 key hash) #.*optimize-hot*)
  (let* ((items (hash-set-items set))
         (index (%find-slot items key hash)))
    (b2-assert (= (aref items index) 0))
    (setf (aref items index) key)
    (incf (hash-set-count set))
    nil))

(defun %grow-table (set)
  "b2GrowTable: double the capacity and reinsert the keys in slot order."
  (declare (type hash-set set))
  (let* ((old-items (hash-set-items set))
         (old-count (hash-set-count set)))
    (declare (ignorable old-count))
    (setf (hash-set-count set) 0
          (hash-set-items set) (make-array (* 2 (length old-items)) :element-type 'u64
                                                                    :initial-element 0))
    (loop for key of-type u64 across old-items
          unless (= key 0)
            do (%add-key-have-capacity set key (key-hash key)))
    (b2-assert (= (hash-set-count set) old-count))
    set))

(defun contains-key (set key)
  "b2ContainsKey"
  (declare (type hash-set set) (type u64 key) #.*optimize-hot*)
  (b2-validate (/= key 0))
  (let ((items (hash-set-items set)))
    (= (aref items (%find-slot items key (key-hash key))) key)))

(defun contains-hashed-key (set key hash)
  "b2ContainsHashedKey: CONTAINS-KEY with HASH = (key-hash KEY) precomputed."
  (declare (type hash-set set) (type u64 key hash) #.*optimize-hot*)
  (b2-validate (/= key 0))
  (let ((items (hash-set-items set)))
    (= (aref items (%find-slot items key hash)) key)))

(defun add-key (set key)
  "b2AddKey: add KEY (non-zero). Returns true if it was already in the set."
  (declare (type hash-set set) (type u64 key) #.*optimize-hot*)
  (b2-assert (/= key 0))
  (let* ((hash (key-hash key))
         (items (hash-set-items set))
         (index (%find-slot items key hash)))
    (b2-assert (/= hash 0))
    (cond ((/= (aref items index) 0)
           (b2-assert (= (aref items index) key))
           t)
          (t
           (when (>= (* 2 (hash-set-count set)) (length items))
             (%grow-table set))
           (%add-key-have-capacity set key hash)
           nil))))

(defun remove-key (set key)
  "b2RemoveKey: remove KEY, refilling its probe chain (backward shift).
Returns true if the key was found."
  (declare (type hash-set set) (type u64 key) #.*optimize-hot*)
  (let* ((items (hash-set-items set))
         (i (%find-slot items key (key-hash key))))
    (declare (type array-index i))
    (when (= (aref items i) 0)
      (return-from remove-key nil))
    (setf (aref items i) 0)
    (b2-assert (> (hash-set-count set) 0))
    (decf (hash-set-count set))
    (let ((j i) (mask (- (length items) 1)))
      (declare (type array-index j mask))
      (loop
        (setf j (logand (+ j 1) mask))
        (when (= (aref items j) 0) (return))
        ;; k is the home slot of the key at j; it stays if k lies cyclically in (i, j]
        (let ((k (logand (key-hash (aref items j)) mask)))
          (unless (if (<= i j)
                      (and (< i k) (<= k j))
                      (or (< i k) (<= k j)))
            (setf (aref items i) (aref items j)
                  (aref items j) 0
                  i j)))))
    t))
