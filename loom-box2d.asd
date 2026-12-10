(asdf:defsystem #:loom-box2d
  :description "A Common Lisp (SBCL) port of box2d v3, built on loom-math."
  :license "MIT"
  :version "0.0.1"
  :depends-on (#:loom-math)
  :serial t
  :pathname "src/"
  :components ((:file "package")
               (:file "core")             ; constants, assertions, integer types
               (:file "collision-types")  ; shapes, proxies, manifolds (collision.h)
               ;; --- stage 1: leaves that depend only on the math
               (:file "containers")       ; growable arrays, id pool, bit set, hash set
               (:file "geometry")         ; geometry.c
               (:file "hull")             ; hull.c
               (:file "distance")         ; distance.c
               (:file "dynamic-tree")     ; dynamic_tree.c
               ;; --- stage 2a
               (:file "manifold")         ; manifold.c
               (:file "types")            ; types.h, id.h, types.c: defs, ids, events
               (:file "world-types")      ; internal structs of body.h ... physics_world.h
               ;; --- stage 2b (this order matters for DEFVFUN macros; see PORTING.md)
               (:file "solver-set")
               (:file "constraint-graph")
               (:file "island")
               (:file "broad-phase")
               (:file "sensor")
               (:file "shape")
               (:file "contact")
               (:file "body")
               (:file "scheduler")        ; scheduler.c: the built-in worker threads
               (:file "world")            ; physics_world.c without queries
               ;; --- stage 3
               (:file "joint")
               (:file "distance-joint")
               (:file "motion-lock-joint")
               (:file "motor-joint")
               (:file "mover-joint")
               (:file "pogo-joint")
               (:file "prismatic-joint")
               (:file "revolute-joint")
               (:file "weld-joint")
               (:file "wheel-joint")
               (:file "contact-solver")
               (:file "contact-solver-wide")
               (:file "solver")
               (:file "mover")
               (:file "world-query")
               (:file "chain-builder")
               (:file "debug-draw")       ; b2DebugDraw, b2World_Draw, b2Draw*Joint
               (:file "api"))             ; package LOOM-BOX2D (B2): the public API
  :in-order-to ((asdf:test-op (asdf:test-op #:loom-box2d/test))))

(asdf:defsystem #:loom-box2d/test
  :depends-on (#:loom-box2d)
  :serial t
  :pathname "tests/"
  :components ((:file "harness")
               (:file "core")
               (:file "containers")
               (:file "geometry")
               (:file "hull")
               (:file "distance")
               (:file "dynamic-tree")
               (:file "manifold")
               (:file "types")
               (:file "world-types")
               (:file "solver-set")
               (:file "constraint-graph")
               (:file "island")
               (:file "broad-phase")
               (:file "sensor")
               (:file "shape")
               (:file "contact")
               (:file "body")
               (:file "world")
               (:file "joint")
               (:file "distance-joint")
               (:file "motion-lock-joint")
               (:file "motor-joint")
               (:file "mover-joint")
               (:file "pogo-joint")
               (:file "prismatic-joint")
               (:file "revolute-joint")
               (:file "weld-joint")
               (:file "wheel-joint")
               (:file "contact-solver")
               (:file "contact-solver-wide")
               (:file "solver")
               (:file "mover")
               (:file "world-query")
               (:file "chain-builder")
               (:file "scenes")
               (:file "debug-draw")
               (:file "api"))
  :perform (asdf:test-op (op c) (uiop:symbol-call '#:loom-box2d/test '#:run)))
