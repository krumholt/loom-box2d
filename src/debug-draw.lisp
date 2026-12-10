;;;; debug-draw.lisp -- debug drawing: b2DebugDraw, b2DefaultDebugDraw and
;;;; b2HexColor (types.h, types.c), b2World_Draw with b2DrawShape and its query
;;;; callback (physics_world.c), b2DrawJoint (joint.c) and the b2Draw*Joint
;;;; function of each joint file
;;;;
;;;; This is a port of box2d (c) Erin Catto, MIT license. See LICENSE.
;;;;
;;;; Deviation from "one Lisp file per C file": every piece of debug drawing is
;;;; here, including the per-joint draw functions that box2d keeps in the joint
;;;; files, so that debug drawing is one self-contained addition.
;;;;
;;;; Callbacks. A DEBUG-DRAW holds one function per b2DebugDraw callback; there
;;;; is no context argument (close over what you need). World positions (b2Pos,
;;;; double in box2d's BOX2D_DOUBLE_PRECISION build, so double here) are not
;;;; passed as arguments but in POS, a (simple-array double-float (4)) owned by
;;;; the DEBUG-DRAW: POS[0] POS[1] is the first position, POS[2] POS[3] the
;;;; second (lines, capsules). A full call boxes every double-float argument,
;;;; and drawing runs every frame, so this keeps a draw allocation free. All
;;;; other arguments are what C passes: single-floats (rotation c s, local
;;;; vectors, radii, sizes, AABBs), fixnums (counts, colors) and objects.
;;;; POS, the vertex arrays and the strings belong to the draw or the world:
;;;; read them during the call, do not keep or modify them. Return values are
;;;; ignored; a callback that returns a double-float has it boxed by the full
;;;; call, so end such a callback with NIL.
;;;;
;;;;   DRAW-POLYGON-FCN        (pos c s vertices vertex-count color)
;;;;   DRAW-SOLID-POLYGON-FCN  (pos c s vertices vertex-count radius color)
;;;;   DRAW-CIRCLE-FCN         (pos radius color)
;;;;   DRAW-SOLID-CIRCLE-FCN   (pos c s center-x center-y radius color)
;;;;   DRAW-SOLID-CAPSULE-FCN  (pos radius color)           ; pos: p1 p2
;;;;   DRAW-LINE-FCN           (pos color)                  ; pos: p1 p2
;;;;   DRAW-TRANSFORM-FCN      (pos c s)
;;;;   DRAW-POINT-FCN          (pos size color)
;;;;   DRAW-STRING-FCN         (pos string color)
;;;;   DRAW-BOUNDS-FCN         (lower-x lower-y upper-x upper-y color)
;;;;
;;;; For the polygon and solid-circle callbacks POS[0] POS[1] and C S are the
;;;; b2WorldTransform; VERTICES is a flat single-float array x0 y0 x1 y1 ...
;;;; (a POINT-ARRAY) of VERTEX-COUNT points local to it. COLOR is a b2HexColor
;;;; integer #xRRGGBB (the +COLOR-...+ constants). STRING is a string, possibly
;;;; with a fill pointer.
;;;;
;;;; Bit sets. box2d keeps the four "already drawn" bit sets (debugBodySet,
;;;; debugJointSet, debugContactSet, debugIslandSet) in b2World; here they live
;;;; in the DEBUG-DRAW, which also owns the scratch position array, the text
;;;; buffer and the weld joint's box. Same semantics; after the first draw of a
;;;; world of a given size, drawing allocates nothing (tested), except that
;;;; DRAW-JOINT-EXTRAS calls the joint files' force getters, which box the
;;;; doubles returned by GET-BODY-TRANSFORM (body.lisp) while it is a full call.
;;;;
;;;; Text. box2d formats numbers with snprintf ("%.2f", "%.1f", "%g", "%d")
;;;; into 32- or 64-byte buffers. The port formats into one reused string with
;;;; the exact decimal rounding of glibc's printf (round half to even on the
;;;; exact binary value) and the same truncation; it uses integer arithmetic,
;;;; which stays in fixnums except for extreme magnitudes.

(in-package #:loom-box2d/internal)

(eval-when (:compile-toplevel :load-toplevel :execute)
  (export '(hex-color debug-draw-pos default-debug-draw world-draw
            draw-joint draw-distance-joint draw-motion-lock-joint draw-prismatic-joint
            draw-revolute-joint draw-weld-joint draw-wheel-joint)))

(declaim #.*optimize-default*)

;;; ------------------------------------------------------------ b2HexColor

(deftype hex-color () "b2HexColor: #xRRGGBB" '(unsigned-byte 32))

(macrolet ((def (&rest rows)
             `(progn
                (eval-when (:compile-toplevel :load-toplevel :execute)
                  (export ',(mapcar #'first rows)))
                ,@(loop for (name value c-name) in rows
                        collect `(defconstant ,name ,value ,c-name)))))
  (def
   (+color-alice-blue+ #xF0F8FF "b2_colorAliceBlue")
   (+color-antique-white+ #xFAEBD7 "b2_colorAntiqueWhite")
   (+color-aqua+ #x00FFFF "b2_colorAqua")
   (+color-aquamarine+ #x7FFFD4 "b2_colorAquamarine")
   (+color-azure+ #xF0FFFF "b2_colorAzure")
   (+color-beige+ #xF5F5DC "b2_colorBeige")
   (+color-bisque+ #xFFE4C4 "b2_colorBisque")
   (+color-black+ #x000000 "b2_colorBlack")
   (+color-blanched-almond+ #xFFEBCD "b2_colorBlanchedAlmond")
   (+color-blue+ #x0000FF "b2_colorBlue")
   (+color-blue-violet+ #x8A2BE2 "b2_colorBlueViolet")
   (+color-brown+ #xA52A2A "b2_colorBrown")
   (+color-burlywood+ #xDEB887 "b2_colorBurlywood")
   (+color-cadet-blue+ #x5F9EA0 "b2_colorCadetBlue")
   (+color-chartreuse+ #x7FFF00 "b2_colorChartreuse")
   (+color-chocolate+ #xD2691E "b2_colorChocolate")
   (+color-coral+ #xFF7F50 "b2_colorCoral")
   (+color-cornflower-blue+ #x6495ED "b2_colorCornflowerBlue")
   (+color-cornsilk+ #xFFF8DC "b2_colorCornsilk")
   (+color-crimson+ #xDC143C "b2_colorCrimson")
   (+color-cyan+ #x00FFFF "b2_colorCyan")
   (+color-dark-blue+ #x00008B "b2_colorDarkBlue")
   (+color-dark-cyan+ #x008B8B "b2_colorDarkCyan")
   (+color-dark-golden-rod+ #xB8860B "b2_colorDarkGoldenRod")
   (+color-dark-gray+ #xA9A9A9 "b2_colorDarkGray")
   (+color-dark-green+ #x006400 "b2_colorDarkGreen")
   (+color-dark-khaki+ #xBDB76B "b2_colorDarkKhaki")
   (+color-dark-magenta+ #x8B008B "b2_colorDarkMagenta")
   (+color-dark-olive-green+ #x556B2F "b2_colorDarkOliveGreen")
   (+color-dark-orange+ #xFF8C00 "b2_colorDarkOrange")
   (+color-dark-orchid+ #x9932CC "b2_colorDarkOrchid")
   (+color-dark-red+ #x8B0000 "b2_colorDarkRed")
   (+color-dark-salmon+ #xE9967A "b2_colorDarkSalmon")
   (+color-dark-sea-green+ #x8FBC8F "b2_colorDarkSeaGreen")
   (+color-dark-slate-blue+ #x483D8B "b2_colorDarkSlateBlue")
   (+color-dark-slate-gray+ #x2F4F4F "b2_colorDarkSlateGray")
   (+color-dark-turquoise+ #x00CED1 "b2_colorDarkTurquoise")
   (+color-dark-violet+ #x9400D3 "b2_colorDarkViolet")
   (+color-deep-pink+ #xFF1493 "b2_colorDeepPink")
   (+color-deep-sky-blue+ #x00BFFF "b2_colorDeepSkyBlue")
   (+color-dim-gray+ #x696969 "b2_colorDimGray")
   (+color-dodger-blue+ #x1E90FF "b2_colorDodgerBlue")
   (+color-fire-brick+ #xB22222 "b2_colorFireBrick")
   (+color-floral-white+ #xFFFAF0 "b2_colorFloralWhite")
   (+color-forest-green+ #x228B22 "b2_colorForestGreen")
   (+color-fuchsia+ #xFF00FF "b2_colorFuchsia")
   (+color-gainsboro+ #xDCDCDC "b2_colorGainsboro")
   (+color-ghost-white+ #xF8F8FF "b2_colorGhostWhite")
   (+color-gold+ #xFFD700 "b2_colorGold")
   (+color-golden-rod+ #xDAA520 "b2_colorGoldenRod")
   (+color-gray+ #x808080 "b2_colorGray")
   (+color-green+ #x008000 "b2_colorGreen")
   (+color-green-yellow+ #xADFF2F "b2_colorGreenYellow")
   (+color-honey-dew+ #xF0FFF0 "b2_colorHoneyDew")
   (+color-hot-pink+ #xFF69B4 "b2_colorHotPink")
   (+color-indian-red+ #xCD5C5C "b2_colorIndianRed")
   (+color-indigo+ #x4B0082 "b2_colorIndigo")
   (+color-ivory+ #xFFFFF0 "b2_colorIvory")
   (+color-khaki+ #xF0E68C "b2_colorKhaki")
   (+color-lavender+ #xE6E6FA "b2_colorLavender")
   (+color-lavender-blush+ #xFFF0F5 "b2_colorLavenderBlush")
   (+color-lawn-green+ #x7CFC00 "b2_colorLawnGreen")
   (+color-lemon-chiffon+ #xFFFACD "b2_colorLemonChiffon")
   (+color-light-blue+ #xADD8E6 "b2_colorLightBlue")
   (+color-light-coral+ #xF08080 "b2_colorLightCoral")
   (+color-light-cyan+ #xE0FFFF "b2_colorLightCyan")
   (+color-light-golden-rod-yellow+ #xFAFAD2 "b2_colorLightGoldenRodYellow")
   (+color-light-gray+ #xD3D3D3 "b2_colorLightGray")
   (+color-light-green+ #x90EE90 "b2_colorLightGreen")
   (+color-light-pink+ #xFFB6C1 "b2_colorLightPink")
   (+color-light-salmon+ #xFFA07A "b2_colorLightSalmon")
   (+color-light-sea-green+ #x20B2AA "b2_colorLightSeaGreen")
   (+color-light-sky-blue+ #x87CEFA "b2_colorLightSkyBlue")
   (+color-light-slate-gray+ #x778899 "b2_colorLightSlateGray")
   (+color-light-steel-blue+ #xB0C4DE "b2_colorLightSteelBlue")
   (+color-light-yellow+ #xFFFFE0 "b2_colorLightYellow")
   (+color-lime+ #x00FF00 "b2_colorLime")
   (+color-lime-green+ #x32CD32 "b2_colorLimeGreen")
   (+color-linen+ #xFAF0E6 "b2_colorLinen")
   (+color-magenta+ #xFF00FF "b2_colorMagenta")
   (+color-maroon+ #x800000 "b2_colorMaroon")
   (+color-medium-aqua-marine+ #x66CDAA "b2_colorMediumAquaMarine")
   (+color-medium-blue+ #x0000CD "b2_colorMediumBlue")
   (+color-medium-orchid+ #xBA55D3 "b2_colorMediumOrchid")
   (+color-medium-purple+ #x9370DB "b2_colorMediumPurple")
   (+color-medium-sea-green+ #x3CB371 "b2_colorMediumSeaGreen")
   (+color-medium-slate-blue+ #x7B68EE "b2_colorMediumSlateBlue")
   (+color-medium-spring-green+ #x00FA9A "b2_colorMediumSpringGreen")
   (+color-medium-turquoise+ #x48D1CC "b2_colorMediumTurquoise")
   (+color-medium-violet-red+ #xC71585 "b2_colorMediumVioletRed")
   (+color-midnight-blue+ #x191970 "b2_colorMidnightBlue")
   (+color-mint-cream+ #xF5FFFA "b2_colorMintCream")
   (+color-misty-rose+ #xFFE4E1 "b2_colorMistyRose")
   (+color-moccasin+ #xFFE4B5 "b2_colorMoccasin")
   (+color-navajo-white+ #xFFDEAD "b2_colorNavajoWhite")
   (+color-navy+ #x000080 "b2_colorNavy")
   (+color-old-lace+ #xFDF5E6 "b2_colorOldLace")
   (+color-olive+ #x808000 "b2_colorOlive")
   (+color-olive-drab+ #x6B8E23 "b2_colorOliveDrab")
   (+color-orange+ #xFFA500 "b2_colorOrange")
   (+color-orange-red+ #xFF4500 "b2_colorOrangeRed")
   (+color-orchid+ #xDA70D6 "b2_colorOrchid")
   (+color-pale-golden-rod+ #xEEE8AA "b2_colorPaleGoldenRod")
   (+color-pale-green+ #x98FB98 "b2_colorPaleGreen")
   (+color-pale-turquoise+ #xAFEEEE "b2_colorPaleTurquoise")
   (+color-pale-violet-red+ #xDB7093 "b2_colorPaleVioletRed")
   (+color-papaya-whip+ #xFFEFD5 "b2_colorPapayaWhip")
   (+color-peach-puff+ #xFFDAB9 "b2_colorPeachPuff")
   (+color-peru+ #xCD853F "b2_colorPeru")
   (+color-pink+ #xFFC0CB "b2_colorPink")
   (+color-plum+ #xDDA0DD "b2_colorPlum")
   (+color-powder-blue+ #xB0E0E6 "b2_colorPowderBlue")
   (+color-purple+ #x800080 "b2_colorPurple")
   (+color-rebecca-purple+ #x663399 "b2_colorRebeccaPurple")
   (+color-red+ #xFF0000 "b2_colorRed")
   (+color-rosy-brown+ #xBC8F8F "b2_colorRosyBrown")
   (+color-royal-blue+ #x4169E1 "b2_colorRoyalBlue")
   (+color-saddle-brown+ #x8B4513 "b2_colorSaddleBrown")
   (+color-salmon+ #xFA8072 "b2_colorSalmon")
   (+color-sandy-brown+ #xF4A460 "b2_colorSandyBrown")
   (+color-sea-green+ #x2E8B57 "b2_colorSeaGreen")
   (+color-sea-shell+ #xFFF5EE "b2_colorSeaShell")
   (+color-sienna+ #xA0522D "b2_colorSienna")
   (+color-silver+ #xC0C0C0 "b2_colorSilver")
   (+color-sky-blue+ #x87CEEB "b2_colorSkyBlue")
   (+color-slate-blue+ #x6A5ACD "b2_colorSlateBlue")
   (+color-slate-gray+ #x708090 "b2_colorSlateGray")
   (+color-snow+ #xFFFAFA "b2_colorSnow")
   (+color-spring-green+ #x00FF7F "b2_colorSpringGreen")
   (+color-steel-blue+ #x4682B4 "b2_colorSteelBlue")
   (+color-tan+ #xD2B48C "b2_colorTan")
   (+color-teal+ #x008080 "b2_colorTeal")
   (+color-thistle+ #xD8BFD8 "b2_colorThistle")
   (+color-tomato+ #xFF6347 "b2_colorTomato")
   (+color-turquoise+ #x40E0D0 "b2_colorTurquoise")
   (+color-violet+ #xEE82EE "b2_colorViolet")
   (+color-wheat+ #xF5DEB3 "b2_colorWheat")
   (+color-white+ #xFFFFFF "b2_colorWhite")
   (+color-white-smoke+ #xF5F5F5 "b2_colorWhiteSmoke")
   (+color-yellow+ #xFFFF00 "b2_colorYellow")
   (+color-yellow-green+ #x9ACD32 "b2_colorYellowGreen")
   (+color-box2d-red+ #xDC3132 "b2_colorBox2DRed")
   (+color-box2d-blue+ #x30AEBF "b2_colorBox2DBlue")
   (+color-box2d-green+ #x8CC924 "b2_colorBox2DGreen")
   (+color-box2d-yellow+ #xFFEE8C "b2_colorBox2DYellow")
   ))

;;; ------------------------------------------------------------ b2DebugDraw

(deftype debug-draw-pos ()
  "The world positions of one draw call: x1 y1 x2 y2 (doubles)."
  '(simple-array double-float (4)))

(deftype %debug-draw-text () '(and (vector character) (not simple-array)))

(defconstant +debug-draw-text-capacity+ 128)

;;; The empty callbacks of b2DefaultDebugDraw (b2EmptyDrawPolygon etc.)
(defun %debug-draw-empty-polygon (pos c s vertices vertex-count color)
  (declare (ignore pos c s vertices vertex-count color)))
(defun %debug-draw-empty-solid-polygon (pos c s vertices vertex-count radius color)
  (declare (ignore pos c s vertices vertex-count radius color)))
(defun %debug-draw-empty-circle (pos radius color)
  (declare (ignore pos radius color)))
(defun %debug-draw-empty-solid-circle (pos c s center-x center-y radius color)
  (declare (ignore pos c s center-x center-y radius color)))
(defun %debug-draw-empty-solid-capsule (pos radius color)
  (declare (ignore pos radius color)))
(defun %debug-draw-empty-line (pos color)
  (declare (ignore pos color)))
(defun %debug-draw-empty-transform (pos c s)
  (declare (ignore pos c s)))
(defun %debug-draw-empty-point (pos size color)
  (declare (ignore pos size color)))
(defun %debug-draw-empty-string (pos string color)
  (declare (ignore pos string color)))
(defun %debug-draw-empty-bounds (lower-x lower-y upper-x upper-y color)
  (declare (ignore lower-x lower-y upper-x upper-y color)))

(define-b2-struct debug-draw
  "b2DebugDraw. The -FCN slots are the callbacks (see the header of
src/debug-draw.lisp for their lambda lists: world positions arrive in the
draw's POS array, everything else as arguments); MAKE-DEBUG-DRAW fills them
with functions that do nothing. DRAWING-BOUNDS is a single-float AABB (an empty
box draws nothing). There is no context slot: callbacks are closures. The
SCRATCH- slots and the -SET bit sets are the draw's own reusable storage (box2d
keeps the bit sets in the world)."
  (draw-polygon-fcn #'%debug-draw-empty-polygon :type function)
  (draw-solid-polygon-fcn #'%debug-draw-empty-solid-polygon :type function)
  (draw-circle-fcn #'%debug-draw-empty-circle :type function)
  (draw-solid-circle-fcn #'%debug-draw-empty-solid-circle :type function)
  (draw-solid-capsule-fcn #'%debug-draw-empty-solid-capsule :type function)
  (draw-line-fcn #'%debug-draw-empty-line :type function)
  (draw-transform-fcn #'%debug-draw-empty-transform :type function)
  (draw-point-fcn #'%debug-draw-empty-point :type function)
  (draw-string-fcn #'%debug-draw-empty-string :type function)
  (draw-bounds-fcn #'%debug-draw-empty-bounds :type function)
  (drawing-bounds aabb)
  (force-scale 0f0 :type single-float)
  (joint-scale 0f0 :type single-float)
  (draw-contacts nil :type boolean)
  (draw-anchor-a nil :type boolean)
  (draw-shapes nil :type boolean)
  (draw-chain-normals nil :type boolean)
  (draw-joints nil :type boolean)
  (draw-joint-extras nil :type boolean)
  (draw-bounds nil :type boolean)
  (draw-mass nil :type boolean)
  (draw-body-names nil :type boolean)
  (draw-graph-colors nil :type boolean)
  (draw-contact-features nil :type boolean)
  (draw-contact-normals nil :type boolean)
  (draw-contact-forces nil :type boolean)
  (draw-friction-forces nil :type boolean)
  (draw-islands nil :type boolean)
  (scratch-pos (make-array 4 :element-type 'double-float :initial-element 0d0)
               :type debug-draw-pos)
  (scratch-text (make-array +debug-draw-text-capacity+ :element-type 'character :fill-pointer 0)
                :type %debug-draw-text)
  (scratch-box (make-polygon) :type polygon)
  (body-set (create-bit-set 0) :type bit-set)
  (joint-set (create-bit-set 0) :type bit-set)
  (contact-set (create-bit-set 0) :type bit-set)
  (island-set (create-bit-set 0) :type bit-set))

(defun default-debug-draw ()
  "b2DefaultDebugDraw: callbacks that do nothing (set the ones you implement),
drawing bounds of +-FLT_MAX, force and joint scale 1, only shapes drawn."
  (let ((draw (make-debug-draw)))
    (setf (debug-draw-drawing-bounds draw) (values (- +flt-max+) (- +flt-max+) +flt-max+ +flt-max+)
          (debug-draw-force-scale draw) 1.0f0
          (debug-draw-joint-scale draw) 1.0f0
          (debug-draw-draw-shapes draw) t)
    draw))

;;; ------------------------------------------------------------ calling the callbacks
;;; Position arguments are forms giving a world position (two doubles) or a
;;; world transform (px py double, c s single).

(defmacro %dd-line (draw p1 p2 color)
  "DrawLineFcn( p1, p2, color )"
  (let ((x1 (gensym)) (y1 (gensym)) (x2 (gensym)) (y2 (gensym)) (pos (gensym "POS")))
    `(multiple-value-bind (,x1 ,y1) ,p1
       (multiple-value-bind (,x2 ,y2) ,p2
         (let ((,pos (debug-draw-scratch-pos ,draw)))
           (setf (aref ,pos 0) ,x1 (aref ,pos 1) ,y1 (aref ,pos 2) ,x2 (aref ,pos 3) ,y2)
           (funcall (debug-draw-draw-line-fcn ,draw) ,pos ,color))))))

(defmacro %dd-capsule (draw p1 p2 radius color)
  "DrawSolidCapsuleFcn( p1, p2, radius, color )"
  (let ((x1 (gensym)) (y1 (gensym)) (x2 (gensym)) (y2 (gensym)) (pos (gensym "POS")))
    `(multiple-value-bind (,x1 ,y1) ,p1
       (multiple-value-bind (,x2 ,y2) ,p2
         (let ((,pos (debug-draw-scratch-pos ,draw)))
           (setf (aref ,pos 0) ,x1 (aref ,pos 1) ,y1 (aref ,pos 2) ,x2 (aref ,pos 3) ,y2)
           (funcall (debug-draw-draw-solid-capsule-fcn ,draw) ,pos ,radius ,color))))))

(defmacro %dd-at (fcn-accessor draw p &rest args)
  "Call the callback (FCN-ACCESSOR DRAW) with the world position P in POS and ARGS."
  (let ((x (gensym)) (y (gensym)) (pos (gensym "POS")))
    `(multiple-value-bind (,x ,y) ,p
       (let ((,pos (debug-draw-scratch-pos ,draw)))
         (setf (aref ,pos 0) ,x (aref ,pos 1) ,y)
         (funcall (,fcn-accessor ,draw) ,pos ,@args)))))

(defmacro %dd-point (draw p size color)
  "DrawPointFcn( p, size, color )"
  `(%dd-at debug-draw-draw-point-fcn ,draw ,p ,size ,color))

(defmacro %dd-circle (draw p radius color)
  "DrawCircleFcn( p, radius, color )"
  `(%dd-at debug-draw-draw-circle-fcn ,draw ,p ,radius ,color))

(defmacro %dd-string (draw p string color)
  "DrawStringFcn( p, s, color )"
  `(%dd-at debug-draw-draw-string-fcn ,draw ,p ,string ,color))

(defmacro %dd-with-transform ((pos c s) draw transform &body body)
  (let ((px (gensym)) (py (gensym)))
    `(multiple-value-bind (,px ,py ,c ,s) ,transform
       (let ((,pos (debug-draw-scratch-pos ,draw)))
         (setf (aref ,pos 0) ,px (aref ,pos 1) ,py)
         ,@body))))

(defmacro %dd-transform (draw transform)
  "DrawTransformFcn( transform )"
  (let ((pos (gensym)) (c (gensym)) (s (gensym)))
    `(%dd-with-transform (,pos ,c ,s) ,draw ,transform
       (funcall (debug-draw-draw-transform-fcn ,draw) ,pos ,c ,s))))

(defmacro %dd-polygon (draw transform vertices count color)
  "DrawPolygonFcn( transform, vertices, count, color )"
  (let ((pos (gensym)) (c (gensym)) (s (gensym)))
    `(%dd-with-transform (,pos ,c ,s) ,draw ,transform
       (funcall (debug-draw-draw-polygon-fcn ,draw) ,pos ,c ,s ,vertices ,count ,color))))

(defmacro %dd-solid-polygon (draw transform vertices count radius color)
  "DrawSolidPolygonFcn( transform, vertices, count, radius, color )"
  (let ((pos (gensym)) (c (gensym)) (s (gensym)))
    `(%dd-with-transform (,pos ,c ,s) ,draw ,transform
       (funcall (debug-draw-draw-solid-polygon-fcn ,draw) ,pos ,c ,s ,vertices ,count ,radius ,color))))

(defmacro %dd-solid-circle (draw transform center radius color)
  "DrawSolidCircleFcn( transform, center, radius, color )"
  (let ((pos (gensym)) (c (gensym)) (s (gensym)) (cx (gensym)) (cy (gensym)))
    `(%dd-with-transform (,pos ,c ,s) ,draw ,transform
       (multiple-value-bind (,cx ,cy) ,center
         (funcall (debug-draw-draw-solid-circle-fcn ,draw) ,pos ,c ,s ,cx ,cy ,radius ,color)))))

(defmacro %dd-bounds (draw aabb color)
  "DrawBoundsFcn( aabb, color )"
  (let ((lx (gensym)) (ly (gensym)) (ux (gensym)) (uy (gensym)))
    `(multiple-value-bind (,lx ,ly ,ux ,uy) ,aabb
       (funcall (debug-draw-draw-bounds-fcn ,draw) ,lx ,ly ,ux ,uy ,color))))

;;; ------------------------------------------------------------ snprintf
;;; Exact decimal conversion of a single-float (promoted to double by C's
;;; varargs, which changes nothing): x = m 2^e with integers m, e, and
;;; x 10^k = m 5^k 2^(e+k). Rounding is to nearest, ties to even, as glibc.

(declaim (type simple-vector **debug-draw-powers-of-5**))
(sb-ext:defglobal **debug-draw-powers-of-5**
    (coerce (loop for i below 27 collect (expt 5 i)) 'simple-vector)
  "5^0 ... 5^26 (fixnums)")

(defun %dd-pow5 (k)
  (declare (type (integer 0 1000) k))
  (if (< k 27) (svref **debug-draw-powers-of-5** k) (expt 5 k)))

(defun %dd-scaled-round (m e k)
  "round-half-even(M 2^E 10^K) for an integer M >= 0."
  (declare (type (integer 0) m) (type fixnum e k))
  (let ((num m) (den 1) (s (+ e k)))
    (if (>= k 0)
        (setf num (* num (%dd-pow5 k)))
        (setf den (%dd-pow5 (- k))))
    (cond ((>= s 0) (setf num (ash num s)))
          ;; den >= 2^-s > 2 num: rounds to 0 (and saves a bignum)
          ((and (= den 1) (< (integer-length num) (- s))) (return-from %dd-scaled-round 0))
          (t (setf den (ash den (- s)))))
    (multiple-value-bind (q r) (floor num den)
      (let ((r2 (* 2 r)))
        (cond ((> r2 den) (1+ q))
              ((< r2 den) q)
              ((oddp q) (1+ q))
              (t q))))))

(defun %dd-push-char (text char)
  (declare (type %debug-draw-text text))
  (vector-push char text)
  nil)

(defun %dd-push-string (text string)
  (declare (type %debug-draw-text text) (type simple-string string))
  (loop for char across string do (vector-push char text))
  nil)

(defun %dd-push-integer (text n &optional (min-digits 1))
  "The decimal digits of the integer N >= 0, at least MIN-DIGITS (zero padded)."
  (declare (type %debug-draw-text text) (type (integer 0) n) (type fixnum min-digits))
  (let ((start (fill-pointer text)) (count 0))
    (declare (type fixnum count))
    (loop do (multiple-value-bind (q r) (floor n 10)
               (vector-push (code-char (+ 48 r)) text)
               (setf n q)
               (incf count))
          until (and (zerop n) (>= count min-digits)))
    ;; reverse the digits in place
    (let ((i start) (j (1- (fill-pointer text))))
      (declare (type fixnum i j))
      (loop while (< i j)
            do (rotatef (char text i) (char text j))
               (incf i) (decf j))))
  nil)

(defun %dd-push-sign-and-special (text x)
  "The '-' of a negative X (also -0.0 and negative NaN); then, for an infinite
or NaN X, \"inf\" or \"nan\" and true."
  (declare (type %debug-draw-text text) (type single-float x))
  (when (logbitp 31 (ldb (byte 32 0) (sb-kernel:single-float-bits x)))
    (%dd-push-char text #\-))
  (cond ((sb-ext:float-nan-p x) (%dd-push-string text "nan") t)
        ((sb-ext:float-infinity-p x) (%dd-push-string text "inf") t)
        (t nil)))

(defun %dd-push-fixed (text x precision)
  "printf(\"%.<PRECISION>f\", (double)X)"
  (declare (type %debug-draw-text text) (type single-float x) (type (integer 0 9) precision))
  (unless (%dd-push-sign-and-special text x)
    (multiple-value-bind (m e) (integer-decode-float (abs x))
      (let ((r (%dd-scaled-round m e precision)))
        (%dd-push-integer text r (1+ precision))
        (when (> precision 0)
          ;; insert the point before the last PRECISION digits
          (vector-push #\. text)
          (let ((end (1- (fill-pointer text))))
            (loop for i from end above (- end precision)
                  do (setf (char text i) (char text (1- i))))
            (setf (char text (- end precision)) #\.)))))))

(defun %dd-push-g (text x)
  "printf(\"%g\", (double)X): 6 significant digits, %f or %e style, trailing
zeros removed."
  (declare (type %debug-draw-text text) (type single-float x))
  (unless (%dd-push-sign-and-special text x)
    (when (zerop x)
      (%dd-push-char text #\0)
      (return-from %dd-push-g nil))
    (multiple-value-bind (m e) (integer-decode-float (abs x))
      (let* ((binary-exponent (+ e (integer-length m) -1))
             ;; an estimate of floor(log10 |x|), corrected below
             (exponent (floor (* binary-exponent 78913) 262144))
             (digits 0))
        (declare (type fixnum exponent))
        ;; DIGITS: the 6 significant digits, rounded, of |x| = DIGITS 10^(EXPONENT-5)
        (loop (setf digits (%dd-scaled-round m e (- 5 exponent)))
              (cond ((>= digits 1000000) (incf exponent))
                    ((< digits 100000) (decf exponent))
                    (t (return))))
        (let ((digit-chars (fill-pointer text)))
          ;; the 6 digits, then strip trailing zeros
          (%dd-push-integer text digits)
          (let ((last (1- (fill-pointer text))))
            (loop while (char= (char text last) #\0) do (decf last))
            (let ((significant (- last digit-chars -1))) ; 1..6
              (setf (fill-pointer text) digit-chars)
              (progn
                (cond
                  ((and (<= -4 exponent) (< exponent 6))
                   ;; %f style with precision 5 - exponent
                   (if (>= exponent 0)
                       (let ((integer-digits (1+ exponent)))
                         ;; digits are already in place: keep the integer part
                         ;; and the significant fractional digits
                         (setf (fill-pointer text) (+ digit-chars (max integer-digits significant)))
                         (when (> significant integer-digits)
                           ;; shift the fraction right by one and insert the point
                           (vector-push #\. text)
                           (loop for i from (1- (fill-pointer text)) above (+ digit-chars integer-digits)
                                 do (setf (char text i) (char text (1- i))))
                           (setf (char text (+ digit-chars integer-digits)) #\.)))
                       ;; 0.000ddd: move the SIGNIFICANT digits right by 1 - exponent
                       (let ((shift (- 1 exponent)))
                         (setf (fill-pointer text) (+ digit-chars significant shift))
                         (loop for i from (1- significant) downto 0
                               do (setf (char text (+ digit-chars shift i)) (char text (+ digit-chars i))))
                         (setf (char text digit-chars) #\0
                               (char text (+ digit-chars 1)) #\.)
                         (loop for i from 2 below shift
                               do (setf (char text (+ digit-chars i)) #\0)))))
                  (t
                   ;; %e style: d.ddddde+XX
                   (setf (fill-pointer text) (+ digit-chars significant))
                   (when (> significant 1)
                     (vector-push #\. text)
                     (loop for i from (1- (fill-pointer text)) above (+ digit-chars 1)
                           do (setf (char text i) (char text (1- i))))
                     (setf (char text (+ digit-chars 1)) #\.))
                   (vector-push #\e text)
                   (vector-push (if (minusp exponent) #\- #\+) text)
                   (%dd-push-integer text (abs exponent) 2)))))))))))

(defmacro %dd-format ((draw text size) &body body)
  "snprintf into a SIZE byte buffer: BODY pushes onto TEXT (DRAW's text
buffer, emptied first); the result is TEXT cut to SIZE - 1 characters."
  `(let ((,text (debug-draw-scratch-text ,draw)))
     (setf (fill-pointer ,text) 0)
     ,@body
     (when (> (fill-pointer ,text) ,(1- size))
       (setf (fill-pointer ,text) ,(1- size)))
     ,text))

;;; ------------------------------------------------------------ joints

;; MAYBE-INLINE: DRAW-JOINT inlines them, since a full call boxes the four
;; doubles of the two transforms.
(declaim (sb-ext:maybe-inline %draw-distance-joint %draw-motion-lock-joint %draw-prismatic-joint
                              %draw-revolute-joint %draw-weld-joint %draw-wheel-joint))

(defvfun draw-distance-joint (draw base (transform-a xf) (transform-b xf))
  "b2DrawDistanceJoint (distance_joint.c): TRANSFORM-A/B are the world
transforms of the two bodies."
  (declare (type debug-draw draw) (type joint-sim base))
  (declare (type double-float transform-a.px transform-a.py transform-b.px transform-b.py)
           (type single-float transform-a.c transform-a.s transform-b.c transform-b.s))
  (b2-assert (eq (joint-sim-type base) :distance))
  (with-arithmetic (:f32)
    (let ((joint (joint-sim-distance-joint base)))
      (vlet* (((pa v2) (wxf-point transform-a (xf-p (joint-sim-local-frame-a base))))
              ((pb v2) (wxf-point transform-b (xf-p (joint-sim-local-frame-b base))))
              ((axis v2) (v2-normalize (pos-sub pb pa))))
        (when (and (< (distance-joint-min-length joint) (distance-joint-max-length joint))
                   (distance-joint-enable-limit joint))
          (vlet* (((p-min v2) (pos-offset pa (v2-scale (distance-joint-min-length joint) axis)))
                  ((p-max v2) (pos-offset pa (v2-scale (distance-joint-max-length joint) axis)))
                  ((offset v2) (v2-scale (* 0.05f0 (the single-float (length-units-per-meter)))
                                         (v2-right-perp axis))))
            (when (> (distance-joint-min-length joint) (linear-slop))
              (%dd-line draw (pos-offset p-min (v2-neg offset)) (pos-offset p-min offset)
                        +color-light-green+))
            (when (< (distance-joint-max-length joint) (huge))
              (%dd-line draw (pos-offset p-max (v2-neg offset)) (pos-offset p-max offset) +color-red+))
            (when (and (> (distance-joint-min-length joint) (linear-slop))
                       (< (distance-joint-max-length joint) (huge)))
              (%dd-line draw p-min p-max +color-gray+))))
        (%dd-line draw pa pb +color-white+)
        (%dd-point draw pa 4.0f0 +color-white+)
        (%dd-point draw pb 4.0f0 +color-white+)
        (when (and (> (distance-joint-hertz joint) 0.0f0) (distance-joint-enable-spring joint))
          (%dd-point draw (pos-offset pa (v2-scale (distance-joint-length joint) axis)) 4.0f0
                     +color-blue+))))))

(defvfun draw-motion-lock-joint (draw base (transform-a xf) (transform-b xf) draw-scale)
  "b2DrawMotionLockJoint (motion_lock_joint.c)"
  (declare (type debug-draw draw) (type joint-sim base) (type single-float draw-scale))
  (declare (type double-float transform-a.px transform-a.py transform-b.px transform-b.py)
           (type single-float transform-a.c transform-a.s transform-b.c transform-b.s))
  (b2-assert (eq (joint-sim-type base) :motion-lock))
  (with-arithmetic (:f32)
    (let ((joint (joint-sim-motion-lock-joint base))
          (length (* 0.25f0 draw-scale)))
      (vlet* (((frame-a xf) (wxf-mul transform-a (joint-sim-local-frame-a base)))
              ((frame-b xf) (wxf-mul transform-b (joint-sim-local-frame-b base))))
        (dotimes (i 2)
          (unless (zerop (sbit (motion-lock-joint-lock-linear joint) i))
            (vlet* (((offset v2) (v2-scale length (if (= i 0)
                                                       (rot-x-axis (xf-q frame-a))
                                                       (rot-y-axis (xf-q frame-a))))))
              (%dd-line draw (pos-offset (xf-p frame-a) (v2-neg offset)) (pos-offset (xf-p frame-a) offset)
                        (if (= i 0) +color-red+ +color-green+)))))
        (%dd-line draw (xf-p frame-a) (xf-p frame-b) +color-dark-sea-green+)))))

(defvfun draw-prismatic-joint (draw base (transform-a xf) (transform-b xf) draw-scale)
  "b2DrawPrismaticJoint (prismatic_joint.c)"
  (declare (type debug-draw draw) (type joint-sim base) (type single-float draw-scale))
  (declare (type double-float transform-a.px transform-a.py transform-b.px transform-b.py)
           (type single-float transform-a.c transform-a.s transform-b.c transform-b.s))
  (b2-assert (eq (joint-sim-type base) :prismatic))
  (with-arithmetic (:f32)
    (let ((joint (joint-sim-prismatic-joint base)))
      (vlet* (((frame-a xf) (wxf-mul transform-a (joint-sim-local-frame-a base)))
              ((frame-b xf) (wxf-mul transform-b (joint-sim-local-frame-b base)))
              ((axis-a v2) (rot-rotate (xf-q frame-a) (v2 1.0f0 0.0f0))))
        (%dd-line draw (xf-p frame-a) (xf-p frame-b) +color-dim-gray+)
        (if (prismatic-joint-enable-limit joint)
            (let ((b (* 0.25f0 draw-scale)))
              (vlet* (((lower v2) (pos-offset (xf-p frame-a)
                                              (v2-scale (prismatic-joint-lower-translation joint) axis-a)))
                      ((upper v2) (pos-offset (xf-p frame-a)
                                              (v2-scale (prismatic-joint-upper-translation joint) axis-a)))
                      ((perp v2) (v2-left-perp axis-a)))
                (%dd-line draw lower upper +color-gray+)
                (%dd-line draw (pos-offset lower (v2-scale (- b) perp)) (pos-offset lower (v2-scale b perp))
                          +color-green+)
                (%dd-line draw (pos-offset upper (v2-scale (- b) perp)) (pos-offset upper (v2-scale b perp))
                          +color-red+)))
            (%dd-line draw (pos-offset (xf-p frame-a) (v2-neg axis-a)) (pos-offset (xf-p frame-a) axis-a)
                      +color-gray+))
        (when (prismatic-joint-enable-spring joint)
          (%dd-point draw (pos-offset (xf-p frame-a)
                                      (v2-scale (prismatic-joint-target-translation joint) axis-a))
                     8.0f0 +color-violet+))
        (%dd-point draw (xf-p frame-a) 5.0f0 +color-gray+)
        (%dd-point draw (xf-p frame-b) 5.0f0 +color-blue+)))))

(defvfun draw-revolute-joint (draw base (transform-a xf) (transform-b xf) draw-scale)
  "b2DrawRevoluteJoint (revolute_joint.c)"
  (declare (type debug-draw draw) (type joint-sim base) (type single-float draw-scale))
  (declare (type double-float transform-a.px transform-a.py transform-b.px transform-b.py)
           (type single-float transform-a.c transform-a.s transform-b.c transform-b.s))
  (b2-assert (eq (joint-sim-type base) :revolute))
  (with-arithmetic (:f32)
    (let* ((joint (joint-sim-revolute-joint base))
           (radius (* 0.25f0 draw-scale)))
      (vlet* (((frame-a xf) (wxf-mul transform-a (joint-sim-local-frame-a base)))
              ((frame-b xf) (wxf-mul transform-b (joint-sim-local-frame-b base)))
              ((rx v2) (v2 radius 0.0f0))
              ((r v2) (rot-rotate (xf-q frame-a) rx)))
        (%dd-circle draw (xf-p frame-b) radius +color-gray+)
        (%dd-line draw (xf-p frame-a) (pos-offset (xf-p frame-a) r) +color-gray+)
        (setf r (rot-rotate (xf-q frame-b) rx))
        (%dd-line draw (xf-p frame-b) (pos-offset (xf-p frame-b) r) +color-blue+)
        (when (debug-draw-draw-joint-extras draw)
          (let* ((joint-angle (rot-relative-angle (xf-q frame-a) (xf-q frame-b)))
                 (text (%dd-format (draw text 32)
                         (%dd-push-char text #\Space)
                         (%dd-push-fixed text (/ (* 180.0f0 joint-angle) +b2-pi+) 1)
                         (%dd-push-string text " deg"))))
            (%dd-string draw (pos-offset (xf-p frame-a) r) text +color-white+)))
        (when (revolute-joint-enable-limit joint)
          (vlet* (((rlo v2) (rot-rotate (rot-mul (xf-q frame-a) (make-rot (revolute-joint-lower-angle joint)))
                                        rx))
                  ((rhi v2) (rot-rotate (rot-mul (xf-q frame-a) (make-rot (revolute-joint-upper-angle joint)))
                                        rx)))
            (%dd-line draw (xf-p frame-b) (pos-offset (xf-p frame-b) rlo) +color-green+)
            (%dd-line draw (xf-p frame-b) (pos-offset (xf-p frame-b) rhi) +color-red+)))
        (when (revolute-joint-enable-spring joint)
          (vlet* (((v v2) (rot-rotate (rot-mul (xf-q frame-a) (make-rot (revolute-joint-target-angle joint)))
                                      rx)))
            (%dd-line draw (xf-p frame-b) (pos-offset (xf-p frame-b) v) +color-violet+)))
        (%dd-line draw (xf-p frame-a) (xf-p frame-b) +color-gold+)
        (when (debug-draw-draw-joint-extras draw)
          (%dd-line draw (xf-p transform-a) (xf-p frame-a) +color-gold+)
          (%dd-line draw (xf-p transform-b) (xf-p frame-b) +color-gold+))))))

(defvfun draw-weld-joint (draw base (transform-a xf) (transform-b xf) draw-scale)
  "b2DrawWeldJoint (weld_joint.c). The box is DRAW's scratch polygon."
  (declare (type debug-draw draw) (type joint-sim base) (type single-float draw-scale))
  (declare (type double-float transform-a.px transform-a.py transform-b.px transform-b.py)
           (type single-float transform-a.c transform-a.s transform-b.c transform-b.s))
  (b2-assert (eq (joint-sim-type base) :weld))
  (with-arithmetic (:f32)
    (vlet* (((frame-a xf) (wxf-mul transform-a (joint-sim-local-frame-a base)))
            ((frame-b xf) (wxf-mul transform-b (joint-sim-local-frame-b base))))
      (let ((box (make-box (* 0.25f0 draw-scale) (* 0.125f0 draw-scale) (debug-draw-scratch-box draw))))
        (%dd-polygon draw frame-a (polygon-vertices box) 4 +color-dark-orange+)
        (%dd-polygon draw frame-b (polygon-vertices box) 4 +color-dark-cyan+)))))

(defvfun draw-wheel-joint (draw base (transform-a xf) (transform-b xf) draw-scale)
  "b2DrawWheelJoint (wheel_joint.c)"
  (declare (type debug-draw draw) (type joint-sim base) (type single-float draw-scale))
  (declare (type double-float transform-a.px transform-a.py transform-b.px transform-b.py)
           (type single-float transform-a.c transform-a.s transform-b.c transform-b.s))
  (b2-assert (eq (joint-sim-type base) :wheel))
  (with-arithmetic (:f32)
    (let ((joint (joint-sim-wheel-joint base))
          (c1 +color-gray+) (c2 +color-green+) (c3 +color-red+) (c4 +color-dim-gray+) (c5 +color-blue+))
      (vlet* (((frame-a xf) (wxf-mul transform-a (joint-sim-local-frame-a base)))
              ((frame-b xf) (wxf-mul transform-b (joint-sim-local-frame-b base)))
              ((axis-a v2) (rot-rotate (xf-q frame-a) (v2 1.0f0 0.0f0))))
        (%dd-line draw (xf-p frame-a) (xf-p frame-b) c5)
        (if (wheel-joint-enable-limit joint)
            (vlet* (((lower v2) (pos-offset (xf-p frame-a)
                                            (v2-scale (wheel-joint-lower-translation joint) axis-a)))
                    ((upper v2) (pos-offset (xf-p frame-a)
                                            (v2-scale (wheel-joint-upper-translation joint) axis-a)))
                    ((perp v2) (v2-left-perp axis-a)))
              (%dd-line draw lower upper c1)
              (%dd-line draw (pos-offset lower (v2-scale (* -0.1f0 draw-scale) perp))
                        (pos-offset lower (v2-scale (* 0.1f0 draw-scale) perp)) c2)
              (%dd-line draw (pos-offset upper (v2-scale (* -0.1f0 draw-scale) perp))
                        (pos-offset upper (v2-scale (* 0.1f0 draw-scale) perp)) c3))
            (%dd-line draw (pos-offset (xf-p frame-a) (v2-neg axis-a)) (pos-offset (xf-p frame-a) axis-a) c1))
        (%dd-point draw (xf-p frame-a) 5.0f0 c1)
        (%dd-point draw (xf-p frame-b) 5.0f0 c4)))))

(defun draw-joint (draw world joint)
  "b2DrawJoint (joint.c): draw JOINT unless one of its bodies is disabled."
  (declare (type debug-draw draw) (type world world) (type joint joint)
           (inline %draw-distance-joint %draw-motion-lock-joint %draw-prismatic-joint
                   %draw-revolute-joint %draw-weld-joint %draw-wheel-joint))
  (let ((body-a (body-array-ref (world-bodies world) (joint-edge-body-id joint 0)))
        (body-b (body-array-ref (world-bodies world) (joint-edge-body-id joint 1))))
    (when (or (= (body-set-index body-a) +disabled-set+) (= (body-set-index body-b) +disabled-set+))
      (return-from draw-joint nil))
    (with-arithmetic (:f32)
      (let ((joint-sim (get-joint-sim world joint)))
        (vlet* (((xf-a xf) (get-body-transform-quick world body-a))
                ((xf-b xf) (get-body-transform-quick world body-b))
                ((pa v2) (wxf-point xf-a (xf-p (joint-sim-local-frame-a joint-sim))))
                ((pb v2) (wxf-point xf-b (xf-p (joint-sim-local-frame-b joint-sim))))
                (scale (max-float 0.0001f0 (* (debug-draw-joint-scale draw) (joint-draw-scale joint)))))
          (ecase (joint-type joint)
            (:distance (draw-distance-joint draw joint-sim xf-a xf-b))
            (:filter
             (%dd-point draw pa 8.0f0 +color-light-sky-blue+)
             (%dd-point draw pb 8.0f0 +color-light-sky-blue+)
             (when (debug-draw-draw-joint-extras draw)
               (%dd-line draw pa pb +color-gold+)))
            (:motor
             (%dd-point draw pa 8.0f0 +color-yellow-green+)
             (%dd-point draw pb 8.0f0 +color-plum+)
             (when (debug-draw-draw-joint-extras draw)
               (%dd-line draw pa pb +color-light-gray+)))
            (:mover (%dd-point draw pb 8.0f0 +color-plum+))
            (:pogo (%dd-line draw pa pb +color-light-gray+))
            (:prismatic (draw-prismatic-joint draw joint-sim xf-a xf-b scale))
            (:revolute (draw-revolute-joint draw joint-sim xf-a xf-b scale))
            (:weld (draw-weld-joint draw joint-sim xf-a xf-b scale))
            (:wheel (draw-wheel-joint draw joint-sim xf-a xf-b scale))
            (:motion-lock (draw-motion-lock-joint draw joint-sim xf-a xf-b scale)))
          (when (debug-draw-draw-graph-colors draw)
            (let ((color-index (joint-color-index joint)))
              (when (/= color-index +null-index+)
                (%dd-point draw (pos-lerp pa pb 0.5f0) 5.0f0 (get-graph-color color-index)))))
          (when (debug-draw-draw-joint-extras draw)
            (multiple-value-bind (fx fy) (%get-joint-constraint-force world joint)
              (declare (type single-float fx fy))
              (let ((torque (%get-joint-constraint-torque world joint)))
                (declare (type single-float torque))
                (vlet* (((p v2) (pos-lerp pa pb 0.5f0)))
                  (%dd-line draw p (pos-offset p (v2-scale 0.001f0 (v2 fx fy))) +color-azure+)
                  (let ((text (%dd-format (draw text 64)
                                (%dd-push-string text "f = [")
                                (%dd-push-g text fx)
                                (%dd-push-string text ", ")
                                (%dd-push-g text fy)
                                (%dd-push-string text "], t = ")
                                (%dd-push-g text torque))))
                    (%dd-string draw p text +color-azure+))))))))))
  nil)

;;; ------------------------------------------------------------ b2World_Draw

(defun %debug-draw-shape (draw shape body-sim color draw-chain-normals)
  "b2DrawShape (static in physics_world.c), with the transform of BODY-SIM."
  (declare (type debug-draw draw) (type shape shape) (type body-sim body-sim) (type hex-color color))
  (with-arithmetic (:f32)
    (vlet* (((transform xf) (body-sim-transform body-sim)))
      (case (shape-type shape)
        (#.+capsule-shape+
         (let ((capsule (shape-capsule shape)))
           (%dd-capsule draw (wxf-point transform (capsule-center1 capsule))
                        (wxf-point transform (capsule-center2 capsule))
                        (capsule-radius capsule) color)))
        (#.+circle-shape+
         (let ((circle (shape-circle shape)))
           (%dd-solid-circle draw transform (circle-center circle) (circle-radius circle) color)))
        (#.+polygon-shape+
         (let ((poly (shape-polygon shape)))
           (%dd-solid-polygon draw transform (polygon-vertices poly) (polygon-count poly)
                              (polygon-radius poly) color)))
        (#.+segment-shape+
         (let ((segment (shape-segment shape)))
           (%dd-line draw (wxf-point transform (segment-point1 segment))
                     (wxf-point transform (segment-point2 segment)) color)))
        (#.+chain-segment-shape+
         (let ((segment (shape-chain-segment shape)))
           (vlet* (((p1 v2) (wxf-point transform (chain-segment-point1 segment)))
                   ((p2 v2) (wxf-point transform (chain-segment-point2 segment))))
             (%dd-line draw p1 p2 color)
             (%dd-point draw p2 4.0f0 color)
             (when draw-chain-normals
               (vlet* (((c v2) (pos-lerp p1 p2 0.5f0))
                       ((n v2) (v2-right-perp (v2-normalize (pos-sub p2 p1))))
                       (l (* 0.2f0 (the single-float (length-units-per-meter)))))
                 (%dd-line draw c (pos-offset c (v2-scale l n)) +color-pale-green+)))))))))
  nil)

(defun %debug-draw-shape-color (shape body body-sim)
  "The color DrawQueryCallback picks for SHAPE."
  (declare (type shape shape) (type body body) (type body-sim body-sim))
  (let ((custom (surface-material-custom-color (shape-material shape))))
    (cond ((/= custom 0) custom)
          ;; Bad body
          ((and (= (body-type body) +dynamic-body+) (= (body-mass body) 0.0f0)) +color-red+)
          ((= (body-set-index body) +disabled-set+) +color-slate-gray+)
          ((/= (shape-sensor-index shape) +null-index+) +color-wheat+)
          ((logtest (body-sim-flags body-sim) +had-time-of-impact+) +color-lime+)
          ((and (logtest (body-sim-flags body-sim) +is-bullet+) (= (body-set-index body) +awake-set+))
           +color-turquoise+)
          ((logtest (body-flags body) +is-speed-capped+) +color-yellow+)
          ((logtest (body-sim-flags body-sim) +is-fast+) +color-salmon+)
          ((= (body-type body) +static-body+) +color-pale-green+)
          ((= (body-type body) +kinematic-body+) +color-royal-blue+)
          ((= (body-set-index body) +awake-set+) +color-pink+)
          (t +color-gray+))))

(defun %debug-draw-contacts (draw world body)
  "The drawContacts part of b2World_Draw for BODY (dynamic)."
  (declare (type debug-draw draw) (type world world) (type body body))
  (let ((k-axis-scale 0.3f0)
        (speculative-color +color-gainsboro+)
        (add-color +color-green+)
        (persist-color +color-blue+)
        (normal-color +color-dim-gray+)
        (impulse-color +color-magenta+)
        (friction-color +color-yellow+)
        (linear-slop (linear-slop))
        (contact-set (debug-draw-contact-set draw))
        (contact-key (body-head-contact-key body)))
    (declare (type i32 contact-key))
    (with-arithmetic (:f32)
      (loop while (/= contact-key +null-index+)
            do (let* ((contact-id (ash contact-key -1))
                      (edge-index (logand contact-key 1))
                      (contact (contact-array-ref (world-contacts world) contact-id)))
                 (setf contact-key (contact-edge-next-key contact edge-index))
                 ;; avoid double draw
                 (unless (get-bit contact-set contact-id)
                   (let* ((contact-sim (get-contact-sim world contact))
                          (body-sim-a (get-body-sim world (body-array-ref (world-bodies world)
                                                                          (contact-edge-body-id contact 0))))
                          (body-sim-b (get-body-sim world (body-array-ref (world-bodies world)
                                                                          (contact-edge-body-id contact 1))))
                          (manifold (contact-sim-manifold contact-sim))
                          (point-count (manifold-point-count manifold)))
                     (vlet* (((normal v2) (manifold-normal manifold)))
                       (dotimes (j point-count)
                         (let ((mp (if (= j 0) (manifold-point1 manifold) (manifold-point2 manifold))))
                           (vlet* (((p v2) (if (debug-draw-draw-anchor-a draw)
                                               (pos-offset (body-sim-center body-sim-a)
                                                           (manifold-point-anchor-a mp))
                                               (pos-offset (body-sim-center body-sim-b)
                                                           (manifold-point-anchor-b mp)))))
                             (cond ((and (debug-draw-draw-graph-colors draw)
                                         (/= (contact-color-index contact) +null-index+))
                                    ;; graph color
                                    (let ((point-size (if (= (contact-color-index contact) +overflow-index+)
                                                          7.5f0
                                                          5.0f0)))
                                      (%dd-point draw p point-size
                                                 (get-graph-color (contact-color-index contact)))))
                                   ((> (manifold-point-separation mp) linear-slop)
                                    ;; Speculative
                                    (%dd-point draw p 5.0f0 speculative-color))
                                   ((not (manifold-point-persisted mp))
                                    ;; Add
                                    (%dd-point draw p 10.0f0 add-color))
                                   (t
                                    ;; Persist
                                    (%dd-point draw p 5.0f0 persist-color)))
                             (cond ((debug-draw-draw-contact-normals draw)
                                    (%dd-line draw p (pos-offset p (v2-scale k-axis-scale normal)) normal-color)
                                    (%dd-string draw p (%dd-format (draw text 32)
                                                         (%dd-push-char text #\Space)
                                                         (%dd-push-fixed text (manifold-point-separation mp) 2))
                                                +color-white+))
                                   ((debug-draw-draw-contact-forces draw)
                                    ;; multiply by one-half due to relax iteration
                                    (let ((force (* (* 0.5f0 (manifold-point-total-normal-impulse mp))
                                                    (world-inv-dt world))))
                                      (%dd-line draw p (pos-offset p (v2-scale (* (debug-draw-force-scale draw) force)
                                                                               normal))
                                                impulse-color)
                                      (%dd-string draw p (%dd-format (draw text 32) (%dd-push-fixed text force 1))
                                                  +color-white+))))
                             (when (debug-draw-draw-contact-features draw)
                               (%dd-string draw p (%dd-format (draw text 32)
                                                    (%dd-push-integer text (manifold-point-id mp)))
                                           +color-orange+))
                             (when (debug-draw-draw-friction-forces draw)
                               (let ((force (* (* 0.5f0 (manifold-point-tangent-impulse mp)) (world-inv-h world))))
                                 (%dd-line draw p (pos-offset p (v2-scale (* (debug-draw-force-scale draw) force)
                                                                          (v2-right-perp normal)))
                                           friction-color)
                                 (%dd-string draw p (%dd-format (draw text 32) (%dd-push-fixed text force 1))
                                             +color-white+)))))))
                     (set-bit contact-set contact-id)))))))
  nil)

(defun %debug-draw-island (draw world body)
  "The drawIslands part of b2World_Draw for BODY."
  (declare (type debug-draw draw) (type world world) (type body body))
  (let ((island-id (body-island-id body))
        (island-set (debug-draw-island-set draw)))
    (when (and (/= island-id +null-index+) (not (get-bit island-set island-id)))
      (let ((island (island-array-ref (world-islands world) island-id)))
        ;; box2d `continue`s here, which in its loop also skips clearing the
        ;; body's bit (an endless loop); a live body's island always has a set.
        (when (= (island-set-index island) +null-index+)
          (return-from %debug-draw-island nil))
        (let ((shape-count 0)
              (fat-aabbs (aabb-array-data (world-fat-aabbs world)))
              (bodies (island-bodies island)))
          (declare (type fixnum shape-count))
          (with-arithmetic (:f32)
            (vlet* (((bounds aabb) (aabb +flt-max+ +flt-max+ (- +flt-max+) (- +flt-max+))))
              (dotimes (body-index (int-array-count bodies))
                (let* ((island-body (body-array-ref (world-bodies world) (int-array-ref bodies body-index)))
                       (shape-id (body-head-shape-id island-body)))
                  (declare (type i32 shape-id))
                  (loop while (/= shape-id +null-index+)
                        do (let ((shape (shape-array-ref (world-shapes world) shape-id)))
                             (setf bounds (aabb-union bounds (aabb-aref fat-aabbs shape-id)))
                             (incf shape-count)
                             (setf shape-id (shape-next-shape-id shape))))))
              (when (> shape-count 0)
                (%dd-bounds draw bounds +color-orange-red+)))))
        (set-bit island-set island-id))))
  nil)

(defun %debug-draw-body (draw world body)
  "The per-body part of b2World_Draw: name, mass, joints, contacts, island."
  (declare (type debug-draw draw) (type world world) (type body body))
  (with-arithmetic (:f32)
    (when (and (debug-draw-draw-body-names draw) (plusp (length (body-name body))))
      (let ((body-sim (get-body-sim world body)))
        (vlet* (((transform xf) (make-xf (body-sim-center body-sim) (body-sim-transform-q body-sim))))
          (%dd-string draw (wxf-point transform (v2 0.1f0 0.1f0)) (body-name body) +color-white-smoke+))))
    (when (and (debug-draw-draw-mass draw) (= (body-type body) +dynamic-body+))
      (let ((body-sim (get-body-sim world body)))
        (vlet* (((transform xf) (make-xf (body-sim-center body-sim) (body-sim-transform-q body-sim))))
          (%dd-line draw (body-sim-center0 body-sim) (body-sim-center body-sim) +color-white-smoke+)
          (%dd-transform draw transform)
          (%dd-string draw (wxf-point transform (v2 0.1f0 0.1f0))
                      (%dd-format (draw text 32)
                        (%dd-push-string text "  ")
                        (%dd-push-fixed text (body-mass body) 2))
                      +color-white+)))))
  (when (debug-draw-draw-joints draw)
    (let ((joint-set (debug-draw-joint-set draw))
          (joint-key (body-head-joint-key body)))
      (declare (type i32 joint-key))
      (loop while (/= joint-key +null-index+)
            do (let* ((joint-id (ash joint-key -1))
                      (edge-index (logand joint-key 1))
                      (joint (joint-array-ref (world-joints world) joint-id)))
                 ;; avoid double draw
                 (unless (get-bit joint-set joint-id)
                   (draw-joint draw world joint)
                   (set-bit joint-set joint-id))
                 (setf joint-key (joint-edge-next-key joint edge-index))))))
  (when (and (debug-draw-draw-contacts draw) (= (body-type body) +dynamic-body+))
    (%debug-draw-contacts draw world body))
  (when (debug-draw-draw-islands draw)
    (%debug-draw-island draw world body))
  nil)

;; todo (box2d) this has varying order for moving shapes, causing flicker when
;; overlapping shapes are moving
(defun world-draw (world-id draw)
  "b2World_Draw: call DRAW's callbacks for the shapes whose fat AABB overlaps
its drawing bounds and, per the DEBUG-DRAW flags, for their bodies' joints,
contacts, masses, names and islands. Shapes are visited per tree (static,
kinematic, dynamic) in tree order, then bodies in id order. Does nothing on a
locked world. Allocates nothing once DRAW has seen a world of this size."
  (declare (type world-id world-id) (type debug-draw draw))
  (let ((world (get-world-from-id world-id)))
    (b2-assert (not (world-locked world)))
    (when (world-locked world)
      (return-from world-draw nil))
    (b2-assert (aabb-valid-p (debug-draw-drawing-bounds draw)))
    (let ((body-set (debug-draw-body-set draw)))
      (set-bit-count-and-clear body-set (get-id-capacity (world-body-id-pool world)))
      (set-bit-count-and-clear (debug-draw-joint-set draw) (get-id-capacity (world-joint-id-pool world)))
      (set-bit-count-and-clear (debug-draw-contact-set draw) (get-id-capacity (world-contact-id-pool world)))
      (set-bit-count-and-clear (debug-draw-island-set draw) (get-id-capacity (world-island-id-pool world)))
      (flet ((draw-query-callback (proxy-id user-data)
               ;; DrawQueryCallback
               (declare (ignore proxy-id) (type u64 user-data))
               (let* ((shape-id (ldb (byte 32 0) user-data))
                      (shape (shape-array-ref (world-shapes world) shape-id))
                      (body (body-array-ref (world-bodies world) (shape-body-id shape)))
                      (body-sim (get-body-sim world body)))
                 (b2-assert (= (shape-id shape) shape-id))
                 (set-bit body-set (shape-body-id shape))
                 (when (debug-draw-draw-shapes draw)
                   (%debug-draw-shape draw shape body-sim (%debug-draw-shape-color shape body body-sim)
                                      (debug-draw-draw-chain-normals draw)))
                 (when (debug-draw-draw-bounds draw)
                   (%dd-bounds draw (aabb-aref (aabb-array-data (world-fat-aabbs world)) shape-id)
                               +color-gold+))
                 t)))
        (declare (dynamic-extent #'draw-query-callback))
        (dotimes (i +body-type-count+)
          (dynamic-tree-overlap-aabb-all (broad-phase-tree (world-broad-phase world) i)
                                         (debug-draw-drawing-bounds draw) #'draw-query-callback)))
      (let ((word-count (bit-set-block-count body-set))
            (bits (bit-set-bits body-set)))
        (dotimes (k word-count)
          (let ((word (aref bits k)))
            (declare (type u64 word))
            (loop until (zerop word)
                  do (let* ((ctz (1- (integer-length (logxor word (1- word)))))
                            (body-id (+ (* 64 k) ctz)))
                       (%debug-draw-body draw world (body-array-ref (world-bodies world) body-id))
                       ;; Clear the smallest set bit
                       (setf word (logand word (1- word))))))))))
  nil)
