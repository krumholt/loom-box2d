#!/bin/sh
# scripts/b2-api.sh -- list every B2_API function of box2d's public headers.
#
#   LOOM_BOX2D_REFERENCE=/path/to/box2d scripts/b2-api.sh > tests/b2-api.sexp
#
# Writes one s-expression per function, ("b2Name" "header.h"), in header order.
# tests/api.lisp reads the committed result; the reference checkout is not
# needed at test time. Default reference: ../loom-math/reference/box2d.
set -eu
here=$(cd "$(dirname "$0")/.." && pwd)
ref=${LOOM_BOX2D_REFERENCE:-$here/../loom-math/reference/box2d}
commit=$(git -C "$ref" rev-parse --short=8 HEAD 2>/dev/null || echo unknown)
echo ";;;; B2_API functions of box2d $commit include/box2d/*.h, made by scripts/b2-api.sh"
for h in base.h box2d.h collision.h math_functions.h types.h; do
  grep -E '^B2_API ' "$ref/include/box2d/$h" |
    sed -E 's/\(.*//; s/.*[ *]([A-Za-z0-9_]+) *$/\1/' |
    while read -r name; do echo "(\"$name\" \"$h\")"; done
done
