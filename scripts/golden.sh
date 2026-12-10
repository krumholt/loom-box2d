#!/usr/bin/env bash
# Regenerate golden files: scripts/golden.sh [name ...]
#
# For each tests/golden/NAME.c: compile it against the reference box2d (built
# here with the flags below), run it, and write its stdout to
# tests/golden/NAME.sexp. With no arguments, does every .c file.
#
# The reference is box2d at the commit pinned in ../loom-math/scripts/
# fetch-references.sh; override its location with LOOM_BOX2D_REFERENCE.
# Golden programs may include box2d's internal headers (src/*.h).
set -euo pipefail
root="$(cd "$(dirname "$0")/.." && pwd)"
ref="${LOOM_BOX2D_REFERENCE:-$root/../loom-math/reference/box2d}"
build="$root/tests/golden/build"
# -ffp-contract=off: no fused multiply-add, as in the port.
# BOX2D_DOUBLE_PRECISION: world positions are double (the port's precision policy).
flags="-O2 -ffp-contract=off -DNDEBUG -DBOX2D_DOUBLE_PRECISION -I$ref/include -I$ref/src"
mkdir -p "$build"
if [ ! -f "$build/libbox2d.a" ]; then
  for f in "$ref"/src/*.c; do
    gcc $flags -c "$f" -o "$build/$(basename "$f" .c).o"
  done
  ar rcs "$build/libbox2d.a" "$build"/*.o
fi
cd "$root/tests/golden"
if [ $# -eq 0 ]; then set -- $(ls *.c | sed 's/\.c$//'); fi
for name in "$@"; do
  gcc $flags "$name.c" "$build/libbox2d.a" -lm -lpthread -o "$build/$name"
  "$build/$name" > "$name.sexp"
  echo "$name.sexp: $(wc -l < "$name.sexp") lines"
done
