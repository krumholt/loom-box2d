// Golden data for src/island.lisp: the hand-built world of solver-set.c
// without sleeping, waking or merging sets (link, unlink, split only), so
// it needs nothing outside solver-set, constraint-graph and island.
#define NO_SLEEP 1
#include "solver-set.c"
