# loom-box2d

A Common Lisp (SBCL) port of [box2d](https://github.com/erincatto/box2d) v3,
built on [loom-math](../loom-math).

Status: in progress. [PORTING.md](PORTING.md) has the conventions, the stage
plan and what is done.

    sbcl --non-interactive --load tests/run.lisp

expects `loom-math` checked out next to this directory.

box2d is (c) Erin Catto, MIT license; so is this port. See [LICENSE](LICENSE).
