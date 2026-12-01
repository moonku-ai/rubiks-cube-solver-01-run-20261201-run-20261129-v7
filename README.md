# Rubik's Cube Solver — v7

Entry for [Build the best Rubik's Cube solver, 29 November 2026](https://make.fun/competitions/rubiks-cube-solver-01-run-20261129) on make.fun ($175, top 50 paid).

A from-scratch Kociemba two-phase solver in TypeScript (Node 22, zero dependencies).
It solves each cube in two phases — phase-1 IDA* into the
`<U,D,R2,L2,F2,B2>` subgroup with pruning tables, then phase-2 IDA* inside the
subgroup — trying the cube and its inverse, plus whole-cube rotations
(rotations 2, 8 and 12, direct and inverse, via conjugation) for cubes stuck
above the target length, and keeps the shortest valid solution found within a
deterministic node-count budget (never the wall clock, so two runs are
byte-identical).

## Run

```sh
MAKEFUN_INPUT_DIR=<input-dir> MAKEFUN_OUTPUT_DIR=<output-dir> node main.ts
```

Reads `/input/<id>/cube.txt` for each instance and writes
`/output/<id>/solution.txt` (a move string in standard Singmaster notation),
as soon as each cube is solved.

## Local grade (practice set)

`grade-local --driver process`: **740.829 / 1,000**, 10/10 instances answered,
average 18.1 moves (16, 17, 16, 20, 17, 19, 20, 19, 20, 17), wall about
42 s of the 60 s budget (about 33 s CPU time).

## License

MIT
