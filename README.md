# Rubik's Cube Solver

[![make.fun competition](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/charry99/rubiks-cube-solver/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/charry99/rubiks-cube-solver/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129)

A fast 3x3x3 Rubik's Cube solver for the make.fun competition
[rubiks-cube-solver-01-run-20261129](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129).
One Node program (`main.ts`, no dependencies) reads ten scrambled cubes and
writes a short solving move sequence for each, in the half-turn metric.

## How it works

Kociemba's two-phase algorithm, built from the cube's geometry:

- The six face turns are derived from 3D sticker coordinates (position and
  normal of every facelet), then read back as cubie permutations.
- Phase coordinates (corner twist, edge flip, slice edges, corner and edge
  permutations) get move tables; breadth-first pruning tables over
  coordinate pairs (slice+twist, slice+flip, twist+flip for phase 1;
  corner+slice+parity, edge+slice+parity for phase 2) guide the search.
- The search deepens phase 1 past the subgroup distance, because a longer
  phase 1 can land on a subgroup state with a much shorter phase 2, and
  keeps the shortest solution found within a fixed node budget.
- Each cube is attacked from six views: itself, its inverse, and conjugates
  that put the RL and FB axes in the UD role (each with its inverse). The
  shortest mapped-back solution wins, after a commutation-based cleanup.

The search budgets nodes, never the clock, so repeated runs write identical
bytes. Everything is computed at startup; the repository ships one file.

## Run it

```
mkdir -p out
MAKEFUN_INPUT_DIR=<dir with i001..i010/cube.txt> MAKEFUN_OUTPUT_DIR=out node main.ts
```

Each `solution.txt` holds moves separated by spaces (`U`, `U2`, `U'`, ...).

## Licence

MIT. See [LICENSE](LICENSE).
