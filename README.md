# Rubik's Cube Solver — two-phase search with a joint orientation bound

[![Bounty](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![Rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/Robekk/makefun-rubiks-cube-solver-20261206/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![Reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/Robekk/makefun-rubiks-cube-solver-20261206/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)

Entry for the make.fun bounty [Build the best Rubik's Cube solver, 6 December 2026](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206).

A from-scratch two-phase solver in a single `main.ts` (Node 22, no
dependencies):

- Cubie model with coordinate move tables (twist, flip, slice, corner
  permutation, phase-2 edge/slice permutations), all generated at startup.
- Phase 1 (into the G1 subgroup) is an IDA* search pruned by three pattern
  tables: twist x slice, flip x slice, and a joint twist x flip table that
  captures the correlation between the two orientation coordinates.
- Phase 2 (inside G1) is an IDA* search pruned by corner x slicePerm and
  edge x slicePerm tables, with move ordering by child distance and an
  exact transposition table that persists across the whole run.
- The solver shortens its first solution by cycling six views of the cube
  (three phase-1 axes via whole-cube rotations, each also inverted — NISS),
  always trying the view that produced the current best first.
- All search budgets count nodes, never wall time, so the output is
  byte-for-byte deterministic across runs.

On the kit practice set it solves all 10 cubes with an average of 19.3
moves (193 total; grade-local score 692,538 against the house two-phase
baseline).

## Run

The harness runs `main.ts`, which reads `/input/<id>/cube.txt` and writes
`/output/<id>/solution.txt` (the directories can be overridden with
`MAKEFUN_INPUT_DIR` / `MAKEFUN_OUTPUT_DIR`).

## License

MIT — see `LICENSE`.
