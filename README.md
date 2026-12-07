# Rubik's Cube Solver — make.fun entry

[![make.fun](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/fmx951066688-rgb/make-fun-rubiks-cube-solver/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/fmx951066688-rgb/make-fun-rubiks-cube-solver/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206)

A Rubik's Cube solver written from scratch for [make.fun's "Build the best Rubik's Cube solver" bounty](https://make.fun/bounty/rubiks-cube-solver-01-run-20261206) ($150, deadline 2026-12-08 08:00 CST). One program answers all 10 cubes of a set, as short as it can, in the half-turn metric.

## Results on the practice set

| instance | scramble | par | solution | points |
|----------|----------|-----|----------|--------|
| i001 | 18 | 16 | 20 | 712 |
| i002 | 16 | 14 | 20 | 592 |
| i003 | 17 | 15 | 20 | 650 |
| i004 | 16 | 14 | 21 | 556 |
| i005 | 18 | 16 | 19 | 767 |
| i006 | 16 | 14 | 20 | 592 |
| i007 | 18 | 16 | 21 | 664 |
| i008 | 17 | 15 | 18 | 756 |
| i009 | 17 | 15 | 19 | 699 |
| i010 | 17 | 15 | 20 | 650 |

**Total: 663,744** (house baseline two-phase 1.0.0: 585,405). All 10 instances answered, 5.3 s for the whole set — 9% of the 60 s wall budget. Two executions produce byte-identical output (verified by the kit grader: "L1 regrade reproduced byte for byte").

## How it works

`main.ts` (Node 22, standard library only, no network, no clock reads) implements Herbert Kociemba's two-phase algorithm from scratch:

- **Cubie model** — the 6 face turns as corner/edge permutations and orientation changes; the 54-letter facelet string is parsed into that model.
- **Coordinates** — phase 1: corner twist (3⁷), edge flip (2¹¹), UD-slice position (C(12,4)); phase 2: corner permutation (8!), UD-edge permutation (8!), slice permutation (4!). Every move table is derived from the face turns at startup.
- **Pruning tables** — exact distances to solved, built by breadth-first search at startup: twist+flip, slice+twist, slice+flip, corner+slice, edge+slice (about 1.3 s).
- **Search** — two passes over one phase-1 enumeration (phase 1 bounded by its own depth, at most 12 moves to the subgroup G1; at every G1 state, phase 2 is searched by iterative deepening for the shortest finish). Pass A stops at the first solution of at most 22 moves; pass B re-runs the enumeration with the total budget tightened to one less than the best length found, keeping the shortest solution the node budget allows. On the practice set pass B exhausts the phase-1 tree for every cube, so the solutions are the optimal two-phase solutions (phase-1 depth ≤ 12) for those cubes.
- **Determinism** — the search budget is counted in nodes, never in wall-clock time, so the output depends only on the input cubes. No randomness, no environment reads that affect the answers.

## Running it

```sh
node main.ts
# reads /input/<id>/cube.txt, writes /output/<id>/solution.txt
```

For local testing on the practice set (as the kit's starter does):

```sh
MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
MAKEFUN_DEBUG=1 MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts  # per-cube node counts on stderr
```

Grade it the way the server does (from the kit directory):

```sh
node cli/makefun.mjs grade-local --kit . --bot <this repository> --driver process
```

## Files

- `main.ts` — the whole solver (the only code file).
- `LICENSE` — MIT.
- `.makefun/owner.json` — the claim file naming the payout wallet.
