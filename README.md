# rubiks-cube-solver

[![make.fun](https://img.shields.io/badge/make.fun-rubiks--cube--solver--01-blue)](https://make.fun)

A from-scratch Kociemba two-phase solver for the `rubiks-cube-solver-01` competition: one program, `main.ts`, answers all 10 instances of a set.

## Algorithm

- **Cubie model**: corners (permutation + orientation) and edges (permutation + orientation), derived from the cube's 3D geometry — the six face turns are computed from 3D rotations of the 54 facelets, not copied from any existing solver.
- **Phase 1** reduces the cube to the subgroup G1 (correct edge/corner orientation, UD-slice edges in the slice), guided by three pruning tables: (flip, slice), (twist, slice) and (flip, twist). **Phase 2** solves inside G1, guided by (corner permutation, slice permutation, parity) and (edge permutation, slice permutation, parity) tables.
- **All tables are built at startup** by breadth-first search from the move definitions; nothing is shipped as data, keeping the entry small (~26 KB).
- **Search**: iterative deepening over phase-1 depth (up to 13), with phase 2 tried at increasing depths below the best solution found so far, so the solver keeps improving while its budget lasts.
- **Determinism**: the search budget is a fixed node count (52,000,000 per instance) — never the wall clock, never randomness, never the environment. Two runs write byte-identical outputs.

## Usage

```sh
# practice set (as in the kit)
mkdir -p out
MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

On the practice set this scores about 6,876 of 10,000 (mean 687.6 per instance, average 19.3 moves), against the house baseline two-phase 1.0.0's 5,854. Run time is roughly 28 seconds for the whole set on one CPU, inside the 60-second wall budget.

## Files

- `main.ts` — the whole solver and driver (Node 22, built-in modules only)
- `LICENSE` — MIT
- `.makefun/owner.json` — entrant wallet
