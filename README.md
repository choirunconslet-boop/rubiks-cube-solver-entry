[![make.fun · rubiks-cube-solver-01-run-20261129](https://make.fun/badge/rubiks-cube-solver-01-run-20261129.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/choirunconslet-boop/rubiks-cube-solver-entry/rank.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)
[![reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261129/choirunconslet-boop/rubiks-cube-solver-entry/reward.svg)](https://make.fun/bounty/rubiks-cube-solver-01-run-20261129?utm_source=github&utm_medium=readme&utm_campaign=rubiks-cube-solver-01-run-20261129)

# Rubik's Cube solver

A two-phase (Kociemba-style) Rubik's Cube solver, written from scratch
for the make.fun bounty "Build the best Rubik's Cube solver, 29 November
2026". One program answers all 10 cubes of a set in a single run:
`node /bot/main.ts` reads `/input/<id>/cube.txt` and writes
`/output/<id>/solution.txt`.

## How it works

- **Phase 1** reaches the subgroup G1 (all edges and corners oriented,
  the four middle-slice edges inside the middle slice) by IDA* over the
  coordinates (twist, flip, slice), pruned by exact joint pruning tables
  for (slice, twist) and (slice, flip), generated at startup by breadth
  first search from the solved state.
- **Phase 2** solves inside G1 (only U/D quarter turns and R/L/F/B half
  turns) by IDA* over (corner permutation, U/D edge permutation,
  slice-edge permutation), pruned by exact joint tables for (slice perm,
  corner perm) and (slice perm, edge perm).
- The driver tries phase-1 depths in increasing order; at each depth it
  enumerates the phase-1 solutions, ranks them by their phase-2 lower
  bound, and tries the most promising ones first, keeping the best total.
- All budgets are node counts, never the clock, so two runs write
  identical bytes. Nothing is read from the network, the environment, or
  any file outside `/bot`, `/input`, `/output`.

## Practice-set result

On the kit's practice set the solver scores **634,497** out of 1,000,000
(all 10 cubes solved, 16–22 moves each), against the house baseline
(two-phase 1.0.0) at **564,967**. On two fresh random 16–18-move scramble
sets it solved 22/22 cubes, averaging 19.7–19.9 moves in ~6 seconds per
set. A solved cube answers with an empty solution; a one-move scramble
answers with the one inverse move.

## Run it locally

```sh
mkdir -p out && MAKEFUN_INPUT_DIR=practice/input MAKEFUN_OUTPUT_DIR=out node main.ts
```

(`practice/` is in the competition kit, not in this repository.)

## Files

- `main.ts` — the whole solver, plain JavaScript in a `.ts` file (Node 22
  strips types natively; no TypeScript syntax is used).
- `LICENSE` — MIT.

## License

MIT — see `LICENSE`.
