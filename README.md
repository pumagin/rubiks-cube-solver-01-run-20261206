# Rubik's Cube Solver

[![Rubik's Cube Solver](https://make.fun/badge/rubiks-cube-solver-01-run-20261206.svg)](https://make.fun/competitions/rubiks-cube-solver-01-run-20261206)
[![Rank](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/pumagin/rubiks-cube-solver-01-run-20261206/rank.svg)](https://make.fun/competitions/rubiks-cube-solver-01-run-20261206)
[![Reward](https://make.fun/badge/rubiks-cube-solver-01-run-20261206/pumagin/rubiks-cube-solver-01-run-20261206/reward.svg)](https://make.fun/competitions/rubiks-cube-solver-01-run-20261206)

A solver for the [Rubik's Cube Solver](https://make.fun/competitions/rubiks-cube-solver-01-run-20261206)
competition (`rubiks-cube-solver-01-run-20261206`, $150, free entry). It solves a set of
ten randomly scrambled cubes (16–18 moves each) in a single run, writing one
`solution.txt` per cube.

## How it works

`main.ts` is a single self-contained Node 22 program — no dependencies, no
installed packages, no shipped lookup tables. Everything is derived at run time:

- **Cubie model** — the six quarter turns as corner/edge permutation and
  orientation tables; the 18 half-turn-metric moves are built by composing them.
- **Coordinates and exact distance tables** — edge flip (2048), corner twist
  (2187), slice-edge positions (495), URF-to-DLF corners (20160), UR-to-DF edges
  (20160) and the slice permutation (24), with distances computed by
  breadth-first search from the solved state. The joint flip+slice and
  twist+slice tables guide phase 1; the corner/edge parity tables guide phase 2.
- **Kociemba two-phase search** — phase 1 reaches the subgroup
  `<U, D, R2, F2, L2, B2>` (flip, twist and slice all solved), phase 2 finishes
  inside it. The search is iterative-deepening with the exact tables as the
  heuristic, so it finds short solutions quickly.
- **Three orientations** — each cube is also solved after two whole-cube
  rotations, because which pair of faces is the phase-1 axis changes how deep
  phase 1 has to go and therefore how short a solution the search reaches.
  Solutions found in a rotated orientation are mapped back to the original
  cube. A first-solution pass (at most 22 moves) answers every cube as a safety
  net; the improvement pass then looks for solutions of at most 20 moves.
- **Deterministic** — all budgets are node counts, never the clock, so two runs
  write identical bytes. The whole practice set runs in about 23 s, well inside
  the 60 s wall-clock budget.

## Practice-set results

| Cube | Scramble | Par | Solution | Points |
|------|----------|-----|----------|--------|
| i001 | 18 | 16 | 19 | 767 |
| i002 | 16 | 14 | 20 | 592 |
| i003 | 17 | 15 | 19 | 699 |
| i004 | 16 | 14 | 20 | 592 |
| i005 | 18 | 16 | 19 | 767 |
| i006 | 16 | 14 | 19 | 634 |
| i007 | 18 | 16 | 20 | 712 |
| i008 | 17 | 15 | 18 | 756 |
| i009 | 17 | 15 | 19 | 699 |
| i010 | 17 | 15 | 18 | 756 |

Mean 697.3 points per cube — **score ≈ 697,332**, against the house two-phase
baseline's ≈ 599,000. Every solution was verified to solve its cube with the
kit's own checker, and two full runs produced byte-identical output.

## Running it

```sh
node main.ts
```

It reads `/input/<id>/cube.txt` and writes `/output/<id>/solution.txt` for every
instance directory it finds. `MAKEFUN_INPUT_DIR` and `MAKEFUN_OUTPUT_DIR`
override those paths (an unset output directory means `/output`; a relative
one is resolved against the repository root).

## License

0BSD — see [LICENSE](LICENSE).

---

Referral code: `z9221bm1`
