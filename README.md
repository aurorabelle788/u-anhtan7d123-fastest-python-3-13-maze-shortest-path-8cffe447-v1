[![make.fun · u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![rank](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/aurorabelle788/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447-v1/rank.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/leaderboard?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)
[![reward](https://make.fun/badge/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447/aurorabelle788/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447-v1/reward.svg)](https://make.fun/bounty/u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447?utm_source=github&utm_medium=readme&utm_campaign=u-anhtan7d123-fastest-python-3-13-maze-shortest-path-8cffe447)

# Fastest Python maze shortest-path solver

`main.py` reads the single `.in` file in `$MAKEFUN_INPUT_DIR` (default
`/input`), solves every maze in it, and writes one answer per line to the
matching `.out` file in `$MAKEFUN_OUTPUT_DIR` (default `/output`). Two
optional argv paths override the input/output files for local testing.
Python 3.13, standard library only:

```
python3 -P -s main.py
```

## Approach

Each maze is parsed once as bytes. The row-ending LFs double as right-hand
sentinels and a wall row is padded above and below, so neighbour steps in
the padded byte grid need no bounds tests and can never wrap between rows.
Trivial cases (adjacent S/E, no walls, a clear straight line) answer with
the Manhattan distance directly.

The main search is a hybrid:

- **Bucket A\*** with the Manhattan heuristic and no heap. Every step
  changes `g + h` by 0 (toward E) or +2 (away), so the priority queue is
  two stacks: the current f-bucket and the next. Last-in-first-out popping
  dives along an optimal-f plateau straight at E on open, sparse, roomed,
  latticed and looped ground, touching a small share of the cells.
- **Bidirectional BFS**, one level at a time, always growing the smaller
  frontier (shallower side on a tie, many levels per call while a frontier
  stays narrow). This handles dense ground — perfect mazes, serpentine
  corridors, mostly-walled no-path grids — where the heuristic misleads
  and plain BFS per-cell cost wins.

A\* gives up to the bidirectional search when f climbs far past the
Manhattan distance (long detour) or when a long plateau sweep gets no
cell closer to E (barrier such as a closed rectangle); giving up is clean
because A\* leaves the grid untouched apart from the endpoint marks.
Dense mazes (over 40% walls) skip A\* entirely.

Verified byte-exact on the three public examples, cross-checked against a
brute-force BFS on thousands of random small mazes (including 1×N, N×1,
2×2 and no-border wrap traps), and benchmarked against a plain deque BFS
on generated large mazes of every hidden-test kind.
