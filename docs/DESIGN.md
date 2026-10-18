# Design

This document records how the reimplementation is built and why. The original C++/CGAL
code from 2015 is lost; this is a from-the-paper port, so every choice below is ours.

## Problem
m unlabeled unit-disc robots (radius r after scaling) in a polygonal workspace with
polygonal obstacles; starts S, goals T; minimise the total path length under the
separation assumptions (pairwise >= 4r, obstacle clearance >= sqrt(5) r).

## Modules (`src/unlabeled_discs/`)
| module | role |
|---|---|
| `geometry.py` | scalar 2-D primitives: cross products, point-segment distance, convex-piece tests (Cyrus-Beck), ray-casting point-in-polygon, segment/disc exit parameter |
| `freespace.py` | grows obstacles by r into a union of convex *pieces* (edge bands + circumscribed arc sectors), builds graph *nodes* (arc vertices with tangent directions), spatial grid for segment queries, dynamic disc obstacles for filled goals |
| `visibility.py` | incremental tangent-pruned visibility graph + deterministic Dijkstra with early exit; path cache invalidated by new discs |
| `hungarian.py` | O(n^3) Kuhn-Munkres with potentials (deterministic) |
| `planner.py` | the algorithm of Sec. V: assignment -> standalone goal -> 0-hop / 1-hop move; `Instance`, `Move`, `Solution` |
| `validate.py` | instance checks (separation, clearance, simple polygons) and solution checks (sequential collision-freeness, goals filled, cost bound) |
| `schedule.py` | departure times that run the plan with all robots at once, and an independent checker |
| `scenarios.py` | the four paper scenarios (grid exact; maze, cross from the figure; triangles regenerated), the Fig. 3 example, random generator |
| `viewer.py` | matplotlib live viewer |
| `cli.py` | `python -m unlabeled_discs.cli run <scenario>`; JSON export used by the demo and fixtures |

## Free space representation
A robot of radius r is collision-free at p iff dist(p, obstacles) >= r (robots are open
discs; touching is allowed). Rather than an exact arrangement of segments and circular arcs
(what the original did with CGAL), we represent the *grown* obstacle region as a union of
convex pieces with exact membership tests:
- for every obstacle edge, the rectangle "band" swept by the edge towards the free side;
- for every convex obstacle vertex (convex as seen from the solid), the exact disc *sector* of
  radius r between the two edge normals (two wedge half-planes plus a quadratic);
- for every filled goal t, the exact disc of radius 2r around t.
The workspace boundary is an obstacle loop with the solid outside (oriented clockwise;
obstacles counter-clockwise), so the same code handles both. The union of these pieces is
exactly the Minkowski sum of the obstacles with a disc of radius r (plus the parked robots).

Graph nodes are placed on the *circumscribed* polygons of the arcs (angular step
`arc_step_deg`, default 10 degrees): a vertex at radius r / cos(step/2) in the middle of each
step, with the two tangent lines as its boundary directions. Nodes are therefore slightly
outside the grown region, every path between nodes is tested against the exact pieces, and so
every path we output is truly collision-free (up to eps, see below). Path lengths can exceed the
exact-arc optimum by at most the factor 1/cos(step/2) on the curved parts (0.4% at 10 degrees;
the straight parts are exact). Passages of any positive slack are open; a passage of exactly
zero slack can only be crossed along its tangent (docs/notes/LIMITATIONS.md L1).

"Touching" semantics: all piece tests shrink the piece by `eps` (1e-9 x scene size) so a
segment along a band, tangent to an arc or tangent to a parked robot is free.

## Shortest paths
Nodes = arc-polygon vertices (each with its two boundary tangent directions), filled-goal
polygon vertices, and the active starts/goals (unconstrained direction). An edge (u,v) is a
candidate iff the segment is a supporting line of the local wedge at both ends (the
classic bitangent test; starts/goals impose no constraint), and it is kept iff it enters no
piece. Dijkstra (binary heap, ties by node index, strict improvement) runs from each start
and stops when all active goals are settled. Lengths are sums of sqrt(dx*dx+dy*dy) in path
order; no `hypot`, no fused ops, so the JS engine reproduces the doubles exactly.

Incremental updates per iteration: adding a filled-goal disc removes edges entering it,
invalidates nodes inside it, and connects its vertices; cached (start, goal) paths that do
not enter the new disc stay valid (a path that is shortest in F~ and still inside F~' is
shortest in F~' because F~' ⊂ F~).

## The algorithm (planner.py)
1. All-pairs shortest paths between active starts and goals; Hungarian assignment; the
   first iteration's assignment cost is the reported lower bound |Gamma_1|.
2. Standalone goal: scanning the active starts in index order, the first start whose assigned
   goal t_k has dist(t_k, gamma_i) >= 2r - eps for all other assigned paths. (Theorem 4 guarantees existence in exact arithmetic; if none is
   found numerically the planner picks the goal with the fewest interferences and records a
   `fallback`; the validator will catch any resulting collision.)
3. 0-hop if no other start is within 2r - eps of gamma_k; otherwise the 1-hop path from the
   start s_i that owns the farthest point x of gamma_k lying within 2r - eps of a start (x is the
   exit parameter of the segment/disc intersection, so |x - s_i| = 2r - eps). The same eps
   (1e-9 x scene size) is used in both tests so that exact tangency is consistently "not
   interfering", as with the paper's open discs.
4. Retire the moved start and t_k; add the disc.

`mode="paper"` searches x over all starts (literal Definition 6); `mode="corrected"`
(default) excludes s_k. They coincide on every instance we have tried and must coincide
whenever gamma_k is a shortest path (docs/notes/PAPER_ERRATA.md E3), so the "paper" mode is
an assertion of that argument rather than a different algorithm.

## Parallel execution (schedule.py)
The algorithm emits the moves in an order and bounds their summed length, but the plan is meant
to run with all robots at once: every path keeps 2r away from every robot that is not moving
(waiting robots by the 0-hop/1-hop construction, parked robots because their discs are
obstacles). `parallel_schedule` turns the order into departure times: move k departs at the
earliest time, not before move k-1, such that its robot never comes within 2r of an earlier
robot still in motion and, once parked, no earlier robot still in motion comes within 2r of it
(an earlier path may cross a goal that was still empty in the production order). Positions are
sampled every dt = r/4 with margins 2dt (two movers) and dt (one mover) at unit speed, so the
schedule is collision-free in continuous time; `check_parallel_schedule` verifies that
independently at r/20 resolution. The schedule is deterministic and part of the parity
fixtures. On the cross scenario every robot departs at time zero; on the paper's scenarios the
makespan is 6-14% of the summed path length.

## Infeasibility
If the assignment has an unreachable pair the instance is infeasible (Theorem 11's
condition fails) and `Solution.feasible` is False.

## Determinism and JS parity
No randomness in the planner. The JS engine (`docs/engine.js`) is a statement-for-statement
port; `tests/fixtures/parity/*.json` hold instances and the Python output, and both
`pytest` and `npm test` check them: combinatorial structure, costs and every path vertex must
be exactly equal (the engines use only +, -, *, /, sqrt, floor, ceil and the series-based trig
in dtrig.py, all correctly rounded in IEEE-754 doubles).
