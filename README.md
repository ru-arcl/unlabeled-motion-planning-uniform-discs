# Unlabeled discs with optimality guarantees

**Complete, near-optimal motion planning for unlabeled unit-disc robots among polygonal obstacles: total path length at most OPT + 4rm, as a small dependency-free Python package with a bit-identical JavaScript port.**

[![demo](docs/figures/demo.gif)](https://ru-arcl.github.io/unlabeled-motion-planning-uniform-discs/)

*Live demo: <https://ru-arcl.github.io/unlabeled-motion-planning-uniform-discs/> (drag any disc to replan; works offline from `docs/index.html`). The GIF shows the cross scenario with all robots moving at once; the demo can also replay the moves one at a time in the order the algorithm produced them.*

## The idea

We have m indistinguishable disc robots, m start positions and m goal positions in a planar workspace with polygonal obstacles. Any robot may end at any goal, and we want to minimise the total distance travelled. Our RSS 2015 paper gives, to the best of our knowledge, the first algorithm that is complete and comes with an additive optimality guarantee, under two separation assumptions: starts and goals are at least 4r apart from one another and at least √5 r from the obstacles. The algorithm first ignores robot–robot collisions: it computes a shortest path for every (start, goal) pair in the free space of one disc and takes the optimal assignment Γ. The length of Γ is a lower bound on the optimum.

The key observation is that an optimal assignment always contains a *standalone goal*, a goal that no other path of Γ comes within 2r of. The robot assigned to it can move there without disturbing anyone, unless its path passes close to another waiting robot. In that case the waiting robot that sits farthest along the path simply *hops* onto the path and takes the goal instead (a 1-hop path), and the robot that lost its goal will later use the freed start as a stepping stone. Each hop costs at most 4r more than the paths it replaces. The robot parked at the goal becomes an obstacle, one start and one goal are removed, and we recurse. After m rounds every goal is occupied and the total length is at most OPT + 4rm. Everything is combinatorial: no sampling, no parameters, and we report "no solution" exactly when none exists. Because every path stays 2r away from all robots that are not moving, the plan is readily executed in parallel: each robot departs as soon as the robots already under way are out of its path, and all of them move at once.

![the 1-hop construction](docs/figures/concepts.png)

*Real planner output on the example of Fig. 3 of the paper: the optimal assignment, the 1-hop path, and the switch path that proves the +4r bound (`docs/figures/make_concepts.py`).*

![the four paper scenarios](docs/figures/scenarios.png)

*Our solutions of the four scenarios of the paper (grid is an exact reconstruction; `docs/figures/make_scenarios.py`). Green: 0-hop moves, orange: 1-hop moves.*

## What is here

| path | contents |
|---|---|
| `src/unlabeled_discs/` | pure-Python implementation (no dependencies): free space of a disc as grown obstacles, tangent-pruned visibility graph, Hungarian assignment, the planner, the start-time schedule that runs the plan with all robots at once, an independent validator, the paper's scenarios, a matplotlib live viewer and a CLI |
| `docs/` | the browser demo (vanilla JS, no build step, works from `file://`), `engine.js` (a statement-for-statement port of the Python core), `DESIGN.md`, `notes/` with what we found about the paper, and the figures with the scripts that regenerate them |
| `tests/` | pytest suite: the paper's worked examples and Table I numbers, independent oracles (brute force, LP, point-robot visibility graphs, unpruned graphs, straight-segment roadmaps) on random inputs, and JS/Python parity fixtures; `tests/js/` for `npm test` |

## Quick start

```bash
pip install .            # Python >= 3.9, no runtime dependencies
unlabeled-discs run cross -v          # plan a paper scenario, validate, print the moves
unlabeled-discs run maze --json out.json
unlabeled-discs view cross            # live viewer: drag discs with the mouse, 'p' toggles one-at-a-time playback (needs matplotlib)
```

From Python:

```python
from unlabeled_discs import plan, scenarios, check_solution

inst = scenarios.cross()                      # or Instance(workspace, obstacles, radius, starts, goals)
sol = plan(inst)
print(sol.feasible, sol.lower_bound, sol.cost, sol.bound)   # cost <= bound = lower_bound + 4 r m
for mv in sol.moves:
    print(mv.kind, mv.start, "->", mv.goal, mv.path[:2], "...")
assert check_solution(inst, sol) == []        # sequential execution is collision-free

from unlabeled_discs import parallel_schedule, check_parallel_schedule
starts = parallel_schedule(inst, sol)          # departure times: all robots move at once, collision-free
assert check_parallel_schedule(inst, sol, starts) == []
```

Tests (the oracle tests need numpy and scipy, the parity tests need node for the JS side):

```bash
pip install -e ".[test,viz]" && python -m pytest -q
npm install && npm test                     # JS engine against the Python fixtures
python docs/figures/make_scenarios.py       # regenerate a figure; every figure has such a script
                                            # (the GIF script also needs ffmpeg and Chrome, see its header)
```

## Differences from the original implementation

The 2015 implementation was C++ on CGAL with exact arithmetic and circular arcs; its source was lost, so this is a port from the paper, not of the code.

- **Polygonal visibility graph on an exact free space.** We grow obstacles by r into exact pieces (edge bands, disc sectors at convex vertices, discs around parked robots) and place the graph nodes on circumscribed polygons of the arcs (`arc_step_deg`, default 10°). Every path we return is collision-free, and lengths exceed the exact-arc optimum by at most 0.4% on the curved parts. One measure-zero case is lost: a passage of exactly zero slack (two grown obstacles touching at a point) can be crossed only along its tangent, since no node sits at the contact point. Details and a reproduction: `docs/notes/LIMITATIONS.md`.
- **Speed.** The paper reports 19 s to 6394 s for the four scenarios with exact arithmetic on CGAL arrangements; here they take between a tenth of a second and about two seconds in pure Python. The numbers are not comparable (different machines, exact versus polygonal geometry), but the pure-Python port is fast enough for interactive use, helped by an incremental visibility graph that keeps cached shortest paths the newly parked robot does not touch.
- **Determinism and parity.** No randomness anywhere; ties are broken by index; transcendental functions are implemented with plain arithmetic so the JS and Python engines produce bit-identical doubles, and the parity tests assert exact equality (`tests/fixtures/parity`). This holds on every 64-bit platform; 32-bit x87 builds of CPython, which round intermediates differently, are not supported.
- **Validation.** An independent checker verifies every output: clearance from obstacles, clearance from all parked and waiting robots during each move, every goal filled, and the cost bound.
- **Parallel execution.** The algorithm produces the moves in an order, and the analysis bounds their total length. Since every path keeps 2r away from every robot that is not moving, the moves run concurrently: `parallel_schedule` starts each move as soon as the robots already under way are clear of it (and will stay clear of its goal), which is what the demo and the GIF show. On the cross scenario every robot can depart at time zero; on the paper's scenarios the makespan is 6-14% of the summed path length.
- **The paper.** We found no error in the algorithm. The things we did find (a column of Table I that does not add up, two sloppy proof sentences, figure geometry that does not match the stated vertex counts) are in `docs/notes/PAPER_ERRATA.md`; our numbers next to Table I are in `docs/notes/RESULTS.md`.

## Citing

```bibtex
@inproceedings{SoloveyYuZamirHalperin2015,
  author    = {Kiril Solovey and Jingjin Yu and Or Zamir and Dan Halperin},
  title     = {Motion Planning for Unlabeled Discs with Optimality Guarantees},
  booktitle = {Proceedings of Robotics: Science and Systems},
  year      = {2015},
  month     = {July},
  address   = {Rome, Italy},
  doi       = {10.15607/RSS.2015.XI.011}
}
```

BSD-3-Clause, © Algorithmic Robotics and Control (ARC) Lab, Rutgers University.
