"""Regenerate tests/fixtures/parity/*.json: instances plus the Python planner's output.

    python scripts/make_parity_fixtures.py

Both `pytest tests/test_parity.py` and `npm test` check their engine against these files.
"""
import json
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "src"))

from unlabeled_discs import plan, scenarios, parallel_schedule  # noqa: E402

OUT = os.path.join(ROOT, "tests", "fixtures", "parity")

CASES = [
    ("fig3", scenarios.fig3(), 10.0),
    ("cross", scenarios.cross(), 10.0),
    ("grid", scenarios.grid(), 10.0),
    ("maze", scenarios.maze(), 10.0),
    ("triangles", scenarios.triangles(), 10.0),
    ("cross-coarse", scenarios.cross(), 20.0),
] + [("random-%d" % s, scenarios.random_instance(1000 + s, m=4 + s % 4, r=0.05 + 0.01 * (s % 3), n_obs=s % 5), 10.0) for s in range(8)]


def main():
    os.makedirs(OUT, exist_ok=True)
    for name, inst, step in CASES:
        sol = plan(inst, arc_step_deg=step)
        d = {"name": name, "arc_step_deg": step, "instance": inst.to_dict(), "expected": sol.to_dict()}
        d["expected"]["stats"] = {k: sol.stats[k] for k in ("zero_hop", "one_hop", "fallbacks", "iterations")}
        d["expected"]["schedule"] = parallel_schedule(inst, sol)
        with open(os.path.join(OUT, name + ".json"), "w") as f:
            json.dump(d, f, separators=(",", ":"))
        print("%-14s m=%2d cost=%.12f" % (name, inst.m, sol.cost))


if __name__ == "__main__":
    main()
