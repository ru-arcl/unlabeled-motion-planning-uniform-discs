"""The planner must reproduce the stored fixtures bit for bit (determinism across machines)."""
import glob
import json
import os

import pytest

from unlabeled_discs import plan, Instance, parallel_schedule

FIX = sorted(glob.glob(os.path.join(os.path.dirname(__file__), "fixtures", "parity", "*.json")))


@pytest.mark.parametrize("path", FIX, ids=[os.path.basename(p) for p in FIX])
def test_parity_fixture(path):
    with open(path) as f:
        fx = json.load(f)
    inst = Instance.from_dict(fx["instance"])
    sol = plan(inst, arc_step_deg=fx["arc_step_deg"]).to_dict()
    exp = fx["expected"]
    assert sol["feasible"] == exp["feasible"]
    # exact equality: the engines use only correctly rounded IEEE-754 operations (see DESIGN.md)
    assert sol["cost"] == exp["cost"]
    assert sol["lower_bound"] == exp["lower_bound"]
    assert [(m["start"], m["goal"], m["kind"], m["owner"]) for m in sol["moves"]] == \
           [(m["start"], m["goal"], m["kind"], m["owner"]) for m in exp["moves"]]
    for a, b in zip(sol["moves"], exp["moves"]):
        assert len(a["path"]) == len(b["path"])
        for p, q in zip(a["path"], b["path"]):
            assert p[0] == q[0] and p[1] == q[1]
    assert {k: sol["stats"][k] for k in exp["stats"]} == exp["stats"]
    if "schedule" in exp:
        assert parallel_schedule(inst, plan(inst, arc_step_deg=fx["arc_step_deg"])) == exp["schedule"]
