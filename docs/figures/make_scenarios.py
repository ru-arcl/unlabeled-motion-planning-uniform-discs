"""Regenerate scenarios.png: the four paper scenarios with our solutions.

    python docs/figures/make_scenarios.py
"""
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "src"))

import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle, Polygon  # noqa: E402

from unlabeled_discs import plan, scenarios, check_solution  # noqa: E402

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "scenarios.png")


def main():
    fig, axes = plt.subplots(1, 4, figsize=(16, 5.0))
    for ax, name in zip(axes, ["grid", "triangles", "maze", "cross"]):
        inst = scenarios.by_name(name)
        sol = plan(inst)
        assert sol.feasible and not check_solution(inst, sol)
        ax.set_aspect("equal")
        ax.set_xlim(-1.03, 1.03)
        ax.set_ylim(-1.03, 1.03)
        ax.set_xticks([])
        ax.set_yticks([])
        ax.add_patch(Polygon(inst.workspace, fill=False, lw=1.5, color="0.5"))
        for o in inst.obstacles:
            ax.add_patch(Polygon(o, color="0.72"))
        for mv in sol.moves:
            ax.plot([p[0] for p in mv.path], [p[1] for p in mv.path], lw=0.9,
                    color="#1f9d7a" if mv.kind == "0-hop" else "#e58e26", alpha=0.9)
        for p in inst.starts:
            ax.add_patch(Circle(p, inst.radius, color="#d94841", alpha=0.85))
        for p in inst.goals:
            ax.add_patch(Circle(p, inst.radius, fill=False, color="#2f6fd6", lw=1.2))
        ax.set_title("%s: m=%d, |Γ₁|=%.2f, |Π|=%.2f\n%d zero-hop, %d one-hop" % (
            name, inst.m, sol.lower_bound, sol.cost, sol.stats["zero_hop"], sol.stats["one_hop"]), fontsize=10)
    fig.tight_layout(rect=(0, 0, 1, 0.97))
    fig.savefig(OUT, dpi=110)
    print("wrote", OUT)


if __name__ == "__main__":
    main()
