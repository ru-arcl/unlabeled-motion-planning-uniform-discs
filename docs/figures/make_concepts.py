"""Regenerate concepts.png: the 1-hop construction (Fig. 3 of the paper) from real planner output.

    python docs/figures/make_concepts.py
"""
import math
import os
import sys

ROOT = os.path.dirname(os.path.dirname(os.path.dirname(os.path.abspath(__file__))))
sys.path.insert(0, os.path.join(ROOT, "src"))

import matplotlib  # noqa: E402
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib.patches import Circle  # noqa: E402

from unlabeled_discs import plan, scenarios  # noqa: E402

OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "concepts.png")


def main():
    inst = scenarios.fig3()
    sol = plan(inst)
    r = inst.radius
    sk, si = inst.starts
    tk, ti = inst.goals
    first, second = sol.moves
    x = first.hop
    fig, axes = plt.subplots(1, 3, figsize=(13, 3.9))
    titles = ["1. optimal assignment Γ (robots ignored)", "2. 1-hop path: s_i joins γ_k at x", "3. the remaining robot follows the switch"]
    for ax, title in zip(axes, titles):
        ax.set_aspect("equal")
        ax.set_xlim(-2.5, 14)
        ax.set_ylim(-8.0, 2.5)
        ax.set_xticks([])
        ax.set_yticks([])
        ax.set_title(title, fontsize=10)
        for p, c in ((sk, "#d94841"), (si, "#d94841")):
            ax.add_patch(Circle(p, r, color=c, alpha=0.9))
        for p in (tk, ti):
            ax.add_patch(Circle(p, r, fill=False, ls="--", color="#2f6fd6", lw=1.5))
        ax.annotate("s_k", sk, (-0.3, 0.9), fontsize=9)
        ax.annotate("s_i", si, (si[0] + 1.3, si[1] - 0.3), fontsize=9)
        ax.annotate("t_k", tk, (tk[0] - 0.3, tk[1] + 0.9), fontsize=9)
        ax.annotate("t_i", ti, (ti[0] + 0.5, ti[1] - 0.6), fontsize=9)
    ax = axes[0]
    ax.plot([sk[0], tk[0]], [sk[1], tk[1]], color="#9a7bd9", lw=2, label="γ_k")
    ax.plot([si[0], ti[0]], [si[1], ti[1]], color="#9a7bd9", lw=2)
    ax.add_patch(Circle(si, 2 * r, fill=False, ls=":", color="#d94841"))
    ax.text(-2.0, -5.6, "γ_k passes within 2r of s_i (dotted circle),\nso it is not 0-hop; t_k is standalone", fontsize=8, ha="left", va="top")
    ax.text(6.2, -3.6, "γ_i", fontsize=9, color="#9a7bd9")
    ax.text(2.0, 0.4, "γ_k", fontsize=9, color="#9a7bd9")
    ax = axes[1]
    ax.plot([sk[0], tk[0]], [sk[1], tk[1]], color="#9a7bd9", lw=1.5, ls="--")
    px = [p[0] for p in first.path]
    py = [p[1] for p in first.path]
    ax.plot(px, py, color="#e58e26", lw=2.5)
    ax.plot([x[0]], [x[1]], "x", color="#e58e26", ms=8, mew=2)
    ax.text(x[0] + 0.2, x[1] + 0.35, "x", fontsize=9)
    ax.text(-2.0, -5.6, "1-hop path H (orange): s_i → x, then along γ_k to t_k\n|H| = |s_i x| + |γ_k[x..t_k]| = 2r + %.3f = %.3f" % (first.length - 2 * r, first.length), fontsize=8, ha="left", va="top")
    ax = axes[2]
    ax.add_patch(Circle(tk, r, color="#6f8fc9", alpha=0.9))
    ax.add_patch(Circle(tk, 2 * r, fill=False, ls=":", color="#6f8fc9"))
    ax.add_patch(Circle(si, r, color="white"))
    ax.add_patch(Circle(si, r, fill=False, ls=":", color="#d94841"))
    switch = [sk, x, si, ti]
    ax.plot([p[0] for p in switch], [p[1] for p in switch], color="#2a6fdb", lw=1.2, ls="--", label="switch path")
    px = [p[0] for p in second.path]
    py = [p[1] for p in second.path]
    ax.plot(px, py, color="#1f9d7a", lw=2.5)
    sw = math.dist(sk, x) + math.dist(x, si) + math.dist(si, ti)
    ax.text(-2.0, -5.6, "switch path (blue dashed) = γ_k[s_k..x] + x s_i + γ_i\nis a valid assignment for the rest, so (Cor. 10)\n|H| + |switch| = |γ_i| + |γ_k| + 4r = %.3f;\nthe actual next move (green) is shorter: %.3f" % (first.length + sw, second.length), fontsize=8, ha="left", va="top")
    fig.tight_layout()
    fig.savefig(OUT, dpi=130)
    print("wrote", OUT)


if __name__ == "__main__":
    main()
