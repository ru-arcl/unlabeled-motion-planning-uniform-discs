"""Small matplotlib live viewer: drag a start or goal with the mouse, the plan is recomputed
and animated; press space to replay, 'n' to step through moves, 'p' to toggle between the
paper's one-robot-at-a-time execution and the greedy parallel schedule, 'q' to quit.

    python -m unlabeled_discs.cli view cross
"""
import math

from .planner import plan, Instance
from .validate import check_instance, check_solution
from .schedule import parallel_schedule, move_position, _cumulative


class LiveViewer:
    def __init__(self, instance, arc_step_deg=10.0):
        import matplotlib.pyplot as plt
        from matplotlib.patches import Polygon, Circle
        self.plt, self.Polygon, self.Circle = plt, Polygon, Circle
        self.inst = instance
        self.arc_step = arc_step_deg
        self.fig, self.ax = plt.subplots(figsize=(7, 7))
        self.fig.canvas.manager.set_window_title("unlabeled discs: " + (instance.name or "instance"))
        self.drag = None
        self.sol = None
        self.frame = 0
        self.timer = None
        self.parallel = False
        self.fig.canvas.mpl_connect("button_press_event", self.on_press)
        self.fig.canvas.mpl_connect("motion_notify_event", self.on_motion)
        self.fig.canvas.mpl_connect("button_release_event", self.on_release)
        self.fig.canvas.mpl_connect("key_press_event", self.on_key)
        self.replan()

    # ------------------------------------------------------------------ planning
    def replan(self):
        self.sol = plan(self.inst, arc_step_deg=self.arc_step)
        self.problems = check_solution(self.inst, self.sol) if self.sol.feasible else ["infeasible"]
        self.violations = check_instance(self.inst)
        self.schedule = parallel_schedule(self.inst, self.sol) if self.sol.feasible else []
        self.frames = self._frames()
        self.frame = 0
        self.draw()
        self.start_timer()

    def _frames(self, step=None):
        """Robot positions over time: one robot at a time, or all under the parallel schedule."""
        if not self.sol or not self.sol.feasible:
            return []
        r = self.inst.radius
        step = step or r * 0.5
        if self.parallel:
            moves = self.sol.moves
            cums = [_cumulative(mv.path) for mv in moves]
            horizon = max(self.schedule[k] + cums[k][-1] for k in range(len(moves))) if moves else 0.0
            frames = []
            n = max(1, int(horizon / step))
            for i in range(n + 1):
                t = horizon * i / n
                pos = {mv.start: move_position(mv, self.schedule[k], t, cums[k]) for k, mv in enumerate(moves)}
                active = [mv for k, mv in enumerate(moves) if self.schedule[k] < t < self.schedule[k] + cums[k][-1]]
                frames.append((pos, active[0] if active else None))
            return frames
        pos = {i: p for i, p in enumerate(self.inst.starts)}   # robot id -> position
        frames = [(dict(pos), None)]
        for mv in self.sol.moves:
            path = mv.path
            rid = mv.start
            dist = 0.0
            acc = []
            for a, b in zip(path[:-1], path[1:]):
                L = math.dist(a, b)
                acc.append((a, b, L))
            total = sum(L for _, _, L in acc)
            n = max(1, int(total / step))
            for k in range(1, n + 1):
                d = total * k / n
                for a, b, L in acc:
                    if d <= L or (a, b, L) is acc[-1]:
                        t = min(1.0, d / L) if L > 0 else 1.0
                        pos[rid] = (a[0] + t * (b[0] - a[0]), a[1] + t * (b[1] - a[1]))
                        break
                    d -= L
                frames.append((dict(pos), mv))
            pos[rid] = tuple(self.inst.goals[mv.goal])
            frames.append((dict(pos), mv))
        return frames

    # ------------------------------------------------------------------ drawing
    def draw(self):
        ax = self.ax
        inst = self.inst
        ax.clear()
        ax.set_aspect("equal")
        xs = [p[0] for p in inst.workspace]
        ys = [p[1] for p in inst.workspace]
        pad = 0.05 * max(max(xs) - min(xs), max(ys) - min(ys))
        ax.set_xlim(min(xs) - pad, max(xs) + pad)
        ax.set_ylim(min(ys) - pad, max(ys) + pad)
        ax.add_patch(self.Polygon(inst.workspace, fill=False, lw=2, color="0.4"))
        for o in inst.obstacles:
            ax.add_patch(self.Polygon(o, color="0.6"))
        for i, p in enumerate(inst.starts):
            ax.add_patch(self.Circle(p, inst.radius, facecolor="#e24a33", alpha=0.35, edgecolor="#e24a33"))
        for j, p in enumerate(inst.goals):
            ax.add_patch(self.Circle(p, inst.radius, facecolor="#348abd", alpha=0.35, edgecolor="#348abd"))
        if self.sol and self.sol.feasible:
            for mv in self.sol.moves:
                px = [p[0] for p in mv.path]
                py = [p[1] for p in mv.path]
                ax.plot(px, py, lw=1, color="#2a9d8f" if mv.kind == "0-hop" else "#f4a261")
                if mv.hop:
                    ax.plot([mv.hop[0]], [mv.hop[1]], "o", ms=3, color="#f4a261")
        self.robot_patches = {}
        if self.frames:
            pos, _ = self.frames[min(self.frame, len(self.frames) - 1)]
            for rid, p in pos.items():
                c = self.Circle(p, inst.radius, facecolor="#e24a33", edgecolor="k", lw=0.8)
                ax.add_patch(c)
                self.robot_patches[rid] = c
        title = "drag a disc to replan - space: replay, n: step, p: %s, q: quit\n" % ("one robot at a time" if self.parallel else "parallel schedule")
        if self.sol and self.sol.feasible:
            title += "lower bound %.3f, cost %.3f (<= %.3f), %d zero-hop, %d one-hop, validator %s" % (
                self.sol.lower_bound, self.sol.cost, self.sol.bound, self.sol.stats["zero_hop"],
                self.sol.stats["one_hop"], "ok" if not self.problems else "FAILED")
        else:
            title += "no solution"
        if self.violations:
            title += "\n%d separation violation(s)" % len(self.violations)
        ax.set_title(title, fontsize=9)
        self.fig.canvas.draw_idle()

    def update_frame(self):
        if not self.frames or self.frame >= len(self.frames) - 1:
            self.stop_timer()
            return
        self.frame += 1
        pos, _ = self.frames[self.frame]
        for rid, p in pos.items():
            if rid in self.robot_patches:
                self.robot_patches[rid].center = p
        self.fig.canvas.draw_idle()

    def start_timer(self):
        self.stop_timer()
        self.timer = self.fig.canvas.new_timer(interval=30)
        self.timer.add_callback(self.update_frame)
        self.timer.start()

    def stop_timer(self):
        if self.timer is not None:
            self.timer.stop()
            self.timer = None

    # ------------------------------------------------------------------ interaction
    def _pick(self, x, y):
        best = None
        for kind, pts in (("s", self.inst.starts), ("t", self.inst.goals)):
            for i, p in enumerate(pts):
                d = math.dist((x, y), p)
                if d <= self.inst.radius * 1.5 and (best is None or d < best[0]):
                    best = (d, kind, i)
        return best

    def on_press(self, ev):
        if ev.inaxes != self.ax or ev.xdata is None:
            return
        hit = self._pick(ev.xdata, ev.ydata)
        if hit:
            self.stop_timer()
            self.drag = (hit[1], hit[2])

    def on_motion(self, ev):
        if not self.drag or ev.inaxes != self.ax or ev.xdata is None:
            return
        kind, i = self.drag
        pts = self.inst.starts if kind == "s" else self.inst.goals
        pts[i] = (float(ev.xdata), float(ev.ydata))
        self.sol = None
        self.frames = []
        self.draw()

    def on_release(self, ev):
        if self.drag:
            self.drag = None
            self.replan()

    def on_key(self, ev):
        if ev.key == " ":
            self.frame = 0
            self.draw()
            self.start_timer()
        elif ev.key == "n":
            self.stop_timer()
            # jump to the end of the current move
            cur = self.frames[self.frame][1] if self.frames else None
            while self.frame < len(self.frames) - 1:
                self.frame += 1
                if self.frames[self.frame][1] is not cur:
                    break
            self.draw()
        elif ev.key == "p":
            self.parallel = not self.parallel
            self.frames = self._frames()
            self.frame = 0
            self.draw()
            self.start_timer()
        elif ev.key == "q":
            self.plt.close(self.fig)

    def show(self):
        self.plt.show()
