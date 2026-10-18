"""Grown-obstacle free space for a disc robot, as a union of exact convex pieces.

Edge bands are rectangles, vertex arcs are exact disc sectors and parked robots are exact
discs (ArcPiece); the circumscribed polygons only supply the graph nodes and bounding boxes.
See docs/DESIGN.md, "Free space representation".
"""
import math

from .geometry import ConvexPiece, ArcPiece, point_in_polygon, polygon_point_dist, signed_area
from .dtrig import dsin, dcos, datan2, dacos, PI

__all__ = ["FreeSpace", "Node"]


class Node:
    __slots__ = ("x", "y", "tin_x", "tin_y", "tout_x", "tout_y", "free_dir", "valid", "kind", "ref")

    def __init__(self, x, y, tin=None, tout=None, kind="arc", ref=-1):
        self.x = x
        self.y = y
        self.free_dir = tin is None
        self.tin_x, self.tin_y = (tin if tin is not None else (0.0, 0.0))
        self.tout_x, self.tout_y = (tout if tout is not None else (0.0, 0.0))
        self.valid = True
        self.kind = kind      # "arc", "disc", "start", "goal"
        self.ref = ref        # loop index / disc index / start-goal index

    def tangent_ok(self, dx, dy):
        """True iff the line through the node in direction (dx,dy) supports the local wedge."""
        if self.free_dir:
            return True
        c1 = dx * (-self.tin_y) - dy * (-self.tin_x)
        c2 = dx * self.tout_y - dy * self.tout_x
        # c/|d| is the sine of the angle to the tangent; exact collinearity (the polygon's own
        # edges) comes out as +-1e-19, so treat |sin| < 1e-9 as collinear.
        L = math.sqrt(dx * dx + dy * dy)
        tol = 1e-9 * L + 1e-14 * (abs(self.x) + abs(self.y) + L)
        if c1 > -tol and c1 < tol:
            return True
        if c2 > -tol and c2 < tol:
            return True
        return (c1 > 0.0) == (c2 > 0.0)


def _orient(poly, ccw):
    a = signed_area(poly)
    if (a > 0) != ccw:
        return list(reversed(poly))
    return list(poly)


class FreeSpace:
    """Free space of a disc of radius `r` inside `workspace` (polygon) minus `obstacles`."""

    def __init__(self, workspace, obstacles, r, arc_step_deg=10.0, eps_rel=1e-9):
        self.r = float(r)
        self.arc_step = arc_step_deg * PI / 180.0
        self.workspace = _orient(workspace, ccw=True)
        self.obstacles = [_orient(o, ccw=True) for o in obstacles]
        # loops with the solid on the LEFT: obstacles ccw, outer boundary cw
        self.loops = [list(reversed(self.workspace))] + self.obstacles
        xs = [p[0] for p in self.workspace]
        ys = [p[1] for p in self.workspace]
        self.xmin, self.xmax, self.ymin, self.ymax = min(xs), max(xs), min(ys), max(ys)
        self.scale = max(self.xmax - self.xmin, self.ymax - self.ymin)
        self.eps = eps_rel * self.scale
        self.pieces = []          # ConvexPiece
        self.piece_alive = []     # bool (static pieces never die)
        self.nodes = []           # Node
        self.discs = []           # (cx, cy, R, piece index)
        self._build_static()
        self._build_grid()
        for nd in self.nodes:
            if not self.point_free(nd.x, nd.y):
                nd.valid = False

    # ------------------------------------------------------------------ construction
    def _build_static(self):
        r = self.r
        for li, loop in enumerate(self.loops):
            n = len(loop)
            # bands
            for i in range(n):
                ax, ay = loop[i]
                bx, by = loop[(i + 1) % n]
                ex = bx - ax
                ey = by - ay
                length = math.sqrt(ex * ex + ey * ey)
                if length == 0.0:
                    continue
                nx = ey / length * r
                ny = -ex / length * r
                # band ccw: a, a+n, b+n, b  (free side is to the right of a->b, i.e. +n)
                self._add_piece(ConvexPiece([(ax, ay), (ax + nx, ay + ny), (bx + nx, by + ny), (bx, by)]))
            # sectors at convex (left-turn) vertices
            for i in range(n):
                px, py = loop[(i - 1) % n]
                vx, vy = loop[i]
                qx, qy = loop[(i + 1) % n]
                e1x, e1y = vx - px, vy - py
                e2x, e2y = qx - vx, qy - vy
                turn = e1x * e2y - e1y * e2x
                if turn <= 0.0:
                    continue  # reflex or straight: no arc
                l1 = math.sqrt(e1x * e1x + e1y * e1y)
                l2 = math.sqrt(e2x * e2x + e2y * e2y)
                a_in = datan2(-e1x / l1, e1y / l1)    # angle of right normal of e1
                dot = (e1x * e2x + e1y * e2y) / (l1 * l2)
                if dot > 1.0:
                    dot = 1.0
                if dot < -1.0:
                    dot = -1.0
                theta = dacos(dot)                      # exterior turning angle
                self._add_arc(vx, vy, r, a_in, theta, li, sector=True)

    def _add_arc(self, cx, cy, R, a_in, theta, ref, sector, kind="arc"):
        """Add the circumscribed polygon of the arc from angle a_in sweeping ccw by theta.

        sector=True: the piece is the sector (centre + tangent points + arc vertices);
        sector=False: theta = 2pi, the piece is the full circumscribed polygon.
        Returns the list of new node indices.
        """
        k = int(math.ceil(theta / self.arc_step - 1e-12))
        if k < 1:
            k = 1
        delta = theta / k
        rr = R / dcos(delta / 2.0)
        verts = []
        new_nodes = []
        for i in range(k):
            phi = a_in + (i + 0.5) * delta
            x = cx + rr * dcos(phi)
            y = cy + rr * dsin(phi)
            verts.append((x, y))
            a0 = a_in + i * delta
            a1 = a_in + (i + 1) * delta
            tin = (-dsin(a0), dcos(a0))
            tout = (-dsin(a1), dcos(a1))
            new_nodes.append(Node(x, y, tin, tout, kind=kind, ref=ref))
        u_in = (dcos(a_in), dsin(a_in))
        u_out = (dcos(a_in + theta), dsin(a_in + theta))
        if sector:
            pin = (cx + R * u_in[0], cy + R * u_in[1])
            pout = (cx + R * u_out[0], cy + R * u_out[1])
            piece = ArcPiece(cx, cy, R, u_in, u_out, [(cx, cy), pin] + verts + [pout], False)
        else:
            piece = ArcPiece(cx, cy, R, u_in, u_out, verts, True)
        pidx = self._add_piece(piece)
        base = len(self.nodes)
        self.nodes.extend(new_nodes)
        return list(range(base, base + len(new_nodes))), pidx

    def _add_piece(self, piece):
        self.pieces.append(piece)
        self.piece_alive.append(True)
        if hasattr(self, "grid"):
            self._grid_insert(len(self.pieces) - 1)
        return len(self.pieces) - 1

    # ------------------------------------------------------------------ spatial grid
    def _build_grid(self):
        npieces = max(1, len(self.pieces))
        self.ncell = max(4, min(64, int(math.sqrt(npieces * 2))))
        self.cell_w = (self.xmax - self.xmin) / self.ncell
        self.cell_h = (self.ymax - self.ymin) / self.ncell
        self.grid = [[] for _ in range(self.ncell * self.ncell)]
        self._stamp = [0] * len(self.pieces)
        self._stamp_id = 0
        for i in range(len(self.pieces)):
            self._grid_insert(i)

    def _cell_range(self, x0, x1, y0, y1):
        i0 = int((x0 - self.xmin) / self.cell_w)
        i1 = int((x1 - self.xmin) / self.cell_w)
        j0 = int((y0 - self.ymin) / self.cell_h)
        j1 = int((y1 - self.ymin) / self.cell_h)
        i0 = min(max(i0, 0), self.ncell - 1)
        i1 = min(max(i1, 0), self.ncell - 1)
        j0 = min(max(j0, 0), self.ncell - 1)
        j1 = min(max(j1, 0), self.ncell - 1)
        return i0, i1, j0, j1

    def _grid_insert(self, pidx):
        p = self.pieces[pidx]
        i0, i1, j0, j1 = self._cell_range(p.xmin, p.xmax, p.ymin, p.ymax)
        for j in range(j0, j1 + 1):
            for i in range(i0, i1 + 1):
                self.grid[j * self.ncell + i].append(pidx)
        if len(self._stamp) < len(self.pieces):
            self._stamp.extend([0] * (len(self.pieces) - len(self._stamp)))

    def _segment_cells(self, ax, ay, bx, by):
        """Cells crossed by a segment (Amanatides-Woo traversal), as flat indices."""
        i0, _, j0, _ = self._cell_range(ax, ax, ay, ay)
        i1, _, j1, _ = self._cell_range(bx, bx, by, by)
        cells = [j0 * self.ncell + i0]
        if i0 == i1 and j0 == j1:
            return cells
        dx = bx - ax
        dy = by - ay
        stepx = 1 if dx > 0 else -1
        stepy = 1 if dy > 0 else -1
        if dx != 0.0:
            nextx = self.xmin + (i0 + (1 if dx > 0 else 0)) * self.cell_w
            tmaxx = (nextx - ax) / dx
            tdx = abs(self.cell_w / dx)
        else:
            tmaxx = math.inf
            tdx = math.inf
        if dy != 0.0:
            nexty = self.ymin + (j0 + (1 if dy > 0 else 0)) * self.cell_h
            tmaxy = (nexty - ay) / dy
            tdy = abs(self.cell_h / dy)
        else:
            tmaxy = math.inf
            tdy = math.inf
        i, j = i0, j0
        guard = 4 * self.ncell + 4
        while guard > 0:
            guard -= 1
            if tmaxx < tmaxy:
                i += stepx
                tmaxx += tdx
            else:
                j += stepy
                tmaxy += tdy
            if i < 0 or j < 0 or i >= self.ncell or j >= self.ncell:
                break
            cells.append(j * self.ncell + i)
            if i == i1 and j == j1:
                break
        return cells

    # ------------------------------------------------------------------ queries
    def segment_free(self, ax, ay, bx, by):
        """True iff the segment enters no alive piece (touching allowed)."""
        self._stamp_id += 1
        sid = self._stamp_id
        eps = self.eps
        xlo = ax if ax < bx else bx
        xhi = bx if ax < bx else ax
        ylo = ay if ay < by else by
        yhi = by if ay < by else ay
        for c in self._segment_cells(ax, ay, bx, by):
            for pidx in self.grid[c]:
                if self._stamp[pidx] == sid:
                    continue
                self._stamp[pidx] = sid
                if not self.piece_alive[pidx]:
                    continue
                p = self.pieces[pidx]
                if p.xmax < xlo or p.xmin > xhi or p.ymax < ylo or p.ymin > yhi:
                    continue
                if p.segment_enters(ax, ay, bx, by, eps):
                    return False
        return True

    def segment_enters_piece(self, pidx, ax, ay, bx, by):
        return self.pieces[pidx].segment_enters(ax, ay, bx, by, self.eps)

    def point_free(self, px, py):
        """True iff the point is in the (closed) polygonal free space."""
        i0, _, j0, _ = self._cell_range(px, px, py, py)
        for pidx in self.grid[j0 * self.ncell + i0]:
            if self.piece_alive[pidx] and self.pieces[pidx].contains_strict(px, py, self.eps):
                return False
        if not point_in_polygon(px, py, self.workspace):
            return False
        for o in self.obstacles:
            if point_in_polygon(px, py, o):
                return False
        return True

    def true_clearance(self, px, py):
        """Exact distance from a point to the original obstacle set (walls and polygons)."""
        best = polygon_point_dist(px, py, self.workspace)
        if not point_in_polygon(px, py, self.workspace):
            best = 0.0
        for o in self.obstacles:
            if point_in_polygon(px, py, o):
                return 0.0
            d = polygon_point_dist(px, py, o)
            if d < best:
                best = d
        return best

    # ------------------------------------------------------------------ dynamic discs
    def add_disc(self, cx, cy, R, ref):
        """Add a disc obstacle of radius R (the robot now parked at a goal, grown by r)."""
        node_ids, pidx = self._add_arc(cx, cy, R, 0.0, 2.0 * PI, ref, sector=False, kind="disc")
        self.discs.append((cx, cy, R, pidx))
        eps = self.eps
        piece = self.pieces[pidx]
        for nd in self.nodes:
            if nd.valid and piece.contains_strict(nd.x, nd.y, eps):
                nd.valid = False
        for u in node_ids:
            nd = self.nodes[u]
            if not self.point_free(nd.x, nd.y):
                nd.valid = False
        return node_ids, pidx

    def add_point_node(self, x, y, kind, ref):
        self.nodes.append(Node(x, y, None, None, kind=kind, ref=ref))
        return len(self.nodes) - 1
