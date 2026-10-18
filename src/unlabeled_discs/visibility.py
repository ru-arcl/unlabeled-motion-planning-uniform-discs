"""Incremental tangent-pruned visibility graph with deterministic Dijkstra."""
import heapq
import math

from .geometry import seg_len

__all__ = ["VisibilityGraph"]


class VisibilityGraph:
    def __init__(self, fs):
        self.fs = fs
        self.adj = []           # adj[u] = list of (v, length), kept sorted by v
        self.path_cache = {}    # (u, v) -> (length, [node ids])
        self.stats = {"edge_tests": 0, "edges": 0, "dijkstra_runs": 0, "cache_hits": 0}
        for u in range(len(fs.nodes)):
            self.adj.append([])
        self._connect_all(list(range(len(fs.nodes))))

    # ------------------------------------------------------------------ edges
    def _try_edge(self, u, v):
        nu = self.fs.nodes[u]
        nv = self.fs.nodes[v]
        dx = nv.x - nu.x
        dy = nv.y - nu.y
        if dx == 0.0 and dy == 0.0:
            return False
        if not nu.tangent_ok(dx, dy):
            return False
        if not nv.tangent_ok(dx, dy):
            return False
        self.stats["edge_tests"] += 1
        return self.fs.segment_free(nu.x, nu.y, nv.x, nv.y)

    def _connect_all(self, new_ids):
        """Connect every new node to every valid node (including other new nodes)."""
        fs = self.fs
        nodes = fs.nodes
        new_set = set(new_ids)
        for u in new_ids:
            if not nodes[u].valid:
                continue
            for v in range(len(nodes)):
                if v == u or not nodes[v].valid:
                    continue
                if v in new_set and v < u:
                    continue  # handled when v was the outer node
                if self._try_edge(u, v):
                    length = seg_len(nodes[u].x, nodes[u].y, nodes[v].x, nodes[v].y)
                    self.adj[u].append((v, length))
                    self.adj[v].append((u, length))
                    self.stats["edges"] += 1
        for u in range(len(nodes)):
            self.adj[u].sort(key=lambda e: e[0])

    def add_nodes(self, new_ids):
        while len(self.adj) < len(self.fs.nodes):
            self.adj.append([])
        self._connect_all(new_ids)

    def add_point(self, x, y, kind, ref):
        u = self.fs.add_point_node(x, y, kind, ref)
        self.add_nodes([u])
        return u

    def remove_node(self, u):
        self.fs.nodes[u].valid = False
        for v, _ in self.adj[u]:
            self.adj[v] = [e for e in self.adj[v] if e[0] != u]
        self.adj[u] = []
        self.path_cache = {k: p for k, p in self.path_cache.items() if k[0] != u and k[1] != u}

    def add_disc(self, cx, cy, R, ref):
        """Grow the obstacle set by a disc; drop blocked edges, cached paths and nodes."""
        fs = self.fs
        node_ids, pidx = fs.add_disc(cx, cy, R, ref)
        nodes = fs.nodes
        for u in range(len(self.adj)):
            if not self.adj[u]:
                continue
            if not nodes[u].valid:
                self.adj[u] = []
                continue
            keep = []
            for v, length in self.adj[u]:
                if nodes[v].valid and not fs.segment_enters_piece(pidx, nodes[u].x, nodes[u].y, nodes[v].x, nodes[v].y):
                    keep.append((v, length))
            self.adj[u] = keep
        new_cache = {}
        for key, (length, ids) in self.path_cache.items():
            ok = nodes[key[0]].valid and nodes[key[1]].valid
            if ok:
                for i in range(len(ids) - 1):
                    a = nodes[ids[i]]
                    b = nodes[ids[i + 1]]
                    if fs.segment_enters_piece(pidx, a.x, a.y, b.x, b.y):
                        ok = False
                        break
            if ok:
                new_cache[key] = (length, ids)
        self.path_cache = new_cache
        self.add_nodes(node_ids)
        return node_ids

    # ------------------------------------------------------------------ shortest paths
    def shortest_paths(self, src, targets):
        """Dijkstra from src until all targets are settled. Returns {t: (length, ids)}."""
        result = {}
        missing = [t for t in targets if (src, t) not in self.path_cache]
        for t in targets:
            if (src, t) in self.path_cache:
                result[t] = self.path_cache[(src, t)]
                self.stats["cache_hits"] += 1
        if not missing:
            return result
        self.stats["dijkstra_runs"] += 1
        n = len(self.adj)
        dist = [math.inf] * n
        pred = [-1] * n
        done = [False] * n
        dist[src] = 0.0
        heap = [(0.0, src)]
        remaining = set(missing)
        nodes = self.fs.nodes
        while heap and remaining:
            d, u = heapq.heappop(heap)
            if done[u] or d > dist[u]:
                continue
            done[u] = True
            remaining.discard(u)
            for v, length in self.adj[u]:
                if done[v] or not nodes[v].valid:
                    continue
                nd = d + length
                if nd < dist[v]:
                    dist[v] = nd
                    pred[v] = u
                    heapq.heappush(heap, (nd, v))
        for t in missing:
            if dist[t] == math.inf:
                result[t] = (math.inf, [])
                self.path_cache[(src, t)] = (math.inf, [])
                continue
            ids = []
            cur = t
            while cur != -1:
                ids.append(cur)
                cur = pred[cur]
            ids.reverse()
            result[t] = (dist[t], ids)
            self.path_cache[(src, t)] = (dist[t], ids)
        return result

    def coords(self, ids):
        return [(self.fs.nodes[i].x, self.fs.nodes[i].y) for i in ids]
