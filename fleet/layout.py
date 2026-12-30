"""Warehouse graph: one-way aisles plus dead-end parking spurs."""
import heapq
import math

SPACING = 3.0
COLS, ROWS = 6, 4


class Layout:
    def __init__(self):
        self.pos, self.adj = {}, {}
        for c in range(COLS):
            for r in range(ROWS):
                self._node(f"N{c}{r}", c * SPACING, r * SPACING)
        for r in range(ROWS):  # even rows drive east, odd rows west
            for c in range(COLS - 1):
                a, b = f"N{c}{r}", f"N{c + 1}{r}"
                self._edge(a, b) if r % 2 == 0 else self._edge(b, a)
        for c in range(COLS):  # even columns drive south, odd columns north
            for r in range(ROWS - 1):
                a, b = f"N{c}{r}", f"N{c}{r + 1}"
                self._edge(b, a) if c % 2 == 0 else self._edge(a, b)
        self.parking = []
        for i, c in enumerate((1, 2, 3, 4)):
            p = f"P{i + 1}"
            self._node(p, c * SPACING, -SPACING)
            self._edge(p, f"N{c}0")
            self._edge(f"N{c}0", p)
            self.parking.append(p)
        self.sources = ["N03", "N23", "N43"]
        self.sinks = ["N11", "N32", "N51"]

    def _node(self, name, x, y):
        self.pos[name] = (x, y)
        self.adj[name] = []

    def _edge(self, a, b):
        self.adj[a].append(b)

    def length(self, a, b):
        return math.dist(self.pos[a], self.pos[b])

    def route(self, start, goal, avoid_nodes=(), closed_edges=(), reverse=False):
        """Shortest path as node ids, or None. reverse allows wrong-way edges at 5x cost."""
        queue, seen = [(0.0, [start])], set()
        while queue:
            cost, path = heapq.heappop(queue)
            node = path[-1]
            if node == goal:
                return path
            if node in seen:
                continue
            seen.add(node)
            steps = [(n, 1.0) for n in self.adj[node]]
            if reverse:
                steps += [(n, 5.0) for n, out in self.adj.items()
                          if node in out and n not in self.adj[node]]
            for nxt, factor in steps:
                if nxt in avoid_nodes or {(node, nxt), (nxt, node)} & set(closed_edges):
                    continue
                if nxt.startswith("P") and nxt != goal:
                    continue
                heapq.heappush(queue, (cost + factor * self.length(node, nxt), path + [nxt]))
        return None
