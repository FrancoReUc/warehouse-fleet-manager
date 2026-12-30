"""Interactive session for the browser demo (runs under Pyodide)."""
import json
import random
from collections import deque

from .bus import LocalBus
from .layout import Layout
from .master import Master
from .vehicle import Vehicle

DT = 0.1
TASK_EVERY = 7.0   # s between automatic transports
MAX_QUEUE = 6


class Demo:
    def __init__(self, seed=0):
        self.layout, self.bus = Layout(), LocalBus()
        self.master, self.rng = Master(self.bus, self.layout), random.Random(seed)
        self.fleet = [Vehicle(self.bus, self.layout, f"AGV{i + 1}", p)
                      for i, p in enumerate(self.layout.parking)]
        self.orders, self.events = {}, deque(maxlen=40)
        self.tick, self.seen_done, self.seen_lost, self.replans = 0, set(), set(), 0
        for v in self.fleet:
            self.master.register(v.serial, v.last_node)
            self.bus.subscribe(f"{v.serial}/order", self._order)
        self.bus.subscribe("/instantActions", self._cancel)

    @property
    def t(self):
        return self.tick * DT

    def _event(self, kind, who=""):
        self.events.appendleft([round(self.t), kind, who])

    def _order(self, _topic, msg):
        self.orders[msg["serialNumber"]] = msg

    def _cancel(self, _topic, msg):
        self._event("cancel", msg["serialNumber"])

    def geometry(self):
        lay = self.layout
        return json.dumps({"pos": lay.pos, "edges": [[a, b] for a in lay.adj for b in lay.adj[a]],
                           "sources": lay.sources, "sinks": lay.sinks})

    def step(self, n):
        for _ in range(n):
            m = self.master
            if self.tick % round(TASK_EVERY / DT) == 0 and len(m.queue) < MAX_QUEUE:
                m.add_task(self.rng.choice(self.layout.sources), self.rng.choice(self.layout.sinks))
            for v in self.fleet:
                v.step(DT)
                v.publish_state()
            m.step(self.t)
            self.tick += 1
            for x in m.tasks:
                if x.done is not None and x.id not in self.seen_done:
                    self.seen_done.add(x.id)
                    self._event("delivered", x.id)
            for r in m.robots.values():
                if r.lost and r.serial not in self.seen_lost:
                    self.seen_lost.add(r.serial)
                    self._event("lost", r.serial)
            if m.replans > self.replans:
                self.replans = m.replans
                self._event("replan")
        return self.snapshot()

    def toggle_aisle(self, a, b):
        closed = self.master.closed_edges
        opening = (a, b) in closed
        (closed.discard if opening else closed.add)((a, b))
        self._event("open" if opening else "close", f"{a} - {b}")

    def toggle_vehicle(self, index):
        v = self.fleet[index]
        if v.failed:
            v.repair()
            self.master.restore(v.serial)
            self.seen_lost.discard(v.serial)
            self._event("repair", v.serial)
        else:
            v.failed = True
            self._event("fail", v.serial)

    def snapshot(self):
        m = self.master
        robots = []
        for v in self.fleet:
            r = m.robots[v.serial]
            state = ("lost" if r.lost else "failed" if v.failed else "holding" if r.holding
                     else "loaded" if v.loaded else "driving" if r.task else "idle")
            robots.append({"x": v.x, "y": v.y, "loaded": v.loaded, "failed": v.failed,
                           "state": state, "path": r.path, "released": r.released,
                           "goal": r.stops[0][0] if r.stops else ""})
        return json.dumps({"t": self.t, "robots": robots, "owner": m.owner,
                           "closed": sorted(m.closed_edges), "done": len(self.seen_done),
                           "queue": len(m.queue), "replans": m.replans,
                           "events": list(self.events)[:8]})

    def last_order(self, index):
        return json.dumps(self.orders.get(self.fleet[index].serial))
