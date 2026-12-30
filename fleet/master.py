"""Master control: assigns transports, routes vehicles and reserves nodes."""
import random
from dataclasses import dataclass, field

from . import vda5050

LOOKAHEAD = 2        # nodes released ahead of the vehicle
REPLAN_AFTER = 5.0   # s blocked before trying another route
LOST_AFTER = 3.0     # s without a state message
YIELD_TIME = 6.0     # s a vehicle stays aside after making way


@dataclass
class Task:
    id: str
    source: str
    sink: str
    created: float
    picked: bool = False
    done: float | None = None
    stranded: bool = False  # tote on a vehicle that cannot deliver it


@dataclass
class Robot:
    serial: str
    home: str
    node: str
    order_id: str = ""
    update_id: int = 0
    path: list = field(default_factory=list)   # from the current node onwards
    seq: int = 0                               # sequenceId of path[0]
    released: int = 1                          # len of base inside path
    stops: list = field(default_factory=list)  # (node, action or None), in order
    task: Task | None = None
    last_seen: float = 0.0
    waiting: float = 0.0
    lost: bool = False
    holding: bool = False   # carries a stranded tote, needs an operator
    returning: str = ""     # pick station a tote is being taken back to
    pause: float = 0.0      # no new nodes before this time
    retries: int = 0        # replans since the vehicle last moved


class Master:
    def __init__(self, bus, layout):
        self.bus, self.layout = bus, layout
        self.robots, self.tasks, self.queue = {}, [], []
        self.owner = {}              # node -> serial
        self.closed_edges = set()
        self.rng = random.Random(0)
        self.now, self.orders, self.replans = 0.0, 0, 0
        bus.subscribe("/state", self.on_state)
        bus.subscribe("/connection", self.on_connection)
        self.online = set()

    def register(self, serial, home):
        self.robots[serial] = Robot(serial, home, home)
        self.owner[home] = serial

    def add_task(self, source, sink):
        task = Task(f"T{len(self.tasks) + 1}", source, sink, self.now)
        self.tasks.append(task)
        self.queue.append(task)
        return task

    def on_connection(self, _topic, msg):
        serial = msg["serialNumber"]
        if msg["connectionState"] == "ONLINE":
            self.online.add(serial)
            if serial in self.robots:  # may follow a retained last will from an earlier run
                self.robots[serial].last_seen = self.now
        elif serial in self.robots:
            self.online.discard(serial)
            self.robots[serial].last_seen = -LOST_AFTER - 1.0  # lost on the next step

    def on_state(self, _topic, msg):
        r = self.robots[msg["serialNumber"]]
        r.last_seen = self.now
        if msg["orderId"] != r.order_id or not r.path:
            return
        passed = (msg["lastNodeSequenceId"] - r.seq) // 2
        for node in r.path[:passed + 1]:
            if r.stops and node == r.stops[0][0]:
                r.stops.pop(0)
        if passed > 0:
            for node in r.path[:passed]:
                if node not in r.path[passed:r.released]:
                    self._free(node, r)
            r.path, r.seq = r.path[passed:], msg["lastNodeSequenceId"]
            r.released -= passed
            r.node, r.retries = msg["lastNodeId"], 0
        done = {a["actionId"] for a in msg["actionStates"] if a["actionStatus"] == "FINISHED"}
        if r.task:
            r.task.picked = r.task.picked or f"{r.task.id}-pick" in done
        if not msg["nodeStates"] and len(done) == len(msg["actionStates"]):
            if r.task and r.returning and f"{r.task.id}-return" in done:
                r.task.picked, r.task.source = False, r.returning
                self.queue.append(r.task)
                r.task, r.returning = None, ""
            elif r.task and f"{r.task.id}-drop" in done:
                r.task.done = self.now
                r.task = None
            r.order_id, r.path = "", []

    def _free(self, node, r):
        if self.owner.get(node) == r.serial:
            del self.owner[node]

    def blocked(self):
        """Nodes held by vehicles we lost contact with."""
        lost = {r.serial for r in self.robots.values() if r.lost}
        return {n for n, serial in self.owner.items() if serial in lost}

    def route(self, start, goal, avoid=()):
        avoid = set(avoid) | self.blocked()
        if goal in self.blocked():
            return None
        return (self.layout.route(start, goal, avoid, self.closed_edges)
                or self.layout.route(start, goal, avoid, self.closed_edges, reverse=True))

    def _plan(self, r, avoid=()):
        """Route from the last released node through the stops not covered yet."""
        base = r.path[:r.released]
        pending = [n for n, _ in r.stops]
        for node in base:
            if pending and node == pending[0]:
                pending.pop(0)
        path = list(base)
        for stop in pending:
            leg = self.route(path[-1], stop, set(avoid) - {stop})
            if leg is None:
                return None
            path += leg[1:]
        return path

    def _actions(self, r):
        """sequenceId -> actions, matching the stops to the path in order."""
        out, pending = {}, list(r.stops)
        for i, node in enumerate(r.path):
            while pending and node == pending[0][0]:
                act = pending.pop(0)[1]
                if act:
                    out.setdefault(r.seq + 2 * i, []).append(act)
        return out

    def _start_order(self, r, stops, path=None):
        self.orders += 1
        r.order_id, r.update_id = f"O{self.orders}", 0
        r.path, r.seq, r.released, r.waiting = [r.node], 0, 1, 0.0
        r.stops = stops
        r.path = path or self._plan(r)
        self._send(r, 0)

    def _send(self, r, stitch):
        """Send the order from path[stitch], the last node the vehicle knows as released."""
        self.bus.publish(vda5050.topic(r.serial, "order"), vda5050.order(
            r.serial, r.order_id, r.update_id, self.layout, r.path[stitch:],
            r.seq + 2 * stitch, r.released - stitch, self._actions(r)))

    def _resume_held(self):
        """Deliver a tote that was stuck on its vehicle once the drop is reachable again."""
        for r in self.robots.values():
            if r.holding and not r.order_id and not r.lost and self.route(r.node, r.task.sink):
                r.holding = r.task.stranded = False
                self._start_order(r, [(r.task.sink, vda5050.action(f"{r.task.id}-drop", "drop"))])

    def restore(self, serial):
        """An operator put the vehicle back, empty, on its last node."""
        r = self.robots[serial]
        for node in [n for n, s in self.owner.items() if s == serial and n != r.node]:
            del self.owner[node]
        if r.task:
            r.task.picked = r.task.stranded = False
            self.queue.insert(0, r.task)
        r.task, r.order_id, r.path, r.stops, r.returning = None, "", [], [], ""
        r.lost = r.holding = False
        r.last_seen, r.waiting, r.retries = self.now, 0.0, 0

    def _assign(self):
        for task in list(self.queue):
            idle = [r for r in self.robots.values()
                    if not r.order_id and not r.lost and not r.holding]
            if not idle:
                break
            if not self.route(task.source, task.sink):
                continue
            legs = {r.serial: self.route(r.node, task.source) for r in idle}
            able = [r for r in idle if legs[r.serial]]
            if not able:
                continue
            r = min(able, key=lambda r: len(legs[r.serial]))
            self.queue.remove(task)
            r.task = task
            self._start_order(r, [(task.source, vda5050.action(f"{task.id}-pick", "pick")),
                                  (task.sink, vda5050.action(f"{task.id}-drop", "drop"))])
        for r in self.robots.values():
            if not r.order_id and not r.lost and r.node not in self.layout.parking:
                self._park(r)

    def _park(self, r):
        """Send an idle vehicle to the nearest parking spot nobody holds or heads for."""
        taken = set(self.owner) | {o.path[-1] for o in self.robots.values() if o.path}
        routes = [self.route(r.node, p) for p in self.layout.parking if p not in taken]
        routes = [path for path in routes if path]
        if routes:
            best = min(routes, key=len)
            self._start_order(r, [(best[-1], None)], best)

    def _yield(self, r):
        """Step onto any free neighbour, even against the traffic direction, then carry on."""
        here, dead = r.path[0], self.blocked()
        free = [n for n in self.layout.pos
                if (n in self.layout.adj[here] or here in self.layout.adj[n])
                and n not in self.owner and n not in dead and not n.startswith("P")
                and not {(here, n), (n, here)} & self.closed_edges]
        if not free:
            return None
        path = [here, self.rng.choice(free)]
        for stop, _ in r.stops:
            leg = self.route(path[-1], stop)
            if leg is None:
                return None
            path += leg[1:]
        return path

    def _clear_idle(self):
        """A parked-nowhere vehicle moves out of the way if somebody is stuck behind it."""
        wanted = {r.path[1] for r in self.robots.values()
                  if not r.lost and len(r.path) > 1 and r.released == 1 and r.waiting > REPLAN_AFTER / 2}
        for r in self.robots.values():
            if r.order_id or r.lost or r.node not in wanted:
                continue
            r.path, r.stops = [r.node], []
            path = self._yield(r)
            if path:
                self._start_order(r, [(path[1], None)], path)

    def _cancel(self, r):
        self.bus.publish(vda5050.topic(r.serial, "instantActions"),
                         vda5050.cancel_order(r.serial, f"{r.order_id}-cancel"))
        for node in r.path[1:r.released]:
            self._free(node, r)
        r.order_id, r.path, r.stops = "", [], []
        if r.task:
            if not r.task.picked:
                self.queue.insert(0, r.task)
                r.task = None
                return
            # the drop is out of reach: take the tote back to a pick station
            routes = [self.route(r.node, s) for s in self.layout.sources]
            routes = [path for path in routes if path]
            if routes:
                best = min(routes, key=len)
                r.returning = best[-1]
                self._start_order(r, [(best[-1], vda5050.action(f"{r.task.id}-return", "drop"))], best)
            else:
                r.task.stranded = r.holding = True
                r.returning = ""

    def _deadlocks(self, r, node):
        """Would reserving node close a cycle of vehicles waiting for each other?"""
        current, index, seen = r, r.released + 1, set()
        while index < len(current.path):
            wanted = current.path[index]
            serial = r.serial if wanted == node else self.owner.get(wanted)
            if serial is None or serial == current.serial:
                return False
            if serial == r.serial:
                return True
            if serial in seen:
                return False
            seen.add(serial)
            current = self.robots[serial]
            index = current.released
        return False

    def _release(self, r, dt):
        blocked = None
        changed, stitch = False, r.released - 1
        while self.now >= r.pause and r.released < len(r.path) and r.released <= LOOKAHEAD:
            node = r.path[r.released]
            edge = (r.path[r.released - 1], node)
            if (self.owner.get(node, r.serial) != r.serial or edge in self.closed_edges
                    or (node not in self.owner and self._deadlocks(r, node))):
                blocked = node
                break
            self.owner[node] = r.serial
            r.released += 1
            changed = True
        stuck = blocked is not None and r.released == 1
        r.waiting = r.waiting + dt if stuck else 0.0
        closed = any((a, b) in self.closed_edges for a, b in zip(r.path, r.path[1:]))
        dead = self.blocked()
        if (dead or self.closed_edges) and r.released == 1 and self._plan(r) is None:
            self._cancel(r)
            return
        if closed or dead & set(r.path[r.released:]) or r.waiting > REPLAN_AFTER:
            avoid = {blocked} if blocked and r.waiting > REPLAN_AFTER else set()
            new = self._plan(r, avoid)
            if r.released == 1 and r.waiting > REPLAN_AFTER:
                r.retries += 1
                aside = None
                if new is None or new == r.path or r.retries > 2:
                    aside = self._yield(r)
                if aside:  # take that one node and leave the rest to the others for a while
                    new, changed = aside, True
                    self.owner[new[1]] = r.serial
                    r.released = 2
                    r.pause = self.now + YIELD_TIME * self.rng.uniform(1.0, 2.0)
            r.waiting = 0.0
            if new and new != r.path:
                r.path = new
                self.replans += 1
                changed = True
        if changed:
            r.update_id += 1
            self._send(r, stitch)

    def _check_lost(self):
        for r in self.robots.values():
            if r.lost or self.now - r.last_seen <= LOST_AFTER:
                continue
            r.lost = True
            # it is between its last node and the next one: keep those two, free the rest
            for node in set(r.path[2:r.released]) - set(r.path[:2]):
                self._free(node, r)
            r.released = min(r.released, 2)
            if r.task and not r.task.picked:
                self.queue.insert(0, r.task)
                r.task = None

    def step(self, now):
        dt, self.now = now - self.now, now
        self._check_lost()
        self._resume_held()
        self._assign()
        self._clear_idle()
        for r in self.robots.values():
            if r.order_id and not r.lost:
                self._release(r, dt)
