"""Run a fleet on the warehouse graph and report KPIs.  python3 -m fleet.sim"""
import argparse
import itertools
import math
import random

from .bus import LocalBus
from .layout import Layout
from .master import Master
from .vehicle import Vehicle

DT = 0.1


def run(n_robots=4, n_tasks=20, interval=4.0, seed=0, fail_at=None, close_at=None,
        limit=900.0, on_step=None):
    rng = random.Random(seed)
    layout, bus = Layout(), LocalBus()
    master = Master(bus, layout)
    fleet = []
    for i in range(n_robots):
        v = Vehicle(bus, layout, f"AGV{i + 1}", layout.parking[i])
        master.register(v.serial, layout.parking[i])
        fleet.append(v)
    min_gap, t = math.inf, 0.0
    for tick in range(int(limit / DT)):
        t = tick * DT
        if len(master.tasks) < n_tasks and t >= len(master.tasks) * interval:
            master.add_task(rng.choice(layout.sources), rng.choice(layout.sinks))
        if fail_at is not None and abs(t - fail_at) < DT / 2:
            next((v for v in fleet if v.driving), fleet[0]).failed = True
        if close_at is not None and abs(t - close_at) < DT / 2:
            master.closed_edges.add(("N12", "N22"))
        for v in fleet:
            v.step(DT)
            v.publish_state()
        master.step(t)
        for a, b in itertools.combinations(fleet, 2):
            min_gap = min(min_gap, math.hypot(a.x - b.x, a.y - b.y))
        if on_step:
            on_step(t, fleet, master)
        if len(master.tasks) == n_tasks and all(x.done for x in master.tasks):
            break
    done = [x for x in master.tasks if x.done]
    dead = master.blocked()
    lost = {r.task.id for r in master.robots.values() if r.lost and r.task}
    stuck = [x for x in master.tasks if not x.done and not x.stranded and x.id not in lost
             and x.source not in dead and x.sink not in dead]
    return {"robots": n_robots, "done": len(done), "tasks": n_tasks, "time_s": round(t, 1),
            "per_hour": round(3600 * len(done) / t, 1) if t else 0.0,
            "mean_lead_s": round(sum(x.done - x.created for x in done) / len(done), 1) if done else None,
            "min_gap_m": round(min_gap, 2), "replans": master.replans,
            "distance_m": round(sum(v.distance for v in fleet)),
            "unexplained": len(stuck)}


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--robots", type=int, default=4)
    p.add_argument("--tasks", type=int, default=20)
    p.add_argument("--seed", type=int, default=0)
    p.add_argument("--fail-at", type=float)
    p.add_argument("--close-at", type=float)
    a = p.parse_args()
    print(run(a.robots, a.tasks, seed=a.seed, fail_at=a.fail_at, close_at=a.close_at))
