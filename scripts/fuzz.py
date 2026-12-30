"""Random operator abuse: close and open aisles, kill and repair vehicles.

After 300 s everything is opened and repaired; then every transport must be delivered.
PYTHONPATH=. python3 scripts/fuzz.py --runs 500
"""
import argparse
import itertools
import math
import random
import traceback
from concurrent.futures import ProcessPoolExecutor

from fleet.bus import LocalBus
from fleet.layout import Layout
from fleet.master import Master
from fleet.vehicle import Vehicle

DT = 0.1


def one(seed):
    try:
        return seed, *_one(seed)
    except Exception:
        return seed, False, traceback.format_exc(limit=-3)


def _one(seed):
    rng, layout, bus = random.Random(seed), Layout(), LocalBus()
    master = Master(bus, layout)
    fleet = [Vehicle(bus, layout, f"AGV{i + 1}", p) for i, p in enumerate(layout.parking)]
    for v in fleet:
        master.register(v.serial, v.last_node)
    aisles = [(a, b) for a, out in layout.adj.items() for b in out if a[0] == b[0] == "N"]
    gap, worst = math.inf, 6 if seed % 2 else 25   # odd seeds: moderate, even: most aisles shut
    for tick in range(15000):
        t = tick * DT
        if tick % 60 == 0 and len(master.tasks) < 25:
            master.add_task(rng.choice(layout.sources), rng.choice(layout.sinks))
        if t < 300 and tick % 100 == 50:
            what = rng.choice(("close", "open", "kill", "repair"))
            if what == "close" and len(master.closed_edges) < worst:
                master.closed_edges.add(rng.choice(aisles))
            elif what == "open" and master.closed_edges:
                master.closed_edges.discard(rng.choice(sorted(master.closed_edges)))
            elif what == "kill":
                rng.choice(fleet).failed = True
        if t < 300 and tick % 100 == 0 or t >= 300:
            for v in fleet:
                if v.failed and (t >= 300 or rng.random() < .3):
                    v.repair()
                    master.restore(v.serial)
        if t >= 300:
            master.closed_edges.clear()
        for v in fleet:
            v.step(DT)
            v.publish_state()
        master.step(t)
        for v in fleet:  # the node a vehicle stands on must be reserved for it, dead or alive
            near = min(layout.pos, key=lambda n: math.dist(layout.pos[n], (v.x, v.y)))
            if master.owner.get(near) != v.serial:
                return False, f"t {t:.1f} {v.serial} on {near} held by {master.owner.get(near)}"
        gap = min(gap, *(math.hypot(a.x - b.x, a.y - b.y)
                         for a, b in itertools.combinations(fleet, 2)))
        if len(master.tasks) == 25 and all(x.done for x in master.tasks):
            break
    left = [x.id for x in master.tasks if not x.done]
    return not left and gap > 1.0, f"left {left} gap {gap:.2f} t {t:.0f}"


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--runs", type=int, default=300)
    p.add_argument("--first", type=int, default=0)
    p.add_argument("--workers", type=int, default=12)
    a = p.parse_args()
    with ProcessPoolExecutor(a.workers) as pool:
        results = list(pool.map(one, range(a.first, a.first + a.runs), chunksize=4))
    bad = [r for r in results if not r[1]]
    print(f"clean {len(results) - len(bad)}/{len(results)}")
    for seed, _, why in bad[:5]:
        print(seed, why)
