"""Master plus four vehicle processes over a real broker; kills one vehicle mid-run.

Needs a broker on 127.0.0.1 (see README).  PYTHONPATH=. python3 scripts/demo_mqtt.py
"""
import argparse
import random
import subprocess
import sys
import time

from fleet.layout import Layout
from fleet.master import Master
from fleet.mqtt_bus import MqttBus

p = argparse.ArgumentParser()
p.add_argument("--port", type=int, default=1883)
p.add_argument("--speedup", type=float, default=4.0)
p.add_argument("--tasks", type=int, default=20)
p.add_argument("--kill-at", type=float, default=45.0, help="simulated seconds, 0 to disable")
p.add_argument("--seed", type=int, default=0)
a = p.parse_args()

layout, rng = Layout(), random.Random(a.seed)
bus = MqttBus(a.port)
master = Master(bus, layout)
for i, home in enumerate(layout.parking):
    master.register(f"AGV{i + 1}", home)
procs = [subprocess.Popen([sys.executable, "-m", "fleet.node_vehicle", str(i + 1),
                           str(a.port), str(a.speedup)]) for i in range(len(layout.parking))]
try:
    deadline = time.monotonic() + 15
    while len(master.online) < len(procs):
        bus.spin(0.05)
        if time.monotonic() > deadline:
            raise SystemExit("vehicles did not connect")
    start, t, killed, seen_lost = time.monotonic(), 0.0, None, False
    while t < 600:
        bus.spin(0.02)
        t = (time.monotonic() - start) * a.speedup
        if len(master.tasks) < a.tasks and t >= len(master.tasks) * 4.0:
            master.add_task(rng.choice(layout.sources), rng.choice(layout.sinks))
        if a.kill_at and killed is None and t >= a.kill_at:
            victim = next((r for r in master.robots.values() if r.task), None)
            if victim:
                killed = victim.serial
                procs[int(killed[3:]) - 1].kill()
                print(f"t={t:.0f}s killed {killed}")
        master.step(t)
        if killed and not seen_lost and master.robots[killed].lost:
            seen_lost = True
            print(f"t={t:.0f}s master marked {killed} as lost")
        if len(master.tasks) == a.tasks and all(x.done for x in master.tasks):
            break
    done = sum(1 for x in master.tasks if x.done)
    print(f"delivered {done}/{a.tasks} in {t:.0f} simulated s, {master.replans} replans")
finally:
    for proc in procs:
        proc.kill()
        proc.wait()
