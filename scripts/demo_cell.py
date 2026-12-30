"""A PLC cell and the fleet working together, end to end.

Needs a PLC cell with the signals listed in fleet/plc.py (not included) and an MQTT broker.
The PLC runs in real time, the vehicles --speedup times faster.
PYTHONPATH=. python3 scripts/demo_cell.py --totes 3
"""
import argparse
import json
import random
import signal
import subprocess
import sys
import time

from fleet.layout import Layout
from fleet.master import Master
from fleet.mqtt_bus import MqttBus
from fleet.plc import PlcCell

p = argparse.ArgumentParser()
p.add_argument("--port", type=int, default=1883)
p.add_argument("--speedup", type=float, default=4.0)
p.add_argument("--totes", type=int, default=3, help="totes to ship before stopping")
p.add_argument("--tote-size", type=int, default=2, help="parts per tote")
p.add_argument("--kill-first", action="store_true", help="kill the vehicle sent for the first tote")
p.add_argument("--no-vehicles", action="store_true", help="nobody comes: the PLC must raise alarm 7")
p.add_argument("--trace", help="write a JSON trace")
a = p.parse_args()

signal.signal(signal.SIGTERM, lambda *_: sys.exit(1))   # so the cleanup below always runs
layout, rng, start = Layout(), random.Random(0), time.monotonic()
events, trace = [], []


def log(text):
    now = time.monotonic() - start
    events.append([round(now, 1), text])
    print(f"{now:6.1f} s  {text}", flush=True)


bus = MqttBus(a.port)
master = Master(bus, layout)
position = {}
bus.subscribe("/state", lambda _t, m: position.__setitem__(
    m["serialNumber"], [m["agvPosition"]["x"], m["agvPosition"]["y"], bool(m["loads"])]))
for i, home in enumerate(layout.parking):
    master.register(f"AGV{i + 1}", home)
count = 0 if a.no_vehicles else len(layout.parking)
procs = [subprocess.Popen([sys.executable, "-m", "fleet.node_vehicle", str(i + 1), str(a.port),
                           str(a.speedup)]) for i in range(count)]
cell = PlcCell(master, "N23", "N51", log=log)
try:
    while len(master.online) < count:
        bus.spin(0.05)
        if time.monotonic() - start > 15:
            raise SystemExit("vehicles did not connect")
    if cell.read()["tote_done"]:
        cell.write("tote_done", False)
    cell.write("tote_size", a.tote_size)
    shipped0 = cell.read()["totes_shipped"]
    if cell.values["alarm_code"]:
        cell.write("hmi_reset", True)
        time.sleep(0.5)
    while cell.read()["state"] != 0:   # the PLC ignores start while a pick is still finishing
        if time.monotonic() - start > 30:
            raise SystemExit(f"cell not idle: {cell.values}")
        time.sleep(0.2)
    cell.write("hmi_start", True)
    log(f"cell started, {a.tote_size} parts per tote")
    begin, last, killed, tick, alarm = time.monotonic(), None, not a.kill_first, 0, 0
    while time.monotonic() - begin < 240:
        bus.spin(0.02)
        t = (time.monotonic() - begin) * a.speedup
        if count and len(master.tasks) - len(cell.tasks) < t / 25:   # other traffic
            master.add_task(rng.choice(["N03", "N43"]), rng.choice(layout.sinks))
        cell.poll()
        v = cell.values
        if v["alarm_code"] != alarm:
            alarm = v["alarm_code"]
            log(f"PLC alarm {alarm}")
            if alarm == 7:
                break
        if not killed and cell.task:
            r = next((r for r in master.robots.values() if r.task is cell.task), None)
            if r:
                killed = True
                procs[int(r.serial[3:]) - 1].kill()
                log(f"killed {r.serial}, on its way to the cell")
        master.step(t)
        if a.trace and time.monotonic() - begin > tick * 0.2:
            tick += 1
            trace.append({"t": round(time.monotonic() - begin, 2), "wall": time.time(), "plc": dict(v), "agv": dict(position),
                          "lost": [r.serial for r in master.robots.values() if r.lost],
                          "cell_agv": next((r.serial for r in master.robots.values()
                                            if r.task in cell.tasks), None),
                          "delivered": sum(1 for x in cell.tasks if x.done)})
        if sum(1 for x in cell.tasks if x.done) >= a.totes:
            break
    else:
        log("time limit reached")
    v = cell.read()
    log(f"parts {v['picked']}, totes shipped by the PLC {v['totes_shipped'] - shipped0}, "
        f"delivered by the fleet {sum(1 for x in cell.tasks if x.done)}, alarm {v['alarm_code']}")
finally:
    cell.write("hmi_stop", True)
    cell.write("tote_size", 0)
    cell.close()
    for proc in procs:
        proc.kill()
        proc.wait()
if a.trace:
    with open(a.trace, "w") as f:
        json.dump({"events": events, "frames": trace}, f)
