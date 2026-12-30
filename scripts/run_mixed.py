"""Three AGVs and a G1 humanoid under the same master; optional GIF.

    MUJOCO_GL=egl PYTHONPATH=. python scripts/run_mixed.py --seed 0 --gif docs/mixed.gif
"""
import argparse
import itertools
import json
import math
import random

import mujoco
from PIL import Image, ImageDraw, ImageFont

from fleet import scene3d
from fleet.bus import LocalBus
from fleet.humanoid import Humanoid
from fleet.layout import Layout
from fleet.master import Master
from fleet.vehicle import Vehicle

p = argparse.ArgumentParser()
p.add_argument("--seed", type=int, default=0)
p.add_argument("--tasks", type=int, default=12)
p.add_argument("--limit", type=float, default=500.0)
p.add_argument("--gif")
p.add_argument("--every", type=float, default=1.0)
a = p.parse_args()

DT, W, H = 0.1, 800, 500
rng, layout, bus = random.Random(a.seed), Layout(), LocalBus()
master = Master(bus, layout)
agvs = [Vehicle(bus, layout, f"AGV{i + 1}", layout.parking[i]) for i in range(3)]
g1 = Humanoid(bus, layout, "G1", layout.parking[3], "".join(scene3d.agv(i) for i in range(3)), (W, H))
fleet = agvs + [g1]
for i, v in enumerate(fleet):
    master.register(v.serial, layout.parking[i])
model, data = g1.sim.model, g1.sim.data
delivered_by = {}

renderer = camera = None
if a.gif:
    renderer = mujoco.Renderer(model, H, W)
    camera = mujoco.MjvCamera()
    camera.lookat[:] = (7.5, 3.4, 0)
    camera.distance, camera.azimuth, camera.elevation = 19.0, 78, -57
font = ImageFont.load_default(size=16)
images, heading = [], [0.0] * 3


def frame(t):
    for name in ("tote_blue", "tote_handle", "tote_label"):   # ghost when empty, visual only
        model.material(name).rgba[3] = 1.0 if g1.loaded else 0.07
    for i, v in enumerate(agvs):
        mocap = model.body(f"agv_{i}").mocapid[0]
        dx, dy = data.mocap_pos[mocap][:2]
        if math.hypot(v.x - dx, v.y - dy) > .05:
            heading[i] = math.atan2(v.y - dy, v.x - dx)
        data.mocap_pos[mocap] = (v.x, v.y, 0)
        data.mocap_quat[mocap] = (math.cos(heading[i] / 2), 0, 0, math.sin(heading[i] / 2))
        model.geom(f"load_{i}").rgba[3] = 1 if v.loaded else 0
    mujoco.mj_forward(model, data)
    renderer.update_scene(data, camera)
    top = Image.fromarray(renderer.render())
    close = mujoco.MjvCamera()           # picture in picture that follows the robot
    close.lookat[:] = (g1.x, g1.y, .8)
    close.distance, close.azimuth, close.elevation = 3.4, math.degrees(g1.yaw) + 35, -18
    renderer.update_scene(data, close)
    inset = Image.fromarray(renderer.render()).resize((280, 175))
    top.paste(inset, (W - 290, H - 185))
    draw = ImageDraw.Draw(top)
    draw.rectangle((W - 290, H - 185, W - 10, H - 10), outline="white", width=2)
    done = sum(1 for x in master.tasks if x.done)
    carrying = "carrying" if g1.loaded else "empty"
    draw.rectangle((0, 0, W, 34), fill=(247, 247, 245))
    draw.text((14, 8), f"t = {t:3.0f} s     delivered {done}/{a.tasks}     G1 {carrying}",
              font=font, fill=(29, 33, 38))
    images.append(top)


min_gap, t = math.inf, 0.0
for tick in range(int(a.limit / DT)):
    t = tick * DT
    if len(master.tasks) < a.tasks and t >= len(master.tasks) * 6.0:
        master.add_task(rng.choice(layout.sources), rng.choice(layout.sinks))
    for v in fleet:
        v.step(DT)
        v.publish_state()
        for key, status in v.actions.items():
            if key.endswith("-drop") and status == "FINISHED":
                delivered_by[key] = v.serial
    master.step(t)
    min_gap = min(min_gap, *(math.hypot(u.x - w.x, u.y - w.y)
                             for u, w in itertools.combinations(fleet, 2)))
    if a.gif and tick % round(a.every / DT) == 0:
        frame(t)
    if len(master.tasks) == a.tasks and all(x.done for x in master.tasks):
        break

counts = {v.serial: list(delivered_by.values()).count(v.serial) for v in fleet}
print(json.dumps({"seed": a.seed, "done": sum(1 for x in master.tasks if x.done), "tasks": a.tasks,
                  "time_s": round(t, 1), "by_vehicle": counts, "g1_fell": g1.fell,
                  "g1_distance_m": round(g1.distance, 1), "rack_contact_steps": g1.contacts.steps,
                  "min_gap_m": round(min_gap, 2), "replans": master.replans}))
if images:
    palette = images[len(images) // 2].quantize(colors=160)
    images = [im.quantize(palette=palette, dither=Image.Dither.NONE) for im in images]
    images[0].save(a.gif, save_all=True, append_images=images[1:], duration=110, loop=0, optimize=True)
