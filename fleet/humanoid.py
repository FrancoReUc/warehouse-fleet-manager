"""A Unitree G1 as a VDA 5050 vehicle: walks with NVIDIA SONIC in MuJoCo.

Needs the humanoid-tote-carry-ros2 checkout (env HUMANOID_REPO) with its SONIC models, and the
Python environment of that project.
"""
import math
import os
import re
import sys
from dataclasses import replace
from pathlib import Path

import mujoco
import numpy as np

from . import scene3d, vda5050
from .vehicle import ACTION_TIME, Vehicle

REPO = Path(os.environ.get("HUMANOID_REPO", Path.home() / "humanoid-tote-carry-ros2"))
sys.path[:0] = [str(REPO / "src"), str(REPO / "scripts")]

import eval_agv_avoidance as ev          # noqa: E402
import eval_sonic_baseline as es         # noqa: E402
from g1_tote_carry import policy_interface as pi  # noqa: E402
from g1_tote_carry import sonic_task as st        # noqa: E402

WALK, TURN_WALK = 0.6, 0.3     # m/s asked from SONIC, straight and in a sharp turn
REACHED = 0.45                 # m from a node that counts as passing it


class Contacts:
    """Counts control-rate contacts of the robot or tote with a rack."""

    def __init__(self, model, data):
        self.model, self.data, self.steps = model, data, 0
        root = model.body_rootid[model.body("pelvis").id]
        self.robot = {g for g in range(model.ngeom)
                      if model.body_rootid[model.geom_bodyid[g]] == root
                      or model.geom_bodyid[g] == model.body("tote").id}
        self.racks = {g for g in range(model.ngeom) if model.geom(g).name.startswith("rack")}

    def update(self, _t, _dt=None):
        for c in self.data.contact[:self.data.ncon]:
            pair = {int(c.geom1), int(c.geom2)}
            if pair & self.robot and pair & self.racks:
                self.steps += 1
                return


def load_simulation(layout, extra_bodies, size):
    """The carry scene of the humanoid repo with its aisle swapped for our warehouse."""
    xml = ev.AGV_SCENE.read_text()
    head, world = xml.split("<worldbody>", 1)
    world = world.split("</worldbody>", 1)[0]
    lights = "".join(re.findall(r"<attach\b[^>]*/>", world))  # brings the G1
    lights += '<light pos="0 -5 20" dir=".2 .3 -1" directional="true" diffuse=".45 .45 .45" specular="0 0 0"/>'
    bodies = "".join(b for b in re.findall(r'<body name="(?:tote|pallet|agv)".*?</body>', world, re.S))
    floor = '<geom name="floor" type="plane" size="30 30 0.05" rgba=".45 .46 .48 1"/>'
    tail = xml.split("</worldbody>", 1)[1]
    size_attrs = f'offwidth="{size[0]}" offheight="{size[1]}"'
    if "<global" in head:
        head = re.sub(r'\s+off(?:width|height)="\d+"', "", head)
        head = head.replace("<global", f"<global {size_attrs}", 1)
    else:
        head = head.replace("<visual>", f"<visual><global {size_attrs}/>", 1)
    scene = REPO / "assets" / f"_fleet_scene_{os.getpid()}.xml"   # includes resolve relative to this folder
    scene.write_text(head + "<worldbody>" + lights + floor + bodies
                     + scene3d.warehouse(layout, solid_racks=True) + extra_bodies
                     + "</worldbody>" + tail)
    original = ev.AGV_SCENE
    ev.AGV_SCENE = scene
    try:
        far = replace(ev.DEFAULT, pallet_x=-60.0, pallet_y=-60.0, agv_y=-70.0)
        return ev.AgvCarrySimulation(far, ev.TOTE_MASS)
    finally:
        ev.AGV_SCENE = original
        scene.unlink()


class Humanoid(Vehicle):
    def __init__(self, bus, layout, serial, home, extra_bodies="", size=(800, 500)):
        super().__init__(bus, layout, serial, home)
        self.sim = load_simulation(layout, extra_bodies, size)
        es.apply_gains(self.sim)
        self.sim.reset()
        d = self.sim.data
        d.qpos[0:2] = layout.pos[home]
        d.qpos[3:7] = [math.cos(math.pi / 4), 0, 0, math.sin(math.pi / 4)]  # facing north
        mujoco.mj_forward(self.sim.model, d)
        self.sim.place_tote()
        mujoco.mj_forward(self.sim.model, d)
        self.task = st.SonicTask(es.sc.SonicController(es.DEFAULT_MODELS))
        self.task.reset(d.qpos[:es.sc.QPOS_DIM])
        self.contacts = Contacts(self.sim.model, d)
        self.yaw, self.fell = math.pi / 2, False

    def _command(self):
        """[vx, vy, wz] toward the next released node, zeros when there is none."""
        if self.pending or not self.nodes or not self.nodes[0]["released"]:
            return np.zeros(3, dtype=np.float32)
        p = self.nodes[0]["nodePosition"]
        error = math.atan2(p["y"] - self.y, p["x"] - self.x) - self.yaw
        error = math.atan2(math.sin(error), math.cos(error))
        speed = WALK if abs(error) < 0.6 else TURN_WALK
        return np.array([speed, 0.0, np.clip(1.5 * error, -0.8, 0.8)], dtype=np.float32)

    def step(self, dt):
        if self.failed:
            return
        sim, d = self.sim, self.sim.data
        self.driving = False
        for _ in range(int(round(dt / pi.CONTROL_DT))):
            command = self._command()
            targets = self.task.targets(
                d.qpos[:es.sc.QPOS_DIM], d.qvel[6:6 + es.sc.NUM_JOINTS],
                d.sensordata[sim.gyro:sim.gyro + 3], d.qpos[3:7], command)
            es.step_sonic(sim, targets, self.contacts)
            old = (self.x, self.y)
            self.x, self.y = float(d.qpos[0]), float(d.qpos[1])
            self.yaw = ev.yaw_from_quat(d.qpos[3:7])
            self.distance += math.hypot(self.x - old[0], self.y - old[1])
            self.driving = self.driving or bool(command[0])
            if sim.fallen():
                self.failed = self.fell = True
                return
            self._progress()
        if self.pending:
            self._act(dt)

    def _progress(self):
        if self.pending or not self.nodes or not self.nodes[0]["released"]:
            return
        node = self.nodes[0]
        p = node["nodePosition"]
        dx, dy = p["x"] - self.x, p["y"] - self.y
        gap = math.hypot(dx, dy)
        behind = dx * math.cos(self.yaw) + dy * math.sin(self.yaw) < 0
        if gap < REACHED or (gap < 0.8 and behind):
            self.last_node, self.last_seq = node["nodeId"], node["sequenceId"]
            self.nodes.pop(0)
            self._queue(node)

    def _act(self, dt):
        act = self.pending[0]
        if self.actions[act["actionId"]] == "WAITING":
            self.actions[act["actionId"]] = "RUNNING"
            self.action_left = ACTION_TIME
        self.action_left -= dt
        if self.action_left <= 0:
            self.actions[act["actionId"]] = "FINISHED"
            self.loaded = act["actionType"] == "pick"
            self.pending.pop(0)
