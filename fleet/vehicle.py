"""Simulated AGV that follows VDA 5050 orders and reports its state."""
import math

from . import vda5050

SPEED = 1.0          # m/s
ACTION_TIME = 3.0    # s for a pick or drop


class Vehicle:
    def __init__(self, bus, layout, serial, home):
        self.bus, self.layout, self.serial = bus, layout, serial
        self.x, self.y = layout.pos[home]
        self.last_node, self.last_seq = home, 0
        self.order_id, self.update_id = "", 0
        self.nodes = []          # still to be reached
        self.actions = {}        # actionId -> status
        self.pending = []        # actions of the current node
        self.action_left = 0.0
        self.loaded, self.driving, self.failed = False, False, False
        self.distance = 0.0
        bus.subscribe(f"{serial}/order", self.on_order)
        bus.subscribe(f"{serial}/instantActions", self.on_instant)

    def on_instant(self, _topic, msg):
        """cancelOrder, only ever sent while the vehicle stands still."""
        if not self.failed and any(a["actionType"] == "cancelOrder" for a in msg["actions"]):
            self.nodes, self.pending, self.actions = [], [], {}

    def on_order(self, _topic, msg):
        if self.failed:
            return
        new = msg["orderId"] != self.order_id
        if not new and msg["orderUpdateId"] <= self.update_id:
            return
        nodes = msg["nodes"]
        if new:
            self.order_id, self.actions = msg["orderId"], {}
            self.last_seq = nodes[0]["sequenceId"]
            self.nodes = nodes[1:]
            self._queue(nodes[0])
        else:  # stitch: replace everything after the first node of the update
            stitch = nodes[0]["sequenceId"]
            self.nodes = [n for n in self.nodes if n["sequenceId"] <= stitch] + nodes[1:]
            for n in self.nodes:
                if n["sequenceId"] == stitch:
                    n["released"] = True
        self.update_id = msg["orderUpdateId"]

    def repair(self):
        """Back in service, empty, standing on the last node it reported."""
        self.x, self.y = self.layout.pos[self.last_node]
        self.order_id, self.nodes, self.pending, self.actions = "", [], [], {}
        self.failed = self.loaded = self.driving = False

    def _queue(self, node):
        for a in node["actions"]:
            self.actions[a["actionId"]] = "WAITING"
            self.pending.append(a)

    def step(self, dt):
        if self.failed:
            return
        self.driving = False
        if self.pending:
            act = self.pending[0]
            if self.actions[act["actionId"]] == "WAITING":
                self.actions[act["actionId"]] = "RUNNING"
                self.action_left = ACTION_TIME
            self.action_left -= dt
            if self.action_left <= 0:
                self.actions[act["actionId"]] = "FINISHED"
                self.loaded = act["actionType"] == "pick"
                self.pending.pop(0)
        elif self.nodes and self.nodes[0]["released"]:
            node = self.nodes[0]
            tx, ty = node["nodePosition"]["x"], node["nodePosition"]["y"]
            gap, move = math.hypot(tx - self.x, ty - self.y), SPEED * dt
            self.driving = True
            if gap <= move:
                self.x, self.y = tx, ty
                self.distance += gap
                self.last_node, self.last_seq = node["nodeId"], node["sequenceId"]
                self.nodes.pop(0)
                self._queue(node)
            else:
                self.x += (tx - self.x) / gap * move
                self.y += (ty - self.y) / gap * move
                self.distance += move

    def publish_state(self):
        if self.failed:
            return
        self.bus.publish(vda5050.topic(self.serial, "state"), {
            **vda5050.header(self.serial),
            "orderId": self.order_id, "orderUpdateId": self.update_id,
            "lastNodeId": self.last_node, "lastNodeSequenceId": self.last_seq,
            "nodeStates": [{"nodeId": n["nodeId"], "sequenceId": n["sequenceId"],
                            "released": n["released"]} for n in self.nodes],
            "edgeStates": [], "driving": self.driving,
            "agvPosition": {"x": self.x, "y": self.y, "theta": 0.0,
                            "mapId": vda5050.MAP_ID, "positionInitialized": True},
            "actionStates": [{"actionId": k, "actionStatus": v} for k, v in self.actions.items()],
            "loads": [{"loadType": "tote"}] if self.loaded else [],
            "batteryState": {"batteryCharge": 100.0, "charging": False},
            "operatingMode": "AUTOMATIC", "errors": [],
            "safetyState": {"eStop": "NONE", "fieldViolation": False},
        })
