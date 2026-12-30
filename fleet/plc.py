"""OPC UA link to a PLC cell that requests a transport when its tote is full (needs asyncua).

Handshake: the PLC sets tote_request; once the tote is on a vehicle this side sets tote_done;
the PLC drops the request; this side drops tote_done.
"""
import time

from asyncua import ua
from asyncua.sync import Client

URL = "opc.tcp://127.0.0.1:4840/openplc/opcua"
POLL = 0.2   # s
READ = ("state", "alarm_code", "picked", "in_tote", "tote_size", "totes_shipped",
        "tote_request", "tote_done")


class PlcCell:
    def __init__(self, master, station, sink, url=URL, log=print):
        self.master, self.station, self.sink, self.log = master, station, sink, log
        self.client = Client(url, timeout=2)
        self.client.connect()
        self.nodes = {n: self._node(n) for n in READ}
        self.task, self.values, self.tasks, self.next = None, {}, [], 0.0

    def _node(self, name):
        return self.client.get_node(ua.NodeId.from_string(f"ns=2;s=PLC.cell.{name}"))

    def write(self, name, value):
        kind = ua.VariantType.Boolean if isinstance(value, bool) else ua.VariantType.Int16
        self._node(name).write_value(value, kind)

    def read(self):
        self.values = dict(zip(READ, self.client.read_values(list(self.nodes.values()))))
        return self.values

    def poll(self):
        """Call often; talks to the PLC at most every POLL seconds."""
        if time.monotonic() < self.next:
            return
        self.next = time.monotonic() + POLL
        v = self.read()
        if v["tote_request"] and self.task is None and not v["tote_done"]:
            self.task = self.master.add_task(self.station, self.sink)
            self.tasks.append(self.task)
            self.log(f"PLC requests a transport -> {self.task.id}")
        elif v["tote_request"] and self.task and self.task.picked and not v["tote_done"]:
            self.write("tote_done", True)
            self.log(f"{self.task.id} is on a vehicle, PLC released")
        elif not v["tote_request"] and v["tote_done"]:
            self.write("tote_done", False)
            self.task = None

    def close(self):
        self.client.disconnect()
