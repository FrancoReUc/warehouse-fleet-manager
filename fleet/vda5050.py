"""The subset of VDA 5050 2.1 messages used here."""
from datetime import datetime, timezone
from itertools import count

VERSION = "2.1.0"
MANUFACTURER = "sim"
MAP_ID = "warehouse"
_header_ids = count()


def topic(serial, name):
    return f"uagv/v2/{MANUFACTURER}/{serial}/{name}"


def header(serial):
    now = datetime.now(timezone.utc).isoformat(timespec="milliseconds")
    return {"headerId": next(_header_ids), "timestamp": now.replace("+00:00", "Z"),
            "version": VERSION, "manufacturer": MANUFACTURER, "serialNumber": serial}


def action(action_id, action_type):
    return {"actionId": action_id, "actionType": action_type,
            "blockingType": "HARD", "actionParameters": []}


def cancel_order(serial, action_id):
    return {**header(serial), "actions": [action(action_id, "cancelOrder")]}


def connection(serial, state):
    """state: ONLINE, OFFLINE or CONNECTIONBROKEN (the MQTT last will)."""
    return {**header(serial), "connectionState": state}


def order(serial, order_id, update_id, layout, path, start_seq, released, actions):
    """path[:released] is the base (may be driven), the rest is the horizon."""
    nodes, edges = [], []
    for i, name in enumerate(path):
        seq = start_seq + 2 * i
        x, y = layout.pos[name]
        nodes.append({"nodeId": name, "sequenceId": seq, "released": i < released,
                      "nodePosition": {"x": x, "y": y, "mapId": MAP_ID},
                      "actions": actions.get(seq, [])})
        if i:
            edges.append({"edgeId": f"{path[i - 1]}-{name}", "sequenceId": seq - 1,
                          "released": i < released, "startNodeId": path[i - 1],
                          "endNodeId": name, "actions": []})
    return {**header(serial), "orderId": order_id, "orderUpdateId": update_id,
            "nodes": nodes, "edges": edges}
