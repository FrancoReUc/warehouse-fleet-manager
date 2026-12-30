"""Same interface as LocalBus, over MQTT. Single threaded: call spin() to receive."""
import json

import paho.mqtt.client as mqtt

from . import schema, vda5050


class MqttBus:
    def __init__(self, port=1883, serial=None):
        """With a serial, announce that vehicle and leave a last will for it."""
        self.serial, self.handlers = serial, []
        self.client = mqtt.Client(mqtt.CallbackAPIVersion.VERSION2)
        self.client.on_connect = self._connected
        self.client.on_message = self._message
        if serial:
            will = vda5050.connection(serial, "CONNECTIONBROKEN")
            self.client.will_set(vda5050.topic(serial, "connection"), json.dumps(will),
                                 qos=1, retain=True)
        self.client.connect("127.0.0.1", port, keepalive=5)
        self.ready = False
        while not self.ready:
            self.spin(0.1)

    def _connected(self, *_):
        self.ready = True
        for pattern, _callback in self.handlers:
            self.client.subscribe(pattern)
        if self.serial:
            self.publish(vda5050.topic(self.serial, "connection"),
                         vda5050.connection(self.serial, "ONLINE"), qos=1, retain=True)

    def subscribe(self, suffix, callback):
        """suffix is "/state" (all vehicles) or "AGV1/order" (one vehicle)."""
        serial, name = suffix.split("/")
        pattern = f"uagv/v2/+/{serial or '+'}/{name}"
        self.handlers.append((pattern, callback))
        self.client.subscribe(pattern)

    def publish(self, topic, message, qos=0, retain=False):
        schema.check(topic, message)
        self.client.publish(topic, json.dumps(message), qos=qos, retain=retain)

    def _message(self, _client, _data, msg):
        payload = json.loads(msg.payload)
        schema.check(msg.topic, payload)
        for pattern, callback in self.handlers:
            if mqtt.topic_matches_sub(pattern, msg.topic):
                callback(msg.topic, payload)

    def spin(self, seconds):
        self.client.loop(timeout=seconds)
