"""In-process publish/subscribe with MQTT-like topics. JSON round trip on purpose."""
import json


class LocalBus:
    def __init__(self):
        self.subscribers = []

    def subscribe(self, suffix, callback):
        self.subscribers.append((suffix, callback))

    def publish(self, topic, message):
        payload = json.dumps(message)
        for suffix, callback in self.subscribers:
            if topic.endswith(suffix):
                callback(topic, json.loads(payload))
