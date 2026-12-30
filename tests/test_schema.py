import unittest

from fleet import bus
from fleet.sim import run

try:
    from fleet import schema
except ImportError:
    schema = None


@unittest.skipIf(schema is None, "jsonschema not installed")
class SchemaTest(unittest.TestCase):
    def test_every_message_matches_the_official_schema(self):
        original, seen = bus.LocalBus.publish, set()

        def publish(self, topic, message):
            schema.check(topic, message)
            seen.add(topic.rsplit("/", 1)[-1])
            original(self, topic, message)

        bus.LocalBus.publish = publish
        try:
            run(fail_at=45.0, close_at=15.0, limit=200.0)
        finally:
            bus.LocalBus.publish = original
        self.assertEqual(seen, {"order", "state", "instantActions"})


if __name__ == "__main__":
    unittest.main()
