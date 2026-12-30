import unittest

from fleet.bus import LocalBus
from fleet.layout import Layout
from fleet.master import Master
from fleet.sim import run


class LayoutTest(unittest.TestCase):
    def test_every_node_reaches_every_node(self):
        layout = Layout()
        for a in layout.pos:
            for b in layout.pos:
                self.assertIsNotNone(layout.route(a, b), f"{a} -> {b}")


class FleetTest(unittest.TestCase):
    def test_all_transports_finish_without_contact(self):
        for seed in range(20):
            with self.subTest(seed=seed):
                k = run(seed=seed)
                self.assertEqual(k["done"], k["tasks"])
                self.assertGreater(k["min_gap_m"], 1.0)

    def test_closed_aisle_is_routed_around(self):
        for seed in range(10):
            with self.subTest(seed=seed):
                k = run(seed=seed, close_at=20.0)
                self.assertEqual(k["done"], k["tasks"])


class FailureTest(unittest.TestCase):
    def test_a_dead_vehicle_does_not_stall_the_fleet(self):
        for seed in range(10):
            with self.subTest(seed=seed):
                k = run(seed=seed, fail_at=20.0, limit=600.0)
                self.assertEqual(k["unexplained"], 0)
                self.assertGreater(k["min_gap_m"], 1.0)


class ConnectionTest(unittest.TestCase):
    def test_a_stale_last_will_does_not_kill_a_vehicle_that_reconnects(self):
        master = Master(LocalBus(), Layout())
        master.register("AGV1", "P1")
        for state in ("CONNECTIONBROKEN", "ONLINE"):
            master.on_connection("", {"serialNumber": "AGV1", "connectionState": state})
        master.step(0.1)
        self.assertFalse(master.robots["AGV1"].lost)


class OperatorTest(unittest.TestCase):
    def test_random_closures_failures_and_repairs_end_with_everything_delivered(self):
        from scripts.fuzz import one
        for seed in (*range(20), 179, 270):  # the last two once freed the node under a dead vehicle
            with self.subTest(seed=seed):
                _, ok, why = one(seed)
                self.assertTrue(ok, why)

    def test_closed_aisle_and_dead_vehicle_together(self):
        for seed in range(10):
            with self.subTest(seed=seed):
                self.assertEqual(run(seed=seed, fail_at=45.0, close_at=15.0, limit=600.0)["unexplained"], 0)


if __name__ == "__main__":
    unittest.main()
