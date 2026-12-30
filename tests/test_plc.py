import unittest
from types import SimpleNamespace

try:
    from fleet import plc
except ImportError:   # asyncua is optional
    plc = None


@unittest.skipIf(plc is None, "asyncua not installed")
class HandshakeTest(unittest.TestCase):
    def test_one_transport_per_request(self):
        """The PLC is released only once the tote is on a vehicle, and each request gives one task."""
        cell = plc.PlcCell.__new__(plc.PlcCell)
        signals = dict.fromkeys(plc.READ, 0) | {"tote_request": False, "tote_done": False}
        made = []

        def add_task(source, sink):
            made.append(SimpleNamespace(id=f"T{len(made)}", picked=False))
            return made[-1]

        cell.master = SimpleNamespace(add_task=add_task)
        cell.station, cell.sink, cell.log = "N23", "N51", lambda _text: None
        cell.task, cell.tasks = None, []
        cell.read = lambda: dict(signals)
        cell.write = signals.__setitem__

        def poll():
            cell.next = 0.0
            cell.poll()

        for n in (1, 2):
            signals["tote_request"] = True
            poll()
            poll()
            self.assertEqual(len(made), n)
            self.assertFalse(signals["tote_done"])
            made[-1].picked = True
            poll()
            self.assertTrue(signals["tote_done"])
            signals["tote_request"] = False
            poll()
            self.assertFalse(signals["tote_done"])


if __name__ == "__main__":
    unittest.main()
