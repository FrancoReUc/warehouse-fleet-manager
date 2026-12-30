"""One simulated AGV as its own process:  python -m fleet.node_vehicle 1"""
import sys
import time

from .layout import Layout
from .mqtt_bus import MqttBus
from .vehicle import Vehicle


def main(index, port, speedup):
    layout = Layout()
    bus = MqttBus(port, serial=f"AGV{index}")
    vehicle = Vehicle(bus, layout, f"AGV{index}", layout.parking[index - 1])
    last = time.monotonic()
    while True:
        end = last + 0.05
        while time.monotonic() < end:
            bus.spin(0.01)
        now = time.monotonic()
        vehicle.step((now - last) * speedup)
        vehicle.publish_state()
        last = now


if __name__ == "__main__":
    main(int(sys.argv[1]), int(sys.argv[2]), float(sys.argv[3]))
