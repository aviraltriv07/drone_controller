import unittest

from laptop.gesture_controller import PacketStore
from laptop.serial_protocol import AttitudePacket


class PacketStoreTests(unittest.TestCase):
    def test_uptime_reset_advances_packet_generation(self) -> None:
        store = PacketStore()
        store.publish(AttitudePacket(100, 5000, 0.0, 0.0, 0.0, 0), 1.0)
        store.publish(AttitudePacket(0, 100, 0.0, 0.0, 0.0, 0), 2.0)

        packet, _, _, _, _, _, generation = store.snapshot()
        self.assertEqual(packet.sequence if packet else None, 0)
        self.assertEqual(generation, 1)


if __name__ == "__main__":
    unittest.main()
