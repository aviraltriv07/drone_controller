import unittest

from laptop.control import ControlConfig, ControlMapper
from laptop.serial_protocol import AttitudePacket


def packet(roll: float = 0.0, pitch: float = 0.0, yaw: float = 0.0) -> AttitudePacket:
    return AttitudePacket(1, 1000, roll, pitch, yaw, 0)


class ControlMapperTests(unittest.TestCase):
    def test_requires_neutral_before_arming(self) -> None:
        mapper = ControlMapper()
        mapper.update(packet(roll=15), received_at=10.0)
        output = mapper.current(now=10.01)
        self.assertFalse(output.armed)
        self.assertEqual(output.roll, 0.0)

    def test_dead_zone_and_relative_mapping(self) -> None:
        mapper = ControlMapper(ControlConfig(smoothing_seconds=0.0))
        self.assertTrue(mapper.capture_neutral(packet()))
        mapper.update(packet(roll=2.0), received_at=10.0)
        self.assertEqual(mapper.current(now=10.01).roll, 0.0)
        mapper.update(packet(roll=20.0), received_at=10.1)
        self.assertGreater(mapper.current(now=10.11).roll, 0.0)

    def test_pitch_roll_and_yaw_map_and_return_to_neutral(self) -> None:
        mapper = ControlMapper(ControlConfig(smoothing_seconds=0.0))
        mapper.capture_neutral(packet())

        mapper.update(packet(pitch=20.0), received_at=11.0)
        self.assertGreater(mapper.current(now=11.01).pitch, 0.0)

        mapper.update(packet(roll=20.0), received_at=11.1)
        self.assertGreater(mapper.current(now=11.11).roll, 0.0)

        mapper.update(packet(yaw=20.0), received_at=11.2)
        self.assertGreater(mapper.current(now=11.21).yaw, 0.0)

        mapper.update(packet(roll=-20.0), received_at=11.3)
        self.assertLess(mapper.current(now=11.31).roll, 0.0)
        mapper.update(packet(pitch=-20.0), received_at=11.4)
        self.assertLess(mapper.current(now=11.41).pitch, 0.0)
        mapper.update(packet(yaw=-20.0), received_at=11.5)
        self.assertLess(mapper.current(now=11.51).yaw, 0.0)

        mapper.update(packet(), received_at=11.6)
        neutral = mapper.current(now=11.61)
        self.assertEqual((neutral.roll, neutral.pitch, neutral.yaw), (0.0, 0.0, 0.0))

    def test_mapping_configuration_rejects_invalid_ranges(self) -> None:
        mapper = ControlMapper()
        with self.assertRaises(ValueError):
            mapper.configure_mapping(dead_zone_deg=8.0, full_scale_tilt_deg=8.0)
        with self.assertRaises(ValueError):
            mapper.configure_mapping(sensitivity=2.1)

    def test_commands_are_limited_and_yaw_wraps(self) -> None:
        mapper = ControlMapper(ControlConfig(smoothing_seconds=0.0))
        mapper.capture_neutral(packet(yaw=175.0))
        mapper.update(packet(roll=90.0, yaw=-175.0), received_at=20.0)
        output = mapper.current(now=20.01)
        self.assertEqual(output.roll, 100.0)
        self.assertGreater(output.yaw, 0.0)
        self.assertLessEqual(abs(output.yaw), 100.0)

    def test_timeout_and_emergency_stop_zero_every_command(self) -> None:
        mapper = ControlMapper(ControlConfig(smoothing_seconds=0.0))
        mapper.capture_neutral(packet())
        mapper.update(packet(roll=20.0), received_at=30.0)
        mapper.adjust_throttle(1, now=30.1)
        stale = mapper.current(now=31.0)
        self.assertTrue(stale.failsafe)
        self.assertEqual((stale.roll, stale.pitch, stale.yaw, stale.throttle),
                         (0.0, 0.0, 0.0, 0.0))

        mapper.update(packet(), received_at=32.0)
        mapper.emergency_stop()
        stopped = mapper.current(now=32.01)
        self.assertTrue(stopped.emergency_stopped)
        self.assertEqual((stopped.roll, stopped.pitch, stopped.yaw, stopped.throttle),
                         (0.0, 0.0, 0.0, 0.0))

    def test_timeout_disarms_until_new_neutral_capture(self) -> None:
        mapper = ControlMapper(ControlConfig(smoothing_seconds=0.0))
        mapper.capture_neutral(packet())
        mapper.update(packet(roll=25.0), received_at=50.0)
        self.assertNotEqual(mapper.current(now=50.01).roll, 0.0)
        self.assertTrue(mapper.current(now=50.6).failsafe)
        mapper.update(packet(roll=25.0), received_at=50.7)
        reconnected = mapper.current(now=50.71)
        self.assertFalse(reconnected.armed)
        self.assertEqual(reconnected.roll, 0.0)
        self.assertTrue(mapper.capture_neutral(packet(roll=25.0)))
        self.assertTrue(mapper.current(now=50.71).armed)

    def test_reset_requires_new_neutral_capture(self) -> None:
        mapper = ControlMapper()
        mapper.emergency_stop()
        mapper.reset_and_disarm()
        self.assertIsNone(mapper.neutral)
        self.assertTrue(mapper.capture_neutral(packet()))
        mapper.update(packet(), received_at=40.0)
        self.assertFalse(mapper.current(now=40.0).failsafe)


if __name__ == "__main__":
    unittest.main()
