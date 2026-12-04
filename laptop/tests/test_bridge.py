import asyncio
import json
import time
import unittest

from websockets.asyncio.client import connect
from websockets.asyncio.server import serve

from laptop.bridge import BridgeState, make_websocket_handler
from laptop.serial_protocol import AttitudePacket


class BridgeStateTests(unittest.TestCase):
    def setUp(self) -> None:
        self.state = BridgeState()
        self.now = time.monotonic()
        self.state.set_connection(True, "COM-test")
        self.packet = AttitudePacket(1, 1000, 0.0, 0.0, 0.0, 0)
        self.state.publish(self.packet, self.now)

    def test_requires_fresh_serial_data_to_capture_neutral(self) -> None:
        result = self.state.handle_command(json.dumps({"action": "neutral"}))
        self.assertTrue(result["ok"])
        self.assertTrue(self.state.snapshot(self.now + 0.01)["armed"])

        stale_state = BridgeState()
        stale_state.set_connection(True, "COM-test")
        stale_state.publish(self.packet, self.now - 1.0)
        result = stale_state.handle_command(json.dumps({"action": "neutral"}))
        self.assertFalse(result["ok"])

    def test_browser_control_values_are_zero_until_armed_and_fresh(self) -> None:
        state = self.state.snapshot(self.now + 0.01)
        self.assertFalse(state["control_valid"])
        self.assertEqual(state["control"], {
            "roll": 0.0, "pitch": 0.0, "yaw": 0.0, "throttle": 0.0,
        })
        self.assertEqual(state["commands_normalized"], {
            "forward_backward": 0.0,
            "left_right": 0.0,
            "yaw_rate": 0.0,
            "altitude": 0.0,
        })
        self.assertEqual(
            state["raw_orientation"],
            {"roll_deg": 0.0, "pitch_deg": 0.0, "yaw_deg": 0.0},
        )

    def test_fresh_armed_gesture_is_mapped_and_timeout_clears_it(self) -> None:
        self.assertTrue(
            self.state.handle_command(json.dumps({"action": "neutral"}))["ok"]
        )
        tilted = AttitudePacket(2, 1100, 0.0, 25.0, 0.0, 0)
        self.state.publish(tilted, self.now + 0.1)
        self.state.publish(
            AttitudePacket(3, 1200, 0.0, 25.0, 0.0, 0),
            self.now + 0.2,
        )
        active = self.state.snapshot(self.now + 0.21)
        self.assertTrue(active["control_valid"])
        self.assertGreater(active["control"]["pitch"], 0.0)
        self.assertGreater(active["commands_normalized"]["forward_backward"], 0.0)
        self.assertLessEqual(
            active["commands_normalized"]["forward_backward"], 1.0
        )
        self.assertEqual(
            active["relative_orientation"],
            {"roll_deg": 0.0, "pitch_deg": 25.0, "yaw_deg": 0.0},
        )

        stale = self.state.snapshot(self.now + 0.8)
        self.assertFalse(stale["control_valid"])
        self.assertEqual(stale["control"]["pitch"], 0.0)
        self.assertEqual(stale["commands_normalized"]["forward_backward"], 0.0)
        self.assertFalse(stale["armed"])

    def test_invalid_commands_return_explicit_errors(self) -> None:
        result = self.state.handle_command('{"action":"throttle","direction":true}')
        self.assertFalse(result["ok"])
        self.assertIn("direction", result["message"])

    def test_mapping_configuration_command_updates_settings_safely(self) -> None:
        result = self.state.handle_command(json.dumps({
            "action": "mapping_config",
            "settings": {"dead_zone_deg": 4.0, "sensitivity": 1.25},
        }))
        self.assertTrue(result["ok"])
        self.assertEqual(result["mapping_config"]["dead_zone_deg"], 4.0)
        self.assertEqual(result["mapping_config"]["sensitivity"], 1.25)

        invalid = self.state.handle_command(json.dumps({
            "action": "mapping_config",
            "settings": {"dead_zone_deg": 40.0},
        }))
        self.assertFalse(invalid["ok"])


class WebSocketBridgeTests(unittest.IsolatedAsyncioTestCase):
    async def test_server_publishes_state_and_acknowledges_commands(self) -> None:
        state = BridgeState()
        now = time.monotonic()
        state.set_connection(True, "COM-test")
        state.publish(AttitudePacket(5, 2000, 0.0, 0.0, 0.0, 0), now)

        async with serve(
            make_websocket_handler(state), "127.0.0.1", 0, origins=None
        ) as server:
            port = server.sockets[0].getsockname()[1]
            async with connect(f"ws://127.0.0.1:{port}") as websocket:
                first_state = json.loads(await asyncio.wait_for(websocket.recv(), 1))
                self.assertEqual(first_state["type"], "state")
                self.assertEqual(first_state["serial_port"], "COM-test")

                await websocket.send(json.dumps({"action": "neutral"}))
                messages = []
                for _ in range(4):
                    message = json.loads(await asyncio.wait_for(websocket.recv(), 1))
                    messages.append(message)
                    if message.get("type") == "command_result":
                        break
                result = next(
                    message for message in messages
                    if message.get("type") == "command_result"
                )
                self.assertTrue(result["ok"])
                self.assertTrue(state.snapshot()["armed"])

    async def test_disconnect_disarms_controls(self) -> None:
        state = BridgeState()
        now = time.monotonic()
        state.set_connection(True, "COM-test")
        state.publish(AttitudePacket(5, 2000, 0.0, 0.0, 0.0, 0), now)
        self.assertTrue(state.handle_command('{"action":"neutral"}')["ok"])

        async with serve(
            make_websocket_handler(state), "127.0.0.1", 0, origins=None
        ) as server:
            port = server.sockets[0].getsockname()[1]
            async with connect(f"ws://127.0.0.1:{port}") as websocket:
                await websocket.recv()
                await websocket.send('{"action":"neutral"}')
                for _ in range(4):
                    message = json.loads(await asyncio.wait_for(websocket.recv(), 1))
                    if message.get("type") == "command_result":
                        break
                self.assertTrue(state.snapshot()["armed"])

        self.assertFalse(state.snapshot()["armed"])


if __name__ == "__main__":
    unittest.main()
