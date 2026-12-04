"""ESP32 serial-to-WebSocket bridge for the virtual drone simulator."""

from __future__ import annotations

import argparse
import asyncio
from contextlib import suppress
import json
import logging
import math
import threading
import time
from typing import Any

import serial
from serial.tools import list_ports
from websockets.asyncio.server import serve
from websockets.exceptions import ConnectionClosed

from .control import ControlConfig, ControlMapper
from .serial_protocol import AttitudePacket, ProtocolError, parse_frame, sequence_is_newer

LOG = logging.getLogger("drone_bridge")
SERIAL_BAUD_RATE = 115200
SERIAL_TIMEOUT_SECONDS = 0.2
SERIAL_RETRY_SECONDS = 2.0
MAX_LINE_BYTES = 96
MAX_COMMAND_BYTES = 1024
PUBLISH_INTERVAL_SECONDS = 0.05


class BridgeState:
    """Thread-safe latest telemetry, gesture mapping, and browser commands."""

    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._mapper = ControlMapper()
        self._packet: AttitudePacket | None = None
        self._received_at: float | None = None
        self._connected = False
        self._serial_port: str | None = None
        self._invalid_lines = 0
        self._sequence_gaps = 0
        self._generation = 0

    def set_connection(self, connected: bool, port: str) -> None:
        with self._lock:
            self._connected = connected
            self._serial_port = port

    def note_invalid_line(self) -> None:
        with self._lock:
            self._invalid_lines += 1

    def note_sequence_gaps(self, count: int) -> None:
        with self._lock:
            self._sequence_gaps += count

    def publish(self, packet: AttitudePacket, received_at: float) -> None:
        with self._lock:
            if (
                self._packet is not None
                and packet.timestamp_ms < self._packet.timestamp_ms
            ):
                self._generation += 1
            self._packet = packet
            self._received_at = received_at
            self._mapper.update(packet, received_at)
            output = self._mapper.current(received_at)
            relative = self._mapper.relative_angles(packet)
            LOG.debug(
                "Mapped seq=%d abs=(%.2f,%.2f,%.2f) relative=%s "
                "commands=(forward=%.3f,lateral=%.3f,yaw=%.3f,altitude=%.3f) "
                "armed=%s",
                packet.sequence,
                packet.roll_deg,
                packet.pitch_deg,
                packet.yaw_deg,
                tuple(round(value, 2) for value in relative) if relative else None,
                output.pitch / 100.0,
                output.roll / 100.0,
                output.yaw / 100.0,
                output.throttle / 100.0,
                output.armed,
            )

    def disarm_controls(self) -> None:
        with self._lock:
            self._mapper.disarm()

    def snapshot(self, now: float | None = None) -> dict[str, Any]:
        current_time = time.monotonic() if now is None else now
        with self._lock:
            output = self._mapper.current(current_time)
            age_ms = (
                None
                if self._received_at is None
                else max(0, round((current_time - self._received_at) * 1000))
            )
            telemetry_fresh = (
                self._connected
                and age_ms is not None
                and age_ms <= round(
                    self._mapper.config.communication_timeout_seconds * 1000
                )
            )

            if output.emergency_stopped:
                flight_mode = "EMERGENCY STOP"
            elif not telemetry_fresh or output.failsafe:
                flight_mode = "FAILSAFE"
            elif not output.armed:
                flight_mode = "DISARMED"
            else:
                flight_mode = "ARMED"

            packet = self._packet
            relative = (
                self._mapper.relative_angles(packet) if packet is not None else None
            )
            neutral = self._mapper.neutral
            control_valid = (
                telemetry_fresh
                and output.armed
                and not output.failsafe
                and not output.emergency_stopped
            )
            return {
                "type": "state",
                "serial_connected": self._connected,
                "serial_port": self._serial_port,
                "telemetry_age_ms": age_ms,
                "telemetry_fresh": telemetry_fresh,
                "control_valid": control_valid,
                "flight_mode": flight_mode,
                "emergency_stopped": output.emergency_stopped,
                "armed": output.armed,
                "sequence": packet.sequence if packet else None,
                "generation": self._generation,
                "sequence_gaps": self._sequence_gaps,
                "invalid_lines": self._invalid_lines,
                "magnetic_heading_used": (
                    packet.magnetic_heading_used if packet else False
                ),
                "transmission_error_seen": (
                    packet.transmission_error_seen if packet else False
                ),
                "orientation": {
                    "roll_deg": packet.roll_deg if packet else None,
                    "pitch_deg": packet.pitch_deg if packet else None,
                    "yaw_deg": packet.yaw_deg if packet else None,
                },
                "raw_orientation": {
                    "roll_deg": packet.roll_deg if packet else None,
                    "pitch_deg": packet.pitch_deg if packet else None,
                    "yaw_deg": packet.yaw_deg if packet else None,
                },
                "neutral_reference": (
                    {
                        "roll_deg": neutral[0],
                        "pitch_deg": neutral[1],
                        "yaw_deg": neutral[2],
                    }
                    if neutral is not None
                    else None
                ),
                "calibrated_orientation": (
                    {
                        "roll_deg": relative[0],
                        "pitch_deg": relative[1],
                        "yaw_deg": relative[2],
                    }
                    if relative is not None
                    else None
                ),
                "relative_orientation": (
                    {
                        "roll_deg": relative[0],
                        "pitch_deg": relative[1],
                        "yaw_deg": relative[2],
                    }
                    if relative is not None
                    else None
                ),
                "control": {
                    "roll": output.roll if control_valid else 0.0,
                    "pitch": output.pitch if control_valid else 0.0,
                    "yaw": output.yaw if control_valid else 0.0,
                    "throttle": output.throttle if control_valid else 0.0,
                },
                "commands_normalized": {
                    "forward_backward": (
                        max(-1.0, min(1.0, output.pitch / 100.0))
                        if control_valid
                        else 0.0
                    ),
                    "left_right": (
                        max(-1.0, min(1.0, output.roll / 100.0))
                        if control_valid
                        else 0.0
                    ),
                    "yaw_rate": (
                        max(-1.0, min(1.0, output.yaw / 100.0))
                        if control_valid
                        else 0.0
                    ),
                    "altitude": (
                        max(0.0, min(1.0, output.throttle / 100.0))
                        if control_valid
                        else 0.0
                    ),
                },
                "mapping_config": {
                    "dead_zone_deg": self._mapper.config.dead_zone_deg,
                    "full_scale_tilt_deg": self._mapper.config.full_scale_tilt_deg,
                    "sensitivity": self._mapper.config.sensitivity,
                    "smoothing_seconds": self._mapper.config.smoothing_seconds,
                },
                "sensitivity": self._mapper.config.sensitivity,
            }

    def handle_command(self, raw_message: str | bytes) -> dict[str, Any]:
        if isinstance(raw_message, bytes):
            try:
                raw_message = raw_message.decode("utf-8")
            except UnicodeDecodeError:
                return self._command_error("Command must be UTF-8 JSON.")
        if len(raw_message) > MAX_COMMAND_BYTES:
            return self._command_error("Command is too large.")

        try:
            command = json.loads(raw_message)
        except json.JSONDecodeError:
            return self._command_error("Command is not valid JSON.")
        if not isinstance(command, dict):
            return self._command_error("Command must be a JSON object.")

        action = command.get("action")
        now = time.monotonic()
        with self._lock:
            if action == "neutral":
                if (
                    not self._connected
                    or self._packet is None
                    or self._received_at is None
                    or now - self._received_at
                    > self._mapper.config.communication_timeout_seconds
                ):
                    return self._command_error(
                        "Neutral capture requires fresh serial telemetry."
                    )
                if not self._mapper.capture_neutral(self._packet):
                    return self._command_error(
                        "Emergency stop is latched; reset it before re-arming."
                    )
                return self._command_ok(action, "Neutral captured; control armed.")

            if action == "emergency_stop":
                self._mapper.emergency_stop()
                return self._command_ok(action, "Emergency stop latched.")

            if action == "reset":
                self._mapper.reset_and_disarm()
                return self._command_ok(
                    action, "Reset complete; capture neutral to re-arm."
                )

            if action == "sensitivity":
                value = command.get("value")
                if (
                    isinstance(value, bool)
                    or not isinstance(value, (int, float))
                    or not math.isfinite(value)
                ):
                    return self._command_error(
                        "Sensitivity must be a finite number."
                    )
                current = self._mapper.config.sensitivity
                actual = self._mapper.adjust_sensitivity(float(value) - current)
                return self._command_ok(
                    action,
                    "Sensitivity updated.",
                    sensitivity=actual,
                    mapping_config=self._mapping_config(self._mapper.config),
                )

            if action == "mapping_config":
                settings = command.get("settings")
                allowed = {
                    "dead_zone_deg",
                    "full_scale_tilt_deg",
                    "sensitivity",
                    "smoothing_seconds",
                }
                if (
                    not isinstance(settings, dict)
                    or not settings
                    or any(key not in allowed for key in settings)
                ):
                    return self._command_error(
                        "Mapping settings must contain supported numeric fields."
                    )
                try:
                    updated = self._mapper.configure_mapping(**settings)
                except (TypeError, ValueError) as exc:
                    return self._command_error(str(exc))
                return self._command_ok(
                    action,
                    "Gesture mapping settings updated.",
                    mapping_config=self._mapping_config(updated),
                )

            if action == "throttle":
                direction = command.get("direction")
                if (
                    isinstance(direction, bool)
                    or not isinstance(direction, int)
                    or direction not in (-1, 1)
                ):
                    return self._command_error(
                        "Throttle direction must be -1 or 1."
                    )
                before = self._mapper.current(now)
                if not before.armed or before.failsafe:
                    return self._command_error(
                        "Throttle requires armed control and fresh telemetry."
                    )
                throttle = self._mapper.adjust_throttle(direction, now)
                return self._command_ok(
                    action, "Altitude command updated.", throttle=throttle
                )

            return self._command_error("Unknown command action.")

    @staticmethod
    def _command_ok(action: str, message: str, **details: Any) -> dict[str, Any]:
        return {
            "type": "command_result",
            "ok": True,
            "action": action,
            "message": message,
            **details,
        }

    @staticmethod
    def _command_error(message: str) -> dict[str, Any]:
        return {"type": "command_result", "ok": False, "message": message}

    @staticmethod
    def _mapping_config(config: ControlConfig) -> dict[str, float]:
        return {
            "dead_zone_deg": config.dead_zone_deg,
            "full_scale_tilt_deg": config.full_scale_tilt_deg,
            "sensitivity": config.sensitivity,
            "smoothing_seconds": config.smoothing_seconds,
        }


class SerialTelemetryReader(threading.Thread):
    """Reads, validates, and reconnects to the ESP32's USB serial stream."""

    def __init__(self, state: BridgeState, port: str) -> None:
        super().__init__(name="esp32-serial-reader", daemon=True)
        self._state = state
        self._port = port
        self._stop_event = threading.Event()

    def stop(self) -> None:
        self._stop_event.set()

    def run(self) -> None:
        while not self._stop_event.is_set():
            try:
                with serial.Serial(
                    port=self._port,
                    baudrate=SERIAL_BAUD_RATE,
                    timeout=SERIAL_TIMEOUT_SECONDS,
                ) as connection:
                    self._state.set_connection(True, self._port)
                    LOG.info("Connected to %s at %d baud", self._port, SERIAL_BAUD_RATE)
                    last_sequence: int | None = None
                    last_timestamp_ms: int | None = None
                    while not self._stop_event.is_set():
                        line = connection.read_until(b"\n", size=MAX_LINE_BYTES)
                        if not line:
                            continue
                        try:
                            packet = parse_frame(line)
                        except ProtocolError:
                            self._state.note_invalid_line()
                            continue

                        if (
                            last_timestamp_ms is not None
                            and packet.timestamp_ms < last_timestamp_ms
                        ):
                            last_sequence = None
                        if last_sequence is not None:
                            if not sequence_is_newer(
                                packet.sequence, last_sequence
                            ):
                                self._state.note_invalid_line()
                                continue
                            distance = (
                                packet.sequence - last_sequence
                            ) & 0xFFFFFFFF
                            if distance > 1:
                                self._state.note_sequence_gaps(distance - 1)

                        last_sequence = packet.sequence
                        last_timestamp_ms = packet.timestamp_ms
                        LOG.debug(
                            "Serial packet seq=%d timestamp=%d roll=%.2f pitch=%.2f yaw=%.2f",
                            packet.sequence,
                            packet.timestamp_ms,
                            packet.roll_deg,
                            packet.pitch_deg,
                            packet.yaw_deg,
                        )
                        self._state.publish(packet, time.monotonic())
            except (serial.SerialException, OSError) as exc:
                LOG.warning("Serial connection to %s unavailable: %s", self._port, exc)
            finally:
                self._state.set_connection(False, self._port)

            self._stop_event.wait(SERIAL_RETRY_SECONDS)


def make_websocket_handler(state: BridgeState):
    """Build the connection handler used by the local server and tests."""

    async def handler(websocket: Any) -> None:
        state.disarm_controls()
        LOG.info("Browser WebSocket connected from %s", websocket.remote_address)
        send_lock = asyncio.Lock()

        async def publish_updates() -> None:
            while True:
                message = json.dumps(state.snapshot(), separators=(",", ":"))
                try:
                    async with send_lock:
                        await websocket.send(message)
                except ConnectionClosed:
                    return
                await asyncio.sleep(PUBLISH_INTERVAL_SECONDS)

        publisher = asyncio.create_task(publish_updates())
        try:
            async for raw_message in websocket:
                result = state.handle_command(raw_message)
                async with send_lock:
                    await websocket.send(json.dumps(result, separators=(",", ":")))
        except ConnectionClosed:
            LOG.debug("Browser WebSocket disconnected")
        finally:
            publisher.cancel()
            with suppress(asyncio.CancelledError):
                await publisher
            state.disarm_controls()
            LOG.info("Browser WebSocket disconnected")

    return handler


async def run_server(state: BridgeState, websocket_port: int) -> None:
    origins = ("http://localhost:8000", "http://127.0.0.1:8000")
    async with serve(
        make_websocket_handler(state),
        "127.0.0.1",
        websocket_port,
        origins=origins,
        max_size=MAX_COMMAND_BYTES,
        ping_interval=20,
        close_timeout=2,
    ):
        LOG.info("WebSocket server listening at ws://127.0.0.1:%d", websocket_port)
        await asyncio.Future()


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--serial-port", help="ESP32 COM port, for example COM8")
    parser.add_argument(
        "--websocket-port", type=int, default=8765, help="local WebSocket port"
    )
    parser.add_argument(
        "--list-ports", action="store_true", help="list available serial ports and exit"
    )
    parser.add_argument(
        "--verbose", action="store_true", help="log each parsed and mapped attitude packet"
    )
    args = parser.parse_args()

    logging.basicConfig(
        level=logging.DEBUG if args.verbose else logging.INFO,
        format="%(asctime)s %(levelname)s %(message)s",
    )
    if args.list_ports:
        for port in list_ports.comports():
            print(f"{port.device}: {port.description}")
        return
    if not args.serial_port:
        parser.error("--serial-port is required unless --list-ports is used")
    if not 1 <= args.websocket_port <= 65535:
        parser.error("--websocket-port must be between 1 and 65535")

    state = BridgeState()
    reader = SerialTelemetryReader(state, args.serial_port)
    reader.start()
    try:
        asyncio.run(run_server(state, args.websocket_port))
    except KeyboardInterrupt:
        LOG.info("Stopping bridge")
    finally:
        reader.stop()
        reader.join(timeout=1.0)


if __name__ == "__main__":
    main()
