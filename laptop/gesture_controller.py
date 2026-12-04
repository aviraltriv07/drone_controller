"""Windows serial receiver, live attitude plot, and virtual control monitor."""

from __future__ import annotations

import argparse
from collections import deque
import logging
import threading
import time

import matplotlib.pyplot as plt
from matplotlib.animation import FuncAnimation
import serial
from serial.tools import list_ports

from .control import ControlMapper
from .serial_protocol import (
    AttitudePacket,
    ProtocolError,
    parse_frame,
    sequence_is_newer,
)

LOG = logging.getLogger("gesture_controller")
PLOT_HISTORY = 500
SERIAL_BAUD_RATE = 115200
SERIAL_TIMEOUT_SECONDS = 0.2
MAX_LINE_BYTES = 96


class PacketStore:
    def __init__(self) -> None:
        self._lock = threading.Lock()
        self._packet: AttitudePacket | None = None
        self._received_at: float | None = None
        self._connected = False
        self._port: str | None = None
        self._invalid_lines = 0
        self._dropped_packets = 0
        self._generation = 0

    def set_connection(self, connected: bool, port: str | None) -> None:
        with self._lock:
            self._connected = connected
            self._port = port

    def publish(self, packet: AttitudePacket, received_at: float) -> None:
        with self._lock:
            if (
                self._packet is not None
                and packet.timestamp_ms < self._packet.timestamp_ms
            ):
                self._generation += 1
            self._packet = packet
            self._received_at = received_at

    def note_invalid_line(self) -> None:
        with self._lock:
            self._invalid_lines += 1

    def note_dropped_packets(self, count: int) -> None:
        with self._lock:
            self._dropped_packets += count

    def snapshot(
        self,
    ) -> tuple[AttitudePacket | None, float | None, bool, str | None, int, int, int]:
        with self._lock:
            return (
                self._packet,
                self._received_at,
                self._connected,
                self._port,
                self._invalid_lines,
                self._dropped_packets,
                self._generation,
            )


def _port_candidates() -> list[str]:
    ports = list(list_ports.comports())
    if not ports:
        return []

    known_usb_serial = ("cp210", "ch340", "wch", "ftdi", "usb serial", "usb-serial")
    preferred = []
    for port in ports:
        description = " ".join(
            str(value or "")
            for value in (port.description, port.manufacturer, port.product, port.hwid)
        ).lower()
        if any(marker in description for marker in known_usb_serial):
            preferred.append(port.device)
    if preferred:
        return preferred
    return [port.device for port in ports]


def _choose_port(requested: str | None) -> str | None:
    if requested:
        return requested

    candidates = _port_candidates()
    if len(candidates) == 1:
        LOG.info("Auto-selected serial port %s", candidates[0])
        return candidates[0]
    if len(candidates) > 1:
        print("Serial ports:")
        for index, port in enumerate(candidates, 1):
            print(f"  {index}: {port}")
        choice = input("Select ESP32 port number, or press Enter to retry auto-detection: ")
        if choice.strip():
            try:
                return candidates[int(choice) - 1]
            except (ValueError, IndexError):
                raise SystemExit("Invalid port selection.")
    return None


class SerialReader(threading.Thread):
    def __init__(self, store: PacketStore, port: str | None) -> None:
        super().__init__(name="serial-reader", daemon=True)
        self._store = store
        self._port = port
        self._stop_event = threading.Event()
        self._last_auto_candidates: tuple[str, ...] | None = None

    def stop(self) -> None:
        self._stop_event.set()

    def run(self) -> None:
        while not self._stop_event.is_set():
            port = self._port or self._find_auto_port()
            if port is None:
                self._stop_event.wait(2.0)
                continue

            try:
                with serial.Serial(
                    port=port,
                    baudrate=SERIAL_BAUD_RATE,
                    timeout=SERIAL_TIMEOUT_SECONDS,
                ) as connection:
                    self._store.set_connection(True, port)
                    LOG.info("Connected to %s at %d baud", port, SERIAL_BAUD_RATE)
                    last_sequence: int | None = None
                    last_timestamp_ms: int | None = None
                    while not self._stop_event.is_set():
                        line = connection.read_until(b"\n", size=MAX_LINE_BYTES)
                        if not line:
                            continue
                        try:
                            packet = parse_frame(line)
                        except ProtocolError:
                            self._store.note_invalid_line()
                            continue

                        if (
                            last_timestamp_ms is not None
                            and packet.timestamp_ms < last_timestamp_ms
                        ):
                            last_sequence = None
                        if last_sequence is not None:
                            if not sequence_is_newer(packet.sequence, last_sequence):
                                self._store.note_invalid_line()
                                continue
                            distance = (
                                packet.sequence - last_sequence
                            ) & 0xFFFFFFFF
                            if distance > 1:
                                self._store.note_dropped_packets(distance - 1)
                        last_sequence = packet.sequence
                        last_timestamp_ms = packet.timestamp_ms
                        self._store.publish(packet, time.monotonic())
            except (serial.SerialException, OSError) as exc:
                LOG.warning("Serial connection to %s lost: %s", port, exc)
            finally:
                self._store.set_connection(False, port)

            if self._port is None:
                self._stop_event.wait(2.0)
            else:
                self._stop_event.wait(2.0)

    def _find_auto_port(self) -> str | None:
        candidates = tuple(_port_candidates())
        if len(candidates) == 1:
            return candidates[0]
        if candidates != self._last_auto_candidates:
            if candidates:
                LOG.warning(
                    "Multiple serial ports found (%s); restart with --port COMx",
                    ", ".join(candidates),
                )
            else:
                LOG.info("No serial port found; waiting for the ESP32 USB connection")
            self._last_auto_candidates = candidates
        return None


def run_app(port: str | None) -> None:
    store = PacketStore()
    reader = SerialReader(store, port)
    mapper = ControlMapper()
    reader.start()

    times: deque[float] = deque(maxlen=PLOT_HISTORY)
    control_times: deque[float] = deque(maxlen=PLOT_HISTORY)
    angle_values = [deque(maxlen=PLOT_HISTORY) for _ in range(3)]
    control_values = [deque(maxlen=PLOT_HISTORY) for _ in range(4)]
    start_time = time.monotonic()
    last_frame_id: tuple[int, int] | None = None
    latest_packet: AttitudePacket | None = None
    status_text = "Waiting for telemetry"

    figure, (angle_axis, control_axis) = plt.subplots(2, 1, figsize=(10, 7))
    figure.suptitle("Hand Gesture Orientation and Virtual Control Monitor")

    angle_lines = [
        angle_axis.plot([], [], label=label)[0]
        for label in ("Roll", "Pitch", "Yaw")
    ]
    angle_axis.set_ylabel("Angle (degrees)")
    angle_axis.set_ylim(-185, 185)
    angle_axis.grid(True)
    angle_axis.legend(loc="upper right")

    control_lines = [
        control_axis.plot([], [], label=label)[0]
        for label in ("Roll command", "Pitch command", "Yaw command", "Altitude")
    ]
    control_axis.set_xlabel("Time (seconds)")
    control_axis.set_ylabel("Virtual command")
    control_axis.set_ylim(-110, 110)
    control_axis.grid(True)
    control_axis.legend(loc="upper right")
    command_text = figure.text(0.02, 0.01, "", fontsize=9)

    def on_key(event: object) -> None:
        nonlocal status_text
        key = getattr(event, "key", None)
        packet, received_at, _, _, _, _, _ = store.snapshot()
        now = time.monotonic()

        if key == "n":
            if packet is None or received_at is None or now - received_at > 0.5:
                status_text = "Neutral capture refused: no fresh telemetry"
            elif mapper.capture_neutral(packet):
                status_text = "Neutral captured; control armed"
            else:
                status_text = "Emergency stop is latched; press R first"
        elif key == " ":
            mapper.emergency_stop()
            status_text = "EMERGENCY STOP: outputs latched to zero; press R then N"
        elif key == "r":
            mapper.reset_and_disarm()
            status_text = "Reset complete; press N with hand at neutral to arm"
        elif key in ("+", "=", "]"):
            status_text = f"Sensitivity {mapper.adjust_sensitivity(0.1):.1f}x"
        elif key in ("-", "["):
            status_text = f"Sensitivity {mapper.adjust_sensitivity(-0.1):.1f}x"
        elif key in ("up", "w"):
            mapper.adjust_throttle(1, now)
        elif key in ("down", "s"):
            mapper.adjust_throttle(-1, now)

    def update_plot(_frame: int) -> list[object]:
        nonlocal last_frame_id, latest_packet, status_text
        now = time.monotonic()
        (
            packet,
            received_at,
            connected,
            active_port,
            invalid_lines,
            dropped_packets,
            generation,
        ) = store.snapshot()
        if packet is not None and received_at is not None:
            frame_id = (generation, packet.sequence)
            if frame_id != last_frame_id:
                mapper.update(packet, received_at)
                latest_packet = packet
                last_frame_id = frame_id
                x = received_at - start_time
                times.append(x)
                for values, angle in zip(
                    angle_values,
                    (packet.roll_deg, packet.pitch_deg, packet.yaw_deg),
                ):
                    values.append(angle)

        output = mapper.current(now)
        if times:
            for line, values in zip(angle_lines, angle_values):
                line.set_data(times, values)
            angle_axis.set_xlim(max(0.0, times[0]), max(10.0, times[-1]))

        if output.failsafe:
            safety_state = "FAILSAFE: telemetry timeout; commands neutral"
        elif output.emergency_stopped:
            safety_state = "EMERGENCY STOP"
        elif not output.armed:
            safety_state = "DISARMED: press N to capture neutral"
        else:
            safety_state = "ARMED"

        connection_state = (
            f"{active_port} connected" if connected and active_port else "disconnected/reconnecting"
        )
        magnetometer_state = (
            "mag heading" if latest_packet and latest_packet.magnetic_heading_used
            else "gyro yaw (relative/drifting)"
        )
        tx_state = (
            " | ESP TX error reported"
            if latest_packet and latest_packet.transmission_error_seen
            else ""
        )
        command_text.set_text(
            f"{connection_state} | {safety_state} | {magnetometer_state} | "
            f"Roll {output.roll:6.1f}  Pitch {output.pitch:6.1f}  "
            f"Yaw {output.yaw:6.1f}  Altitude {output.throttle:5.1f} | "
            f"Sensitivity {mapper.config.sensitivity:.1f}x | "
            f"Rejected lines {invalid_lines}, sequence gaps {dropped_packets}\n"
            "Keys: N neutral/re-arm, Space emergency stop, R reset/disarm, "
            "+/- sensitivity, W/Up throttle+, S/Down throttle-"
            + (f"\n{status_text}" if status_text else "")
            + tx_state
        )

        if times:
            control_times.append(now - start_time)
            control_values[0].append(output.roll)
            control_values[1].append(output.pitch)
            control_values[2].append(output.yaw)
            control_values[3].append(output.throttle)
            for line, values in zip(control_lines, control_values):
                line.set_data(control_times, values)
            control_axis.set_xlim(
                max(0.0, control_times[0]), max(10.0, control_times[-1])
            )
        return [*angle_lines, *control_lines, command_text]

    figure.canvas.mpl_connect("key_press_event", on_key)
    animation = FuncAnimation(
        figure, update_plot, interval=50, cache_frame_data=False
    )
    try:
        plt.show()
    finally:
        reader.stop()
        reader.join(timeout=1.0)
        del animation


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--port", help="ESP32 serial port, for example COM5")
    parser.add_argument("--list-ports", action="store_true", help="list available COM ports and exit")
    args = parser.parse_args()

    logging.basicConfig(
        level=logging.INFO,
        format="%(asctime)s %(levelname)s %(message)s",
    )
    if args.list_ports:
        for port in list_ports.comports():
            print(f"{port.device}: {port.description}")
        return

    try:
        selected_port = _choose_port(args.port)
    except (EOFError, KeyboardInterrupt):
        raise SystemExit("Port selection cancelled.")
    if selected_port is None:
        LOG.info("No unique port selected; auto-detection will keep retrying")
    run_app(selected_port)


if __name__ == "__main__":
    main()
