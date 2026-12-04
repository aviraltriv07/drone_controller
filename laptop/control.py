"""Pure hand-attitude to virtual-drone command mapping."""

from __future__ import annotations

from dataclasses import dataclass, replace
import math
import time

from .serial_protocol import AttitudePacket


@dataclass(frozen=True)
class ControlConfig:
    dead_zone_deg: float = 3.0
    full_scale_tilt_deg: float = 35.0
    sensitivity: float = 1.0
    smoothing_seconds: float = 0.12
    communication_timeout_seconds: float = 0.5
    output_limit: float = 100.0
    throttle_step: float = 5.0


@dataclass(frozen=True)
class ControlOutput:
    roll: float
    pitch: float
    yaw: float
    throttle: float
    failsafe: bool
    armed: bool
    emergency_stopped: bool


class ControlMapper:
    """Maps relative hand angles to bounded commands; no simulator is involved."""

    def __init__(self, config: ControlConfig | None = None) -> None:
        self.config = config or ControlConfig()
        self.neutral: tuple[float, float, float] | None = None
        self.emergency_stopped = False
        self._last_packet_time: float | None = None
        self._last_update_time: float | None = None
        self._smoothed = [0.0, 0.0, 0.0]
        self._throttle = 0.0

    @staticmethod
    def _angle_difference(angle: float, reference: float) -> float:
        return (angle - reference + 180.0) % 360.0 - 180.0

    def relative_angles(
        self, packet: AttitudePacket
    ) -> tuple[float, float, float] | None:
        if self.neutral is None:
            return None
        neutral_roll, neutral_pitch, neutral_yaw = self.neutral
        return (
            self._angle_difference(packet.roll_deg, neutral_roll),
            self._angle_difference(packet.pitch_deg, neutral_pitch),
            self._angle_difference(packet.yaw_deg, neutral_yaw),
        )

    def capture_neutral(self, packet: AttitudePacket) -> bool:
        if self.emergency_stopped:
            return False
        self.neutral = (packet.roll_deg, packet.pitch_deg, packet.yaw_deg)
        self._smoothed = [0.0, 0.0, 0.0]
        self._last_update_time = None
        return True

    def emergency_stop(self) -> None:
        self.emergency_stopped = True
        self._smoothed = [0.0, 0.0, 0.0]
        self._throttle = 0.0

    def reset_and_disarm(self) -> None:
        """Clear the emergency latch and require a fresh neutral capture."""
        self.emergency_stopped = False
        self.disarm()

    def disarm(self) -> None:
        """Stop virtual output and require neutral capture, preserving emergency latch."""
        self.neutral = None
        self._smoothed = [0.0, 0.0, 0.0]
        self._throttle = 0.0
        self._last_update_time = None

    def adjust_sensitivity(self, change: float) -> float:
        current = self.config.sensitivity
        new_value = min(2.0, max(0.25, current + change))
        return self.configure_mapping(sensitivity=new_value).sensitivity

    def configure_mapping(
        self,
        *,
        dead_zone_deg: float | None = None,
        full_scale_tilt_deg: float | None = None,
        sensitivity: float | None = None,
        smoothing_seconds: float | None = None,
    ) -> ControlConfig:
        requested = {
            "dead_zone_deg": dead_zone_deg,
            "full_scale_tilt_deg": full_scale_tilt_deg,
            "sensitivity": sensitivity,
            "smoothing_seconds": smoothing_seconds,
        }
        changes: dict[str, float] = {}
        bounds = {
            "dead_zone_deg": (0.0, 10.0),
            "full_scale_tilt_deg": (5.0, 90.0),
            "sensitivity": (0.25, 2.0),
            "smoothing_seconds": (0.0, 1.0),
        }
        for name, value in requested.items():
            if value is None:
                continue
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(value)
            ):
                raise ValueError(f"{name} must be a finite number")
            minimum, maximum = bounds[name]
            if not minimum <= value <= maximum:
                raise ValueError(
                    f"{name} must be between {minimum:g} and {maximum:g}"
                )
            changes[name] = float(value)

        updated = replace(self.config, **changes)
        if updated.full_scale_tilt_deg <= updated.dead_zone_deg:
            raise ValueError("full-scale tilt must be greater than the deadzone")
        self.config = updated
        return updated

    def adjust_throttle(self, direction: int, now: float | None = None) -> float:
        if direction == 0 or self.emergency_stopped or self.neutral is None:
            return self._throttle
        if self._is_stale(time.monotonic() if now is None else now):
            return 0.0
        delta = self.config.throttle_step if direction > 0 else -self.config.throttle_step
        self._throttle = min(100.0, max(0.0, self._throttle + delta))
        return self._throttle

    def update(self, packet: AttitudePacket, received_at: float | None = None) -> None:
        now = time.monotonic() if received_at is None else received_at
        timed_out = (
            self._last_packet_time is not None
            and now - self._last_packet_time
            > self.config.communication_timeout_seconds
        )
        if timed_out:
            self.neutral = None
            self._smoothed = [0.0, 0.0, 0.0]
            self._throttle = 0.0
            self._last_update_time = None
        self._last_packet_time = now
        if self.emergency_stopped or self.neutral is None:
            self._smoothed = [0.0, 0.0, 0.0]
            self._last_update_time = now
            return

        deltas = self.relative_angles(packet)
        if deltas is None:
            return
        targets = [self._map_axis(delta) for delta in deltas]
        if self._last_update_time is None:
            delta_time = 0.0
        else:
            delta_time = max(0.0, min(0.5, now - self._last_update_time))
        self._last_update_time = now

        if self.config.smoothing_seconds <= 0.0:
            alpha = 1.0
        else:
            alpha = 1.0 - math.exp(-delta_time / self.config.smoothing_seconds)
        for axis in range(3):
            self._smoothed[axis] += alpha * (targets[axis] - self._smoothed[axis])

    def current(self, now: float | None = None) -> ControlOutput:
        current_time = time.monotonic() if now is None else now
        if self._is_stale(current_time):
            if self._last_packet_time is not None:
                self.neutral = None
            self._smoothed = [0.0, 0.0, 0.0]
            self._throttle = 0.0
            return ControlOutput(0.0, 0.0, 0.0, 0.0, True, False,
                                 self.emergency_stopped)
        if self.emergency_stopped or self.neutral is None:
            return ControlOutput(0.0, 0.0, 0.0, 0.0, False,
                                 False, self.emergency_stopped)
        return ControlOutput(
            roll=self._smoothed[0],
            pitch=self._smoothed[1],
            yaw=self._smoothed[2],
            throttle=self._throttle,
            failsafe=False,
            armed=True,
            emergency_stopped=False,
        )

    def _is_stale(self, now: float) -> bool:
        return (
            self._last_packet_time is None
            or now - self._last_packet_time
            > self.config.communication_timeout_seconds
        )

    def _map_axis(self, angle_delta: float) -> float:
        magnitude = abs(angle_delta)
        if magnitude <= self.config.dead_zone_deg:
            return 0.0
        usable_range = max(
            1.0, self.config.full_scale_tilt_deg - self.config.dead_zone_deg
        )
        normalized = (magnitude - self.config.dead_zone_deg) / usable_range
        command = normalized * self.config.output_limit * self.config.sensitivity
        return math.copysign(min(self.config.output_limit, command), angle_delta)
