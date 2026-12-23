"""Input filtering and Xbox control-state mapping."""

from __future__ import annotations

from dataclasses import dataclass
from enum import Enum

import numpy as np

from .input import RawInput


class ControlState(str, Enum):
    PAUSED = "paused"
    NORMAL = "normal"
    PRECISION = "precision"


@dataclass(frozen=True)
class MappedInput:
    left_x: float = 0.0
    left_y: float = 0.0
    z: float = 0.0
    yaw: float = 0.0
    pitch: float = 0.0
    roll: float = 0.0
    close_gripper: bool = False
    open_gripper: bool = False
    state: ControlState = ControlState.PAUSED
    active_arm: int = 0
    mark: bool = False
    rewind: bool = False
    rebase: bool = False
    collision_view_toggle: bool = False
    emergency: bool = False
    escape: bool = False
    quit_requested: bool = False
    connected: bool = True
    calibration: bool = False
    calibration_warning: bool = False


class AxisFilter:
    def __init__(self, enter: float = 0.05, exit: float = 0.04, smoothing: float = 0.35):
        if not 0 < exit <= enter < 1:
            raise ValueError("axis dead-zone requires 0 < exit <= enter < 1")
        self.enter = float(enter)
        self.exit = float(exit)
        self.smoothing = float(smoothing)
        self.center = 0.0
        self.value = 0.0
        self._active = False

    def set_center(self, value: float) -> None:
        self.center = float(value)
        self.value = 0.0
        self._active = False

    def update(self, raw: float) -> float:
        shifted = float(raw) - self.center
        magnitude = abs(shifted)
        was_active = self._active
        threshold = self.exit if was_active else self.enter
        if magnitude <= threshold:
            self._active = False
            target = 0.0
        else:
            self._active = True
            scale_threshold = self.exit if was_active else self.enter
            target = np.sign(shifted) * min(
                1.0, (magnitude - scale_threshold) / (1.0 - scale_threshold)
            )
        self.value = self.smoothing * target + (1.0 - self.smoothing) * self.value
        if not self._active and abs(self.value) < 1e-4:
            self.value = 0.0
        return float(self.value)


def normalize_trigger(raw: float) -> float:
    """Normalize SDL trigger values from either [-1,1] or [0,1]."""
    value = float(raw)
    if value < -0.05:
        return float(np.clip((value + 1.0) / 2.0, 0.0, 1.0))
    return float(np.clip(value, 0.0, 1.0))


class InputMapper:
    """Convert raw joystick snapshots into filtered control commands."""

    CALIBRATION_SECONDS = 0.5
    INPUT_TIMEOUT_SECONDS = 0.2

    def __init__(
        self, deadzone_enter: float = 0.05, deadzone_exit: float = 0.04,
        *, arm_count: int = 2, active_arm: int = 0,
    ):
        if arm_count < 1 or not 0 <= active_arm < arm_count:
            raise ValueError("active_arm must index one of arm_count arms")
        self.filters = {
            name: AxisFilter(deadzone_enter, deadzone_exit)
            for name in ("left_x", "left_y", "right_x", "right_y")
        }
        self.state = ControlState.PAUSED
        self.arm_count = arm_count
        self.active_arm = active_arm
        self._previous_buttons: frozenset[str] = frozenset()
        self._calibration_samples: list[RawInput] = []
        self._calibration_elapsed = 0.0
        self.last_update_time = 0.0
        self.calibration_warning = False

    @staticmethod
    def _edge(button: str, current: frozenset[str], previous: frozenset[str]) -> bool:
        return button in current and button not in previous

    def _calibrate(self, raw: RawInput, dt: float) -> bool:
        if self._calibration_elapsed >= self.CALIBRATION_SECONDS:
            return False
        self._calibration_elapsed += max(0.0, float(dt))
        self._calibration_samples.append(raw)
        if self._calibration_elapsed < self.CALIBRATION_SECONDS:
            return True
        for name in self.filters:
            values = np.asarray([getattr(item, name) for item in self._calibration_samples])
            center = float(values.mean())
            self.filters[name].set_center(center)
            # A centered stick should have a small magnitude.  A large
            # starting offset is reported but does not move the robot because
            # the controller starts paused.
            self.calibration_warning |= abs(center) > 0.12
            self.calibration_warning |= float(np.max(np.abs(values - center))) > 0.12
        return True

    def update(self, raw: RawInput, dt: float) -> MappedInput:
        calibrating = self._calibrate(raw, dt)
        current = raw.buttons
        previous = self._previous_buttons
        a_edge = self._edge("A", current, previous)
        if not calibrating and a_edge:
            self.state = {
                ControlState.PAUSED: ControlState.NORMAL,
                ControlState.NORMAL: ControlState.PRECISION,
                ControlState.PRECISION: ControlState.PAUSED,
            }[self.state]
        if not calibrating:
            direction = int(self._edge("Y", current, previous)) - int(
                self._edge("X", current, previous)
            )
            self.active_arm = (self.active_arm + direction) % self.arm_count

        emergency = "BACK" in current and "START" in current
        if emergency or raw.escape or not raw.connected:
            self.state = ControlState.PAUSED

        self._previous_buttons = current
        if calibrating or not raw.connected:
            return MappedInput(
                state=self.state,
                active_arm=self.active_arm,
                emergency=emergency,
                escape=raw.escape,
                quit_requested=raw.quit_requested,
                connected=raw.connected,
                calibration=calibrating,
                calibration_warning=self.calibration_warning,
            )

        filtered = {
            name: self.filters[name].update(getattr(raw, name))
            for name in self.filters
        }
        left_trigger = normalize_trigger(raw.left_trigger)
        right_trigger = normalize_trigger(raw.right_trigger)
        mapped = MappedInput(
            left_x=filtered["left_x"],
            left_y=filtered["left_y"],
            z=right_trigger - left_trigger,
            yaw=filtered["right_x"],
            pitch=-filtered["right_y"],
            roll=float(raw.hat[0]),
            close_gripper="LB" in current,
            open_gripper="RB" in current,
            state=self.state,
            active_arm=self.active_arm,
            mark=self._edge("BACK", current, previous) and not emergency,
            rewind=self._edge("B", current, previous) and not emergency,
            rebase=self._edge("START", current, previous) and not emergency,
            collision_view_toggle=(
                self._edge("RS", current, previous) or raw.collision_view_toggle
            ),
            emergency=emergency,
            escape=raw.escape,
            quit_requested=raw.quit_requested,
            connected=True,
            calibration_warning=self.calibration_warning,
        )
        return mapped

    def force_pause(self) -> None:
        self.state = ControlState.PAUSED
