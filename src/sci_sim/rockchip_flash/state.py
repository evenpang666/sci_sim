"""Contact-driven task state for the LubanCat-4 Rockchip flash task.

This module intentionally has no dependency on the legacy ``fpga_test`` task or
the shared benchmark task state. Firmware detection, flashing, first boot and
reboot durations below are deterministic simulation proxies, not measurements
of RKDevTool or a physical board.
"""

from __future__ import annotations

import math
from dataclasses import asdict, dataclass, field

SCENARIOS = ("success", "not_recognized", "flash_failure", "boot_failure")


@dataclass
class RockchipFacts:
    """Measured scene facts consumed by :class:`RockchipFlashState`.

    Geometry, contact and robot code own the truth values. This state machine
    does not infer insertion, stability, button contact, or sorting from action
    commands.
    """

    board_on_bench: bool = False
    board_stable: bool = False
    board_released: bool = True
    usb_connected: bool = False
    power_connected: bool = False
    mr_pressed: bool = False
    host_start_pressed: bool = False
    board_in_pass: bool = False
    board_in_fail: bool = False
    dropped: bool = False
    robot_collision: bool = False
    wrong_port: bool = False

    def __post_init__(self) -> None:
        # Contact predicates may return NumPy booleans; keep exported task
        # state and recorded facts independent of a numerical library.
        for name in self.__dataclass_fields__:
            setattr(self, name, bool(getattr(self, name)))

    def to_dict(self) -> dict:
        return asdict(self)


@dataclass(frozen=True)
class RockchipTiming:
    """Adjustable simulation-only dwell thresholds, all expressed in seconds."""

    detection_seconds: float = 0.25
    detection_timeout_seconds: float = 3.0
    flash_seconds: float = 3.0
    first_boot_seconds: float = 2.0
    reboot_seconds: float = 1.0
    boot_seconds: float = 2.0
    settle_seconds: float = 0.3

    def __post_init__(self) -> None:
        values = asdict(self)
        if any(not math.isfinite(value) or value <= 0 for value in values.values()):
            raise ValueError("Rockchip simulation timings must be finite and positive")
        if self.detection_seconds >= self.detection_timeout_seconds:
            raise ValueError("MASKROM detection proxy must be shorter than its timeout")


@dataclass
class RockchipFlashState:
    """Independent task state and scenario-controlled device result.

    A device-side failure is a valid episode outcome when the operator sorts
    the board into the fail area. ``failed`` is reserved for task failures such
    as a dropped board, severe robot collision, or incorrect sorting.
    """

    scenario: str = "success"
    timing: RockchipTiming = field(default_factory=RockchipTiming)

    phase: str = "place_board"
    success: bool = False
    failed: bool = False
    failure_reason: str = ""

    board_result: str = "pending"
    result_reason: str = ""
    powered: bool = False
    maskrom_recognized: bool = False
    mr_was_held_at_power_on: bool = False
    host_status: str = "Place the board on the bench"
    progress: float = 0.0

    detection_dwell: float = 0.0
    detection_elapsed: float = 0.0
    flash_dwell: float = 0.0
    first_boot_dwell: float = 0.0
    reboot_dwell: float = 0.0
    boot_dwell: float = 0.0
    settle_dwell: float = 0.0
    previous_host_start_pressed: bool = False
    previous_power_connected: bool = False

    def __post_init__(self) -> None:
        if self.scenario not in SCENARIOS:
            raise ValueError(f"scenario must be one of {SCENARIOS}")
        if not isinstance(self.timing, RockchipTiming):
            raise TypeError("timing must be a RockchipTiming instance")

    def update(self, facts: RockchipFacts, dt: float) -> None:
        """Advance from measured facts; terminal outcomes remain latched."""
        if not isinstance(facts, RockchipFacts):
            raise TypeError("facts must be RockchipFacts")
        if not math.isfinite(dt) or dt < 0:
            raise ValueError("dt must be finite and non-negative")
        dt = float(dt)
        if self.failed or self.success:
            return

        if facts.dropped:
            self._fail("object_dropped")
            return
        if facts.robot_collision:
            self._fail("inter_arm_collision")
            return

        host_start_edge = facts.host_start_pressed and not self.previous_host_start_pressed
        power_rising = facts.power_connected and not self.previous_power_connected
        phase_at_start = self.phase
        self.previous_host_start_pressed = facts.host_start_pressed
        self.previous_power_connected = facts.power_connected
        self.powered = facts.power_connected

        ready_on_bench = facts.board_on_bench and facts.board_stable and facts.board_released

        # A plug can already occupy the wrong socket at reset, or remain there
        # across a phase transition. This is a measured insertion fact, not a
        # transient action edge or a proximity test.
        if facts.wrong_port and self.board_result == "pending":
            self._set_board_failure("wrong_usb_port")

        if self.board_result != "pending":
            self._advance_sorting(facts, dt)
            return

        if self.phase == "place_board":
            self.host_status = "Place the board on the bench"
            if ready_on_bench:
                self.phase = "connect_usb"
        if self.phase == "connect_usb":
            self.host_status = "Connect the USB OTG cable while the board is off"
            if facts.power_connected:
                self._set_board_failure("powered_before_usb_maskrom_sequence")
            elif facts.usb_connected and ready_on_bench:
                self.phase = "hold_mr"
        if self.phase == "hold_mr":
            self.host_status = "Hold MR, then connect the separate power cable"
            if facts.power_connected:
                self._set_board_failure("power_connected_before_usb_maskrom_sequence")
            elif not facts.usb_connected:
                self.phase = "connect_usb"
            elif facts.usb_connected and not facts.board_released:
                self._set_board_failure("board_grasped_during_connection")
            elif facts.usb_connected and facts.mr_pressed and ready_on_bench:
                self.phase = "connect_power"
        if self.phase == "connect_power":
            self.host_status = "Keep MR held and connect board power"
            if not facts.usb_connected:
                if facts.power_connected:
                    self._set_board_failure("usb_disconnected_before_power")
                else:
                    self.phase = "connect_usb"
            elif not facts.mr_pressed:
                if facts.power_connected:
                    self._set_board_failure("mr_not_held_at_power_on")
                else:
                    self.phase = "hold_mr"
            elif power_rising:
                self.powered = True
                self.mr_was_held_at_power_on = True
                self.detection_dwell = 0.0
                self.detection_elapsed = 0.0
                self.phase = "wait_maskrom"

        if self.phase == "wait_maskrom":
            if not facts.power_connected or not facts.usb_connected:
                self._set_board_failure("connection_lost_before_maskrom_detection")
            elif not facts.mr_pressed:
                self._set_board_failure("mr_released_before_maskrom_detection")
            else:
                self.detection_elapsed += dt
                if self.scenario != "not_recognized":
                    self.detection_dwell += dt
                    if self.detection_dwell >= self.timing.detection_seconds:
                        self.maskrom_recognized = True
                        self.phase = "release_mr"
                if (not self.maskrom_recognized
                        and self.detection_elapsed >= self.timing.detection_timeout_seconds):
                    self._set_board_failure("maskrom_device_not_recognized")

        if self.phase == "release_mr":
            self.host_status = "MASKROM device detected; release MR"
            if not facts.power_connected or not facts.usb_connected:
                self._set_board_failure("connection_lost_after_maskrom_detection")
            elif not facts.mr_pressed:
                self.phase = "host_flash"

        if self.phase == "host_flash":
            self.host_status = "Select Debian update.img and start RKDevTool upgrade"
            if not facts.power_connected or not facts.usb_connected:
                self._set_board_failure("connection_lost_before_flash")
            elif host_start_edge and phase_at_start == "host_flash":
                self.phase = "flashing"
                self.flash_dwell = 0.0

        if self.phase in ("flashing", "first_boot", "rebooting", "booting"):
            if not facts.power_connected or not facts.usb_connected:
                if self.phase == "flashing":
                    self._set_board_failure("connection_lost_during_flash")
                else:
                    self._set_board_failure("connection_lost_during_first_boot")
            elif self.phase == "flashing":
                self.flash_dwell += dt
                self.progress = min(1.0, self.flash_dwell / self.timing.flash_seconds)
                if self.flash_dwell >= self.timing.flash_seconds:
                    if self.scenario == "flash_failure":
                        self._set_board_failure("rkdevtool_flash_failed")
                    else:
                        self.phase = "first_boot"
                        self.first_boot_dwell = 0.0
            elif self.phase == "first_boot":
                self.first_boot_dwell += dt
                if self.first_boot_dwell >= self.timing.first_boot_seconds:
                    self.phase = "rebooting"
                    self.reboot_dwell = 0.0
            elif self.phase == "rebooting":
                self.reboot_dwell += dt
                if self.reboot_dwell >= self.timing.reboot_seconds:
                    self.phase = "booting"
                    self.boot_dwell = 0.0
            elif self.phase == "booting":
                self.boot_dwell += dt
                if self.boot_dwell >= self.timing.boot_seconds:
                    if self.scenario == "boot_failure":
                        self._set_board_failure("first_boot_failed")
                    else:
                        self.board_result = "pass"
                        self.result_reason = "firmware_booted_after_first_boot_reboot"
                        self.powered = True
                        self.phase = "disconnect"
                        self.progress = 1.0

        self._set_status()

    def _advance_sorting(self, facts: RockchipFacts, dt: float) -> None:
        """Require unplugging before sorting; device failures sort normally."""
        if self.phase not in ("disconnect", "sort_board"):
            return
        self.powered = facts.power_connected
        if facts.power_connected or facts.usb_connected:
            self.host_status = "Disconnect both cables before sorting"
            self.settle_dwell = 0.0
            return
        self.phase = "sort_board"
        self.host_status = (
            "Sort the successful board into the pass area"
            if self.board_result == "pass"
            else "Sort the failed board into the fail area"
        )
        correct_region = (
            facts.board_in_pass if self.board_result == "pass" else facts.board_in_fail
        )
        wrong_region = facts.board_in_fail if self.board_result == "pass" else facts.board_in_pass
        if wrong_region and facts.board_stable and facts.board_released:
            self._fail("incorrect_sort")
            return
        settled = correct_region and facts.board_stable and facts.board_released
        self.settle_dwell = self.settle_dwell + dt if settled else 0.0
        if self.settle_dwell >= self.timing.settle_seconds:
            self.success = True
            self.phase = "complete"
            self.host_status = "Board correctly sorted"

    def _set_board_failure(self, reason: str) -> None:
        """Latch a device/procedure outcome without failing correct sorting."""
        if self.board_result != "pending":
            return
        self.board_result = "fail"
        self.result_reason = reason
        self.progress = 0.0
        self.phase = "disconnect"

    def _fail(self, reason: str) -> None:
        self.failed = True
        self.failure_reason = reason
        self.phase = "failed"
        self.host_status = "Task failed; check board handling and sorting"

    def _set_status(self) -> None:
        statuses = {
            "place_board": "Place the board on the bench",
            "connect_usb": "Connect the USB OTG cable while the board is off",
            "hold_mr": "Hold MR, then connect the separate power cable",
            "connect_power": "Keep MR held and connect board power",
            "wait_maskrom": "Waiting for host MASKROM detection",
            "release_mr": "MASKROM device detected; release MR",
            "host_flash": "Select Debian update.img and start RKDevTool upgrade",
            "flashing": "Writing eMMC image (simulation proxy)",
            "first_boot": "First-boot system configuration (simulation proxy)",
            "rebooting": "Automatic first-boot reboot (simulation proxy)",
            "booting": "Starting the installed system (simulation proxy)",
            "disconnect": "Disconnect both cables before sorting",
            "sort_board": "Sort the board into the indicated result area",
            "complete": "Board correctly sorted",
        }
        if self.board_result == "fail" and self.phase == "disconnect":
            self.host_status = f"Device/procedure failed: {self.result_reason}; disconnect cables"
        else:
            self.host_status = statuses.get(self.phase, self.host_status)

    def to_dict(self) -> dict:
        """Return JSON-friendly state, including the explicit proxy timings."""
        result = asdict(self)
        return result
