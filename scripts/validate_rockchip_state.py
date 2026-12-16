"""Validate protocol logic independently of geometry, contact, and rendering."""

from __future__ import annotations

import json
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from sci_sim.rockchip_flash import RockchipFacts, RockchipFlashState, RockchipTiming

DT = 0.1
FAST = RockchipTiming(
    detection_seconds=0.2,
    detection_timeout_seconds=0.5,
    flash_seconds=0.3,
    first_boot_seconds=0.2,
    reboot_seconds=0.1,
    boot_seconds=0.2,
    settle_seconds=0.2,
)


def bench_facts(**overrides):
    values = {"board_on_bench": True, "board_stable": True}
    values.update(overrides)
    return RockchipFacts(**values)


def powered_facts(**overrides):
    values = {"usb_connected": True, "power_connected": True}
    values.update(overrides)
    return bench_facts(**values)


def advance(state, facts, seconds, dt=DT):
    steps = round(seconds / dt)
    for _ in range(steps):
        state.update(facts, dt)


def at_phase(target, scenario="success"):
    """Reach a phase through measured facts, with a bound on regression hangs."""
    state = RockchipFlashState(scenario=scenario, timing=FAST)
    for _ in range(100):
        if state.phase == target:
            return state
        if state.phase == "place_board":
            state.update(bench_facts(), DT)
        elif state.phase == "connect_usb":
            state.update(bench_facts(usb_connected=True), DT)
        elif state.phase == "hold_mr":
            state.update(bench_facts(usb_connected=True, mr_pressed=True), DT)
        elif state.phase == "connect_power":
            # The physical power edge starts detection; zero dt proves that
            # transition itself does not impose a fixed MR hold duration.
            state.update(powered_facts(mr_pressed=True), 0)
        elif state.phase == "wait_maskrom":
            state.update(powered_facts(mr_pressed=True), DT)
        elif state.phase == "release_mr":
            state.update(powered_facts(), DT)
        elif state.phase == "host_flash":
            state.update(powered_facts(host_start_pressed=True), DT)
        elif state.phase in ("flashing", "first_boot", "rebooting", "booting"):
            state.update(powered_facts(), DT)
        else:
            raise AssertionError(f"Reached {state.phase!r} before {target!r}")
    raise AssertionError(f"Never reached {target!r}; ended in {state.phase!r}")


def finish_device_and_sort(state):
    """Unplug in either order and put the board in its measured target area."""
    assert state.phase == "disconnect" and state.board_result in ("pass", "fail")
    was_pass = state.board_result == "pass"
    state.update(bench_facts(power_connected=True), DT)
    assert state.phase == "disconnect"
    state.update(bench_facts(), DT)
    assert state.phase == "sort_board"
    advance(
        state,
        bench_facts(board_in_pass=was_pass, board_in_fail=not was_pass),
        FAST.settle_seconds,
    )
    assert state.success and not state.failed and state.phase == "complete"


def validate():
    checks = []

    # The complete success path contains first boot and an automatic reboot;
    # writing the image alone is insufficient to receive a pass result.
    success = at_phase("disconnect")
    assert success.board_result == "pass"
    assert success.mr_was_held_at_power_on and success.maskrom_recognized
    assert success.first_boot_dwell >= FAST.first_boot_seconds
    assert success.reboot_dwell >= FAST.reboot_seconds
    assert success.boot_dwell >= FAST.boot_seconds
    assert success.progress == 1.0
    finish_device_and_sort(success)
    assert all(
        key in success.to_dict()["timing"]
        for key in ("detection_seconds", "flash_seconds", "first_boot_seconds")
    )
    json.dumps(success.to_dict())
    checks.append("success_after_first_boot_and_automatic_reboot")

    replay = at_phase("disconnect")
    finish_device_and_sort(replay)
    assert success.to_dict() == replay.to_dict()
    latched = success.to_dict()
    success.update(RockchipFacts(dropped=True), DT)
    assert success.to_dict() == latched
    checks.append("deterministic_replay_and_success_latch")

    early = at_phase("wait_maskrom")
    early.update(powered_facts(mr_pressed=False), DT)
    assert early.board_result == "fail"
    assert early.result_reason == "mr_released_before_maskrom_detection"
    finish_device_and_sort(early)
    checks.append("premature_mr_release_and_correct_fail_sort")

    # No minimum MR duration is imposed independently of detection. Varying the
    # host-recognition proxy changes when release becomes valid.
    quick = RockchipFlashState(timing=RockchipTiming(detection_seconds=0.01))
    quick.update(bench_facts(), DT)
    quick.update(bench_facts(usb_connected=True), DT)
    quick.update(bench_facts(usb_connected=True, mr_pressed=True), DT)
    quick.update(powered_facts(mr_pressed=True), 0.01)
    assert quick.phase == "release_mr" and quick.maskrom_recognized
    quick.update(powered_facts(), 0)
    assert quick.phase == "host_flash" and quick.board_result == "pending"
    checks.append("mr_release_is_detection_driven_without_three_second_rule")

    absent = at_phase("disconnect", "not_recognized")
    assert absent.board_result == "fail"
    assert absent.result_reason == "maskrom_device_not_recognized"
    finish_device_and_sort(absent)
    checks.append("not_recognized_timeout_and_correct_fail_sort")

    order = at_phase("connect_usb")
    order.update(bench_facts(power_connected=True), DT)
    assert order.board_result == "fail"
    assert order.result_reason == "powered_before_usb_maskrom_sequence"
    at_power_edge = at_phase("connect_power")
    at_power_edge.update(powered_facts(mr_pressed=False), DT)
    assert at_power_edge.board_result == "fail"
    assert at_power_edge.result_reason == "mr_not_held_at_power_on"
    checks.append("power_requires_usb_and_mr_sequence")

    # Disconnecting while still off may be corrected. Active flashing/boot
    # interruptions are a latched device/procedure failure and require sorting.
    loose_usb = at_phase("hold_mr")
    loose_usb.update(bench_facts(), DT)
    assert loose_usb.phase == "connect_usb" and loose_usb.board_result == "pending"
    checks.append("unpowered_usb_disconnect_returns_to_connect_usb")

    # A wrong socket can already be occupied at reset, remain occupied across
    # transitions, or be selected after recognition; no insertion edge is needed.
    wrong_phases = (
        "place_board", "connect_usb", "hold_mr", "connect_power", "wait_maskrom",
        "release_mr", "host_flash", "flashing", "first_boot", "rebooting", "booting",
    )
    for phase in wrong_phases:
        wrong_port = at_phase(phase)
        wrong_port.update(powered_facts(wrong_port=True, mr_pressed=True), DT)
        assert wrong_port.board_result == "fail", phase
        assert wrong_port.result_reason == "wrong_usb_port", phase
        assert not wrong_port.failed
        finish_device_and_sort(wrong_port)
    checks.append("wrong_port_detected_in_every_pending_phase")

    queued = at_phase("wait_maskrom")
    advance(
        queued,
        powered_facts(mr_pressed=True, host_start_pressed=True),
        FAST.detection_seconds,
    )
    assert queued.phase == "release_mr"
    queued.update(powered_facts(host_start_pressed=True), DT)
    assert queued.phase == "host_flash" and queued.flash_dwell == 0
    queued.update(powered_facts(), DT)
    queued.update(powered_facts(host_start_pressed=True), DT)
    assert queued.phase == "flashing"
    checks.append("host_start_requires_new_press_after_mr_release")

    for scenario, reason in (
        ("flash_failure", "rkdevtool_flash_failed"),
        ("boot_failure", "first_boot_failed"),
    ):
        faulted = at_phase("disconnect", scenario)
        assert faulted.board_result == "fail" and not faulted.failed
        assert faulted.result_reason == reason
        finish_device_and_sort(faulted)
    checks.append("flash_and_boot_failures_correctly_sort_to_fail")

    interrupted_phases = {
        "wait_maskrom": "connection_lost_before_maskrom_detection",
        "release_mr": "connection_lost_after_maskrom_detection",
        "host_flash": "connection_lost_before_flash",
        "flashing": "connection_lost_during_flash",
        "first_boot": "connection_lost_during_first_boot",
        "rebooting": "connection_lost_during_first_boot",
        "booting": "connection_lost_during_first_boot",
    }
    for phase, reason in interrupted_phases.items():
        for connection in ("usb_connected", "power_connected"):
            interrupted = at_phase(phase)
            interrupted.update(powered_facts(mr_pressed=True, **{connection: False}), DT)
            assert interrupted.board_result == "fail", (phase, connection)
            assert interrupted.result_reason == reason, (phase, connection)
            finish_device_and_sort(interrupted)
    checks.append("usb_and_power_loss_across_detection_flash_and_boot")

    # Both cables must be out before either result region counts as sorting.
    for connection in ("usb_connected", "power_connected"):
        unplug = at_phase("disconnect")
        unplug.update(bench_facts(board_in_pass=True, **{connection: True}), DT)
        assert unplug.phase == "disconnect" and not unplug.success
        unplug.update(bench_facts(), DT)
        assert unplug.phase == "sort_board"
    checks.append("both_cables_must_be_disconnected_before_sorting")

    # Both directions of incorrect sorting fail. Carrying a held board above
    # the wrong region, or moving an unstable board through it, does not sort.
    for scenario in ("success", "flash_failure"):
        wrong_sort = at_phase("disconnect", scenario)
        was_pass = wrong_sort.board_result == "pass"
        wrong_sort.update(bench_facts(), DT)
        wrong_region = {"board_in_pass": not was_pass, "board_in_fail": was_pass}
        wrong_sort.update(bench_facts(board_released=False, **wrong_region), DT)
        assert not wrong_sort.failed
        wrong_sort.update(bench_facts(board_stable=False, **wrong_region), DT)
        assert not wrong_sort.failed
        wrong_sort.update(bench_facts(**wrong_region), DT)
        assert wrong_sort.failed and wrong_sort.failure_reason == "incorrect_sort"
    checks.append("incorrect_sort_fails_in_both_directions")

    # Settling must be continuous; a briefly held or unstable board resets it.
    unsettled = at_phase("disconnect")
    unsettled.update(bench_facts(), DT)
    unsettled.update(bench_facts(board_in_pass=True), DT)
    assert 0 < unsettled.settle_dwell < FAST.settle_seconds
    unsettled.update(bench_facts(board_in_pass=True, board_stable=False), DT)
    assert unsettled.settle_dwell == 0 and not unsettled.success
    advance(unsettled, bench_facts(board_in_pass=True), FAST.settle_seconds)
    assert unsettled.success
    checks.append("sorting_requires_continuous_released_stable_dwell")

    for facts, reason in (
        (RockchipFacts(dropped=True), "object_dropped"),
        (RockchipFacts(robot_collision=True), "inter_arm_collision"),
    ):
        physical = RockchipFlashState(timing=FAST)
        physical.update(facts, DT)
        assert physical.failed and physical.failure_reason == reason
        latched = physical.to_dict()
        physical.update(RockchipFacts(), DT)
        assert physical.to_dict() == latched
    checks.append("physical_task_errors_and_failure_latch")

    for kwargs in ({"flash_seconds": 0}, {"boot_seconds": float("nan")},
                   {"detection_seconds": 3, "detection_timeout_seconds": 3}):
        try:
            RockchipTiming(**kwargs)
        except ValueError:
            pass
        else:
            raise AssertionError(f"Invalid timing was accepted: {kwargs}")
    try:
        RockchipFlashState(scenario="random")
    except ValueError:
        pass
    else:
        raise AssertionError("Unknown scenario was accepted")
    for dt in (-0.1, float("nan"), float("inf")):
        try:
            RockchipFlashState().update(RockchipFacts(), dt)
        except ValueError:
            pass
        else:
            raise AssertionError(f"Invalid dt was accepted: {dt}")
    checks.append("invalid_scenario_timing_and_dt_rejected")
    return checks


if __name__ == "__main__":
    checks = validate()
    print(json.dumps({"status": "passed", "scope": "pure_state_logic", "checks": checks}, indent=2))
