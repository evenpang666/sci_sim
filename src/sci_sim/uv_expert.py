"""Contact-only handling of the hinged Novascan PSD-UV4."""

from __future__ import annotations

import math

import numpy as np
import sapien

from .chem_expert import _transfer
from .planning import PlanningFailure
from .shelf_transfer import shift
from .uv_ozone import INTERACTION, OPEN_ANGLE, handle_pose, key_surface, uv_stage


def swing(e, opening):
    s = e.base.station
    f = e.base.last_facts
    hood = s.chem["uv"]["links"]["hood"]
    cycle_done = e.base.task_state.uv_complete
    e.operation = (
        ("reopen_uv" if cycle_done else "open_uv")
        if opening
        else ("park_uv" if cycle_done else "close_uv")
    )
    start = f.uv_angle

    def grip(a):
        # The tube's cross-section rotates with the hood; follow that frame so
        # the finger pads do not roll off its smaller, lower-mounted grip.
        beta = 0.53 - min(a, 1.30)
        return sapien.Pose(handle_pose(s, a).p, [-math.sin(beta / 2), math.cos(beta / 2), 0, 0])

    e.grippers[0] = 0.58
    e.hold(0.4)
    e.move(0, shift(grip(start), dy=-0.058, dz=0.098))
    e.move(0, grip(start), linear=True, touch=[hood])
    e.gripper(0, True)
    if not e.base.is_held(hood):
        raise PlanningFailure("uv_hood_not_grasped")
    goal = OPEN_ANGLE - 0.004 if opening else 0.004
    for theta in np.linspace(start, goal, 17)[1:]:
        e.move(0, grip(theta), linear=True, touch=[hood])
        if abs(e.base.last_facts.uv_angle - theta) > 0.06:
            raise PlanningFailure("uv_hood_off_arc")
        if not e.base.is_held(hood):
            raise PlanningFailure("uv_hood_slipped")
    e.ease_open(0, 0.58)
    e.move(0, shift(grip(goal), dy=-0.055, dz=0.094), linear=True, touch=[hood])
    f = e.base.last_facts
    if not (f.uv_open if opening else f.uv_closed):
        raise PlanningFailure("uv_hood_drift")


def load(e):
    s = e.base.station
    e.operation = "load_uv"
    _transfer(
        e,
        0,
        "substrate",
        uv_stage(s),
        [s.fixtures["source_rack"]],
        [s.chem["uv"]["links"]["stage"]],
        1.134,
    )
    if not e.base.last_facts.uv_seated:
        raise PlanningFailure("uv_loading_error")


def key(e, k):
    from scipy.spatial.transform import Rotation

    e.operation = "uv_" + k
    link = e.base.station.chem["uv"]["links"][k]
    point, normal = key_surface(e.base.station, k)
    x = np.array([1.0, 0.0, 0.0])
    q = Rotation.from_matrix(np.column_stack((x, np.cross(-normal, x), -normal))).as_quat(
        scalar_first=True
    )
    pre = sapien.Pose(point + 0.085 * normal, q)
    target = sapien.Pose(point + 0.0115 * normal, q)
    e.gripper(0, True)
    transit = e.move(0, pre, linear=k != "time")
    e.move(0, target, linear=True, touch=[link], speed_scale=0.5)
    e.hold(0.2)
    if not getattr(e.base.last_facts, "uv_" + k + "_pressed"):
        raise PlanningFailure("no_uv_key_stroke_" + k)
    e.move(0, pre, linear=True, touch=[link])
    e.hold(0.15)
    return transit


def master(e, enabled):
    from .uv_ozone import ROCKER

    e.operation = "uv_power_on" if enabled else "uv_power_off"
    s = e.base.station
    uv = s.chem["uv"]
    switch = uv["links"]["master"]
    pitch = -0.485
    q = [-math.sin(pitch / 2), math.cos(pitch / 2), 0.0, 0.0]
    pivot = uv["instrument"].pose.sp * sapien.Pose(ROCKER)
    # This reconstruction has a vertical rocker around X. Press its upper
    # half to turn on, lower half to turn off, along the rear +Y face.
    lever = INTERACTION["rocker_press_lever_z_m"]
    point = pivot.p + [0, INTERACTION["rocker_front_y_m"] + 0.012, lever if enabled else -lever]
    target = sapien.Pose(point, q)
    approach = shift(target, dy=0.015)
    over = shift(approach, dz=0.140)
    e.grippers[0] = 0.63
    e.hold(0.3)
    if enabled:
        transit = e.targets[0].copy()
        e.move(0, over)
    else:
        transit = e.move(0, over, linear=True)
    e.move(0, approach, linear=True)
    e.move(0, target, linear=True, touch=[switch], speed_scale=0.32)
    e.hold(0.25)
    if e.base.last_facts.uv_power != enabled:
        raise PlanningFailure("uv_master_missed")
    e.move(0, approach, linear=True, touch=[switch], speed_scale=0.44)
    e.move(0, over, linear=True)
    if e.base.last_facts.uv_power != enabled:
        raise PlanningFailure("uv_master_did_not_latch")
    return transit


def run_uv(e):
    from .uv_ozone import OFF_WAIT, PRESETS, SECONDS_PER_MINUTE

    s = e.base.station
    state = e.base.task_state
    swing(e, True)
    load(e)
    swing(e, False)
    if not state.uv_sealed:
        raise PlanningFailure("uv_no_closed_chamber")
    to_master = master(e, True)
    if not state.uv_armed:
        raise PlanningFailure("uv_switch_contact_missing")
    key(e, "time")
    if state.uv_minutes != PRESETS[0]:
        raise PlanningFailure("uv_preset_missed")
    to_start = key(e, "start")
    if not state.uv_running:
        raise PlanningFailure("uv_start_missed")
    for _ in range(
        math.ceil((state.uv_minutes * SECONDS_PER_MINUTE + OFF_WAIT + 1.0) * e.base.control_freq)
    ):
        if state.uv_standby:
            break
        e.operation = "uv_expose" if state.uv_running else "uv_wait"
        e.step()
    if not state.uv_standby:
        raise PlanningFailure("uv_dwell_incomplete")
    e.operation = "uv_power_off"
    e.retrace(0, to_start)
    from .oven_expert import checked_transit

    to_off = master(e, False)
    e.retrace(0, to_off)
    checked_transit(e, [to_master])
    if not state.uv_switched_off:
        raise PlanningFailure("uv_power_off_missed")
    swing(e, True)
    e.operation = "handover"
    handover = s.fixtures["handover"]
    _transfer(
        e,
        0,
        "substrate",
        handover.pose.sp * sapien.Pose([0, 0, 0.011]),
        [s.chem["uv"]["links"]["stage"]],
        [handover],
        1.134,
    )
    if not state.uv_unloaded:
        raise PlanningFailure("uv_unload_not_observed")
    swing(e, False)
    e.hold(0.2)
