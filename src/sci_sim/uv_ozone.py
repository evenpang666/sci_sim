"""PSD-UV4 task facts and timed process over the bundled Blender reconstruction.

Compatibility exports keep existing callers; geometry and interaction frames live
with the instrument asset. Physical parameters remain engineering estimates.
"""

from __future__ import annotations

import numpy as np

from .resources.bundled_assets.instruments.novascan_psd_uv4.runtime import (
    HANDLE,
    HINGE,
    INTERACTION,
    KEYS,
    OPEN_ANGLE,
    ROCKER,
    SIZE,
    STAGE,
    THROW,
    build_uv,
    handle_pose,
    key_surface,
    reset_uv,
    uv_stage,
)

__all__ = [
    "HANDLE",
    "HINGE",
    "INTERACTION",
    "KEYS",
    "OFF_WAIT",
    "OPEN_ANGLE",
    "PRESETS",
    "ROCKER",
    "SECONDS_PER_MINUTE",
    "SIZE",
    "STAGE",
    "THROW",
    "advance_uv",
    "build_uv",
    "handle_pose",
    "key_surface",
    "measure_uv",
    "reset_uv",
    "uv_stage",
]


def measure_uv(env, f):
    from .resources.bundled_assets.instruments.chemlab_runtime import _touch_link

    s = env.station
    uv = s.chem["uv"]
    links = uv["links"]
    q = np.asarray(uv["instrument"].get_qpos()).reshape(-1)
    f.rack_route = True
    f.uv_angle = -float(q[uv["indices"]["uv_hinge"]])
    f.uv_switch_angle = float(q[uv["indices"]["uv_master"]])
    f.uv_power = f.uv_switch_angle > 0.09
    f.uv_master_contact = _touch_link(env, links["master"])
    f.uv_lid_contact = _touch_link(env, links["hood"])
    window = getattr(env, "_edge_contacts", None)
    f.uv_interlock = True
    if window is not None and window.station is s:
        f.uv_master_contact |= any(
            obj == links["master"]._bodies[0].entity and force > 0.02 and "finger" in robot.name
            for (robot, obj), force in window.external.items()
        )
        f.uv_interlock = window.lid_sealed
    f.uv_open = f.uv_angle > 1.29
    f.uv_closed = f.uv_angle < 0.012
    f.uv_interlock &= f.uv_closed
    for key in KEYS:
        stroke = -float(q[uv["indices"]["uv_" + key]])
        setattr(f, "uv_" + key + "_m", stroke)
        setattr(f, "uv_" + key + "_pressed", bool(stroke > 0.0007 and _touch_link(env, links[key])))
    g = s.objects["substrate"]
    delta = g.pose.sp.p - uv_stage(s).p
    f.uv_seated = bool(
        f.face_up
        and np.linalg.norm(delta[:2]) < 0.005
        and abs(delta[2]) < 0.00025
        and env.contact(g, links["stage"], 0.003)
    )


# One model minute per simulated second. A wait is an elapsed-time proxy,
# not a prediction of the remaining ozone concentration.
PRESETS = (15, 30, 45, 60, 90, 120)
SECONDS_PER_MINUTE = 1.0
OFF_WAIT = 5.0 * SECONDS_PER_MINUTE


def advance_uv(s, f, dt):
    """UV process monitor. Cannot move the cover, power switch, keys or glass."""
    if s.uv_unloaded:
        return True
    if not s.incoming_dry:
        s.phase = "await_dry_glass"
        return False

    def abort(reason):
        s.uv_running = False
        s.failed = True
        s.failure_reason = reason
        return False

    if f.substrate_on_chuck:
        return abort("premature_coating")
    supported = f.uv_seated and f.released and f.stable and f.face_up
    if f.uv_lid_contact:
        if s.uv_switched_off:
            s.uv_reopen_touch = True
        elif s.uv_loaded:
            s.uv_close_touch = True
        elif not f.uv_power:
            s.uv_open_touch = True
    s.uv_opened |= s.uv_open_touch and f.uv_open and not f.uv_power
    s.uv_input_grasp |= s.uv_opened and f.uv_open and f.edge_grasp
    s.uv_loaded |= s.uv_input_grasp and f.uv_open and supported and f.grippers_clear
    ready = s.uv_loaded and supported and f.uv_interlock and f.grippers_clear
    s.uv_sealed |= s.uv_close_touch and ready
    if s.uv_sealed and not s.uv_complete:
        s.uv_power_touch |= f.uv_master_contact and ready
        s.uv_armed |= s.uv_power_touch and f.uv_power and ready
    time_key = f.uv_time_pressed and not s.last_uv_time
    start_key = f.uv_start_pressed and not s.last_uv_start
    s.last_uv_time = f.uv_time_pressed
    s.last_uv_start = f.uv_start_pressed
    if s.uv_running:
        if start_key or not (ready and f.uv_power):
            return abort("uv_exposure_interrupted")
        s.uv_elapsed += dt
        if s.uv_elapsed + 1e-9 >= s.uv_minutes * SECONDS_PER_MINUTE:
            s.uv_running = False
            s.uv_complete = True
    elif s.uv_complete:
        if not s.uv_standby:
            if not (ready and f.uv_power):
                return abort("uv_chamber_opened_before_wait")
            s.uv_dark_s += dt
            s.uv_standby = s.uv_dark_s + 1e-9 >= OFF_WAIT
        if s.uv_standby and not s.uv_switched_off:
            if not ready:
                return abort("uv_opened_before_power_off")
            s.uv_off_touch |= f.uv_master_contact
            s.uv_switched_off = s.uv_off_touch and f.uv_switch_angle < -0.09
        if s.uv_switched_off:
            if f.uv_power:
                return abort("uv_repowered_during_unload")
            s.uv_reopened |= s.uv_reopen_touch and f.uv_open and supported
            s.uv_exit_grasp |= s.uv_reopened and f.uv_open and f.uv_seated and f.edge_grasp
            s.uv_unloaded |= s.uv_exit_grasp and f.uv_open and f.edge_grasp and not f.uv_seated
    elif s.uv_armed:
        if not ready or not f.uv_power:
            return abort("uv_setup_interrupted")
        if time_key:
            s.uv_minutes = PRESETS[
                0 if not s.uv_minutes else (PRESETS.index(s.uv_minutes) + 1) % len(PRESETS)
            ]
        elif start_key and s.uv_minutes and not f.uv_time_pressed:
            s.uv_running = True

    progress = (
        (s.uv_opened, "open_uv"),
        (s.uv_loaded, "load_uv"),
        (s.uv_sealed, "close_uv"),
        (s.uv_armed, "uv_power_on"),
        (s.uv_minutes, "uv_time"),
        (s.uv_running or s.uv_complete, "uv_start"),
        (s.uv_complete, "uv_expose"),
        (s.uv_standby, "uv_wait"),
        (s.uv_switched_off, "uv_power_off"),
        (s.uv_reopened, "reopen_uv"),
    )
    s.phase = next((name for done, name in progress if not done), "unload_uv")
    return bool(s.uv_unloaded)
