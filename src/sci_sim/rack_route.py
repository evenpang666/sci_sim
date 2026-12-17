"""Bench coordinates and observed custody of the vertical substrate carrier."""

import math

import numpy as np
import sapien

from .config import TABLE_TOP, OVEN_XY
from .wash_labware import (
    BASE,
    BASKET_Z,
    BATH_LEVEL,
    DI_LEVEL,
    FLOOR,
    WORK_Y,
    RADIUS,
    CUP_R,
    WALL,
    stock_pose,
)
from .substrate_tray import in_pocket

OVEN_SEAT = (-0.055, -0.098, 0.156)


def configure_layout(s, layout):
    if s.task == "slide_cleaning":
        # Keep space for the complete FD 56 door stroke to the left of the bath.
        # The stainless basket stays in the bath. No lid over the protruding post.
        xy = {
            "instrument": (0.252, -0.092),
            "cover_rest": (0.372, 0.185),
            "source_rack": (0.611, -0.344),
            "dip_start": (0.49, -0.345),
            "cup_rest": (0.325, -0.353),
            "oven_rest": (-0.618, -0.289),
            "rack_transfer": (0.002, -0.32),
            "drying_oven": OVEN_XY,
        }
        if not s.shared_output:
            xy["source_rack"] = (0.611, -0.204)
            xy["target_rack"] = (0.612, -0.345)
            xy["dry_pickup"] = (0.485, -0.237)
        layout.pop("basket_rest", None)
        for name, (x, y) in xy.items():
            layout[name] = [x, y, TABLE_TOP]
        layout["bath_fill"] = layout["instrument"].copy()
    else:
        layout.pop("drying_oven", None)
        layout["ozone"] = [-0.287, -0.237, TABLE_TOP]
        if s.upstream is None:
            layout["source_rack"] = [-0.598, -0.322, TABLE_TOP]


def place(s, key, z=0.0):
    return sapien.Pose(s.world(np.array(s.layout[key]) + [0.0, 0.0, z]))


def oven_seat(s):
    return s.drying_oven.pose.sp * sapien.Pose(OVEN_SEAT)


def reset_wash(s):
    from .resources.bundled_assets.instruments.chemlab_runtime import cover_rest_pose

    source = s.fixtures["source_rack"]
    for slot, blank in {**s.stock, s.stock_slot: s.objects["substrate"]}.items():
        blank.set_pose(stock_pose(source, slot))
        blank.set_linear_velocity(np.zeros(3))
        blank.set_angular_velocity(np.zeros(3))
    s.objects["slide_rack"].set_pose(place(s, "dip_start"))
    s.objects["di_beaker"].set_pose(
        place(s, "cup_rest") * sapien.Pose(q=[math.sqrt(0.5), 0, 0, math.sqrt(0.5)])
    )
    s.basket.set_pose(place(s, "instrument", BASKET_Z + 0.00005))
    s.cover.set_pose(cover_rest_pose(s))
    s.beaker_water = s.bath_water = True


def in_carrier(s):
    y = s.batch.work_y if s.batch else WORK_Y
    return in_groove(s.objects["slide_rack"], s.objects["substrate"], y)


def in_groove(rack, g, y):
    rel = rack.pose.sp.inv() * g.pose.sp
    m = rel.to_transformation_matrix()[:3, :3]
    center = rel.p + 0.001 * m[:, 2]
    return bool(
        abs(center[0]) < 0.009
        and abs(center[1] - y) < 0.00175
        and abs(center[2] - BASE - 0.0125) < 0.001
        and m[2, 1] > 0.98
        and m[1, 2] < -0.98
        and m[0, 0] > 0.98
    )


def supported_dip(env, s):
    rack = s.objects["slide_rack"]
    return bool(in_carrier(s) and env.contact(s.objects["substrate"], rack, 0.002))


def near(a, b, tolerance=0.005):
    return bool(
        np.linalg.norm(a.pose.sp.p - b.p) < tolerance
        and a.pose.sp.to_transformation_matrix()[2, 2] > 0.99
    )


def oven_loaded(env, s):
    rack = s.objects["slide_rack"]
    return bool(
        near(rack, oven_seat(s), 0.008)
        and (s.batch.all_supported() if s.batch else supported_dip(env, s))
        and env.contact(rack, s.chem["drying_oven"]["links"]["rack_1"], 0.01)
        and not env.is_held(rack)
    )


def measure_wash(env, f):
    from .resources.bundled_assets.instruments.chemlab_runtime import _touch_link, cover_rest_pose

    s = env.station
    g = s.objects["substrate"]
    cup = s.objects["di_beaker"]
    rack = s.objects["slide_rack"]
    basket = s.basket
    f.rack_route = True
    table = s.furniture[0]
    f.rack_held = env.is_held(rack)
    f.cup_held = env.is_held(cup)
    f.slide_in_rack = supported_dip(env, s)
    f.rack_aligned = in_carrier(s)
    f.rack_on_table = env.contact(rack, table)
    # Unlike oven_sample_loaded this remains true during initial regrasp,
    # while the shelf and the fingers share the load.
    f.rack_on_shelf = env.contact(rack, s.chem["drying_oven"]["links"]["rack_1"], 0.001)
    f.rack_at_handover = f.rack_on_table and near(rack, place(s, "rack_transfer"), 0.007)
    f.substrate_at_input = bool(
        np.linalg.norm(g.pose.sp.p - stock_pose(s.fixtures["source_rack"], s.stock_slot).p) < 0.001
        and env.contact(g, s.fixtures["source_rack"], 0.003)
    )
    f.cover_open = near(s.cover, cover_rest_pose(s), 0.012) and env.contact(s.cover, table)
    f.basket_in_bath = near(basket, place(s, "instrument", BASKET_Z), 0.005) and env.contact(
        basket, s.chem["links"]["tank"]
    )
    f.beaker_on_table = near(cup, place(s, "cup_rest"), 0.008) and env.contact(cup, table)
    f.beaker_in_cleaner = (
        f.basket_in_bath and near(cup, basket.pose.sp, 0.009) and env.contact(cup, basket)
    )
    rel = cup.pose.sp.inv() * rack.pose.sp
    f.rack_in_beaker = bool(
        env.contact(rack, cup, 0.01)
        and abs(rel.p[2] - FLOOR) < 0.001
        and np.linalg.norm(rel.p[:2]) < CUP_R - WALL - RADIUS + 0.0003
        and rel.to_transformation_matrix()[2, 2] > 0.99
    )
    top = float((cup.pose.sp.inv() * g.pose.sp).p[2] + 0.013)
    f.water_ready = bool(
        s.beaker_water
        and s.bath_water
        and f.rack_in_beaker
        and f.slide_in_rack
        and top < DI_LEVEL
        and BATH_LEVEL > BASKET_Z + 0.03
    )
    if s.batch:
        f.batch_loaded = s.batch.all_supported()
        f.water_ready &= f.batch_loaded and s.batch.min_immersion_mm() > 0
    f.cup_tilt_deg = math.degrees(
        math.acos(float(np.clip(cup.pose.sp.to_transformation_matrix()[2, 2], -1, 1)))
    )
    f.button_contact = _touch_link(env, s.chem["links"]["button_start"])
    f.substrate_target = in_pocket(env, g, s.fixtures["target_rack"])
    f.grippers_clear = all(
        np.linalg.norm(a.tcp.pose.sp.p - g.pose.sp.p) > 0.08 for a in env.active_agents
    )
    if s.shared_output and f.substrate_target:
        right = env.active_agents[1].robot
        boundary = s.fixtures["target_rack"].pose.sp.p[0]
        f.grippers_clear &= (
            all(float(a.tcp.pose.sp.p[0]) < boundary - 0.47 for a in env.active_agents)
            and float(right.links_map["forearm_link"].pose.sp.p[0]) < -0.92
            and float(np.linalg.norm(np.asarray(right.get_qvel())[0, :6])) < 0.04
        )


def advance_wash(state, f, dt):
    """Only measured support, contact and motion advance this sequence."""
    safe = f.stable and f.released
    state.start_grasp |= f.edge_grasp and f.substrate_at_input
    state.has_rack_loaded |= bool(
        state.start_grasp and f.slide_in_rack and f.rack_on_table and f.batch_loaded and safe
    )
    if state.has_rack_loaded and not state.dryer_reopened and not f.rack_aligned:
        state.failed, state.failure_reason = True, "slide_left_carrier"
        return False
    if state.has_beaker_returned and not f.beaker_on_table:
        state.failed, state.failure_reason = True, "returned_beaker_displaced"
        return False
    if f.cup_tilt_deg > 10.0:
        state.failed, state.failure_reason = True, "cleaning_beaker_tilt"
        return False
    state.dip_lift |= (
        state.has_rack_loaded and f.rack_held and not f.rack_on_table and f.rack_aligned
    )
    state.has_beaker_loaded |= bool(state.dip_lift and f.water_ready and f.beaker_on_table and safe)
    if state.has_beaker_loaded and not state.has_beaker_returned and not f.water_ready:
        state.failed, state.failure_reason = True, "unsupported_rack_or_insufficient_immersion"
        return False
    state.cup_lift |= state.has_beaker_loaded and f.cup_held and not f.beaker_on_table
    # START needs a settled load. During sonication keep the entire support
    # chain and clearance, allowing angular vibration of the thin glass.
    coupled = f.water_ready and f.beaker_in_cleaner and f.cover_open and f.released
    ready = coupled and f.stable
    state.bath_loaded |= state.cup_lift and ready
    if state.bath_loaded and not state.has_cleaned and not coupled:
        state.failed, state.failure_reason = True, "indirect_bath_support_lost"
        return False
    push = f.button_contact and not state.previous_start_contact
    state.previous_start_contact = f.button_contact
    if state.running:
        state.run_dwell += dt
        if state.run_dwell >= state.run_required:
            state.running = False
            state.has_cleaned = True
    elif push and state.bath_loaded and ready and not state.has_cleaned:
        state.running = True
    state.cup_withdrawn |= state.has_cleaned and f.cup_held and not f.beaker_in_cleaner
    state.has_beaker_returned |= (
        state.cup_withdrawn and f.beaker_on_table and f.water_ready and safe
    )
    state.rack_removed |= (
        state.has_beaker_returned and f.rack_held and f.beaker_on_table and not f.rack_in_beaker
    )
    state.ready_to_dry |= (
        state.rack_removed and f.beaker_on_table and f.slide_in_rack and f.rack_at_handover and safe
    )
    if state.ready_to_dry:
        advance_oven(state, f, safe)
    if state.dryer_reopened and not state.has_dryer_unloaded and not f.rack_aligned:
        state.failed, state.failure_reason = True, "premature_slide_removal"
        return False
    state.extracted |= (
        state.has_dryer_unloaded
        and f.rack_on_table
        and f.oven_door_closed
        and f.edge_grasp
        and not f.rack_aligned
    )
    steps = [
        (state.has_rack_loaded, "load_carrier"),
        (state.has_beaker_loaded, "load_beaker"),
        (state.bath_loaded, "load_cleaner"),
        (state.running or state.has_cleaned, "start_cleaning"),
        (state.has_cleaned, "clean"),
        (state.has_beaker_returned, "return_beaker"),
        (state.ready_to_dry, "remove_rack"),
        (state.has_dryer_opened, "open_dryer"),
        (state.has_dryer_loaded, "load_dryer"),
        (state.oven_cycle_seen, "close_dryer"),
        (state.input_dry, "dry_substrate"),
        (state.dryer_reopened, "reopen_dryer"),
        (state.has_dryer_unloaded, "unload_dryer"),
        (f.oven_door_closed, "park_dryer"),
    ]
    state.phase = next((name for complete, name in steps if not complete), "retrieve_carrier")
    return bool(
        state.extracted
        and f.oven_door_closed
        and f.rack_on_table
        and f.beaker_on_table
        and f.substrate_target
        and f.grippers_clear
        and safe
        and not state.failed
    )


def advance_oven(s, f, safe):
    if f.oven_door_contact:
        if s.input_dry:
            s.door_reopen_touch = True
        elif s.has_dryer_loaded:
            s.door_close_touch = True
        else:
            s.door_open_touch = True
    accessible = s.door_open_touch and f.oven_door_open and f.oven_rack_in
    supported = f.oven_sample_loaded and safe and f.slide_in_rack
    enclosed = f.oven_door_closed and f.oven_rack_in and supported
    s.has_dryer_opened |= accessible
    s.has_dryer_loaded |= accessible and supported
    if f.oven_failure_reason:
        s.failed, s.failure_reason = True, f.oven_failure_reason
        return
    if (
        s.has_dryer_loaded
        and s.door_close_touch
        and enclosed
        and f.oven_running
        and f.oven_power_on
    ):
        s.oven_cycle_seen = True
    if s.oven_cycle_seen and not s.input_dry:
        if not enclosed or not f.oven_power_on or not (f.oven_running or f.oven_process_complete):
            s.failed, s.failure_reason = True, "oven_cycle_interrupted"
            return
        s.input_dwell = f.oven_dwell
        s.input_dry = f.oven_process_complete and not f.oven_running
    s.dryer_reopened |= s.input_dry and s.door_reopen_touch and accessible and supported
    s.shelf_pinched |= (
        s.dryer_reopened and accessible and f.oven_grasp_at_shelf and f.oven_process_complete
    )
    s.has_dryer_unloaded |= (
        s.shelf_pinched and accessible and f.rack_on_table and f.slide_in_rack and safe
    )
