"""Audit every step of a locally generated stride-1 film trace.

Only load trusted pickle data. For JSON-only inspection use check_film.py.
"""

import argparse
import json
import math
import pickle
from pathlib import Path

import numpy as np
from check_film import audit, require


def same_boundary_state(after, before):
    """All bodies and joint states, including both inactive arms, must match exactly."""
    return after.keys() == before.keys() and all(
        after[group].keys() == before[group].keys()
        and all(np.array_equal(after[group][k], before[group][k]) for k in after[group])
        for group in after
    )


def transfer_metrics(path, pairs, first, vertical=None):
    """Read orientation from wxyz body poses, independently of the gripper tool."""
    path = path.astype(np.float64)
    q = path[:, 3:7]
    w, x, y, z = (q / np.linalg.norm(q, axis=1, keepdims=True)).T
    # Project the upper-face normal onto world Z. Yaw is a rotation in the
    # table plane and must not be interpreted as spilling or flipping a sample.
    up = 1 - 2 * (x * x + y * y)
    if vertical == "load_carrier":
        require(np.all(abs(up) < 0.1), "stock was not upright")
    elif vertical == "retrieve_carrier":
        require(
            abs(up[0]) < 0.1 and up.min() > -0.1 and up[-1] > 0.98, "incorrect turn from vertical"
        )
    else:
        require(np.all(up > 0), "carried substrate turned face down")
    tilt = np.degrees(np.arccos(np.clip(up, -1, 1)))
    yaw = np.degrees(np.arctan2(2 * (x * y + w * z), 1 - 2 * (y * y + z * z)))
    weakest = int(pairs.min(axis=2).argmin())
    shift, substep = divmod(weakest, pairs.shape[1])
    return {
        "start_control_step": first,
        "end_control_step": first + len(path) - 1,
        "yaw_initial_deg": round(float(yaw[0]), 4),
        "yaw_final_deg": round(float(yaw[-1]), 4),
        "max_tilt_from_horizontal_deg": round(float(tilt.max()), 5),
        "max_tilt_step": first + int(tilt.argmax()),
        "lift_from_start_mm": round(float(path[:, 2].max() - path[0, 2]) * 1000, 3),
        "path_length_mm": round(
            float(np.linalg.norm(np.diff(path[:, :3], axis=0), axis=1).sum()) * 1000, 3
        ),
        "min_force_N": float(pairs.min()),
        "min_force_step": first + shift,
        "min_force_substep": substep + 1,
        "max_force_N": float(pairs.max()),
        "two_sides_samples": pairs.size // 2,
    }


def body_poses(frames, suffix, group="actors"):
    (name,) = [key for key in frames[0]["state"][group] if key.endswith("_" + suffix)]
    return np.asarray([f["state"][group][name][0].numpy() for f in frames], dtype=np.float64)


def check_nested_trace(stage, frames, glass):
    """Reconstruct the carrier and glass poses from independent free bodies."""
    from scipy.spatial.transform import Rotation

    def rot(x):
        return Rotation.from_quat(x[:, [4, 5, 6, 3]])

    def step(phase):
        return next(e["step"] for e in stage["events"] if e["phase"] == phase)

    # Verify all 15 physically separate panels, including a noncentral selection.
    first = frames[0]["state"]["actors"]
    panels = [v[0].numpy() for k, v in first.items() if "_blank_" in k]
    stock = np.asarray([glass[0], *panels])
    original = np.asarray(stage["layout_m"]["source_rack"])
    centers = stock[:, :3] + 0.001 * rot(stock).apply([0, 0, 1]) - original
    offsets = np.arange(-7, 8) * 0.0055
    selected = stage["handling"]["tray_slots"].index(stage["handling"]["input_slot"])
    require(
        len(stock) == 15
        and np.max(abs(centers[:, 0])) < 0.0001
        and np.max(abs(centers[:, 2] - 0.0155)) < 0.0001
        and np.max(abs(np.sort(centers[:, 1]) - offsets)) < 0.0001
        and abs(centers[0, 1] - offsets[selected]) < 0.0001
        and rot(stock).apply([0, 0, 1])[:, 1].max() < -0.999,
        "incorrect initial vertical comb or selected slot",
    )

    cup = body_poses(frames, "di_beaker_500")
    rack = body_poses(frames, "dip_carrier")
    for name, body in (("beaker", cup), ("rack", rack)):
        require(
            np.isfinite(body).all()
            and np.max(abs(np.linalg.norm(body[:, 3:7], axis=1) - 1)) < 1e-5,
            f"{name}: invalid body",
        )
        require(
            np.linalg.norm(np.diff(body[:, :3], axis=0), axis=1).max() < 0.025,
            f"{name}: discontinuous motion",
        )
    # Reconstruct the vessel axis independently of the logged float32 angles.
    axis = rot(cup).apply([0, 0, 1])
    tilts = np.rad2deg(np.arctan2(np.linalg.norm(axis[:, :2], axis=1), axis[:, 2]))
    require(
        float(tilts.max()) <= 10
        and math.isclose(float(tilts.max()), stage["carrier"]["max_cup_tilt_deg"], abs_tol=0.04),
        "cup tilt inconsistent with poses",
    )
    # The glass actor origin is on the lower broad face. Use the true centre.
    carrier = slice(
        step("load_beaker"), stage["handling"]["grips"]["retrieve_carrier"]["first_step"] + 1
    )
    normal = rot(glass[carrier]).apply([0, 0, 1])
    centre = glass[carrier, :3] + 0.001 * normal
    inv = rot(rack[carrier]).inv()
    inside = inv.apply(centre - rack[carrier, :3])
    require(
        np.abs(inside[:, 0]).max() < 0.009
        and np.abs(inside[:, 1] + 0.0228).max() < 0.00175
        and np.abs(inside[:, 2] - 0.0153).max() < 0.001
        and inv.apply(normal)[:, 1].max() < -0.98,
        "not vertical in the working groove",
    )
    wet = slice(step("load_cleaner"), step("remove_rack") + 1)
    rel = rot(cup[wet]).inv().apply(rack[wet, :3] - cup[wet, :3])
    require(
        np.linalg.norm(rel[:, :2], axis=1).max() < 0.00515
        and np.abs(rel[:, 2] - 0.0026).max() < 0.001
        and all(
            {"slide_in_rack", "rack_in_beaker", "water_ready"} <= set(f["custody"])
            for f in frames[wet]
        ),
        "nested wet load lost",
    )
    # Actual highest corner, including 2 mm thickness and the small measured tilt.
    local = rot(cup[wet]).inv()
    panel = (local * rot(glass[wet])).as_matrix()
    z = local.apply(glass[wet, :3] - cup[wet, :3])[:, 2]
    top = (
        z
        + 0.0125 * (abs(panel[:, 2, 0]) + abs(panel[:, 2, 1]))
        + 0.002 * np.maximum(0, panel[:, 2, 2])
    )
    level = 2.6 + stage["carrier"]["assumed_fill_ml"] * 1000 / (math.pi * (38.5 - 1.65) ** 2)
    require(
        math.isclose(level, stage["carrier"]["static_liquid_surface_mm"], abs_tol=1e-5),
        "DI surface inconsistent with volume",
    )
    depth = level - 1000 * top.max()
    require(depth > 0, "exposed slide in the bath")
    start, stop = step("clean"), step("return_beaker")
    bath = np.asarray(stage["layout_m"]["instrument"]) + [0, 0, 0.1717]
    require(
        np.linalg.norm(cup[start : stop + 1, :3] - bath, axis=1).max() < 0.009
        and all(
            "beaker_in_cleaner" in f["custody"] and "cup_held" not in f["custody"]
            for f in frames[start : stop + 1]
        ),
        "unseated beaker in ultrasound",
    )
    rest = np.asarray(stage["layout_m"]["cup_rest"])
    require(
        np.linalg.norm(cup[step("remove_rack") :, :3] - rest, axis=1).max() < 0.008,
        "cup did not stay on the bench",
    )
    oven = np.asarray(stage["layout_m"]["drying_oven"]) + [-0.055, -0.098, 0.156]
    cycle = slice(step("dry_substrate"), step("reopen_dryer") + 1)
    require(
        np.linalg.norm(rack[cycle, :3] - oven, axis=1).max() < 0.008
        and all(
            {"oven_door_closed", "oven_sample_loaded", "slide_in_rack", "rack_on_shelf"}
            <= set(f["custody"])
            and f["oven"]["door_rad"] <= 0.05
            for f in frames[cycle]
        ),
        "rack not enclosed in oven",
    )

    # Independently audit both pads on the cup wall or carrier post between
    # physical supports. Exclude liftoff/touchdown, where loads are shared.
    transports = {}
    for op in (
        "load_beaker",
        "load_cleaner",
        "return_beaker",
        "remove_rack",
        "stage_rack",
        "load_dryer",
        "unload_dryer",
        "return_dry_rack",
        "present_dry_rack",
    ):
        vessel = op in ("load_cleaner", "return_beaker")
        body = cup if vessel else rack
        indices = np.asarray([f["step"] for f in frames if f["operation"] == op])
        require(len(indices) > 1, f"{op}: missing transit")
        xyz = body[indices, :3]
        require(
            np.linalg.norm(xyz[-1] - xyz[0]) > 0.05 and np.ptp(xyz[:, 2]) > 0.01,
            f"{op}: no physical transfer",
        )
        # Any base above the bench without an instrument/other support.
        free = [
            i
            for i in indices
            if body[i, 2] > 0.762
            and not set(frames[i]["custody"]).intersection(
                ("beaker_in_cleaner",)
                if vessel
                else ("rack_in_beaker", "rack_on_shelf", "oven_sample_loaded")
            )
        ]
        held = "cup_held" if vessel else "rack_held"
        require(free and all(held in frames[i]["custody"] for i in free), f"{op}: dropped payload")
        payload = "di_beaker" if vessel else "slide_rack"
        forces = np.asarray([frames[i].get("support_n", {}).get(payload, [0.0] * 12) for i in free])
        require(
            forces.shape == (len(free), 12) and np.isfinite(forces).all() and forces.min() > 0.02,
            f"{op}: missing pad force on payload",
        )
        transports[op] = {
            "ticks": len(free),
            "paired_samples": forces.size,
            "min_paired_n": round(float(forces.min()), 5),
        }
    return {
        "upright_input_count": len(stock),
        "max_measured_cup_tilt_deg": round(float(tilts.max()), 5),
        "vertical_ticks": len(inside),
        "nested_ticks": len(rel),
        "min_static_immersion_mm": round(float(depth), 3),
        "max_rack_offset_in_beaker_mm": round(
            float(np.linalg.norm(rel[:, :2], axis=1).max() * 1000), 3
        ),
        "container_transfers": transports,
    }


def check_uv_trace(stage, frames, glass):
    def start(phase):
        return next(e["step"] for e in stage["events"] if e["phase"] == phase)

    joints = body_poses(frames, "novascan_psd_uv4", "articulations")[:, 13:17]
    # SAPIEN qpos order for the PSD-UV4 is hood, TIME, START and rear rocker.
    recorded = np.asarray(
        [
            [
                -f["uv"]["hood_rad"],
                -f["uv"]["time_mm"] * 0.001,
                -f["uv"]["start_mm"] * 0.001,
                f["uv"]["rocker_rad"],
            ]
            for f in frames[1:]
        ]
    )
    require(np.allclose(joints[1:], recorded, rtol=0, atol=1e-7), "UV joints differ from telemetry")
    begin, end, wait = start("uv_expose"), start("uv_wait"), start("uv_power_off")
    chamber = np.asarray(stage["layout_m"]["ozone"]) + stage.get("uv_geometry", {}).get(
        "stage_surface_root_m", [0, 0.031, 0.204])
    motion = np.linalg.norm(glass[begin : wait + 1, :3] - chamber, axis=1)
    require(
        motion.max() < 0.005
        and joints[begin : wait + 1, 0].min() > -0.012
        and joints[begin : wait + 1, 3].min() > 0.09,
        "UV cover, power or sample lost",
    )
    for i in range(begin, wait + 1):
        u = frames[i]["uv"]
        require(
            {"uv_closed", "uv_interlock", "uv_seated", "uv_power"} <= set(u["signals"])
            and ("uv_running" in u["events"]) == (i < end)
            and math.isclose(u["elapsed_s"], (min(end, i) - begin) / 20, abs_tol=1e-7)
            and math.isclose(u["wait_s"], max(i - end, 0) / 20, abs_tol=1e-7),
            "interrupted UV exposure or waiting period",
        )
    require(
        joints[start("reopen_uv") :, 3].max() < -0.09
        and joints[start("aspirate_sample") :, 0].min() > -0.012,
        "unsafe UV after treatment",
    )
    return {
        "uv_exposure_ticks": end - begin,
        "closed_wait_ticks": wait - end,
        "max_uv_stage_offset_mm": round(float(motion.max() * 1000), 4),
    }


def inspect(report, trace):
    summary = audit(report)
    nested = report.get("route") == "rack_uv"
    require(trace.get("route", "legacy") == report.get("route", "legacy"), "route mismatch")
    require(trace["success"] and trace["seed"] == report["seed"], "run identity")
    require(trace["stock_slot"] == report["stock_slot"], "wrong input slot")
    connected = bool(report.get("connected"))
    require(bool(trace.get("connected")) == connected, "different physical layout")
    if connected:
        wash, coat = trace["stages"]
        require(
            same_boundary_state(wash["frames"][-1]["state"], coat["frames"][0]["state"]),
            "actors changed at the handoff",
        )
    motions = {}
    total = 0
    max_step = 0.0
    max_blank = 0.0
    peak_normal_force = 0.0
    min_normal_force = float("inf")
    for st, recorded in zip(report["stages"], trace["stages"], strict=True):
        require(recorded["task"] == st["task"], "phase identity")
        frames = recorded["frames"]
        require([f["step"] for f in frames] == list(range(st["steps"] + 1)), "missing steps")
        actors = frames[0]["state"]["actors"]
        (key,) = [name for name in actors if name.endswith("_substrate")]
        require(key == st.get("entity", key), "different substrate actor")
        glass = np.asarray([f["state"]["actors"][key][0].numpy() for f in frames])
        require(glass.shape[1] == 13 and np.isfinite(glass).all(), "invalid body state")
        require(
            np.allclose(glass[0, :3], st["input_position_m"], atol=1e-7)
            and np.allclose(glass[-1, :3], st["output_position_m"], atol=1e-7),
            "endpoints",
        )
        delta = np.diff(glass[:, :3], axis=0)
        # A discontinuous step is detectable even when its endpoints are legal.
        jump = np.linalg.norm(delta, axis=1)
        max_step = max(max_step, float(jump.max()))
        require(jump.max() < 0.025, "discontinuous glass translation")
        require(np.max(abs(np.linalg.norm(glass[:, 3:7], axis=1) - 1)) < 1e-5, "glass rotation")
        spare_keys = sorted(k for k in actors if "_blank_" in k)
        expected = st["handling"]["other_slots"]
        require(len(spare_keys) == len(expected), "blank count")
        for k in spare_keys:
            pose = np.asarray([f["state"]["actors"][k][0, :7].numpy() for f in frames])
            d = np.linalg.norm(pose[:, :3] - pose[0, :3], axis=1)
            require(
                float(d.max()) <= 0.00025 and np.min(np.abs(pose[:, 3:7] @ pose[0, 3:7])) > 0.9999,
                "disturbed neighbour",
            )
            max_blank = max(max_blank, float(d.max()))
        if nested:
            check = check_nested_trace if st["task"] == "slide_cleaning" else check_uv_trace
            summary.update(check(st, frames, glass))
        grips = st["handling"]["grips"]
        carry = np.zeros(len(frames), dtype=bool)
        for op, grip in grips.items():
            begin, end = grip["first_step"], grip["last_step"] + 1
            carry[begin:end] = True
            require(
                np.allclose(glass[begin, :3], grip["start_m"], atol=1e-7)
                and np.allclose(glass[end - 1, :3], grip["end_m"], atol=1e-7)
                and abs(float(glass[begin:end, 2].max()) - grip["peak_z_m"]) < 1e-7,
                f"{op}: different trajectory",
            )
            samples = frames[begin:end]
            require(
                all(
                    f["operation"] == op
                    and f.get("carrying") == f.get("edge_arm") == grip["arm"]
                    and f["edge_force_n"] > 0.02
                    for f in samples
                ),
                f"{op}: unverified grip",
            )
            values = [f["edge_force_n"] for f in samples]
            pairs = np.asarray([f["edges_n"] for f in samples])
            ratio = st["physics_hz"] // st["control_hz"]
            require(
                pairs.shape == (len(samples), ratio, 2)
                and np.isfinite(pairs).all()
                and np.all(pairs > 0.02)
                and np.array_equal(pairs.min(axis=(1, 2)), values),
                f"{op}: broken substep contact or missing finger",
            )
            require(math.isclose(min(values), grip["min_edge_force_n"]), f"{op}: contact load")
            min_normal_force = min(min_normal_force, min(values))
            peak_normal_force = max(peak_normal_force, float(pairs.min(axis=2).max()))
            motions[op] = transfer_metrics(
                glass[begin:end], pairs, st["initial_control_step"] + begin, op if nested else None
            )
            total += len(samples)
        require(
            [i for i, f in enumerate(frames) if f.get("carrying") is not None]
            == np.flatnonzero(carry).tolist(),
            "unreported transfer",
        )
        require(all(f["task_phase"] == "complete" for f in frames[-1:]), "incomplete stage")
    require(total == summary["edge_steps"], "contact total")
    return {
        **summary,
        "same_scene": connected,
        "total_control_steps": sum(st["steps"] for st in report["stages"]),
        "transport_actions": len(motions),
        "transfers": motions,
        "max_glass_motion_per_tick_mm": max_step * 1000,
        "max_other_motion_from_start_mm": max_blank * 1000,
        "weaker_edge_load_range_n": [min_normal_force, peak_normal_force],
    }


def export_forces(report, trace, path):
    """One line per transported physics sample, independent of video frame rate."""
    import csv

    with path.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(
            (
                "control_step",
                "substep",
                "time_s",
                "task",
                "operation",
                "local_arm",
                "negative_x_edge_N",
                "positive_x_edge_N",
            )
        )
        start = 0
        for stage in trace["stages"]:
            for frame in stage["frames"]:
                if frame.get("carrying") is None:
                    continue
                step = start + frame["step"]
                for k, (minus, plus) in enumerate(frame["edges_n"], 1):
                    writer.writerow(
                        (
                            step,
                            k,
                            f"{(step - 1) / 20 + k / 240:.8f}",
                            stage["task"],
                            frame["operation"],
                            frame["carrying"],
                            minus,
                            plus,
                        )
                    )
            start += stage["frames"][-1]["step"]


def challenges(report, trace):
    """After a positive audit, check that evidence removed in memory is rejected."""
    from copy import deepcopy

    failures = {}

    def rejected(label, fn, *args):
        try:
            fn(*args)
        except ValueError as exc:
            failures[label] = str(exc)
        else:
            raise AssertionError(f"{label} was accepted")

    require(report["connected"], "challenge suite requires the continuous line")
    for name, stage, key, value in (
        ("extra_collider", 0, "glass_collision_shapes", 3),
        ("disturbed_neighbour", 0, "max_other_xy_mm", 0.3),
        ("contact_with_neighbour", 1, "other_contact", True),
        ("finger_on_upper_face", 1, "top_face_contact", True),
        ("wrong_source_slot", 0, "input_slot", "unassigned"),
    ):
        bad = deepcopy(report)
        bad["stages"][stage]["handling"][key] = value
        rejected(name, audit, bad)
    bad = deepcopy(report)
    bad["stages"][1]["entity_id"] += 1
    rejected("different_glass", audit, bad)
    nested = report.get("route") == "rack_uv"
    if nested:
        for key, value in (("liquid", "tap water"), ("assumed_fill_ml", 0)):
            bad = deepcopy(report)
            bad["stages"][0]["carrier"][key] = value
            rejected("invalid_" + key, audit, bad)
        for tag, field in (
            ("no_rear_switch", "rocker_rad"),
            ("missing_timer_travel", "time_mm"),
            ("missing_start_travel", "start_mm"),
            ("short_exposure", "elapsed_s"),
            ("short_closed_wait", "wait_s"),
        ):
            bad = deepcopy(report)
            for event in bad["stages"][1]["events"]:
                if "uv" in event:
                    event["uv"][field] = 0
            rejected(tag, audit, bad)
        bad = deepcopy(report)
        table = bad["stages"][1]["robot_contacts"]["raise_lid"]
        table["lid_glass"] = deepcopy(table["lid_handle"])
        rejected("finger_on_transparent_lid", audit, bad)
        bad = deepcopy(report)
        bad["stages"][0]["interarm_contacts"]["arm_pair"] = 1.0
        rejected("arms_collided", audit, bad)
        bad = deepcopy(report)
        for item in bad["stages"][0]["robot_contacts"]["load_beaker"].values():
            item["links"]["left_outer_finger"] = 0.2
        rejected("post_brush", audit, bad)
    cup_tests = (
        (
            "slide_in_rack",
            "water_ready",
            "beaker_in_cleaner",
            "basket_in_bath",
            "rack_in_beaker",
            "cup_held",
            "rack_held",
            "uv_lid_contact",
            "uv_interlock",
            "uv_master_contact",
            "uv_time_pressed",
            "uv_start_pressed",
            "uv_seated",
            "uv_power",
        )
        if nested
        else ()
    )
    for name, key, value in (
        ("wrong_arm", "arm", 1),
        ("pickup_away_from_shelf", "start_m", [0.05, 0.1, 0.8]),
        ("no_lift", "peak_z_m", 0.0),
        ("unaccounted_substep", "two_edge_substeps", 0),
    ):
        bad = deepcopy(report)
        bad["stages"][1]["handling"]["grips"]["handover" if nested else "unload_dryer"][key] = value
        rejected(name, audit, bad)
    for flag in (
        *cup_tests,
        "button_contact",
        "oven_door_contact",
        "oven_grasp_at_shelf",
        "plunger_contact",
        "substrate_following",
        "on_anneal_plate",
        "rotor_stopped",
    ):
        bad = deepcopy(report)
        for st in bad["stages"]:
            for e in st["events"]:
                if flag in e["facts"]:
                    e["facts"].remove(flag)
        rejected("no_" + flag, audit, bad)
    bad = deepcopy(report)
    bad["stages"][1]["state"]["cool_dwell"] = 0.0
    rejected("no_cooling", audit, bad)

    # Replace only the affected trace frame, without touching the input data.
    def altered(j, i):
        stages = [{**st, "frames": st["frames"].copy()} for st in trace["stages"]]
        frame = deepcopy(stages[j]["frames"][i])
        stages[j]["frames"][i] = frame
        return {**trace, "stages": stages}, frame

    if nested:
        for label, phase in (("beaker_removed", "clean"), ("rack_left_oven", "dry_substrate")):
            j = next(e["step"] for e in report["stages"][0]["events"] if e["phase"] == phase) + 2
            bad, frame = altered(0, j)
            suffix = "di_beaker_500" if phase == "clean" else "dip_carrier"
            name = next(n for n in frame["state"]["actors"] if n.endswith(suffix))
            frame["state"]["actors"][name][0, 1] += 0.012
            rejected(label, inspect, report, bad)
        j = next(e["step"] for e in report["stages"][1]["events"] if e["phase"] == "uv_wait") + 5
        bad, frame = altered(1, j)
        name = next(n for n in frame["state"]["articulations"] if n.endswith("novascan_psd_uv4"))
        frame["state"]["articulations"][name][0, 13] = -0.08
        rejected("lid_opened_during_wait", inspect, report, bad)
        bad, frame = altered(
            0,
            next(
                f["step"]
                for f in trace["stages"][0]["frames"]
                if f["operation"] == "return_beaker" and "cup_held" in f.get("custody", [])
            )
            + 50,
        )
        frame["support_n"]["di_beaker"][4] = 0.0
        rejected("lost_cup_pad_for_1_over_240_s", inspect, report, bad)
        for name, key, value in (
            ("inconsistent_volume", "static_liquid_surface_mm", 105.0),
            ("unreported_tilt", "max_cup_tilt_deg", 9.8),
        ):
            bad = deepcopy(report)
            bad["stages"][0]["carrier"][key] = value
            rejected(name, inspect, bad, trace)
        bad, frame = altered(0, 0)
        q = frame["state"]["actors"][report["stages"][0]["entity"]]
        q[0, 3:7] = 0
        q[0, 3] = 1
        rejected("flat_slide_in_vertical_stock", inspect, report, bad)
        t = (
            next(e["step"] for e in report["stages"][0]["events"] if e["phase"] == "dry_substrate")
            + 1
        )
        bad, frame = altered(0, t)
        frame["custody"].remove("rack_on_shelf")
        rejected("no_shelf_contact_during_heating", inspect, report, bad)
    i = report["stages"][0]["handling"]["grips"]["load_carrier"]["first_step"] + 3
    bad, frame = altered(0, i)
    frame["edges_n"][5] = (frame["edges_n"][5][0], 0.0)
    rejected("one_finger_missing_for_1_over_240_s", inspect, report, bad)
    bad, frame = altered(0, i)
    frame["state"]["actors"][report["stages"][0]["entity"]][0, 0] += 0.05
    rejected("glass_teleport", inspect, report, bad)
    wet = report["stages"][1]["handling"]["grips"]["transfer_to_plate"]
    bad, frame = altered(1, (wet["first_step"] + wet["last_step"]) // 2)
    pose = frame["state"]["actors"][report["stages"][1]["entity"]]
    pose[0, 3:7] = 0
    pose[0, 4] = 1  # Normalised 180-degree X rotation, translation untouched.
    rejected("wet_film_upside_down", inspect, report, bad)
    bad, frame = altered(0, i)
    other = next(key for key in frame["state"]["actors"] if "_blank_" in key)
    frame["state"]["actors"][other][0, 1] += 0.001
    rejected("neighbour_motion_in_trace", inspect, report, bad)
    bad, frame = altered(1, 0)
    joints = frame["state"]["articulations"]
    robot = max(joints.values(), key=lambda v: v.numel())
    robot[0, 13] += 0.01
    rejected("joint_reset_at_boundary", inspect, report, bad)
    bad, _ = altered(0, i)
    bad["stages"][0]["frames"].pop(i)
    rejected("missing_step", inspect, report, bad)
    return {"rejected": len(failures), "cases": failures}


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path, help="Own local film output with report.json and trace.pkl")
    p.add_argument(
        "--csv",
        action="store_true",
        help="Write edges.csv and per-transfer pose statistics in transfers.json",
    )
    p.add_argument("--challenges", action="store_true", help="Check corrupted data in memory")
    opts = p.parse_args()
    report = json.loads((opts.folder / "report.json").read_text())
    with (opts.folder / "trace.pkl").open("rb") as file:
        trace = pickle.load(file)
    result = inspect(report, trace)
    if opts.csv:
        export_forces(report, trace, opts.folder / "edges.csv")
        if report.get("route") == "rack_uv":
            from rack_signals import write_signals

            write_signals(opts.folder, report, trace)
        payload = {
            "scope": (
                "While carrying, body poses at 20 Hz and paired forces at 240 Hz. "
                "Yaw about world Z. Tilt is the angle between the upper surface normal "
                "and world +Z. Values are simulated, not hardware specifications."
            ),
            "slot": report["stock_slot"],
            "transfers": result["transfers"],
        }
        (opts.folder / "transfers.json").write_text(
            json.dumps(payload, indent=2, allow_nan=False) + "\n"
        )
    if opts.challenges:
        result["negative_controls"] = challenges(report, trace)
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()
