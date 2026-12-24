"""Audit film CLI reports independently of the renderer, without loading pickle data."""

import argparse
import json
import math
from itertools import groupby
from pathlib import Path


def require(condition, detail):
    if not condition:
        raise ValueError(detail)


def audit_oven(coat, *, loaded_rack=False):
    """Validate physical custody and oven telemetry independently of the success bit."""
    state = coat["state"]
    for flag in (
        "has_dryer_loaded",
        "oven_cycle_seen",
        "input_dry",
        "dryer_reopened",
        "has_dryer_unloaded",
        "extracted" if loaded_rack else "has_substrate_loaded",
    ):
        require(state.get(flag), f"oven: missing {flag}")

    geo = coat["oven_geometry"]
    require(geo["rack_travel_m"] == 0 and geo["scale"] > 0, "oven: expected fixed shelf")
    exposed = {"oven_door_open", "oven_rack_in"}
    supported = {"oven_sample_loaded", "released", "stable", "grippers_clear"}
    supported.update({"slide_in_rack", "beaker_on_table"} if loaded_rack else {"face_up"})
    inside = supported | {"oven_door_closed", "oven_rack_in", "oven_ready", "oven_power_on"}
    events = iter(coat["events"])
    last_step = -1

    def observe(phase, required):
        nonlocal last_step
        event = next(
            (e for e in events if e["phase"] == phase and required <= set(e["facts"])), None
        )
        require(event, f"oven: {phase} out of order or missing contact")
        require(event["step"] > last_step, "oven: non-monotonic steps")
        last_step = event["step"]
        obs = event["oven"]
        require(not obs["failure"], "oven: controller failure")
        return {**obs, "position_m": event["position_m"]}

    observe("open_dryer", {"oven_door_contact"})
    if loaded_rack:
        observe("load_dryer", exposed | {"rack_held", "oven_grasp_at_shelf", "slide_in_rack"})
    loaded = observe("close_dryer", exposed | supported)
    observe("close_dryer", {"oven_door_contact", "oven_sample_loaded"})
    start = observe("dry_substrate", inside | {"oven_running"})
    finish = observe("reopen_dryer", inside | {"oven_process_complete"})
    require(
        start["running"]
        and not start["complete"]
        and finish["complete"]
        and not finish["running"]
        and finish["door_rad"] <= 0.05,
        "oven: incomplete cycle",
    )
    require(
        start["required_s"] == finish["required_s"] > 0
        and state["input_dwell"] == finish["dwell_s"] >= finish["required_s"],
        "oven: short dwell",
    )
    require(
        start["heating_enabled"]
        and finish["heating_enabled"]
        and abs(finish["temperature_c"] - finish["setpoint_c"]) <= 1.0,
        "oven: not at set point",
    )
    observe("reopen_dryer", {"oven_door_contact", "oven_process_complete"})
    before = observe("unload_dryer", exposed | supported | {"oven_process_complete"})
    pickup = observe(
        "unload_dryer" if loaded_rack else "open_lid",
        exposed
        | {
            "rack_held" if loaded_rack else "substrate_held",
            "oven_grasp_at_shelf",
            "oven_process_complete",
        },
    )
    require(not pickup["supported"] and not pickup["heating_enabled"], "oven: invalid pickup")
    site = [
        x + d * geo["scale"]
        for x, d in zip(coat["layout_m"]["drying_oven"], (-0.030, -0.175, 0.195), strict=True)
    ]
    if loaded_rack:
        # Shelf is fixed. Disc rests on the shelf and the glass bottom is
        # 2.8 mm above it, in the second groove from the open side.
        site = [
            x + d
            for x, d in zip(coat["layout_m"]["drying_oven"], (-0.055, -0.1198, 0.1713), strict=True)
        ]
    for observation in (loaded, start, finish, before):
        pos = observation["position_m"]
        require(
            observation["supported"]
            and math.dist(pos[:2], site[:2]) < 0.008
            and abs(pos[2] - site[2]) < 0.002,
            "oven: glass outside fixed shelf site",
        )
    require(math.dist(before["position_m"], pickup["position_m"]) < 0.008, "oven: detached pickup")
    if loaded_rack:
        observe(
            "park_dryer",
            {"rack_on_table", "slide_in_rack", "oven_door_open", "oven_process_complete"},
        )
        observe("retrieve_carrier", {"oven_door_contact", "rack_on_table", "oven_door_closed"})
        return
    observe(
        "aspirate_sample",
        {"substrate_on_chuck", "released", "stable", "lid_open", "rotor_stopped", "face_up"},
    )


def ordered_witnesses(stage, checks):
    """Require measured events in order. Phases change on the confirming tick."""
    events = iter(stage["events"])
    result = {}
    last = -1
    for label, phase, facts, absent in checks:
        match = next(
            (
                e
                for e in events
                if e["phase"] == phase
                and set(facts.split()) <= set(e["facts"])
                and not set(absent.split()).intersection(e["facts"])
            ),
            None,
        )
        require(match and match["step"] > last, f"{label}: missing contact or wrong order")
        result[label] = match
        last = match["step"]
    return result


def audit_indirect_wash(wash):
    carrier = wash["carrier"]
    require(
        carrier["liquid"] == "deionized water"
        and carrier["beaker"] == "Borosil 1070024"
        and carrier["assumed_fill_ml"] == 300
        and 0 <= carrier["max_cup_tilt_deg"] <= 10,
        "invalid wash vessel",
    )
    require(
        all(
            wash["state"][key]
            for key in (
                "has_rack_loaded",
                "has_beaker_loaded",
                "cup_lift",
                "bath_loaded",
                "cup_withdrawn",
                "rack_removed",
                "ready_to_dry",
                "shelf_pinched",
                "extracted",
            )
        ),
        "incomplete wash custody",
    )
    wet = "slide_in_rack rack_in_beaker water_ready "
    bath = wet + "cover_open basket_in_bath beaker_in_cleaner "
    observed = ordered_witnesses(
        wash,
        (
            ("pick", "load_carrier", "substrate_at_input edge_grasp", ""),
            ("rack", "load_beaker", "slide_in_rack rack_on_table released stable", ""),
            ("raise", "load_beaker", "slide_in_rack rack_held", "rack_on_table"),
            ("cup", "load_cleaner", wet + "beaker_on_table released stable", ""),
            ("lift", "load_cleaner", wet + "cup_held", "beaker_on_table beaker_in_cleaner"),
            ("tank", "start_cleaning", bath + "released stable", ""),
            ("start", "clean", bath + "button_contact released stable", ""),
            ("stop", "return_beaker", bath + "released", ""),
            ("withdraw", "return_beaker", wet + "cup_held", "beaker_in_cleaner beaker_on_table"),
            ("return", "remove_rack", wet + "beaker_on_table stable released", "beaker_in_cleaner"),
            (
                "separate",
                "remove_rack",
                "slide_in_rack beaker_on_table rack_held",
                "rack_in_beaker",
            ),
            (
                "rest",
                "open_dryer",
                "slide_in_rack rack_at_handover beaker_on_table released stable",
                "",
            ),
            (
                "dry",
                "retrieve_carrier",
                "oven_door_closed oven_process_complete slide_in_rack rack_on_table",
                "",
            ),
            (
                "extract",
                "retrieve_carrier",
                "oven_door_closed edge_grasp rack_on_table",
                "rack_aligned",
            ),
        ),
    )
    elapsed = (observed["stop"]["step"] - observed["start"]["step"]) / wash["control_hz"]
    require(elapsed + 1e-7 >= wash["state"]["run_required"] > 0, "early cup removal")
    for event in wash["events"]:
        if observed["cup"]["step"] <= event["step"] <= observed["return"]["step"]:
            require(set(wet.split()) <= set(event["facts"]), "rack left beaker in transit")
        if observed["rack"]["step"] <= event["step"] <= observed["dry"]["step"]:
            require("rack_aligned" in event["facts"], "glass left rack in transit")


def audit_uv(coat):
    st = coat["state"]
    require(
        st["incoming_dry"]
        and st["uv_unloaded"]
        and st["uv_switched_off"]
        and st["uv_complete"]
        and not st["uv_running"],
        "incomplete UV treatment",
    )
    seated = "uv_seated released stable face_up grippers_clear "
    sealed = seated + "uv_closed uv_interlock "
    active = sealed + "uv_power "
    obs = ordered_witnesses(
        coat,
        (
            ("open", "open_uv", "uv_lid_contact", "uv_power"),
            ("access", "load_uv", "uv_open", "uv_power"),
            ("grasp", "load_uv", "edge_grasp uv_open", "uv_power"),
            ("place", "close_uv", seated + "uv_open", "uv_power"),
            ("lid", "close_uv", "uv_lid_contact uv_seated", "uv_power"),
            ("close", "uv_power_on", sealed, "uv_power"),
            ("on", "uv_time", active + "uv_master_contact", ""),
            ("time", "uv_start", active + "uv_time_pressed", "uv_start_pressed"),
            ("start", "uv_expose", active + "uv_start_pressed", "uv_time_pressed"),
            ("end", "uv_wait", active, ""),
            ("wait", "uv_power_off", active, ""),
            ("off", "reopen_uv", sealed + "uv_master_contact", "uv_power"),
            ("reopen", "reopen_uv", "uv_lid_contact uv_seated", "uv_power"),
            ("access_again", "unload_uv", seated + "uv_open", "uv_power"),
            ("pinch", "unload_uv", "uv_seated uv_open edge_grasp", "uv_power"),
            ("lift", "open_lid", "uv_open edge_grasp", "uv_power uv_seated"),
            (
                "chuck",
                "aspirate_sample",
                "uv_closed substrate_on_chuck lid_open rotor_stopped face_up",
                "uv_power",
            ),
        ),
    )
    scale = coat["uv_time_scale_s_per_min"]
    require(
        scale == 1 and obs["time"]["uv"]["minutes"] == st["uv_minutes"] == 15, "incorrect UV preset"
    )
    require(
        obs["time"]["uv"]["time_mm"] > 0.7
        and obs["start"]["uv"]["start_mm"] > 0.7
        and obs["on"]["uv"]["rocker_rad"] > 0.09
        and obs["off"]["uv"]["rocker_rad"] < -0.09
        and obs["access"]["uv"]["hood_rad"] > 1.29
        and obs["access_again"]["uv"]["hood_rad"] > 1.29,
        "unmeasured UV controls",
    )
    for start, finish, key, duration, value in (
        ("start", "end", "elapsed_s", st["uv_minutes"], st["uv_elapsed"]),
        ("end", "wait", "wait_s", 5, st["uv_dark_s"]),
    ):
        dt = (obs[finish]["step"] - obs[start]["step"]) / coat["control_hz"]
        require(
            dt >= duration * scale
            and math.isclose(dt, obs[finish]["uv"][key])
            and math.isclose(dt, value),
            "short UV exposure or dark wait",
        )
    for event in coat["events"]:
        if obs["start"]["step"] <= event["step"] <= obs["wait"]["step"]:
            require(
                set(active.split()) <= set(event["facts"]) and event["uv"]["hood_rad"] < 0.012,
                "UV lid or support interrupted",
            )


def audit_pipette(coat):
    events = iter(coat["events"])
    last = -1
    for phase, immersed, over, low, high in (
        ("aspirate_sample", False, False, 0.004, 0.0075),
        ("aspirate_sample", True, False, 0.004, 0.0075),
        ("dispense_sample", True, False, 0, 0.001),
        ("dispense_sample", False, True, 0.004, 0.0075),
        ("return_pipette", False, True, 0.0075, 0.010),
    ):

        def valid(e, phase=phase, low=low, high=high, immersed=immersed, over=over):
            f = e["facts"]
            return (
                e["phase"] == phase
                and low <= e["plunger_m"] < high
                and (not low or "plunger_contact" in f)
                and "pipette_held" in f
                and "substrate_on_chuck" in f
                and ("pipette_at_source" in f) == immersed
                and ("tip_over_sample" in f) == over
            )

        event = next((e for e in events if valid(e)), None)
        require(event and event["step"] > last, f"{phase}: invalid piston stroke")
        last = event["step"]


def audit_handling(report):
    """Reject a visually plausible result without opposing contacts or tray custody."""
    wash, coat = report["stages"]
    nested = report.get("route") == "rack_uv"
    slots = [r + c for r in "ABCDE" for c in "123"]
    selected = report["stock_slot"]
    require(selected in slots, "input index")
    connected = report.get("connected", False)
    if connected:
        require(
            wash["entity"] == coat["entity"] and wash["entity_id"] == coat["entity_id"],
            "glass identity",
        )
        require(
            wash["initial_control_step"] == 0
            and wash["final_control_step"] == coat["initial_control_step"] == wash["steps"]
            and coat["final_control_step"] == wash["steps"] + coat["steps"],
            "control clock",
        )
        require(
            wash["output_position_m"] == coat["input_position_m"]
            and wash["output_quaternion_wxyz"] == coat["input_quaternion_wxyz"]
            and math.dist(wash["layout_m"]["target_rack"], coat["layout_m"]["source_rack"]) < 1e-6,
            "discontinuous physical transfer",
        )
    total = 0
    for stage, sites in (
        (wash, {"load_carrier": 1, "retrieve_carrier": 1}),
        (
            coat,
            {
                **({"load_uv": 0} if nested else {"load_dryer": 0, "unload_dryer": 0}),
                "handover": 0,
                "load_substrate": 1,
                "transfer_to_plate": 1,
                "retrieve_substrate": 1,
            },
        ),
    ):
        h = stage["handling"]
        require(stage["physics_hz"] == 240 and stage["control_hz"] == 20, "unexpected sampling")
        ratio = stage["physics_hz"] // stage["control_hz"]
        require(
            h["glass_size_mm"] == [25, 25, 2] and h["glass_collision_shapes"] == 1,
            "expected one unmodified square",
        )
        require(not h["top_face_contact"], "finger on upper surface")
        pitch = [0, 5.5] if nested and stage is wash else [30.3, 27.5]
        require(h["tray_slots"] == slots and h["pitch_xy_mm"] == pitch, "tray geometry")
        require(
            h["input_slot"] == (selected if stage is wash else "C2") and h["output_slot"] == "C2",
            "slot selection",
        )
        others = [slot for slot in slots if slot != selected] if stage is wash or connected else []
        require(
            h["other_slots"] == others
            and not h["other_contact"]
            and 0 <= h["max_other_xy_mm"] <= 0.25,
            "unused glass moved or touched",
        )
        require(stage["output_xy_error_mm"] < 1.01, "outside target pocket")
        require(set(h["grips"]) == set(sites), "missing transfer")
        last = 0
        for op, arm in sites.items():
            g = h["grips"][op]
            first = g["first_step"]
            require(
                g["arm"] == arm and last < first <= g["last_step"] <= stage["steps"],
                f"{op}: wrong arm or out of sequence",
            )
            last = g["last_step"]
            require(
                g["two_edge_steps"] == g["carry_steps"] == last - first + 1
                and g["two_edge_substeps"] == ratio * g["carry_steps"]
                and math.isfinite(g["min_edge_force_n"])
                and g["min_edge_force_n"] > 0.02,
                f"{op}: interrupted two-edge contact",
            )
            total += g["two_edge_steps"]
            require(
                g["peak_z_m"] - max(g["start_m"][2], g["end_m"][2]) >= 0.02
                and math.dist(g["start_m"], g["end_m"]) > 0.04,
                f"{op}: no physical lift",
            )
            contacts = [e for e in stage["events"] if first <= e["step"] <= last]
            require(
                contacts
                and contacts[0]["step"] == first
                and all(
                    e["operation"] == op
                    and e["carrying"] == e["edge_arm"] == arm
                    and e["edge_force_n"] > 0.02
                    and len(e["edges_n"]) == ratio
                    and all(
                        len(pair) == 2 and all(math.isfinite(v) and v > 0.02 for v in pair)
                        for pair in e["edges_n"]
                    )
                    and min(map(min, e["edges_n"])) == e["edge_force_n"]
                    and "edge_grasp" in e["facts"]
                    for e in contacts
                ),
                f"{op}: missing contact event",
            )
        require(
            all(
                "top_face_contact" not in e["facts"] and "stock_disturbed" not in e["facts"]
                for e in stage["events"]
            ),
            "invalid tray or top contact",
        )
    row, col = "ABCDE".index(selected[0]) - 2, int(selected[1]) - 2
    offset = (0.0303 * row, 0.0275 * col, 0.011)
    if nested:
        offset = (0, (slots.index(selected) - 7) * 0.0055 + 0.001, 0.0155)
    raw = [d + x for d, x in zip(wash["layout_m"]["source_rack"], offset, strict=True)]
    require(math.dist(raw, wash["input_position_m"]) < 0.0001, "incorrect initial glass")
    require(
        math.dist(raw, wash["handling"]["grips"]["load_carrier"]["start_m"]) < 0.001,
        "grasp away from selected slot",
    )

    # Reconstruct seat locations from machine geometry, independently of the
    # trajectory. A plausible path elsewhere cannot stand in for the specified trip.
    def site(stage, name, delta=(0.0, 0.0, 0.011)):
        return [x + d for x, d in zip(stage["layout_m"][name], delta, strict=True)]

    transfer = site(coat, "source_rack")
    handover = site(coat, "handover")
    chuck = site(coat, "instrument", (0.0, 0.023, 0.096))
    plate = site(coat, "anneal_plate", (0.0, 0.056, 0.085))
    if nested:
        seat = (0, -0.0218, 0.0153)
        basket = site(wash, "dip_start", seat)
        pickup = site(wash, "dip_start" if connected else "dry_pickup", seat)
        # Old reports predate the Blender asset and retain their old landmark.
        chamber = site(coat, "ozone", coat.get("uv_geometry", {}).get(
            "stage_surface_root_m", (0, 0.031, 0.204)))
        treatment = ((coat, "load_uv", transfer, chamber), (coat, "handover", chamber, handover))
    else:
        scale = coat["oven_geometry"]["scale"]
        oven = site(coat, "drying_oven", (-0.03 * scale, -0.175 * scale, 0.195 * scale))
        basket = pickup = site(wash, "basket_rest", (0.060, 0.0, 0.0412))
        treatment = (
            (coat, "load_dryer", transfer, oven),
            (coat, "unload_dryer", oven, transfer),
            (coat, "handover", transfer, handover),
        )
    for stage, op, a, b in (
        (wash, "load_carrier", raw, basket),
        (wash, "retrieve_carrier", pickup, site(wash, "target_rack")),
        *treatment,
        (coat, "load_substrate", handover, chuck),
        (coat, "transfer_to_plate", chuck, plate),
        (coat, "retrieve_substrate", plate, site(coat, "target_rack")),
    ):
        g = stage["handling"]["grips"][op]
        for role, target in (("start_m", a), ("end_m", b)):
            # The removable basket itself can land several mm off its parking mark.
            tol = 0.012 if target is basket or target is pickup else 0.002
            require(math.dist(g[role], target) < tol, f"{op}: incorrect {role}")
    return total


def audit_robot_contacts(stage, *, disturbed=False):
    """A successful task alone does not exclude grazing a neighbouring part."""
    expected = {
        "substrate": "load_carrier retrieve_carrier load_uv handover load_substrate transfer_to_plate retrieve_substrate",
        "dip_carrier": "load_beaker remove_rack stage_rack load_dryer unload_dryer return_dry_rack present_dry_rack",
        "di_beaker_500": "load_cleaner return_beaker",
        "button_start": "start_cleaning start_spin",
        "door_handle": "open_dryer close_dryer reopen_dryer park_dryer",
        "uv_hood": "open_uv close_uv reopen_uv park_uv",
        "uv_master": "uv_power_on uv_power_off",
        "uv_time": "uv_time",
        "uv_start": "uv_start",
        "lid_handle": "raise_lid lower_lid reopen_lid",
        "pipette": (
            "grasp_pipette withdraw_pipette approach_precursor press_first_stop_in_air "
            "immerse_pressed_tip release_plunger_in_liquid position_over_glass "
            "dispense_first_stop dispense_blowout clear_dispense_area return_pipette"
        ),
        "pipette_plunger": (
            "press_first_stop_in_air immerse_pressed_tip release_plunger_in_liquid "
            "dispense_first_stop dispense_blowout"
        ),
    }
    required = (
        "load_carrier load_beaker load_cleaner start_cleaning return_beaker remove_rack stage_rack "
        "open_dryer load_dryer close_dryer reopen_dryer unload_dryer park_dryer return_dry_rack "
        "present_dry_rack retrieve_carrier"
        if stage["task"] == "slide_cleaning"
        else "open_uv load_uv close_uv uv_power_on uv_time uv_start uv_power_off reopen_uv handover "
        "park_uv raise_lid load_substrate grasp_pipette dispense_blowout return_pipette "
        "lower_lid start_spin reopen_lid transfer_to_plate retrieve_substrate"
    )
    require(stage.get("interarm_contacts") == {}, "missing arm audit or inter-arm collision")
    contacts = stage.get("robot_contacts", {})
    observed = set()
    for op, items in contacts.items():
        for key, m in items.items():
            part = key.removeprefix("scene-0_").removeprefix("station0_").removeprefix("station1_")
            if disturbed and part.startswith("loose_"):
                continue
            require(op in expected.get(part, "").split(), f"{op}: incidental contact with {key}")
            pads = {"right_inner_finger_pad", "left_inner_finger_pad"}
            if part == "uv_master":
                pads.add("right_inner_finger")
            require(m["links"] and m["links"].keys() <= pads, f"{op}: unexpected link hit {key}")
            require(
                1 <= m["first"] <= m["last"] <= stage["steps"]
                and 0 < m["ticks"] <= m["last"] - m["first"] + 1
                and 0 < m["peak_n"] == max(m["links"].values()) < math.inf,
                f"{op}: contact metadata",
            )
            observed.add(op)
    require(set(required.split()) <= observed, f"{stage['task']}: missing robot contacts")


def audit(report):
    """Check measured contacts, phase order, custody and final placement in a saved run."""
    require(report["success"] and "error" not in report, "incomplete execution")
    wash, coat = report["stages"]
    require([wash["task"], coat["task"]] == ["slide_cleaning", "spin_coating"], "stage order")
    edge_steps = audit_handling(report)
    transfer = report["handoff"]
    for stage in (wash, coat):
        require(stage["sample_id"] == report["sample_id"] == transfer["sample_id"], "sample ID")
        state = stage["state"]
        require(state["success"] and not state["failed"], stage["task"])
        require(state["run_dwell"] >= state["run_required"], "short instrument cycle")
        require(state["settle_dwell"] >= 0.3, "insufficient settling time")
        last = stage["events"][-1]
        require(last["step"] == stage["steps"] and last["phase"] == "complete", "last event")
        require(
            {"released", "stable", "substrate_target", "grippers_clear"} <= set(last["facts"]),
            "glass not resting on tray",
        )
    nested = report.get("route") == "rack_uv"
    returned = "has_beaker_returned" if nested else "has_basket_returned"
    require(wash["state"]["has_cleaned"] and wash["state"][returned], "wash")
    for stage, rack, end in ((wash, "target_rack", "output"), (coat, "source_rack", "input")):
        local = [
            x - y for x, y in zip(stage[end + "_position_m"], stage["layout_m"][rack], strict=True)
        ]
        require(math.dist(local, transfer["position_m"]) < 1e-6, "tray-relative position changed")
        q = stage[end + "_quaternion_wxyz"]
        require(math.dist(q, transfer["quaternion_wxyz"]) < 1e-6, "orientation changed")
    state = coat["state"]
    if nested:
        for st in (wash, coat):
            audit_robot_contacts(st, disturbed=bool(report.get("obstacles")))
        audit_indirect_wash(wash)
        audit_uv(coat)
    audit_oven(wash if nested else coat, loaded_rack=nested)
    audit_pipette(coat)
    require(state["has_spin_reopened"], "coater lid")
    require(
        (state["source_doses"], state["pipette_doses"], state["dose_count"]) == (0, 0, 1),
        "dose balance",
    )
    require(
        coat["peak_chuck_rad_s"] >= 2
        and coat["following_steps"] >= state["run_required"] * coat["control_hz"] - 1e-6,
        "motor motion",
    )
    require(
        coat["max_follow_error_m"] < 0.004 and coat["min_alignment_cos_half_angle"] > 0.998,
        "chuck slip",
    )
    for phase in ("dry", "anneal", "cool"):
        require(state[phase + "_dwell"] >= state[phase + "_required"], phase)
    films = [key for key, _ in groupby(e["film"] for e in coat["events"])]
    require(films == ["bare", "dosed", "wet", "dry", "annealed"], "film progression")
    for stage, milestones in (
        (
            wash,
            (
                (
                    "clean",
                    {
                        "cover_open",
                        "basket_in_bath",
                        "water_ready",
                        "beaker_in_cleaner",
                        "button_contact",
                    }
                    if nested
                    else {"cover_closed", "rack_in_basket", "basket_in_bath", "button_contact"},
                ),
            ),
        ),
        (
            coat,
            (
                ("dispense_sample", {"pipette_at_source", "substrate_on_chuck"}),
                ("return_pipette", {"tip_over_sample", "substrate_on_chuck"}),
                ("close_lid", {"pipette_returned"}),
                ("spin", {"lid_closed", "start_contact", "substrate_on_chuck"}),
                ("reopen_lid", {"chuck_motion_valid", "substrate_following"}),
                ("transfer_to_plate", {"lid_open", "rotor_stopped"}),
                ("dry_film", {"on_anneal_plate", "grippers_clear"}),
                ("anneal_film", {"on_anneal_plate", "grippers_clear"}),
                ("retrieve_substrate", {"on_anneal_plate", "grippers_clear"}),
                ("cool_film", {"substrate_target", "face_up"}),
                ("complete", {"face_up", "rotor_stopped", "pipette_returned"}),
            ),
        ),
    ):
        events = iter(stage["events"])
        for phase, expected in milestones:
            match = next((e for e in events if e["phase"] == phase), None)
            require(match and expected <= set(match["facts"]), f"{phase}: missing contact or order")
    return {
        "seed": report["seed"],
        "connected": report.get("connected", False),
        "stock_slot": report["stock_slot"],
        "edge_steps": edge_steps,
        "edge_physics_samples": edge_steps * (wash["physics_hz"] // wash["control_hz"]),
        "wash_steps": wash["steps"],
        "coat_steps": coat["steps"],
        "oven_dwell_s": round((wash["state"] if nested else state)["input_dwell"], 3),
        **(
            {
                "max_cup_tilt_deg": wash["carrier"]["max_cup_tilt_deg"],
                "uv_preset_min": state["uv_minutes"],
                "uv_elapsed_s": round(state["uv_elapsed"], 3),
                "uv_wait_s": round(state["uv_dark_s"], 3),
            }
            if nested
            else {}
        ),
        "output_xy_mm": round(coat["output_xy_error_mm"], 4),
        "following_steps": coat["following_steps"],
        "film": films[-1],
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("reports", nargs="+", type=Path)
    args = parser.parse_args()
    for path in args.reports:
        try:
            print(json.dumps(audit(json.loads(path.read_text()))))
        except (KeyError, ValueError, TypeError, IndexError) as exc:
            parser.error(f"{path}: {exc}")


if __name__ == "__main__":
    main()
