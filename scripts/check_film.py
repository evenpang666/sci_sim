"""Audit film CLI reports independently of the renderer, without loading pickle data."""

import argparse
import json
import math
from itertools import groupby
from pathlib import Path


def require(condition, detail):
    if not condition:
        raise ValueError(detail)


def audit_oven(coat):
    """Validate physical custody and oven telemetry independently of the success bit."""
    state = coat["state"]
    for flag in (
        "has_dryer_loaded",
        "oven_cycle_seen",
        "input_dry",
        "dryer_reopened",
        "has_dryer_unloaded",
        "has_substrate_loaded",
    ):
        require(state.get(flag), f"oven: missing {flag}")

    geo = coat["oven_geometry"]
    require(geo["rack_travel_m"] == 0 and geo["scale"] > 0, "oven: expected fixed shelf")
    exposed = {"oven_door_open", "oven_rack_in"}
    supported = {"oven_sample_loaded", "released", "stable", "face_up", "grippers_clear"}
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
        "open_lid", exposed | {"substrate_held", "oven_grasp_at_shelf", "oven_process_complete"}
    )
    require(not pickup["supported"] and not pickup["heating_enabled"], "oven: invalid pickup")
    site = [
        x + d * geo["scale"]
        for x, d in zip(coat["layout_m"]["drying_oven"], (-0.030, -0.175, 0.195), strict=True)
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
    observe(
        "aspirate_sample",
        {"substrate_on_chuck", "released", "stable", "lid_open", "rotor_stopped", "face_up"},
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
                "load_dryer": 0,
                "unload_dryer": 0,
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
        require(h["tray_slots"] == slots and h["pitch_xy_mm"] == [30.3, 27.5], "tray geometry")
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
    raw = [
        d + x
        for d, x in zip(
            wash["layout_m"]["source_rack"], (0.0303 * row, 0.0275 * col, 0.011), strict=True
        )
    ]
    require(math.dist(raw, wash["input_position_m"]) < 0.0001, "incorrect initial glass")
    require(
        math.dist(raw, wash["handling"]["grips"]["load_carrier"]["start_m"]) < 0.001,
        "grasp away from selected slot",
    )

    # Reconstruct seat locations from machine geometry, independently of the
    # trajectory. A plausible path elsewhere cannot stand in for the specified trip.
    def site(stage, name, delta=(0.0, 0.0, 0.011)):
        return [x + d for x, d in zip(stage["layout_m"][name], delta, strict=True)]

    scale = coat["oven_geometry"]["scale"]
    oven = site(coat, "drying_oven", (-0.03 * scale, -0.175 * scale, 0.195 * scale))
    transfer = site(coat, "source_rack")
    handover = site(coat, "handover")
    chuck = site(coat, "instrument", (0.0, 0.023, 0.096))
    plate = site(coat, "anneal_plate", (0.0, 0.056, 0.085))
    basket = site(wash, "basket_rest", (0.060, 0.0, 0.0412))
    for stage, op, a, b in (
        (wash, "load_carrier", raw, basket),
        (wash, "retrieve_carrier", basket, site(wash, "target_rack")),
        (coat, "load_dryer", transfer, oven),
        (coat, "unload_dryer", oven, transfer),
        (coat, "handover", transfer, handover),
        (coat, "load_substrate", handover, chuck),
        (coat, "transfer_to_plate", chuck, plate),
        (coat, "retrieve_substrate", plate, site(coat, "target_rack")),
    ):
        g = stage["handling"]["grips"][op]
        for role, target in (("start_m", a), ("end_m", b)):
            # The removable basket itself can land several mm off its parking mark.
            tol = 0.012 if target is basket else 0.002
            require(math.dist(g[role], target) < tol, f"{op}: incorrect {role}")
    return total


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
    require(wash["state"]["has_cleaned"] and wash["state"]["has_basket_returned"], "wash")
    for stage, rack, end in ((wash, "target_rack", "output"), (coat, "source_rack", "input")):
        local = [
            x - y for x, y in zip(stage[end + "_position_m"], stage["layout_m"][rack], strict=True)
        ]
        require(math.dist(local, transfer["position_m"]) < 1e-6, "tray-relative position changed")
        q = stage[end + "_quaternion_wxyz"]
        require(math.dist(q, transfer["quaternion_wxyz"]) < 1e-6, "orientation changed")
    state = coat["state"]
    audit_oven(coat)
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
            (("clean", {"cover_closed", "rack_in_basket", "basket_in_bath", "button_contact"}),),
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
        "oven_dwell_s": round(state["input_dwell"], 3),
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
