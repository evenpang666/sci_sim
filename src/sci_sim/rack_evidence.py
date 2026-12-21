"""Instrument, custody and incidental contact diagnostics for the rack/UV route."""

from __future__ import annotations

from .uv_ozone import OFF_WAIT, SECONDS_PER_MINUTE
from .wash_labware import CHANNELS, DI_LEVEL, DI_ML, STOCK_PITCH, WORK_Y

WASH_FLAGS = (
    "rack_held",
    "cup_held",
    "slide_in_rack",
    "rack_in_beaker",
    "water_ready",
    "beaker_in_cleaner",
    "beaker_on_table",
    "button_contact",
    "rack_on_table",
    "rack_on_shelf",
    "oven_door_contact",
    "oven_sample_loaded",
    "oven_door_open",
    "oven_door_closed",
    "oven_grasp_at_shelf",
    "oven_running",
    "oven_process_complete",
    "substrate_target",
)
UV_FLAGS = (
    "uv_open",
    "uv_closed",
    "uv_seated",
    "uv_lid_contact",
    "uv_master_contact",
    "uv_power",
    "uv_interlock",
    "uv_time_pressed",
    "uv_start_pressed",
)
UV_STATES = (
    "uv_opened",
    "uv_input_grasp",
    "uv_loaded",
    "uv_sealed",
    "uv_armed",
    "uv_running",
    "uv_complete",
    "uv_standby",
    "uv_switched_off",
    "uv_reopened",
    "uv_exit_grasp",
    "uv_unloaded",
)


def verified_wash(state, facts):
    return (
        state.has_rack_loaded
        and state.has_beaker_loaded
        and state.bath_loaded
        and state.has_cleaned
        and state.has_beaker_returned
        and state.ready_to_dry
        and state.has_dryer_loaded
        and state.oven_cycle_seen
        and state.input_dry
        and state.dryer_reopened
        and state.has_dryer_unloaded
        and state.extracted
        and facts.beaker_on_table
        and facts.rack_on_table
        and facts.oven_door_closed
        and not facts.oven_failure_reason
    )


def verified_uv(state, facts):
    return (
        state.incoming_dry
        and state.uv_unloaded
        and state.uv_reopened
        and state.uv_switched_off
        and not facts.uv_power
        and state.uv_complete
        and state.uv_minutes > 0
        and state.uv_elapsed + 1e-9 >= state.uv_minutes * SECONDS_PER_MINUTE
        and state.uv_dark_s + 1e-9 >= OFF_WAIT
        and not state.uv_running
    )


def setup(station, report):
    report["robot_contacts"] = {}
    report["interarm_contacts"] = {}
    if station.task == "slide_cleaning":
        report["handling"].update(input="upright comb", pitch_xy_mm=[0, 1000 * STOCK_PITCH])
        report["carrier"] = {
            "grooves": len(CHANNELS),
            "working_groove": CHANNELS.index(WORK_Y) + 1,
            "floor_to_handle_mm": 180,
            "liquid": "deionized water",
            "assumed_fill_ml": DI_ML,
            "static_liquid_surface_mm": 1000 * DI_LEVEL,
            "beaker": "Borosil 1070024",
            "max_cup_tilt_deg": 0.0,
        }
    else:
        report["uv_geometry"] = station.asset_metadata["auxiliary_instrument"]
        report["uv_time_scale_s_per_min"] = SECONDS_PER_MINUTE


def capture(base, operation, step, record, readings):
    f = base.last_facts
    s = base.task_state
    w = base._edge_contacts
    # These pairs include ANY link of a robot against external actors, even
    # a one-substep impact. Keep a compact per-operation record.
    for pair, load in w.interarm.items():
        log = record["interarm_contacts"]
        log[pair] = max(load, log.get(pair, 0.0))
    log = record["robot_contacts"]
    for (link, item), load in w.external.items():
        contact = log.setdefault(operation, {}).setdefault(
            item.name, {"first": step, "ticks": 0, "links": {}, "peak_n": 0.0}
        )
        if contact.get("last") != step:
            contact["last"] = step
            contact["ticks"] += 1
        contact["links"][link.name] = max(load, contact["links"].get(link.name, 0.0))
        contact["peak_n"] = max(contact["peak_n"], load)
    if base.task_name == "slide_cleaning":
        record["carrier"]["max_cup_tilt_deg"] = max(
            record["carrier"]["max_cup_tilt_deg"], f.cup_tilt_deg
        )
        readings["cup_tilt_deg"] = f.cup_tilt_deg
        readings["support_n"] = {
            name: forces for name, forces in w.loads.items() if max(forces) > 0
        }
        readings["custody"] = [name for name in WASH_FLAGS if getattr(f, name)]
        return (tuple(readings["custody"]),)
    readings["uv"] = {
        "signals": [name for name in UV_FLAGS if getattr(f, name)],
        "events": [name for name in UV_STATES if getattr(s, name)],
        "hood_rad": f.uv_angle,
        "rocker_rad": f.uv_switch_angle,
        "time_mm": 1000 * f.uv_time_m,
        "start_mm": 1000 * f.uv_start_m,
        "minutes": s.uv_minutes,
        "elapsed_s": s.uv_elapsed,
        "wait_s": s.uv_dark_s,
    }
    return (tuple(readings["uv"]["signals"]), tuple(readings["uv"]["events"]), s.uv_minutes)
