"""Check physical evidence independently of task outcome in one or more film folders.

By default only JSON and CSV are read. Pass --trace only on trusted local
stride-1 runs. Successful runs must also pass the original film audit.
"""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

from check_film import audit, require


def verify_history(folder, obstacles, ticks):
    bodies = obstacles["bodies"]
    seen = {k: [] for k in bodies}
    with (folder / "obstacles.csv").open(newline="") as f:
        for row in csv.DictReader(f):
            name = row["item"]
            require(int(row["step"]) == len(seen[name]) + 1, "gap in obstacle observations")
            values = [float(row[k]) for k in ("x_m", "y_m", "z_m", "qw", "qx", "qy", "qz")]
            require(all(map(math.isfinite, values)), "non-finite obstacle pose")
            q = values[3:]
            require(abs(math.hypot(*q) - 1) < 1e-5, "invalid obstacle orientation")
            angle = math.degrees(math.acos(max(-1.0, min(1.0, 1.0 - 2 * (q[1] ** 2 + q[2] ** 2)))))
            require(abs(angle - float(row["tilt_deg"])) < 1e-4, "incorrect tilt")
            require(angle <= bodies[name]["max_tilt_deg"] + 0.0001, "unreported tilt")
            require(
                math.dist(values[:2], bodies[name]["initial_m"][:2]) * 1000
                <= bodies[name]["max_xy_mm"] + 0.0001,
                "unreported translation",
            )
            seen[name].append(values)
    for name, history in seen.items():
        b = bodies[name]
        require(len(history) * 12 == ticks, "physics/control clock mismatch")
        require(math.dist(history[-1], b["final_m"] + b["final_wxyz"]) < 1e-6, "wrong final pose")
        require(
            math.dist(history[0][:3], b["initial_m"]) < 0.001 and b["table_support_ticks"] > 0,
            "obstacle not initially resting on bench",
        )
        require(
            (b["first_tip"] is not None)
            == (b["max_tilt_deg"] >= obstacles["tipping_threshold_deg"]),
            "tipping event and peak tilt disagree",
        )
        for evt in ("first_tip", "first_drop"):
            require(b[evt] is None or 1 <= b[evt] <= ticks, "invalid event time")
    return seen


def verify_trace(folder, report, history):
    import pickle

    import numpy as np
    from check_film_trace import inspect, same_boundary_state

    with (folder / "trace.pkl").open("rb") as f:
        trace = pickle.load(f)
    require(
        trace["success"] == report["success"]
        and trace["seed"] == report["seed"]
        and trace["stock_slot"] == report["stock_slot"],
        "trace identity mismatch",
    )
    require(
        trace.get("obstacles", "none") == report.get("obstacles", {}).get("profile", "none"),
        "wrong replay layout",
    )
    previous = None
    for rec, stored in zip(report["stages"], trace["stages"], strict=True):
        frames = stored["frames"]
        require(len(frames) == rec["steps"] + 1, "need stride-1 trace")
        if previous is not None:
            require(same_boundary_state(previous, frames[0]["state"]), "state changed at handoff")
        previous = frames[-1]["state"]
        for i, fr in enumerate(frames):
            require(fr["step"] == i, "missing step")
            actors = fr["state"]["actors"]
            require(
                {k for k in actors if k.startswith("loose_")} == {"loose_" + k for k in history},
                "wrong obstacle set",
            )
        for key, rows in history.items():
            start = rec["initial_control_step"]
            actual = np.stack(
                [fr["state"]["actors"]["loose_" + key][0, :7].numpy() for fr in frames[1:]]
            )
            expected = np.asarray(rows[start : start + rec["steps"]])
            require(
                np.allclose(actual, expected, atol=1e-6, rtol=0), "obstacle pose differs from trace"
            )
    if report["success"]:
        inspect(report, trace)


def check(folder, trace=False, commands=None):
    report = json.loads((folder / "report.json").read_text())
    require(report["connected"], "only the connected line supports disturbance probes")
    require(
        report.get("stages") and report["stages"][0]["task"] == "slide_cleaning", "missing wash"
    )
    completed = report["success"]
    if completed:
        audit(report)
    else:
        require(report.get("error"), "failure without reason")
    steps = 0
    for rec in report["stages"]:
        require(
            rec["initial_control_step"] == steps
            and rec["control_hz"] == 20
            and rec["physics_hz"] == 240,
            "incorrect stage clock",
        )
        steps += rec["steps"]
        require(steps == rec["final_control_step"], "wrong control count")
    last = report["stages"][-1]["events"][-1]
    mode = report.get("execution", "original_planner")
    require(mode in ("open_loop", "open_loop_after_wash", "original_planner"), "unknown experiment")
    if mode in ("open_loop", "open_loop_after_wash"):
        for st in report["stages"]:
            if mode == "open_loop_after_wash" and st["task"] == "slide_cleaning":
                require("matched_commands" not in st, "expected normal wash planner")
                continue
            require(st["matched_commands"] == st["steps"], "replay deviated from the command tape")
        if commands is not None:
            require(
                hashlib.sha256(commands.read_bytes()).hexdigest() == report["command_sha256"],
                "different command tape",
            )
    obs = report.get("obstacles")
    history = {}
    if obs:
        require(obs["ticks"] == steps * 12 and obs["physics_hz"] == 240, "missing physics samples")
        history = verify_history(folder, obs, steps * 12)
        for c in obs["contacts"]:
            require(
                0 < c["first_tick"] <= c["last_tick"] <= steps * 12
                and c["first_control_step"] == (c["first_tick"] - 1) // 12 + 1,
                "bad contact time",
            )
            require(
                c["item"] in obs["bodies"]
                and c["peak_contact_n"] > obs["force_threshold_n"]
                and c["normal_impulse_ns"] > 0,
                "invalid contact",
            )
        require(
            any(c["arm"] is not None for c in obs["contacts"]) == obs["robot_contact"],
            "incorrect robot contact flag",
        )
        require(
            any(v["first_tip"] is not None for v in obs["bodies"].values()) == obs["tipped"],
            "incorrect tipping flag",
        )
    if trace:
        verify_trace(folder, report, history)
    err = report.get("error", "").strip().splitlines()
    message = err[-1].split("; qpos=")[0] if err else None
    interactions = obs["contacts"] if obs else []
    first = min(interactions, key=lambda c: c["first_tick"], default=None)
    tips = {k: b["first_tip"] for k, b in (obs or {}).get("bodies", {}).items() if b["first_tip"]}
    clean = bool(completed and not interactions and not tips)
    require(report.get("undisturbed_success", clean) == clean, "wrong undisturbed result")
    return {
        "run": folder.name,
        "seed": report["seed"],
        "slot": report["stock_slot"],
        "execution": mode,
        "profile": obs["profile"] if obs else "none",
        "steps": steps,
        "stage": report["stages"][-1]["task"],
        "operation": last["operation"],
        "task_completed": completed,
        "undisturbed_success": clean,
        "film": last["film"],
        "physical_contact": bool(first),
        "robot_contact": bool(obs and obs["robot_contact"]),
        "first_partner": first["body"] if first else None,
        "first_contact_step": first["first_control_step"] if first else None,
        "tipped_at_tick": tips,
        "max_tilt_deg": {
            k: round(b["max_tilt_deg"], 4) for k, b in (obs or {}).get("bodies", {}).items()
        },
        "planner_named_obstacle": bool(
            message and "loose_" in message and "PlanningFailure" in message
        ),
        "error": message,
    }


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folders", nargs="+", type=Path)
    parser.add_argument(
        "--trace", action="store_true", help="Read trusted local stride-1 pickle files"
    )
    parser.add_argument("--commands", type=Path, help="Check the input hash on any open-loop runs")
    args = parser.parse_args()
    print(
        json.dumps(
            [check(f, args.trace, args.commands) for f in args.folders], indent=2, allow_nan=False
        )
    )
