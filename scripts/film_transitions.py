"""Export one audited continuous four-arm film episode as aligned numeric arrays.

Run in the simulation environment, only on trusted local stride-one output.
Each action is the actual absolute PD command. The wash/coating boundary
contributes one observation, with no terminal flag, extra action or reset.
"""

from __future__ import annotations

import argparse
import hashlib
import json
import pickle
from pathlib import Path

import numpy as np

from check_film import require
from check_film_trace import inspect
from sci_sim.data import PHASES


def schema(robots):
    names, units, targets = [], [], []
    for r in robots:
        for label, unit in (("qpos", "rad"), ("qvel", "rad/s")):
            names += [f"{r['name']}.{label}.{j}" for j in r["joints"]]
            units += [unit] * len(r["joints"])
        targets += [f"{r['name']}.{j}" for j in r["action"]]
    require(
        len(set(names)) == len(names) and len(set(targets)) == len(targets),
        "ambiguous joint identity",
    )
    features = {
        "observation.state": {"dtype": "float32", "shape": [len(names)], "names": names},
        "action": {"dtype": "float32", "shape": [len(targets)], "names": targets},
    }
    for name, dtype in (
        ("reward", "float32"),
        ("done", "bool"),
        ("success", "bool"),
        ("phase", "int64"),
        ("stage", "int64"),
    ):
        features["next." + name] = {"dtype": dtype, "shape": [1], "names": None}
    return features, {"observation.state": units, "action": ["rad"] * len(targets)}


def transitions(report, trace, tape):
    """Use commands sent at t and measured joint values *before* that action."""
    require(
        report.get("connected") and report.get("route") == "rack_uv",
        "requires connected rack/UV line",
    )
    require(
        all(tape[k] == report[k] for k in ("route", "seed", "stock_slot")), "wrong command tape"
    )
    first, second = report["stages"]
    robots = first["controllers"]
    require(
        robots == second["controllers"] and len(robots) == 4, "four unchanged controllers required"
    )
    features, units = schema(robots)
    rows = {key: [] for key in features}
    for i, (stage, samples) in enumerate(zip(report["stages"], trace["stages"], strict=True)):
        frames = samples["frames"]
        commands = tape["stages"][stage["task"]]
        require(
            len(commands) == stage["steps"] == len(frames) - 1, "commands and physics clock differ"
        )
        for t, (before, after, cmd) in enumerate(
            zip(frames[:-1], frames[1:], commands, strict=True)
        ):
            require(
                before["step"] == t
                and after["step"] == t + 1
                and after["operation"] == cmd["operation"]
                and after["carrying"] == cmd["carrying"],
                "unaligned command or carrying label",
            )
            require(set(cmd["action"]) == {r["name"] for r in robots}, "missing arm")
            joints = before["state"]["articulations"]
            state = []
            action = []
            for r in robots:
                q = np.asarray(joints[r["body"]])
                u = np.asarray(cmd["action"][r["name"]])
                require(
                    q.shape == (1, 13 + 2 * len(r["joints"])) and u.shape == (len(r["action"]),),
                    "root/joint layout or action dimension changed",
                )
                state.extend(q[0, 13:])
                action.extend(u)
            outcome = after["outcome"]
            last = i == 1 and t == len(commands) - 1
            require(
                not outcome["truncated"] and outcome["terminated"] == outcome["success"] == last,
                "not a complete continuous episode",
            )
            rows["observation.state"].append(state)
            rows["action"].append(action)
            rows["next.reward"].append([outcome["reward"]])
            rows["next.done"].append([outcome["terminated"] or outcome["truncated"]])
            rows["next.success"].append([outcome["success"]])
            rows["next.phase"].append([PHASES.index(after["task_phase"])])
            rows["next.stage"].append([i])
    arrays = {name: np.asarray(rows[name], dtype=f["dtype"]) for name, f in features.items()}
    require(all(np.isfinite(a).all() for a in arrays.values()), "nonfinite data")
    return arrays, features, units


def export(folder, output):
    report = json.loads((folder / "report.json").read_text())
    commands = (folder / "commands.json").read_bytes()
    with (folder / "trace.pkl").open("rb") as stream:
        trace = pickle.load(stream)
    inspect(report, trace)
    arrays, features, units = transitions(report, trace, json.loads(commands))
    first = report["stages"][0]
    manifest = {
        "fps": first["control_hz"],
        "robot_type": "four_ur7e_robotiq_2f85_edge",
        "controllers": first["controllers"],
        "control_mode": "pd_joint_pos",
        "scope": (
            "One selected validation trajectory, numeric joint channels only. "
            "Expert uses simulator poses, contacts, task state and collision geometry. "
            "No RGB, depth or inferred chemical measurements."
        ),
        "alignment": "obs[t],action[t],outcome[t+1]",
        "features": features,
        "units": units,
        "phase_names": PHASES,
        "stages": [s["task"] for s in report["stages"]],
        "first_coating_row": first["steps"],
        "sample_id": report["sample_id"],
        "stock_slot": report["stock_slot"],
        "commands_sha256": hashlib.sha256(commands).hexdigest(),
        "episodes": [
            {
                "seed": report["seed"],
                "path": "episode.npz",
                "split": "validation",
                "success": report["success"],
                "task": "Wash the upright slide in a DI-water beaker, dry its carrier, treat with UV ozone, spin-coat, anneal and cool the film on glass.",
            }
        ],
    }
    output.mkdir(parents=True, exist_ok=False)
    np.savez_compressed(output / "episode.npz", **arrays)
    (output / "manifest.json").write_text(json.dumps(manifest, indent=2, allow_nan=False) + "\n")
    return {k: list(v.shape) for k, v in arrays.items()}


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path, help="Own film run with --save-actions --stride 1")
    parser.add_argument("--output", type=Path, help="New numeric output directory")
    args = parser.parse_args()
    print(json.dumps(export(args.folder, args.output or args.folder / "numeric")))
