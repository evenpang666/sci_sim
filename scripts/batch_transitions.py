"""Export one independently audited batch as a numeric four-arm LeRobot input.

Each row contains joint telemetry BEFORE one 4 x 7 PD command and metadata of
the resulting physical transition. Shared treatment has sample index -1. A
completed piece is not an episode boundary while there are glasses left.
"""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from check_film_batch import Run, require
from film_transitions import schema

STAGES = ("insert", "treat", "pick", "coat")


def encode_labels(values, labels):
    table = {k: i for i, k in enumerate(labels)}
    return np.array([table[v] for v in values], dtype=np.int64)[:, None]


def arrays(u):
    r, d = u.r, u.d
    hz = r["control_hz"]
    controllers = r["controllers"]
    require(len(controllers) == 4 and hz == 20, "expected 4 UR7e arms at 20 Hz")
    features, units = schema(controllers)
    features["next.sample"] = {"dtype": "int64", "shape": [1], "names": None}
    features["next.film"] = {
        "dtype": "int64",
        "shape": [u.n],
        "names": [v["stock"] for v in r["samples"]],
    }
    q = []
    for c in controllers:
        raw = u.joints[c["body"]]
        require(raw.shape == (u.t + 1, 13 + 2 * len(c["joints"])), "joint schema mismatch")
        q.append(raw[:-1, 13:])
    with np.load(u.path / "commands.npz", allow_pickle=False) as src:
        a = src["action"].reshape(u.t, -1)
    phases = list(dict.fromkeys(d["phase"].tolist()))
    y = d["outcome"]
    rows = {
        "observation.state": np.concatenate(q, axis=1),
        "action": a,
        "next.reward": y[:, 0:1],
        "next.done": y[:, 1:3].any(axis=1, keepdims=True),
        "next.success": y[:, 3:4].astype(bool),
        "next.phase": encode_labels(d["phase"], phases),
        "next.stage": encode_labels(d["stage"], STAGES),
        "next.sample": np.where(d["stage"] == "treat", -1, d["sample"])[:, None],
        "next.film": d["film"].astype(np.int64),
    }
    for key, value in rows.items():
        require(
            value.shape == (u.t, *features[key]["shape"])
            and value.dtype == np.dtype(features[key]["dtype"])
            and np.isfinite(value).all(),
            f"incorrect data schema {key}",
        )
    for key in ("next.done", "next.success"):
        require(np.flatnonzero(rows[key]).tolist() == [u.t - 1], f"premature terminal row {key}")
    return rows, features, units, phases


def export(folder, destination):
    u = Run(folder)
    audit = u.validate()
    rows, features, units, phases = arrays(u)
    r = u.r
    description = {
        "fps": r["control_hz"],
        "physics_hz": r["physics_hz"],
        "robot_type": "four_ur7e_robotiq_2f85_edge",
        "controllers": r["controllers"],
        "control_mode": "pd_joint_pos",
        "controller": {
            "profile": r["control"],
            "frame": "robot_base",
            "sample_order": "zero-based in extraction order. -1 denotes the entire rack",
        },
        "scope": "One simulated validation run, joint state only. Expert uses ground-truth poses, device state, collision shapes and impulses. No camera channels or measured film properties.",
        "alignment": "obs[t],action[t],outcome[t+1]",
        "features": features,
        "units": units,
        "phase_names": phases,
        "stages": STAGES,
        "film_phases": r["film_phases"],
        "samples": r["samples"],
        "commands_sha256": hashlib.sha256((u.path / "commands.npz").read_bytes()).hexdigest(),
        "episodes": [
            {
                "seed": r["seed"],
                "path": "episode.npz",
                "split": "validation",
                "success": audit["success"],
                "task": f"Wash and dry {u.n} upright glass plates together. Extract from the exposed side, UV-ozone treat, dispense, spin-coat, anneal and cool each plate.",
            }
        ],
    }
    destination.mkdir(parents=True, exist_ok=False)
    np.savez_compressed(destination / "episode.npz", **rows)
    (destination / "manifest.json").write_text(
        json.dumps(description, indent=2, allow_nan=False) + "\n"
    )
    return {key: value.shape for key, value in rows.items()}


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("folder", type=Path)
    p.add_argument("--output", type=Path)
    args = p.parse_args()
    print(json.dumps(export(args.folder, args.output or args.folder / "numeric")))
