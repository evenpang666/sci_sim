"""Portable, standard-library scene tools. No simulator or harness imports."""

import argparse
import hashlib
import html
import json
import math
import shutil
import sys
from pathlib import Path

VERSION = 1
TASKS = (
    "mix_transfer",
    "thermal_cycler",
    "centrifuge",
    "elmasonic_cleaning",
    "ossila_coating",
    "fpga_test",
)
ROBOTS = ("ur7e", "ur5e", "franka", "xarm6")


def read(path):
    return json.loads(Path(path).read_text(encoding="utf-8"))


def write(path, value):
    with Path(path).open("x", encoding="utf-8") as stream:
        json.dump(value, stream, ensure_ascii=False, indent=2, allow_nan=False)
        stream.write("\n")


def digest(path):
    return hashlib.sha256(Path(path).read_bytes()).hexdigest()


def number(value):
    return type(value) in (int, float) and math.isfinite(value)


def vector(value, size, positive=False):
    return (
        isinstance(value, list)
        and len(value) == size
        and all(number(v) and (not positive or v > 0) for v in value)
    )


def validate(scene):
    """Validate the portable design contract, not physical feasibility."""
    errors = []

    def check(condition, message):
        if not condition:
            errors.append(message)

    if not isinstance(scene, dict):
        return ["scene must be an object"]
    check(scene.get("schema_version") == VERSION, "schema_version must be 1")
    check(isinstance(scene.get("name"), str) and bool(scene["name"].strip()), "name required")
    check(
        scene.get("units") == {"length": "m", "angle": "rad", "time": "s"}, "units must be m/rad/s"
    )
    check(scene.get("frame") == "right-handed-z-up-wxyz", "frame must be right-handed-z-up-wxyz")
    workspace = scene.get("workspace", {})
    if not isinstance(workspace, dict):
        workspace = {}
    check(vector(workspace.get("size_m"), 3, True), "workspace.size_m must be positive xyz")
    check(vector(workspace.get("center_m"), 3), "workspace.center_m must be xyz")
    components = scene.get("components")
    if not isinstance(components, list) or not components:
        errors.append("components must be a nonempty list")
        components = []
    ids = set()
    for index, component in enumerate(components):
        prefix = f"components[{index}]"
        if not isinstance(component, dict):
            errors.append(f"{prefix} must be an object")
            continue
        ident = component.get("id")
        check(
            isinstance(ident, str) and bool(ident) and ident not in ids,
            f"{prefix}.id must be unique and nonempty",
        )
        if isinstance(ident, str):
            ids.add(ident)
        for key in ("kind", "model", "fidelity"):
            check(
                isinstance(component.get(key), str) and bool(component[key]),
                f"{prefix}.{key} required",
            )
        check(vector(component.get("size_m"), 3, True), f"{prefix}.size_m must be positive xyz")
        check(vector(component.get("position_m"), 3), f"{prefix}.position_m must be xyz")
        q = component.get("quaternion_wxyz")
        check(
            vector(q, 4) and abs(sum(v * v for v in q) - 1) < 1e-5,
            f"{prefix}.quaternion_wxyz must be normalized",
        )
        check(
            isinstance(component.get("capabilities"), list)
            and all(isinstance(v, str) for v in component["capabilities"]),
            f"{prefix}.capabilities must be strings",
        )
        source = component.get("source", {})
        check(
            isinstance(source, dict)
            and source.get("type")
            in ("photo", "cad", "urdf", "mjcf", "usd", "procedural", "measured"),
            f"{prefix}.source.type invalid",
        )
    task = scene.get("task", {})
    check(
        isinstance(task, dict)
        and isinstance(task.get("instruction"), str)
        and bool(task["instruction"]),
        "task.instruction required",
    )
    steps = task.get("steps", []) if isinstance(task, dict) else []
    check(isinstance(steps, list), "task.steps must be a list")
    if isinstance(steps, list):
        for index, step in enumerate(steps):
            check(
                isinstance(step, dict)
                and isinstance(step.get("skill"), str)
                and bool(step["skill"])
                and isinstance(step.get("target"), str)
                and step["target"] in ids
                and all(
                    isinstance(step.get(k), list)
                    and bool(step[k])
                    and all(isinstance(v, str) and v for v in step[k])
                    for k in ("preconditions", "success", "failure")
                ),
                f"task.steps[{index}] requires skill, valid target and predicate lists",
            )
    dataset = scene.get("dataset", {})
    if not isinstance(dataset, dict):
        dataset = {}
    check(
        type(dataset.get("fps")) is int and dataset["fps"] > 0,
        "dataset.fps must be positive integer",
    )
    check(dataset.get("alignment") == "obs[t],action[t],outcome[t+1]", "dataset alignment invalid")
    for key in ("state", "action"):
        channels = dataset.get(key)
        check(isinstance(channels, list), f"dataset.{key} must be a list")
        if isinstance(channels, list):
            names = []
            for channel in channels:
                check(
                    isinstance(channel, dict)
                    and all(
                        isinstance(channel.get(k), str) and bool(channel[k])
                        for k in ("name", "unit", "meaning")
                    ),
                    f"dataset.{key} channels require name/unit/meaning",
                )
                if isinstance(channel, dict):
                    names.append(channel.get("name"))
            check(
                all(isinstance(n, str) for n in names) and len(set(map(str, names))) == len(names),
                f"dataset.{key} names must be unique strings",
            )
    cameras = scene.get("cameras")
    check(isinstance(cameras, list), "cameras must be a list")
    if isinstance(cameras, list):
        camera_ids = []
        for camera in cameras:
            check(
                isinstance(camera, dict)
                and isinstance(camera.get("id"), str)
                and bool(camera["id"])
                and isinstance(camera.get("parent"), str)
                and camera["parent"] in ids | {"world"}
                and vector(camera.get("resolution"), 2, True)
                and all(type(v) is int for v in camera["resolution"]),
                "camera requires id, valid parent, integer resolution [width,height]",
            )
            if isinstance(camera, dict):
                camera_ids.append(camera.get("id"))
        check(len(set(map(str, camera_ids))) == len(camera_ids), "camera IDs must be unique")
    optimization = scene.get("optimization", {})
    constraints = optimization.get("constraints") if isinstance(optimization, dict) else None
    check(
        isinstance(constraints, list)
        and bool(constraints)
        and all(isinstance(v, str) and v for v in constraints),
        "optimization.constraints requires nonempty string list",
    )
    objectives = optimization.get("objectives") if isinstance(optimization, dict) else None
    check(isinstance(objectives, list) and bool(objectives), "optimization.objectives required")
    objective_ids = []
    if isinstance(objectives, list):
        for objective in objectives:
            check(
                isinstance(objective, dict)
                and isinstance(objective.get("metric"), str)
                and bool(objective["metric"])
                and objective.get("direction") in ("min", "max")
                and number(objective.get("weight"))
                and objective["weight"] > 0,
                "objective requires metric/direction(min|max)/positive weight",
            )
            if isinstance(objective, dict):
                objective_ids.append(objective.get("metric"))
        check(
            len(set(map(str, objective_ids))) == len(objective_ids),
            "objective metrics must be unique",
        )
    references = scene.get("references", [])
    check(
        isinstance(references, list)
        and all(isinstance(r, dict) and isinstance(r.get("path"), str) for r in references),
        "references must contain objects with path strings",
    )
    backend = scene.get("backend")
    check(
        isinstance(backend, dict) and isinstance(backend.get("id"), str) and bool(backend["id"]),
        "backend.id required",
    )
    return errors


def init_project(output, name, robot, task, photos):
    template = Path(__file__).resolve().parents[1] / "assets/scene.json"
    scene = read(template)
    scene["name"] = name
    scene["components"][0]["model"] = robot
    scene["task"]["instruction"] = task
    resolved = [Path(p).resolve(strict=True) for p in photos]
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    (output / "references").mkdir()
    scene["references"] = []
    for index, photo in enumerate(resolved):
        target = output / "references" / f"{index:03d}{photo.suffix.lower()}"
        shutil.copyfile(photo, target)
        scene["references"].append(
            {
                "path": target.relative_to(output).as_posix(),
                "sha256": digest(target),
                "role": "uninspected_photo",
                "scale_known": False,
            }
        )
    write(output / "scene.json", scene)
    return {
        "scene": str((output / "scene.json").resolve()),
        "status": "concept",
        "next": "Inspect photos; replace proxy dimensions and task predicates before simulation.",
    }


def plan(scene):
    gaps = []
    if not scene["task"]["steps"]:
        gaps.append("Define observable task steps, preconditions, success and failure predicates.")
    for component in scene["components"]:
        if component["fidelity"] == "proxy":
            gaps.append(
                f"{component['id']}: replace or calibrate proxy geometry, collisions and dynamics."
            )
        if component["kind"] == "robot":
            gaps.append(
                f"{component['id']}: verify joint order, controller, TCP, limits and home pose."
            )
    if not scene["dataset"]["state"] or not scene["dataset"]["action"]:
        gaps.append("Bind state/action names, units and meanings to the actual controller.")
    if any(r.get("role") == "uninspected_photo" for r in scene.get("references", [])):
        gaps.append("Inspect reference photos and record scale, occlusion and uncertain geometry.")
    return {
        "status": "design_only",
        "backend": scene["backend"]["id"],
        "gaps": gaps,
        "stages": [
            "photo/CAD evidence",
            "asset and device adapters",
            "layout and reset",
            "observable task state machine",
            "motion and contact execution",
            "joint asset/action/layout candidate evaluation",
            "LeRobot collection and readback",
        ],
        "validation": [
            "asset provenance and contact openings",
            "reset without penetration",
            "reachability and swept-volume collision",
            "multi-seed full episodes",
            "all-attempt success rate",
            "dataset temporal and unit round trip",
        ],
    }


def preview(scene, output):
    """XY footprint preview only: no IK, physical collision or photogrammetry claims."""
    width, height, _ = scene["workspace"]["size_m"]
    cx, cy, _ = scene["workspace"]["center_m"]
    scale = min(800 / width, 540 / height)

    def point(x, y):
        return 460 + (x - cx) * scale, 330 - (y - cy) * scale

    parts = [
        '<svg xmlns="http://www.w3.org/2000/svg" width="920" height="680" viewBox="0 0 920 680">',
        '<rect width="920" height="680" fill="#f5f7fb"/>',
        '<text x="25" y="30" font-family="sans-serif" font-size="20">'
        + html.escape(scene["name"])
        + "</text>",
        (
            '<text x="25" y="55" font-family="sans-serif" font-size="13">'
            "CONCEPT ONLY: XY bounding boxes; not a physics or reachability validation.</text>"
        ),
    ]
    x, y = point(cx - width / 2, cy + height / 2)
    parts.append(
        f'<rect x="{x}" y="{y}" width="{width * scale}" height="{height * scale}" fill="white" stroke="#52627a"/>'
    )
    for component in scene["components"]:
        x, y = point(*component["position_m"][:2])
        sx, sy, sz = component["size_m"]
        w, qx, qy, qz = component["quaternion_wxyz"]
        # Project the rotated 3D box onto XY (conservative AABB, including tilted boxes).
        ex = (
            abs(1 - 2 * (qy * qy + qz * qz)) * sx
            + abs(2 * (qx * qy - w * qz)) * sy
            + abs(2 * (qx * qz + w * qy)) * sz
        )
        ey = (
            abs(2 * (qx * qy + w * qz)) * sx
            + abs(1 - 2 * (qx * qx + qz * qz)) * sy
            + abs(2 * (qy * qz - w * qx)) * sz
        )
        color = "#9cc8ff" if component["kind"] == "robot" else "#bce2d2"
        parts.append(
            f'<rect x="{x - ex * scale / 2}" y="{y - ey * scale / 2}" width="{ex * scale}" height="{ey * scale}" fill="{color}" fill-opacity=".7" stroke="#39506a"/>'
        )
        parts.append(
            f'<text x="{x}" y="{y}" text-anchor="middle" font-family="sans-serif" font-size="12">{html.escape(component["id"])}</text>'
        )
    parts.append("</svg>")
    with Path(output).open("x", encoding="utf-8") as stream:
        stream.write("\n".join(parts))
    return {"preview": str(Path(output).resolve()), "status": "concept_only"}


def rank(scene, results):
    """Pareto filter plus normalized weighted ranking of comparable measured candidates."""
    candidates = results["candidates"]
    if not candidates:
        raise ValueError("No candidates")
    ids = [c["id"] for c in candidates]
    if len(set(ids)) != len(ids):
        raise ValueError("Candidate IDs must be unique")
    benchmark = results.get("benchmark")
    if not isinstance(benchmark, dict) or not all(
        benchmark.get(k) for k in ("task", "seeds", "budget", "fidelity")
    ):
        raise ValueError("benchmark requires task, seeds, budget and fidelity")
    valid, rejected = [], []
    objectives = scene["optimization"]["objectives"]
    for candidate in candidates:
        checks = candidate.get("constraints", {})
        required = scene["optimization"]["constraints"]
        if not required or not all(checks.get(key) is True for key in required):
            rejected.append(candidate["id"])
            continue
        if not candidate.get("evidence") or not all(
            number(candidate.get("metrics", {}).get(o["metric"])) for o in objectives
        ):
            raise ValueError(f"Missing finite metrics or evidence: {candidate['id']}")
        valid.append(candidate)

    def losses(candidate):
        return [
            candidate["metrics"][o["metric"]] * (1 if o["direction"] == "min" else -1)
            for o in objectives
        ]

    values = [losses(c) for c in valid]
    scored = []
    for i, candidate in enumerate(valid):
        dominated = any(
            all(a <= b for a, b in zip(other, values[i]))
            and any(a < b for a, b in zip(other, values[i]))
            for other in values
        )
        score = 0
        for j, objective in enumerate(objectives):
            lo, hi = min(v[j] for v in values), max(v[j] for v in values)
            score += objective["weight"] * ((values[i][j] - lo) / (hi - lo) if hi > lo else 0)
        scored.append(
            {
                "id": candidate["id"],
                "score": score,
                "pareto": not dominated,
                "metrics": candidate["metrics"],
                "evidence": candidate["evidence"],
            }
        )
    scored.sort(key=lambda row: (row["score"], row["id"]))
    return {
        "benchmark": benchmark,
        "ranking": scored,
        "rejected": rejected,
        "selected": scored[0]["id"] if scored else None,
        "scope": "Ranks supplied measurements; does not run simulation or certify evidence.",
    }


def scisim_commands(task, robot, root, repo_id, episodes, attempts, seed, split, python):
    if task not in TASKS or robot not in ROBOTS:
        raise ValueError("Unsupported stock Sci-Sim task/robot; implement an adapter first")
    if episodes < 1 or attempts < episodes or attempts >= 1_000_000 or not 0 <= seed < 1_000_000:
        raise ValueError("Invalid episode/attempt budget or seed")
    if Path(root).exists():
        raise ValueError("Dataset output already exists; choose a fresh directory")
    instruments = (
        "procedural" if task in ("fpga_test", "elmasonic_cleaning", "ossila_coating") else "bundled"
    )
    common = ["--task", task, "--robot", robot, "--instruments", instruments, "--seed", str(seed)]
    return {
        "backend": "stock-scisim",
        "scene_spec_applied": False,
        "warning": "Stock commands use built-in geometry, cameras and controllers. Custom scene.json is not consumed.",
        "cwd": "Sci-Sim repository root",
        "argv": {
            "render": [
                python,
                "-m",
                "sci_sim",
                "render",
                *common,
                "--layout",
                "single",
                "--output",
                str(Path(root).with_name(Path(root).name + "-preview.png")),
            ],
            "demo": [python, "-m", "sci_sim", "demo", *common],
            "collect": [
                python,
                "-m",
                "sci_sim",
                "collect",
                *common,
                "--root",
                str(root),
                "--repo-id",
                repo_id,
                "--episodes",
                str(episodes),
                "--max-attempts",
                str(attempts),
                "--split",
                split,
            ],
        },
        "readback": [
            "<data-python>",
            "scripts/validate_demo_dataset.py",
            "--root",
            str(root),
            "--repo-id",
            repo_id,
        ],
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    commands = parser.add_subparsers(dest="command", required=True)
    init = commands.add_parser("init")
    init.add_argument("--output", required=True)
    init.add_argument("--name", default="experiment")
    init.add_argument("--robot", default="unspecified-robot")
    init.add_argument(
        "--task", default="Define the experiment and observable completion conditions"
    )
    init.add_argument("--photo", action="append", default=[])
    for command in ("validate", "plan", "preview", "rank"):
        sub = commands.add_parser(command)
        sub.add_argument("--scene", required=True)
        if command == "preview":
            sub.add_argument("--output", required=True)
        if command == "rank":
            sub.add_argument("--results", required=True)
    stock = commands.add_parser("scisim-commands")
    stock.add_argument("--task", required=True)
    stock.add_argument("--robot", default="ur7e")
    stock.add_argument("--root", required=True)
    stock.add_argument("--repo-id", default="local/experiment")
    stock.add_argument("--episodes", type=int, default=10)
    stock.add_argument("--attempts", type=int, default=100)
    stock.add_argument("--seed", type=int, default=42)
    stock.add_argument("--split", choices=("train", "validation", "test"), default="train")
    stock.add_argument("--python", default="python")
    args = parser.parse_args(argv)
    try:
        if args.command == "init":
            result = init_project(args.output, args.name, args.robot, args.task, args.photo)
        elif args.command == "scisim-commands":
            result = scisim_commands(
                args.task,
                args.robot,
                args.root,
                args.repo_id,
                args.episodes,
                args.attempts,
                args.seed,
                args.split,
                args.python,
            )
        else:
            scene = read(args.scene)
            errors = validate(scene)
            if errors:
                print(json.dumps({"ok": False, "errors": errors}, ensure_ascii=False))
                return 2
            if args.command == "validate":
                result = {"valid": True, "scope": "design contract only", "readiness": plan(scene)}
            elif args.command == "plan":
                result = plan(scene)
            elif args.command == "preview":
                result = preview(scene, args.output)
            else:
                result = rank(scene, read(args.results))
        print(json.dumps({"ok": True, "result": result}, ensure_ascii=False, allow_nan=False))
        return 0
    except (ValueError, OSError, KeyError, TypeError) as error:
        print(json.dumps({"ok": False, "error": str(error)}, ensure_ascii=False))
        return 2


if __name__ == "__main__":
    sys.exit(main())
