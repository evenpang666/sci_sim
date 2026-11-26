"""Export aligned NPZ episodes through LeRobot 0.7.0; run in the data environment."""

import argparse
import hashlib
import json
import sys
from contextlib import redirect_stdout
from importlib.metadata import version
from pathlib import Path

import numpy as np

RESERVED = {"index", "frame_index", "episode_index", "timestamp", "task_index", "task"}
NUMERIC = {"float32", "float64", "int64", "int32", "uint16", "uint8", "bool"}


def load_manifest(path):
    path = Path(path).resolve()
    manifest = json.loads(path.read_text(encoding="utf-8"))
    if manifest.get("alignment") != "obs[t],action[t],outcome[t+1]":
        raise ValueError("Explicit obs/action/outcome alignment required")
    if type(manifest.get("fps")) is not int or manifest["fps"] <= 0:
        raise ValueError("fps must be a positive integer")
    if not isinstance(manifest.get("robot_type"), str) or not manifest["robot_type"]:
        raise ValueError("robot_type required")
    features = manifest["features"]
    for key in ("observation.state", "action", "next.reward", "next.done", "next.success"):
        if key not in features:
            raise ValueError(f"Missing feature: {key}")
    if RESERVED.intersection(features):
        raise ValueError(
            "LeRobot supplies index/timestamp/task fields; do not include them in features"
        )
    for key, spec in features.items():
        shape = spec.get("shape")
        if (
            not isinstance(shape, list)
            or not shape
            or any(type(v) is not int or v <= 0 for v in shape)
        ):
            raise ValueError(f"Invalid feature shape: {key}")
        if spec.get("dtype") not in NUMERIC | {"image"}:
            raise ValueError(f"Unsupported lossless feature dtype: {key}")
        if spec["dtype"] == "image" and (len(shape) != 3 or shape[2] not in (1, 3)):
            raise ValueError(f"Images require HWC shape with 1 or 3 channels: {key}")
        if key.startswith("observation.depth.") and (
            spec["dtype"] != "image"
            or spec.get("info", {}).get("is_depth_map") is not True
            or spec.get("info", {}).get("depth_unit") != "mm"
            or shape[-1] != 1
        ):
            raise ValueError("Depth must be a one-channel lossless image, marked as millimetres")
    for key in ("next.done", "next.success"):
        if features[key]["dtype"] != "bool" or features[key]["shape"] != [1]:
            raise ValueError(f"{key} requires bool [1]")
    for key in ("observation.state", "action"):
        spec = features[key]
        if spec["dtype"] not in ("float32", "float64") or len(spec["shape"]) != 1:
            raise ValueError(f"{key} requires a floating point vector")
        names = spec.get("names")
        units = manifest.get("units", {}).get(key)
        if (
            not isinstance(names, list)
            or len(names) != spec["shape"][0]
            or not all(isinstance(n, str) and n for n in names)
            or len(set(names)) != len(names)
            or not isinstance(units, list)
            or len(units) != len(names)
            or not all(isinstance(u, str) and u for u in units)
        ):
            raise ValueError(f"{key} requires unique names and one explicit unit per channel")
    episodes = manifest.get("episodes")
    if not isinstance(episodes, list) or not episodes:
        raise ValueError("At least one episode required")
    seen = set()
    for episode in episodes:
        if (
            type(episode.get("seed")) is not int
            or episode.get("split") not in ("train", "validation", "test")
            or type(episode.get("success")) is not bool
            or not isinstance(episode.get("task"), str)
            or not episode["task"]
            or not isinstance(episode.get("path"), str)
        ):
            raise ValueError("Episode needs path/task/integer seed/split/boolean success")
        # Conservative rule: do not reuse a seed across splits or episodes in this export.
        if episode["seed"] in seen:
            raise ValueError("Duplicate episode seed; use disjoint split seed sets")
        seen.add(episode["seed"])
    if len({e["split"] for e in episodes}) != 1:
        raise ValueError("Export one split per dataset root")
    return path, manifest


def frames(path, features):
    with np.load(path, allow_pickle=False) as archive:
        if set(archive.files) != set(features):
            raise ValueError(f"{path}: NPZ keys must exactly match features")
        arrays = {key: archive[key] for key in features}
    count = None
    for key, spec in features.items():
        array = arrays[key]
        if array.ndim != len(spec["shape"]) + 1 or tuple(array.shape[1:]) != tuple(spec["shape"]):
            raise ValueError(f"{path}: shape mismatch for {key}")
        if count is None:
            count = len(array)
        if not count or len(array) != count:
            raise ValueError("Empty episode or inconsistent frame counts")
        expected = (
            (np.uint16 if spec.get("info", {}).get("is_depth_map") else np.uint8)
            if spec["dtype"] == "image"
            else np.dtype(spec["dtype"])
        )
        if array.dtype != expected:
            raise ValueError(f"{key}: expected {expected}, got {array.dtype}")
        if not np.isfinite(array).all():
            raise ValueError(f"{key}: nonfinite values")
    if arrays["next.done"][:-1].any() or arrays["next.success"][:-1].any():
        raise ValueError("Frames occur after an earlier terminal/success transition")
    if not arrays["next.done"][-1, 0]:
        raise ValueError("Last frame must be terminal (including truncation for failed episodes)")
    return arrays, count


def preflight(path):
    path, manifest = load_manifest(path)
    report = []
    for episode in manifest["episodes"]:
        source = (path.parent / episode["path"]).resolve(strict=True)
        arrays, count = frames(source, manifest["features"])
        if bool(arrays["next.success"][-1, 0]) != episode["success"]:
            raise ValueError(f"Success metadata disagrees with terminal frame: {source}")
        report.append(
            {**episode, "frames": count, "sha256": hashlib.sha256(source.read_bytes()).hexdigest()}
        )
    return path, manifest, report


def export(path, root, repo_id):
    if sys.version_info < (3, 12) or version("lerobot") != "0.7.0":
        raise ValueError("Use Python >=3.12 with lerobot==0.7.0 in a separate data environment")
    from lerobot.datasets.lerobot_dataset import LeRobotDataset

    path, manifest, report = preflight(path)
    root = Path(root).resolve()
    if root.exists():
        raise FileExistsError(f"Refusing to overwrite {root}")
    accepted = [e for e in report if e["success"]]
    if not accepted:
        raise ValueError("No successful episodes; preflight still reports failed attempts")
    features = {
        key: {**spec, "shape": tuple(spec["shape"])} for key, spec in manifest["features"].items()
    }
    dataset = LeRobotDataset.create(
        repo_id=repo_id,
        root=root,
        fps=manifest["fps"],
        robot_type=manifest["robot_type"],
        features=features,
        use_videos=False,
        image_writer_threads=4,
    )
    # Keep all attempt metadata even if a later writer error leaves an incomplete root.
    meta = root / "meta"
    meta.mkdir(exist_ok=True)
    (meta / "experiment_manifest.json").write_text(json.dumps(manifest, indent=2), encoding="utf-8")
    (meta / "experiment_attempts.jsonl").write_text(
        "".join(json.dumps(e) + "\n" for e in report), encoding="utf-8"
    )
    try:
        for episode in accepted:
            source = path.parent / episode["path"]
            if hashlib.sha256(source.read_bytes()).hexdigest() != episode["sha256"]:
                raise ValueError("Episode changed since preflight")
            arrays, count = frames(source, features)
            for index in range(count):
                dataset.add_frame(
                    {
                        **{key: value[index] for key, value in arrays.items()},
                        "task": episode["task"],
                    }
                )
            dataset.save_episode()
    finally:
        dataset.finalize()
    # Every saved row is checked through the public loader, including depth values.
    loaded = LeRobotDataset(repo_id, root=root)
    expected_count = sum(e["frames"] for e in accepted)
    if len(loaded) != expected_count:
        raise ValueError("Readback frame count mismatch")
    offset = 0
    for episode in accepted:
        arrays, count = frames(path.parent / episode["path"], features)
        for index in range(count):
            row = loaded[offset + index]
            for key, spec in features.items():
                actual = row[key].numpy()
                expected = arrays[key][index]
                if spec["dtype"] == "image":
                    expected = expected.transpose(2, 0, 1)
                    if not spec.get("info", {}).get("is_depth_map"):
                        expected = expected.astype(np.float32) / 255
                np.testing.assert_allclose(
                    actual,
                    expected,
                    rtol=0,
                    atol=1e-6,
                    err_msg=f"episode={episode['path']} frame={index} key={key}",
                )
        offset += count
    result = {
        "complete": True,
        "episodes": len(accepted),
        "attempts": len(report),
        "success_rate": len(accepted) / len(report),
        "frames": expected_count,
        "readback": "all rows, all declared features",
        "root": str(root),
        "provenance": "Input success labels are supplied by the adapter; exporter does not verify physics.",
    }
    (root / "export_validation.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--manifest", required=True)
    parser.add_argument("--validate-only", action="store_true")
    parser.add_argument("--root")
    parser.add_argument("--repo-id", default="local/experiment")
    args = parser.parse_args(argv)
    try:
        if args.validate_only:
            _, _, report = preflight(args.manifest)
            result = {"valid": True, "attempts": report, "scope": "input contract only"}
        else:
            if not args.root:
                raise ValueError("--root is required for export")
            with redirect_stdout(sys.stderr):
                result = export(args.manifest, args.root, args.repo_id)
        print(json.dumps({"ok": True, "result": result}))
        return 0
    except Exception as error:  # noqa: BLE001 - CLI boundary serializes third-party writer failures
        print(json.dumps({"ok": False, "error": str(error)}))
        return 2


if __name__ == "__main__":
    sys.exit(main())
