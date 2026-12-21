"""Check thin task integration and short legacy holds without expert execution."""

from __future__ import annotations

import argparse
import ast
import contextlib
import hashlib
import io
import json
import platform
import subprocess
import sys
import traceback
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import patch

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "src"))

from validate_rockchip_state import validate as validate_state

from sci_sim import cli
from sci_sim.collect import collect
from sci_sim.config import INSTRUCTIONS, TASK_IDS, LabConfig, bundled_asset_root
from sci_sim.rockchip_flash import RockchipFlashState


def check_static(output):
    checks = []
    assert TASK_IDS["rockchip_flash"] == "SciSim-RockchipFlash-v0"
    assert TASK_IDS["fpga_test"] == "SciSim-FPGATest-v0"
    assert "Debian update.img" in INSTRUCTIONS["rockchip_flash"]
    for scenario in ("success", "not_recognized", "flash_failure", "boot_failure"):
        assert LabConfig(rockchip_scenario=scenario).to_dict()["rockchip_scenario"] == scenario
    try:
        LabConfig(rockchip_scenario="unknown")
    except ValueError:
        pass
    else:
        raise AssertionError("Unknown scenario accepted")
    checks.append("task_ids_instructions_and_scenario_config")

    unsupported = []
    for command in (
        ["demo", "--task", "rockchip_flash"],
        ["collect", "--task", "rockchip_flash", "--root", str(output / "uncreated_dataset")],
    ):
        stream = io.StringIO()
        with contextlib.redirect_stderr(stream):
            code = cli.main(command)
        assert code == 2 and "not been implemented" in stream.getvalue()
        unsupported.append({"command": command[0], "exit_code": code, "message": stream.getvalue().strip()})
    assert not (output / "uncreated_dataset").exists()
    try:
        collect("rockchip_flash", output / "uncreated_dataset", "local/none")
    except NotImplementedError:
        pass
    else:
        raise AssertionError("Automatic collection accepted")
    checks.append("demo_and_collect_rejected_before_environment_or_dataset_creation")

    class ParsedConfig(Exception):
        pass

    parsed = {}

    def capture_config(task, config):
        parsed.update({"task": task, "config": config.to_dict()})
        raise ParsedConfig

    with patch.object(cli, "make_env", side_effect=capture_config):
        try:
            cli.main(["render", "--task", "rockchip_flash", "--rockchip-scenario", "boot_failure", "--seed", "37"])
        except ParsedConfig:
            pass
    assert parsed["task"] == "rockchip_flash"
    assert parsed["config"]["rockchip_scenario"] == "boot_failure"
    checks.append("cli_passes_selected_scenario_into_environment_configuration")

    catalog = json.loads(Path("src/sci_sim/catalog.json").read_text())
    record = catalog["lubancat4"]
    assert record["selection"] == "rockchip_flash task"
    assert "prox" in record["process_model"].lower()
    assert (bundled_asset_root() / record["asset_contract"]).is_file()
    benchmark = Path("configs/benchmark.yaml").read_text()
    assert TASK_IDS["rockchip_flash"] in benchmark
    assert all(scenario in benchmark for scenario in ("success", "not_recognized", "flash_failure", "boot_failure"))
    checks.append("catalog_contract_resolves_and_benchmark_has_registration_and_scenarios")

    imports = {}
    for path in Path("src/sci_sim/rockchip_flash").glob("*.py"):
        found = []
        for node in ast.walk(ast.parse(path.read_text())):
            if isinstance(node, ast.Import):
                names = [item.name for item in node.names]
            elif isinstance(node, ast.ImportFrom):
                names = [node.module or ""] + [item.name for item in node.names]
            else:
                continue
            assert not any("fpga" in name or name.endswith("task_state") for name in names), (path, names)
            found.extend(names)
        imports[str(path)] = found
    checks.append("new_package_ast_has_no_fpga_or_shared_task_state_imports")

    def phases(source):
        for node in ast.parse(source).body:
            if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == "PHASES" for t in node.targets):
                return ast.literal_eval(node.value)
        raise AssertionError("Missing PHASES")

    # Pin the upstream schema before Rockchip was added. Comparing with HEAD
    # would bless reordered indices immediately after committing the change.
    old = phases(subprocess.check_output([
        "git", "show", "f83d4f7:src/sci_sim/data.py"
    ], text=True))
    new = phases(Path("src/sci_sim/data.py").read_text())
    assert new[:len(old)] == old
    assert len(new) == len(set(new))
    checks.append("legacy_phase_indices_preserved_and_phase_names_unique")

    # The merged schema keeps the published rack/UV indices. Rockchip's
    # unreleased extension follows it; old PR snapshots need their own schema.
    rack_uv = phases(subprocess.check_output([
        "git", "show", "39d8664:src/sci_sim/data.py"
    ], text=True))
    rockchip = phases(subprocess.check_output([
        "git", "show", "ce19a20:src/sci_sim/data.py"
    ], text=True))[len(old):]
    assert new == rack_uv + rockchip
    checks.append("rack_uv_phase_indices_preserved_and_rockchip_extension_appended")

    import gymnasium as gym

    from sci_sim import env

    assert all(uid in gym.registry for uid in TASK_IDS.values())
    state = env._new_task_state("rockchip_flash", LabConfig(rockchip_scenario="boot_failure"))
    assert state.scenario == "boot_failure"
    assert env._new_task_state("fpga_test", LabConfig()).task == "fpga_test"
    checks.append("all_gym_ids_registered_and_state_factory_keeps_independent_state")
    return {"checks": checks, "unsupported_commands": unsupported, "imports": imports}


def check_teleop_recording(output):
    """Round-trip metadata without starting SDL, a viewer, or a robot policy."""
    from sci_sim.teleop.recorder import TeleopRecorder
    from sci_sim.teleop.session import _session_metadata

    folder = output / "metadata_roundtrip"
    for seed, scenario in enumerate(("success", "not_recognized", "flash_failure", "boot_failure"), start=37):
        config = LabConfig(rockchip_scenario=scenario)
        state = RockchipFlashState(scenario=scenario)
        layout = {"station_0": {"instrument": np.array([0.0, -0.18, 0.8])}}
        base = SimpleNamespace(
            lab_config=config,
            layout_seed=seed,
            initial_layout=layout,
            station=SimpleNamespace(asset_metadata={"model": "LubanCat-4", "simulation_feedback": "proxy"}),
        )
        record = folder / scenario
        TeleopRecorder(record).close({
            **_session_metadata(base, task="rockchip_flash", robot="ur7e", seed=seed),
            "task_state": state.to_dict(),
        })
        loaded = json.loads((record / "session.json").read_text())
        assert loaded["seed"] == seed and loaded["layout_seed"] == seed
        assert loaded["config"]["rockchip_scenario"] == scenario
        assert loaded["task_state"]["scenario"] == scenario
        assert loaded["initial_layout"]["station_0"]["instrument"] == [0.0, -0.18, 0.8]
        assert loaded["asset_metadata"]["model"] == "LubanCat-4"
    return {"status": "passed", "scenarios": 4, "evidence": str(folder), "scope": "recorder metadata round-trip; no interactive controller execution"}


def check_scene(task, steps, seed):
    import gymnasium as gym

    from sci_sim import env as registered_envs

    config = LabConfig(robot="ur7e", layout="single", instruments="bundled", width=160, height=120)
    scene = gym.make(
        TASK_IDS[task], lab_config=config.to_dict(), render_mode="rgb_array",
        obs_mode="state_dict", render_backend="none",
    )
    try:
        _, reset_info = scene.reset(seed=seed)
        base = scene.unwrapped
        initial = {name: registered_envs.xyz(obj).copy() for name, obj in base.station.objects.items()}
        action = base.hold_action()
        info = reset_info
        for _ in range(steps):
            _, _, _, _, info = scene.step(action)
        drift = {name: float(np.linalg.norm(registered_envs.xyz(obj) - initial[name])) for name, obj in base.station.objects.items()}
        result = {
            "task": task, "env_id": TASK_IDS[task], "seed": seed,
            "layout_seed": base.layout_seed, "steps": steps,
            "task_state": base.task_state.to_dict(), "object_drift_m": drift,
            "task_failed": bool(base.task_state.failed),
            "scope": "reset and uncommanded hold; no expert, insertion, grasp or rendered visual validation",
        }
        assert not base.task_state.failed, result
        assert drift and max(drift.values()) < 0.025, result
        if task == "rockchip_flash":
            assert isinstance(base.task_state, RockchipFlashState)
            assert base.task_state.scenario == config.rockchip_scenario
            assert info["scenario"] == "success"
            assert info["board_result"] == "pending"
            assert "result_reason" in info
            result["device_result_in_info"] = True
            reset_scenarios = []
            from dataclasses import replace

            for scenario in ("success", "not_recognized", "flash_failure", "boot_failure"):
                base.lab_config = replace(config, rockchip_scenario=scenario)
                _, reset_info = scene.reset(seed=seed)
                assert isinstance(base.task_state, RockchipFlashState)
                assert base.task_state.scenario == scenario
                assert reset_info["scenario"] == scenario
                scene.step(base.hold_action())
                assert not base.task_state.failed
                reset_scenarios.append(scenario)
            result["reset_scenarios"] = reset_scenarios
        result["status"] = "passed"
        return result
    finally:
        scene.close()


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--output", type=Path, default=Path(".agents/validation/rockchip-regression"))
    parser.add_argument("--seed", type=int, default=42)
    parser.add_argument("--fpga-steps", type=int, default=100)
    parser.add_argument("--other-steps", type=int, default=5)
    parser.add_argument("--skip-physics", action="store_true")
    args = parser.parse_args()
    args.output.mkdir(parents=True, exist_ok=True)
    report = {"status": "running", "platform": platform.platform(), "checks": {}, "scene_checks": [], "limits": [
        "Pure state tests do not validate fact measurement or contact geometry.",
        "Short scene holds do not validate expert execution or model visual fidelity.",
        "This regression is separate from the dedicated 10-second stability and local contact reports.",
    ]}

    def save():
        (args.output / "report.json").write_text(json.dumps(report, indent=2) + "\n")

    failures = []
    for name, run in (
        ("state", lambda: {"status": "passed", "scope": "pure_state_logic", "checks": validate_state()}),
        ("thin_integration", lambda: {"status": "passed", **check_static(args.output)}),
        ("teleop_metadata", lambda: check_teleop_recording(args.output)),
    ):
        try:
            report["checks"][name] = run()
        except Exception as error:  # noqa: BLE001 - keep independent failures in one diagnostic report
            failures.append(name)
            report["checks"][name] = {"status": "failed", "error": str(error), "traceback": traceback.format_exc()}
        save()
        print(json.dumps({"check": name, "status": report["checks"][name]["status"]}), flush=True)
    if not args.skip_physics:
        # Legacy FPGA gets the requested 100-step hold. The other tasks get
        # reset and a short hold to catch dispatch/registration regressions.
        for task in TASK_IDS:
            steps = args.fpga_steps if task == "fpga_test" else args.other_steps
            try:
                result = check_scene(task, steps, args.seed)
            except Exception as error:  # noqa: BLE001 - continue checking unaffected legacy scenes
                failures.append(task)
                result = {"task": task, "steps": steps, "status": "failed", "error": str(error), "traceback": traceback.format_exc()}
            report["scene_checks"].append(result)
            save()
            print(json.dumps({"task": task, "status": result["status"], "steps": steps}), flush=True)
    report["source_sha256"] = {str(path): hashlib.sha256(path.read_bytes()).hexdigest() for path in (
        Path("src/sci_sim/rockchip_flash/state.py"), Path("src/sci_sim/rockchip_flash/runtime.py"),
        Path("src/sci_sim/env.py"), Path("src/sci_sim/teleop/session.py"),
        bundled_asset_root() / "instruments/lubancat4/asset_contract.json",
    )}
    report["status"] = "failed" if failures else "passed"
    report["failures"] = failures
    save()
    print(json.dumps({"status": report["status"], "report": str(args.output / "report.json"), "failures": failures}), flush=True)
    return 1 if failures else 0


if __name__ == "__main__":
    raise SystemExit(main())
