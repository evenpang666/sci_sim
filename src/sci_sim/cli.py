import argparse
import json
import sys
from dataclasses import replace
from importlib.resources import files
from pathlib import Path

from .config import ROBOTS, SPIN_MAX_STEPS, TASK_IDS, LabConfig
from .film_obstacles import PRESETS


def make_env(task, config):
    import gymnasium as gym

    from . import env as _env  # noqa: F401
    return gym.make(TASK_IDS[task], lab_config=config.to_dict(), render_mode="rgb_array",
                    max_episode_steps=config.max_steps)


def main(argv=None):
    parser = argparse.ArgumentParser(description="Sci-Sim laboratory benchmark (Linux)")
    commands = parser.add_subparsers(dest="command", required=True)
    film = commands.add_parser("film", help="Validate cleaning through cooled film on glass")
    film.add_argument("--seed", type=int, default=42)
    film.add_argument("--output", type=Path, help="Default: outputs/film, or isolated diagnostics")
    film.add_argument(
        "--obstacles", choices=tuple(PRESETS), nargs="?", const="combined", default="none",
        help="Free-standing labware on the connected line (flag alone: combined, default: none)",
    )
    commands_io = film.add_mutually_exclusive_group()
    commands_io.add_argument("--save-actions", action="store_true",
                             help="Write commands.json after a successful run")
    commands_io.add_argument("--replay-actions", type=Path, metavar="COMMANDS",
                             help="Diagnostic: reissue saved PD commands, without replanning")
    film.add_argument("--replay-from-coating", action="store_true",
                      help="With --replay-actions, run the normal planner through wash first")
    film.add_argument("--stride", type=int,
                      help="Trace every N steps (10 normally, 1 for obstacle/action diagnostics)")
    film.add_argument("--no-trace", action="store_true")
    film.add_argument(
        "--legacy", action="store_true", help="Reproduce the pre-rack single-glass workflow"
    )
    film.add_argument("--separate-scenes", action="store_true",
                      help="Use two independent benches and transfer the measured tray pose at reset")
    film.add_argument(
        "--stock-slot",
        default="C2",
        type=str.upper,
        help="Select one upright glass from the loaded comb (A1 through E3)",
    )
    batch = commands.add_parser("film-batch", help="One physical wash and dry, then coat each glass")
    batch.add_argument("--seed", type=int, default=42)
    batch.add_argument("--stock-slots", nargs="+", default=["C1", "C2", "C3"], type=str.upper)
    batch.add_argument("--grooves", nargs="+", type=int, help="Increasing channel numbers 1 through 13, counted from the front. Physical access is checked while planning")
    batch.add_argument("--output-slots", nargs="+", type=str.upper)
    batch.add_argument("--output", type=Path, required=True, help="A new result directory")
    batch.add_argument("--replay-actions", type=Path)
    probes = batch.add_mutually_exclusive_group()
    probes.add_argument("--probe-gap", action="store_true", help="Diagnostic only, fill between occupied grooves last")
    probes.add_argument("--probe-middle", action="store_true", help="Diagnostic only, attempt buried glass first")
    batch.add_argument("--carry-scale", type=float, default=0.6,
                       help="Velocity and acceleration limit factor for the shared rack and cup")
    batch.add_argument("--insert-tilt", type=float, default=6, help="Wrist pitch in degrees for stock-to-rack transfers (0 to 15)")
    batch.add_argument("--soft-seat", action="store_true", help="Smaller landing gap and slower release")
    batch.add_argument("--stepped", action="store_true", help="Diagnostic: hold targets for 12 ticks")
    commands.add_parser("catalog", help="List tasks, robots, instruments and source URLs")
    assets = commands.add_parser("prepare-assets", help="Download and assemble official arm assets")
    assets.add_argument("--robots", nargs="+", choices=ROBOTS, default=list(ROBOTS))
    commands.add_parser('prepare-instruments', aliases=['import-instruments'],
                        help='Copy bundled instruments and labware into the writable asset directory')
    teleop = commands.add_parser(
        "teleop", aliases=["xbox"], help="Control one EEF with an Xbox controller"
    )
    teleop.add_argument("--probe", action="store_true", help="List SDL controllers without loading a scene")
    teleop.add_argument(
        "--task", choices=(*TASK_IDS, "film"),
        help="Task scene (default: mix_transfer); film opens the connected four-arm line",
    )
    teleop.add_argument("--robot", choices=ROBOTS, default="ur7e")
    teleop.add_argument("--width", type=int, default=640)
    teleop.add_argument("--height", type=int, default=480)
    teleop.add_argument("--seed", type=int, default=0)
    teleop.add_argument(
        "--rockchip-scenario",
        choices=("success", "not_recognized", "flash_failure", "boot_failure"),
        default="success",
        help="Deterministic Rockchip device outcome scenario",
    )
    teleop.add_argument("--no-randomize", action="store_true")
    teleop.add_argument("--layout", choices=("single", "lab", "film_line"), default="single")
    teleop.add_argument("--arm", choices=("left", "right"), default="left")
    teleop.add_argument("--frame", choices=("station", "world", "base"), default="station")
    teleop.add_argument(
        "--collision-policy", choices=("report", "stop", "ignore"), default="report"
    )
    teleop.add_argument("--record", type=Path)
    teleop.add_argument("--device", type=int, default=0, help="SDL joystick index")
    teleop.add_argument(
        "--instruments", choices=("bundled", "procedural", "atombridge"), default="bundled"
    )
    teleop.add_argument(
        "--plate-alignment-mode", choices=("coarse", "per_well"), default="per_well",
        help="Thermal PCR plate placement predicate and collision model",
    )
    for command in ("view", "render", "collect", "demo"):
        p = commands.add_parser(command)
        p.add_argument("--task", choices=TASK_IDS, default="mix_transfer")
        p.add_argument("--robot", choices=ROBOTS, default="ur7e")
        p.add_argument("--width", type=int, default=640)
        p.add_argument("--height", type=int, default=480)
        p.add_argument("--seed", type=int, default=0)
        p.add_argument(
            "--rockchip-scenario",
            choices=("success", "not_recognized", "flash_failure", "boot_failure"),
            default="success",
            help="Deterministic Rockchip device outcome scenario",
        )
        p.add_argument("--no-randomize", action="store_true")
        p.add_argument('--instruments', choices=('bundled', 'procedural', 'atombridge'), default='bundled')
        p.add_argument('--plate-alignment-mode', choices=('coarse', 'per_well'),
                       default='per_well',
                       help='Thermal PCR plate placement predicate and collision model')
        if command not in ('collect', 'demo'):
            p.add_argument("--layout", choices=("single", "lab"), default="lab")
        if command == 'demo':
            p.add_argument('--render', action='store_true', help='Show the live SAPIEN viewer')
        if command == "render":
            p.add_argument("--output", type=Path, default=Path("outputs/overview.png"))
        if command == "collect":
            p.add_argument("--root", type=Path, required=True)
            p.add_argument("--repo-id", default="local/sci-sim")
            p.add_argument("--episodes", type=int, default=10)
            p.add_argument("--max-attempts", type=int)
            p.add_argument("--split", choices=("train", "validation", "test"), default="train")
            p.add_argument("--render", action="store_true")
    args = parser.parse_args(argv)
    if args.command in ("teleop", "xbox"):
        if args.task == "film":
            args.layout = "film_line"
            args.task = "slide_cleaning"
        if args.layout == "film_line":
            if args.task not in (None, "slide_cleaning"):
                parser.error("--layout film_line requires --task film or slide_cleaning")
            args.task = "slide_cleaning"
        elif args.task is None:
            args.task = "mix_transfer"
    if getattr(args, "task", None) == "rockchip_flash" and args.command in ("demo", "collect"):
        print(
            "rockchip_flash supports view, render, and teleop; an expert policy and "
            "automatic collection have not been implemented.",
            file=sys.stderr,
        )
        return 2
    if args.command == "film-batch":
        from .film_batch import recipe, run_batch

        try:
            samples = recipe(args.stock_slots, args.grooves, args.output_slots)
            ok = run_batch(samples, args.seed, args.output, replay=args.replay_actions,
                           middle_probe=args.probe_middle, gap_probe=args.probe_gap,
                           smooth=not args.stepped, insertion_tilt=args.insert_tilt,
                           carry_scale=args.carry_scale, soft_seat=args.soft_seat)
        except (FileExistsError, ValueError) as err:
            parser.error(str(err))
        if not ok:
            raise SystemExit(1)
        return
    if args.command == "film":
        from .film import run_film
        diagnostic = args.obstacles != "none" or args.replay_actions or args.save_actions
        if args.separate_scenes and diagnostic:
            parser.error("obstacles and recorded commands require the connected film line")
        if args.replay_from_coating and args.replay_actions is None:
            parser.error("--replay-from-coating requires --replay-actions")
        out = Path("outputs/film")
        if diagnostic:
            mode = "replay" if args.replay_actions else "plan"
            if args.replay_from_coating:
                mode = "replay_coating"
            out = Path("outputs/film_obstacles") / mode / args.obstacles
        stride = args.stride if args.stride is not None else (1 if diagnostic else 10)
        if stride < 1:
            parser.error("--stride must be positive")
        if not run_film(
            args.seed,
            args.output or out,
            stride,
            not args.no_trace,
            args.stock_slot,
            connected=not args.separate_scenes,
            obstacles=args.obstacles,
            rack_uv=False if args.legacy else None,
            save_actions=args.save_actions,
            replay_actions=args.replay_actions,
            replay_from_coating=args.replay_from_coating,
        ):
            raise SystemExit(1)
        return
    if args.command == "catalog":
        print(json.dumps({"tasks": TASK_IDS, "robots": ROBOTS,
                          "instruments": json.loads(files("sci_sim").joinpath("catalog.json").read_text())},
                         indent=2, ensure_ascii=False))
        return 0
    if args.command == "prepare-assets":
        from .assets import prepare_assets
        print(json.dumps(prepare_assets(args.robots), indent=2))
        return 0
    if args.command in ('prepare-instruments', 'import-instruments'):
        from .bundled_assets import prepare_instruments
        print(json.dumps(prepare_instruments(), indent=2))
        return 0
    if args.command in ("teleop", "xbox") and args.probe:
        from .teleop.input import XboxInput
        try:
            print(json.dumps(XboxInput.probe(), indent=2, ensure_ascii=False))
        except RuntimeError as error:
            print(str(error), file=sys.stderr)
            return 2
        return 0
    config = replace(
        LabConfig(),
        robot=args.robot,
        width=args.width,
        height=args.height,
        max_steps=SPIN_MAX_STEPS
        if getattr(args, "task", None) in ("slide_cleaning", "spin_coating")
        else LabConfig.max_steps,
        rack_uv=True,
        randomize=not args.no_randomize,
        layout=getattr(args, "layout", "single"),
        instruments=args.instruments,
        plate_alignment_mode=args.plate_alignment_mode,
        rockchip_scenario=args.rockchip_scenario,
        interactive=args.command in ("teleop", "xbox"),
    )
    if args.command == "collect":
        if sys.version_info < (3, 12):  # noqa: UP036 - package still supports Python 3.10
            parser.error("LeRobot 0.7.0 requires Python 3.12; use the documented Linux environment")
        from .collect import collect
        summary = collect(args.task, args.root, args.repo_id, args.episodes, args.max_attempts,
                          args.seed, args.split, config, args.render)
        print(json.dumps(summary, indent=2))
        return 0 if summary["complete"] else 2
    if args.command in ("teleop", "xbox"):
        from .teleop.input import XboxInput
        from .teleop.session import run_xbox

        try:
            XboxInput.require_dependency()
            env = make_env(args.task, config)
        except (FileNotFoundError, RuntimeError) as error:
            print(str(error), file=sys.stderr)
            return 2
        try:
            env.reset(seed=args.seed)
            summary = run_xbox(
                env,
                robot=args.robot,
                task=args.task,
                seed=args.seed,
                arm=0 if args.arm == "left" else 1,
                frame=args.frame,
                collision_policy=args.collision_policy,
                record=args.record,
                device_index=args.device,
            )
            print(json.dumps(summary, indent=2, ensure_ascii=False))
            return 0
        except RuntimeError as error:
            print(str(error), file=sys.stderr)
            return 2
        finally:
            env.close()
    env = make_env(args.task, config)
    try:
        obs, _ = env.reset(seed=args.seed)
        if args.command == 'demo':
            from .planning import DualArmExpert, EpisodeComplete, PlanningFailure
            expert = DualArmExpert(env, obs, render=args.render, seed=args.seed)
            try:
                expert.run()
            except EpisodeComplete:
                pass
            except PlanningFailure as error:
                print(str(error), file=sys.stderr)
            print(json.dumps(env.unwrapped.task_state.to_dict(), indent=2))
            return 0 if env.unwrapped.task_state.success else 2
        elif args.command == "render":
            import imageio.v3 as iio

            from .env import array
            args.output.parent.mkdir(parents=True, exist_ok=True)
            frame = array(env.render())
            iio.imwrite(args.output, frame[0] if frame.ndim == 4 else frame)
            print(args.output.resolve())
        else:
            viewer = env.unwrapped.render_human()
            print("Mouse: orbit/pan/zoom. Close the viewer to exit. This command does not collect data.")
            while not viewer.closed:
                env.unwrapped.render_human()
    finally:
        env.close()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
