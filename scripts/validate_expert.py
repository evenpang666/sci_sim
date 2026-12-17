"""Run actual contact-based experts and retain failures as validation evidence."""
import argparse
import json
import pickle
import traceback
from copy import deepcopy
from dataclasses import asdict
from pathlib import Path

import gymnasium as gym

from sci_sim import env as _registered
from sci_sim.config import TASK_IDS
from sci_sim.planning import DualArmExpert, EpisodeComplete


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--output', type=Path, required=True)
    parser.add_argument('--task', choices=TASK_IDS, default='mix_transfer')
    parser.add_argument('--seed', type=int, default=42)
    parser.add_argument('--trace', action='store_true', help='Save physical state snapshots for rendering')
    parser.add_argument('--stride', type=int, default=4, help='Control steps per captured frame')
    args = parser.parse_args()
    if args.stride < 1:
        parser.error('--stride must be positive')
    env = gym.make(TASK_IDS[args.task], obs_mode='state_dict', render_backend='none')
    obs, _ = env.reset(seed=args.seed)
    expert = DualArmExpert(env, obs, seed=args.seed)
    snapshots = []
    phases = []
    def snapshot():
        base = env.unwrapped
        snapshots.append({'step': expert.steps, 'phase': base.task_state.phase,
                          'operation': getattr(expert, 'operation', ''),
                          'task_state': base.task_state.to_dict(),
                          'state': deepcopy(base.get_state_dict())})

    def capture(*unused):
        phase = env.unwrapped.task_state.phase
        if not phases or phases[-1]['phase'] != phase:
            phases.append({'phase': phase, 'step': expert.steps})
        if expert.steps % args.stride == 0:
            snapshot()
    if args.trace:
        snapshot()
        expert.record = capture
    result = {'task': args.task, 'seed': args.seed}
    try:
        expert.run()
    except EpisodeComplete:
        pass
    except Exception:
        result['error'] = traceback.format_exc()
    finally:
        result.update(steps=expert.steps, task_state=env.unwrapped.task_state.to_dict())
        result['phases'] = phases
        base = env.unwrapped
        result['facts'] = {key: bool(value) for key, value in asdict(base.measure_facts()).items()}
        result['objects'] = {k: _registered.xyz(v).tolist() for k, v in base.station.objects.items()}
        result['object_quaternions'] = {k: _registered.array(v.pose.q).tolist() for k, v in base.station.objects.items()}
        result['instrument_origin'] = base.station.instrument_point([0, 0, 0]).tolist()
        if base.station.lid is not None:
            result['lid_angle'] = base.station.lid_angle
            result['knob_angle'] = base.station.knob_angle
        if base.station.flash is not None:
            result['flash_lid_angle'] = base.station.flash.lid_angle
            result['flash_origin'] = base.station.flash.instrument_point([0, 0, 0]).tolist()
        if base.station.dryer is not None:
            result['dryer_door_angle'] = base.station.dryer.lid_angle
            result['dryer_origin'] = base.station.dryer.instrument_point([0, 0, 0]).tolist()
        args.output.parent.mkdir(parents=True, exist_ok=True)
        result['layout'] = base.station.layout
        if not snapshots or snapshots[-1]['step'] != expert.steps:
            snapshot()
        with args.output.with_suffix('.pkl').open('wb') as f:
            pickle.dump(
                {
                    "task": args.task,
                    "seed": args.seed,
                    "frames": snapshots,
                    "rack_uv": base.station.rack_uv,
                    "control_hz": base.control_freq,
                    "success": result["task_state"]["success"] and "error" not in result,
                },
                f,
            )
        args.output.write_text(json.dumps(result, indent=2))
        print(json.dumps(result), flush=True)
        env.close()
    return 0 if result['task_state']['success'] and 'error' not in result else 2


if __name__ == '__main__':
    raise SystemExit(main())
