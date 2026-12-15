"""One independent physical extraction per slot, with the other 14 blanks in place."""

import argparse
import json
from pathlib import Path

import gymnasium as gym

from sci_sim import env as _env  # noqa: F401
from sci_sim.chem_expert import _transfer
from sci_sim.config import TASK_IDS
from sci_sim.planning import DualArmExpert
from sci_sim.substrate_tray import SLOTS, in_pocket


def trial(env, slot, seed):
    """Start at the parked robot home. Test just the rack-to-basket transfer."""
    obs, _ = env.reset(seed=seed, options={"stock_slot": slot})
    base = env.unwrapped
    station = base.station
    glass = station.objects["substrate"]
    tray = station.fixtures["source_rack"]
    expert = DualArmExpert(env, obs, seed=seed)
    expert.operation = "load_carrier"
    start = glass.pose.sp.p
    carry = []
    samples = []
    others = []
    faults = []

    def record(*_):
        f = base.last_facts
        others.append(f.stock_max_xy_m)
        if f.stock_contact or f.stock_disturbed or f.top_face_contact:
            faults.append(expert.steps)
        if expert.carrying_glass is not None:
            carry.append((f.edge_arm, f.edge_force_n, glass.pose.sp.p[2]))
            samples.extend(base._edge_contacts.pairs(expert.carrying_glass))

    expert.record = record
    expert.hold(0.3)
    if not (len(station.stock) == 14 and in_pocket(base, glass, tray, slot)):
        raise ValueError(f"{slot} not fully loaded")
    _transfer(
        expert, 1, "substrate", base.target_position("substrate"), [tray], [station.basket], 1.02
    )
    final = base.last_facts
    seated = sorted(k for k, actor in station.stock.items() if in_pocket(base, actor, tray, k))
    if not (
        final.rack_in_basket
        and final.released
        and final.stable
        and final.grippers_clear
        and len(samples) == len(carry) * base._sim_steps_per_control
        and all(min(pair) > 0.02 for pair in samples)
        and not faults
        and set(seated) == set(SLOTS) - {slot}
        and carry
        and all(a == 1 for a, _, _ in carry)
    ):
        raise ValueError(f"{slot} failed custody check")
    return {
        "slot": slot,
        "success": True,
        "steps": expert.steps,
        "two_edge_steps": len(carry),
        "two_edge_substeps": len(samples),
        "min_edge_force_n": min(force for _, force, _ in carry),
        "max_lift_mm": float(1000 * (max(z for _, _, z in carry) - start[2])),
        "other_slots_seated": len(seated),
        "fault_steps": faults,
        "max_other_xy_mm": max(others) * 1000,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--slots", nargs="+", choices=SLOTS, default=SLOTS)
    parser.add_argument("--seed", default=42, type=int)
    parser.add_argument("--output", type=Path, default=Path("outputs/film/extractions.json"))
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    report = {"seed": args.seed, "scope": "Independent full tray to basket trials", "results": []}
    env = gym.make(TASK_IDS["slide_cleaning"], obs_mode="state_dict", render_backend="none")
    try:
        for slot in args.slots:
            try:
                result = trial(env, slot, args.seed)
            except Exception as exc:  # noqa: BLE001 - report all slot failures
                result = {"slot": slot, "success": False, "error": str(exc)}
            report["results"].append(result)
            print(json.dumps(result), flush=True)
            args.output.write_text(json.dumps(report, indent=2, allow_nan=False) + "\n")
    finally:
        env.close()
    return int(not all(r["success"] for r in report["results"]))


if __name__ == "__main__":
    raise SystemExit(main())
