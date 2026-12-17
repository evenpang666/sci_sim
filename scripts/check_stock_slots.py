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


def trial(env, slot, seed, *, through_beaker=False):
    """Check the upright insertion, optionally followed by the full wrist turn and immersion."""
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
    incidental = set()
    post_samples = []
    post_peak = 0.0
    rack = station.objects.get("slide_rack")

    def record(*_):
        nonlocal post_peak
        f = base.last_facts
        others.append(f.stock_max_xy_m)
        if f.stock_contact or f.stock_disturbed or f.top_face_contact:
            faults.append(expert.steps)
        if station.rack_uv:
            window = base._edge_contacts
            incidental.update(window.interarm)
            in_cup_move = expert.operation == "load_beaker"
            expected = rack if in_cup_move else glass
            for (link, item), force in window.external.items():
                if (
                    item != expected._bodies[0].entity
                    or link not in window.pads
                    or window.pads[link][0] != 1
                ):
                    incidental.add(f"{link.name} / {item.name}")
                elif in_cup_move:
                    post_peak = max(post_peak, force)
            if in_cup_move and rack.pose.sp.p[2] > 0.762 and not f.rack_in_beaker:
                if not (f.rack_held and f.rack_aligned and f.beaker_on_table):
                    faults.append(expert.steps)
                post_samples.extend(window.loads["slide_rack"])
        if expert.carrying_glass is not None:
            carry.append((f.edge_arm, f.edge_force_n, glass.pose.sp.p[2]))
            samples.extend(base._edge_contacts.pairs(expert.carrying_glass))

    expert.record = record
    expert.hold(0.3)
    if not (len(station.stock) == 14 and in_pocket(base, glass, tray, slot)):
        raise ValueError(f"{slot} not fully loaded")
    if station.rack_uv:
        from sci_sim.rack_expert import load_carrier

        load_carrier(expert)
    else:
        _transfer(
            expert,
            1,
            "substrate",
            base.target_position("substrate"),
            [tray],
            [station.basket],
            1.02,
        )
    final = base.last_facts
    seated = sorted(k for k, actor in station.stock.items() if in_pocket(base, actor, tray, k))
    if incidental:
        raise ValueError(f"{slot}: incidental contacts {sorted(incidental)}")
    if not (
        (final.slide_in_rack if station.rack_uv else final.rack_in_basket)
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
    immersion = {}
    if through_beaker:
        from sci_sim.rack_expert import load_cup

        after_insertion = expert.steps
        load_cup(expert, loading=True)
        f = base.last_facts
        if incidental or faults:
            raise ValueError(
                f"{slot}: incidental contacts {sorted(incidental)}, faults {faults[:4]}"
            )
        if not (
            f.water_ready
            and f.rack_in_beaker
            and f.slide_in_rack
            and f.beaker_on_table
            and f.stable
            and not f.rack_held
            and not f.cup_held
            and post_samples
            and min(post_samples) > 0.02
            and base.task_state.has_beaker_loaded
            and all(in_pocket(base, actor, tray, k) for k, actor in station.stock.items())
        ):
            raise ValueError(f"{slot}: incomplete rack insertion or unsupported post")
        immersion = {
            "through_beaker": True,
            "insertion_steps": after_insertion,
            "post_substeps": len(post_samples),
            "min_post_force_n": min(post_samples),
            "peak_post_pad_force_n": post_peak,
        }

    return {
        **immersion,
        "slot": slot,
        "success": True,
        "steps": expert.steps,
        "two_edge_steps": len(carry),
        "two_edge_substeps": len(samples),
        "min_edge_force_n": min(force for _, force, _ in carry),
        "max_lift_mm": float(1000 * (max(z for _, _, z in carry) - start[2])),
        "other_slots_seated": len(seated),
        "fault_steps": faults,
        **({"incidental_contacts": sorted(incidental)} if station.rack_uv else {}),
        "max_other_xy_mm": max(others) * 1000,
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--slots", nargs="+", choices=SLOTS, default=SLOTS)
    parser.add_argument("--seed", default=42, type=int)
    parser.add_argument("--output", type=Path, default=Path("outputs/film/extractions.json"))
    parser.add_argument("--legacy", action="store_true", help="Check the old flat tray instead")
    parser.add_argument(
        "--through-beaker",
        action="store_true",
        help="Also regrasp the post, immerse the loaded carrier, release and retreat",
    )
    args = parser.parse_args()
    if args.through_beaker and args.legacy:
        parser.error("--through-beaker requires the upright rack")
    args.output.parent.mkdir(parents=True, exist_ok=True)
    scope = (
        "Full flat tray to basket" if args.legacy else "Full vertical comb to slotted dip carrier"
    )
    if args.through_beaker:
        scope += " to DI-water beaker"
    report = {"seed": args.seed, "scope": scope, "results": []}
    if args.legacy:
        env = gym.make(
            TASK_IDS["slide_cleaning"],
            obs_mode="state_dict",
            render_backend="none",
            lab_config={"rack_uv": False},
        )
    else:
        from sci_sim.film import make_line

        env = make_line()
    try:
        for slot in args.slots:
            try:
                result = trial(env, slot, args.seed, through_beaker=args.through_beaker)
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
