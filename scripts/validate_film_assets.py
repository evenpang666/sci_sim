"""Inspect the loaded film assets, nominal fits and collision geometry.

This is a geometry/reset check, not an expert-episode or physical-calibration
claim. Optional inspection pictures pose the UV hood to expose its interior.
"""

import argparse
import json
from pathlib import Path

import numpy as np
import sapien
from mplib import Pose
from mplib.collision_detection import fcl

from sci_sim.collision import collision_object
from sci_sim.env import array
from sci_sim.film import make_line
from sci_sim.film_batch import recipe
from sci_sim.pipette_asset import PIPETTE_BUTTON_LOCAL, PIPETTE_TIP_LOCAL
from sci_sim.teleop.collision_view import CollisionVolumeView
from sci_sim.uv_ozone import HANDLE, OPEN_ANGLE
from sci_sim.wash_labware import BASE, CHANNELS, GROOVE, HEIGHT, groove_fit


def require(condition, message):
    if not condition:
        raise AssertionError(message)


def probe(name, geometry, pose):
    return fcl.FCLObject(name, Pose(pose.p, pose.q), [fcl.CollisionObject(geometry)], [Pose()])


def inspect(base):
    wash, coat = base.stations
    metadata = coat.asset_metadata["hand_pipette"]
    require(metadata["asset_type_id"] == "labware.manual_p200", "Wrong pipette selected")
    require(
        np.allclose(metadata["geometry"]["tip_local_m"], PIPETTE_TIP_LOCAL)
        and np.allclose(metadata["geometry"]["button_released_local_m"], PIPETTE_BUTTON_LOCAL),
        "Pipette contract no longer matches the loaded landmarks",
    )
    tool = coat.chem["pipette_tool"]
    require(len(tool.get_active_joints()) == 1, "Pipette must have a physical plunger")
    limits = array(tool.get_qlimits()).reshape(-1, 2)[0]
    require(np.allclose(limits, [0, metadata["dynamics"]["plunger_travel_m"]]), "Wrong travel")

    # Intersect the actual carrier collider with the part of a 25 x 2 mm
    # glass inside the slot walls. Leave its lower face above the floor so
    # intended support contact does not hide a lateral interference.
    rack = wash.objects["slide_rack"]
    rack_shape = collision_object(rack._bodies[0], "carrier")
    slots = []
    for number, y in enumerate(CHANNELS, 1):
        pose = rack.pose.sp * sapien.Pose([0, y, (BASE + HEIGHT) / 2])
        glass = probe("glass_slice", fcl.Box([.025, .002, HEIGHT - BASE - .0002]), pose)
        collision = fcl.collide(rack_shape, glass).is_collision()
        fit = groove_fit(number)
        require(fit["fits"] != collision, f"Groove {number} fit disagrees with actual collision")
        slots.append({**fit, "loaded_collision": collision})
    try:
        recipe(grooves=(1, 3, 5))
    except ValueError as error:
        rejected = str(error)
    else:
        raise AssertionError("Batch accepted undersized groove 1")
    recipe(grooves=(2, 4, 6, 8, 10), stock=("B3", "C1", "C2", "C3", "D1"))

    uv = coat.chem["uv"]
    uv_contract = coat.asset_metadata["auxiliary_instrument"]["assumptions"]
    uv_limits = array(uv["instrument"].get_qlimits()).reshape(-1, 2)
    require(np.allclose(uv_limits[uv["indices"]["uv_hinge"]],
                        [-uv_contract["open_angle_rad"], 0]), "UV hinge contract mismatch")
    for key in ("time", "start"):
        require(np.allclose(uv_limits[uv["indices"]["uv_" + key]],
                            [-uv_contract["key_travel_m"], 0]), "UV key contract mismatch")
    require(np.allclose(uv_limits[uv["indices"]["uv_master"]],
                        [-uv_contract["rocker_half_throw_rad"],
                         uv_contract["rocker_half_throw_rad"]]), "UV rocker contract mismatch")
    hood = uv["links"]["hood"]
    require(np.isclose(float(hood.mass.item()), uv_contract["hood_mass_kg"]), "UV mass mismatch")
    shape = collision_object(hood._bodies[0], "uv_hood")
    handle_checks = []
    # Centre must remain graspable; the former phantom extensions beside
    # the quarter bends must be clear. Test the loaded PhysX -> FCL geometry.
    for point, expected in ((HANDLE, True), ([.140, -.286, .023], False),
                            ([-.140, -.286, .023], False), ([0, -.249, .023], False)):
        pose = hood.pose.sp * sapien.Pose(point)
        test = probe("handle_probe", fcl.Sphere(.0001), pose)
        collision = fcl.collide(shape, test).is_collision()
        require(collision == expected, f"UV handle mismatch at {point}")
        handle_checks.append({"local_point_m": point, "collision": collision})
    return {
        "pipette": {"contract": metadata["asset_type_id"],
                    "loaded_mass_kg": metadata["loaded_mass_kg"], "plunger_limits_m": limits.tolist()},
        "carrier": {"grooves": slots, "rejected_batch": rejected,
                    "nominal_slot_width_m": GROOVE},
        "uv": {"hood_collision_shapes": len(hood._bodies[0].collision_shapes),
               "handle_probes": handle_checks, "joint_limits": uv_limits.tolist()},
    }


def render_inspection(base, output):
    from mani_skill.utils import sapien_utils
    from PIL import Image

    # Visibility only; no physical actors or colliders are removed.
    for station in base.stations:
        for support in station.furniture[1:]:
            for body in support._bodies:
                component = body.entity.find_component_by_type(sapien.render.RenderBodyComponent)
                if component is not None:
                    component.visibility = 0
    for agent in base.agent.agents:
        for link in agent.robot.get_links():
            for body in link._bodies:
                component = body.entity.find_component_by_type(sapien.render.RenderBodyComponent)
                if component is not None:
                    component.visibility = 0
    wash, coat = base.stations
    view = CollisionVolumeView(base.scene)
    camera = base._human_render_cameras["overview"].camera

    def shot(name, center, offset):
        for mode in ("visual", "collision"):
            view.set_mode(mode)
            view.update()
            camera.set_local_pose(sapien_utils.look_at(center + np.array(offset), center).sp)
            rgb = array(base.render_rgb_array())
            Image.fromarray(rgb[0] if rgb.ndim == 4 else rgb).save(output / f"{name}_{mode}.png")

    try:
        shot("pipette", coat.objects["pipette"].pose.sp.p + [0, 0, -.02], [.23, -.35, .16])
        shot("carrier", wash.objects["slide_rack"].pose.sp.p + [0, 0, .045], [.12, -.18, .18])
        hood = coat.chem["uv"]["links"]["hood"]
        shot("uv_handle", (hood.pose.sp * sapien.Pose(HANDLE)).p, [.18, -.26, .10])
        unit = coat.chem["uv"]["instrument"]
        positions = array(unit.get_qpos()).copy()
        positions[0, coat.chem["uv"]["indices"]["uv_hinge"]] = -OPEN_ANGLE
        unit.set_qpos(positions)
        shot("uv_open_posed", unit.pose.sp.p + [0, 0, .17], [.48, -.63, .40])
        require(view.unsupported_shapes == 0, "Collision viewer skipped shapes")
    finally:
        view.close()


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    parser.add_argument("--seeds", type=int, nargs="+", default=[42, 43])
    parser.add_argument("--steps", type=int, default=100)
    parser.add_argument("--render", action="store_true")
    args = parser.parse_args()
    if args.steps < 1:
        parser.error("--steps must be positive")
    args.output.mkdir(parents=True, exist_ok=True)
    results = []
    for seed in args.seeds:
        env = make_line(render_backend="cpu" if args.render else "none")
        try:
            env.reset(seed=seed)
            base = env.unwrapped
            objects = {obj.name: obj for station in base.stations for obj in station.objects.values()}
            result = {"seed": seed, "initial_geometry": inspect(base)}
            action = base.hold_action()
            # Reset deliberately drops the loose bath cover onto the table.
            # Separate that initial settling from subsequent static drift.
            reset_positions = {name: array(obj.pose.p).copy() for name, obj in objects.items()}
            for _ in range(20):
                env.step(action)
            initial = {name: array(obj.pose.p).copy() for name, obj in objects.items()}
            result["initial_settling_m"] = {
                name: float(np.linalg.norm(initial[name] - reset_positions[name])) for name in objects
            }
            for _ in range(args.steps):
                env.step(action)
            drifts = {name: float(np.linalg.norm(array(obj.pose.p) - initial[name]))
                      for name, obj in objects.items()}
            require(max(drifts.values()) < .005, f"Unexpected static drift: {drifts}")
            require(not base.task_state.failed, base.task_state.failure_reason)
            result.update(warmup_steps=20, steps=args.steps, drift_m=drifts,
                          settled_geometry=inspect(base))
            if args.render and seed == args.seeds[0]:
                render_inspection(base, args.output)
                result["pictures"] = "Static inspection; uv_open_posed sets the hood angle for viewing"
            results.append(result)
        finally:
            env.close()
    (args.output / "report.json").write_text(json.dumps(results, indent=2) + "\n")
    print(f"Checked {len(results)} seeds; report: {args.output / 'report.json'}")


if __name__ == "__main__":
    main()
