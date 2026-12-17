"""Physically carry one bare square glass through the Elmasonic station."""

import sapien

from .chem_expert import _button, _transfer
from .planning import PlanningFailure, downward
from .resources.bundled_assets.instruments.chemlab_runtime import cover_home_pose, cover_rest_pose

# Right UR7e, elbow folded towards its own bench. This leaves the adjacent
# oven arm's full door sweep and oblique tray approach unobstructed.
PARK_WASH = [1.30, -0.62, 2.10, -2.59252, -3.93467, 0.17482]


def park_wash(expert):
    from .oven_expert import checked_transit

    expert.operation = "clear_cassette"
    station = expert.base.station
    # Back away from the work volume before folding the elbow.
    retreat = sapien.Pose(station.world([0.345, -0.255, 1.12]), expert.agents[1].tcp.pose.sp.q)
    expert.move(1, retreat, linear=True)
    checked_transit(expert, [PARK_WASH], arm=1)
    expert.hold(0.5)


# Collision-checked UR7e transit waypoints around the front of the tank.
# The last one is near the panel. The button pose is measured on each run.
PANEL_APPROACH = [
    [1.74918, -0.23123, 1.49436, -2.51134, 0.69468, -0.02197],
    [1.95885, -0.43439, 1.52522, -1.96996, -0.24792, 1.05513],
    [2.21907, -0.68627, 1.57558, -1.48255, -1.73776, 2.74271],
    [2.55834, -1.01438, 1.64819, -0.95391, -3.86423, 5.14465],
]


def start_bath(expert):
    if not expert.base.film_line:
        _button(expert, "button_start", 0)
        return
    from .oven_expert import checked_transit

    # The open jaw would touch the bath rim on this low approach.
    expert.gripper(0, True)
    start = expert.targets[0].copy()
    checked_transit(expert, PANEL_APPROACH)
    _button(expert, "button_start", 0)
    checked_transit(expert, [*reversed(PANEL_APPROACH[:-1]), start])


def run_slide_cleaning(expert):
    s = expert.base.station
    if s.rack_uv:
        from .rack_expert import run_wash
        return run_wash(expert)
    table = [s.furniture[0]]
    rim = [s.chem["links"][key] for key in ("rim", "tank")]
    basket_rest = expert.base.target_position("basket_table")
    bath = expert.base.target_position("basket_bath")
    plate = s.objects["substrate"]

    def park_cover():
        expert.operation = "park_cover"
        _transfer(expert, 0, "cover", cover_rest_pose(s), rim, table, 1.15)

    park_cover()
    expert.operation = "load_carrier"
    _transfer(
        expert,
        1,
        "substrate",
        expert.base.target_position("substrate"),
        [s.fixtures["source_rack"]],
        [s.basket],
        1.02,
    )
    expert.operation = "load_bath"
    _transfer(expert, 1, "basket", bath, table, rim, 1.18, contents=[plate])
    expert.move(1, downward(s.world([0.44, -0.18, 1.17])), linear=True)
    expert.operation = "replace_cover"
    _transfer(expert, 0, "cover", cover_home_pose(s), table, rim, 1.15)
    expert.operation = "start_cleaning"
    start_bath(expert)
    expert.hold(expert.base.lab_config.run_seconds + 0.4)
    if not expert.base.task_state.has_cleaned:
        raise PlanningFailure("cleaning_interlock_or_start")
    park_cover()
    expert.operation = "return_basket"
    _transfer(expert, 1, "basket", basket_rest, rim, table, 1.18, contents=[plate])
    expert.operation = "retrieve_carrier"
    _transfer(
        expert,
        1,
        "substrate",
        sapien.Pose(expert.base.target_position("substrate")),
        [s.basket],
        [s.fixtures["target_rack"]],
        1.02,
    )
    if s.shared_output:
        park_wash(expert)
