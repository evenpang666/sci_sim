"""Feedback-corrected motions for a nested rack, a beaker and an upright glass."""

from __future__ import annotations

import math

import numpy as np
import sapien
from scipy.spatial.transform import Rotation

from .edge_tool import ENTRY, pinch, release
from .planning import PlanningFailure, downward
from .rack_route import place, oven_seat
from .shelf_transfer import shift
from .wash_labware import HANDLE_Y, HANDLE_Z, FLOOR, carrier_glass

WAIT_RIGHT = [1.446538, -0.892688, 2.037709, -2.592519, -3.934669, 0.174825]
ACROSS = [0, math.sqrt(0.5), -math.sqrt(0.5), 0]


def pose_xyz(xyz, q=ACROSS):
    return sapien.Pose(xyz, q)


def upright_grip(glass, tilt, setback=0.0):
    # Tilt the wrist towards the front of the carrier, but keep the plane
    # of the carried glass vertical. Track the centre of the exposed blade.
    a = math.radians(tilt)
    dy = 0.012 * math.sin(a) + setback
    lift = 0.0102 + 0.012 * math.cos(a)
    return glass.pose.sp * sapien.Pose([0, lift, 0.001 + dy], pitched(tilt - 90))


def load_carrier(e, *, tilt=0.0, setback=0.0):
    """Lift the selected glass vertically, keeping its long faces clear."""
    e.operation = "load_carrier"
    s = e.base.station
    g = s.objects["substrate"]
    r = s.objects["slide_rack"]
    tcp = e.agents[1].tcp
    e.grippers[1] = ENTRY
    e.hold(0.35)
    pick = pose_xyz(g.pose.sp.p + [0, -0.001, 0.0222])
    if tilt or setback:
        pick = upright_grip(g, tilt, setback)
    over = shift(pick, dz=0.126)
    e.move(1, over)
    e.move(1, pick, linear=True, touch=[g])
    pinch(e, 1, g)
    e.payloads[1] = g
    e.payload_contacts[1] = [s.fixtures["source_rack"]]
    e.move(1, shift(pick, dz=0.066), linear=True)
    e.payload_contacts[1] = []

    def destination():
        pose = carrier_glass(r, s.batch.work_y) if s.batch else carrier_glass(r)
        return pose * g.pose.sp.inv() * tcp.pose.sp

    # From the back slots a diagonal stroke sweeps the outer knuckle
    # through the carrier post. Clear its lane above the stock first.
    dy = float(destination().p[1] - pick.p[1])
    if dy < -0.027:
        e.move(1, shift(pick, dz=0.066, dy=dy), linear=True)
    e.move(1, shift(destination(), dz=0.066), linear=True)
    e.move(1, shift(destination(), dz=0.014), linear=True, speed_scale=0.5)
    e.move(1, shift(destination(), dz=0.00045), linear=True, speed_scale=0.3)
    release(e, 1)
    e.payloads[1] = None
    e.move(1, shift(destination(), dz=0.075), linear=True, touch=[g])
    if not e.base.last_facts.slide_in_rack:
        raise PlanningFailure("glass_not_seated_in_vertical_groove")


def seating_margin(station, standard):
    if station.batch and station.batch.soft_seat:
        return 0.00015
    return standard


def unload_weight(e, arm, opening):
    # Let the arm settle before relaxing its fingers. Decrease clamping
    # force gradually to avoid a kick from the tall off-centre post.
    if e.base.station.batch and e.base.station.batch.soft_seat:
        e.hold(0.35)
        e.ease_open(arm, opening, ticks=42)
    else:
        e.ease_open(arm, opening)


def load_cup(e, *, loading):
    s = e.base.station
    r = s.objects["slide_rack"]
    c = s.objects["di_beaker"]
    g = s.objects["substrate"]
    e.operation = "load_beaker" if loading else "remove_rack"
    tcp = e.agents[1].tcp
    start = downward((r.pose.sp * sapien.Pose([0, HANDLE_Y, HANDLE_Z - 0.014])).p)
    if loading:
        # Turn the wrist only once the outer finger has cleared the 180 mm
        # post. The open jaws at the slot are already close to its side.
        e.move(1, shift(tcp.pose.sp, dz=0.132), linear=True)
    e.grippers[1] = 0.64
    e.hold(0.35)
    e.move(1, shift(start, dz=0.095))
    e.move(1, start, linear=True, touch=[r])
    squeeze(e, 1, 0.74)
    if not e.base.is_held(r):
        raise PlanningFailure("post_not_grasped")
    e.payloads[1] = r
    e.carried_contents[1] = list(s.batch.glasses) if s.batch else [g]
    e.payload_contacts[1] = [s.furniture[0]] if loading else [c]
    e.move(1, shift(start, dz=0.015), linear=True, speed_scale=0.5)
    e.payload_contacts[1] = []
    e.move(1, shift(start, dz=0.187), linear=True, speed_scale=0.65)
    goal = sapien.Pose(c.pose.sp.p + [0, 0, FLOOR]) if loading else place(s, "rack_transfer")

    def target():
        return goal * r.pose.sp.inv() * tcp.pose.sp

    e.move(1, shift(target(), dz=0.185), linear=True, speed_scale=0.68)
    e.move(1, shift(target(), dz=0.153), linear=True, speed_scale=0.52)
    e.move(1, shift(target(), dz=0.012), linear=True, speed_scale=0.6)
    e.payload_contacts[1] = [] if loading else [s.furniture[0]]
    if loading and s.batch and s.batch.soft_seat:
        e.payload_contacts[1] = [c]
    e.move(1, shift(target(), dz=seating_margin(s, 0.00065)), linear=True, speed_scale=0.36)
    e.payload_contacts[1] = []
    rest = tcp.pose.sp
    unload_weight(e, 1, 0.64)
    e.payloads[1] = None
    e.carried_contents[1] = []
    e.move(1, shift(rest, dz=0.094), linear=True, touch=[r])
    f = e.base.last_facts
    if not (f.water_ready if loading else f.rack_at_handover and f.slide_in_rack):
        raise PlanningFailure("dip_carrier_not_supported")


def squeeze(e, arm, q):
    for value in np.linspace(e.grippers[arm], q, 19)[1:]:
        e.grippers[arm] = float(value)
        e.step()
    e.hold(0.3)


def run_wash(e):
    load_carrier(e)
    process_rack(e)
    extract(e)


def process_rack(e):
    """One shared beaker/oven cycle. The entire rack is returned before extraction."""
    load_cup(e, loading=True)
    move_cup(e, loading=True)
    start_wash(e)
    move_cup(e, loading=False)
    load_cup(e, loading=False)
    from .oven_expert import checked_transit, _CLOSED_APPROACH

    s = e.base.station
    e.operation = "clear_wash"
    e.move(1, downward(s.world([0.36, -0.28, 1.14])), linear=True)
    checked_transit(e, [WAIT_RIGHT], arm=1)
    drying(e)
    e.move(0, downward(s.world([-0.366, -0.254, 1.144])), linear=True)
    checked_transit(e, [_CLOSED_APPROACH])
    e.operation = "present_dry_rack"
    move_rack(e, place(s, "dip_start" if s.shared_output else "dry_pickup"), arm=1)


def move_cup(e, *, loading):
    """Pinch below the rolled lip. Leave room for the offset post between the jaws."""
    s = e.base.station
    c = s.objects["di_beaker"]
    r = s.objects["slide_rack"]
    g = s.objects["substrate"]
    e.operation = "load_cleaner" if loading else "return_beaker"
    tcp = e.agents[1].tcp
    pick = pose_xyz(c.pose.sp.p + [0, 0, 0.126])
    top = 1.21
    e.grippers[1] = 0.0
    e.hold(0.5)
    above = pose_xyz([*pick.p[:2], top])
    e.move(1, above)
    e.move(1, pick, linear=True, touch=[c])
    squeeze(e, 1, 0.115)
    if not e.base.is_held(c):
        raise PlanningFailure("beaker_not_grasped")
    e.payloads[1] = c
    e.carried_contents[1] = [r, *s.batch.glasses] if s.batch else [r, g]
    e.payload_contacts[1] = [s.furniture[0]] if loading else [s.basket]
    e.move(1, shift(pick, dz=0.012), linear=True, speed_scale=0.48)
    e.payload_contacts[1] = []
    e.move(1, above, linear=True, speed_scale=0.70)
    point = s.basket.pose.sp.p if loading else place(s, "cup_rest").p
    goal = sapien.Pose(point, [math.sqrt(0.5), 0, 0, math.sqrt(0.5)])

    def target():
        return goal * c.pose.sp.inv() * tcp.pose.sp

    target_high = target()
    target_high.p = [*target_high.p[:2], top]
    e.move(1, target_high, linear=True, speed_scale=0.65)
    e.move(1, shift(target(), dz=0.015), linear=True, speed_scale=0.68)
    if s.batch and s.batch.soft_seat:
        e.payload_contacts[1] = [s.basket if loading else s.furniture[0]]
    e.move(1, shift(target(), dz=seating_margin(s, 0.0008)), linear=True, speed_scale=0.34)
    unload_weight(e, 1, 0.0)
    e.payload_contacts[1] = []
    e.payloads[1] = None
    e.carried_contents[1] = []
    e.move(1, target_high, linear=True, touch=[c])
    f = e.base.last_facts
    if not f.water_ready or not (f.beaker_in_cleaner if loading else f.beaker_on_table):
        raise PlanningFailure("beaker_not_supported")


def start_wash(e):
    from .chem_expert import _button

    e.operation = "start_cleaning"
    from .oven_expert import checked_transit

    start = e.targets[1].copy()
    bend = [0.669996, -0.357433, 1.709191, -2.793023, -1.606359, -1.870855]
    near = [0.285459, -1.131384, 1.858664, -4.302796, -0.558984, -1.955698]
    e.gripper(1, True)
    checked_transit(e, [bend, near], arm=1)
    _button(e, "button_start", 1)
    checked_transit(e, [bend, start], arm=1)
    e.hold(e.base.task_state.run_required + 0.4)
    if not e.base.task_state.has_cleaned:
        raise PlanningFailure("indirect_cleaning_not_started")


def pitched(angle):
    rot = Rotation.from_euler("x", angle, degrees=True) * Rotation.from_quat(
        ACROSS, scalar_first=True
    )
    return rot.as_quat(scalar_first=True)


def move_rack(e, where, *, arm=0, into=False, out=False):
    """Transfer from above the table or through the open oven front."""
    s = e.base.station
    r = s.objects["slide_rack"]
    g = s.objects["substrate"]
    shelf = s.chem["drying_oven"]["links"]["rack_1"]
    table = s.furniture[0]
    tcp = e.agents[arm].tcp
    if into or out:
        grasp = r.pose.sp * sapien.Pose([0, HANDLE_Y, 0.125], pitched(63))
        e.grippers[arm] = 0.55
    else:
        grasp = downward((r.pose.sp * sapien.Pose([0, HANDLE_Y, HANDLE_Z - 0.014])).p)
        e.grippers[arm] = 0.60
    e.hold(0.36)

    def retreat(grip):
        return shift(grip, dy=-0.105, dz=0.035) if (into or out) else shift(grip, dz=0.103)

    approach = retreat(grasp)
    if out:
        e.move(arm, shift(approach, dy=-0.147))
        e.move(arm, approach, linear=True)
    else:
        e.move(arm, approach, center_wrist=True)
    e.move(arm, grasp, linear=True, touch=[r])
    squeeze(e, arm, 0.74)
    if not e.base.is_held(r):
        raise PlanningFailure("rack_handle_not_grasped")
    e.payloads[arm] = r
    e.carried_contents[arm] = list(s.batch.glasses) if s.batch else [g]
    e.payload_contacts[arm] = [shelf if out else table]
    e.move(arm, shift(grasp, dz=0.022), linear=True, speed_scale=0.55)
    e.payload_contacts[arm] = []

    def target():
        return where * r.pose.sp.inv() * tcp.pose.sp

    if out:
        e.move(arm, shift(grasp, dy=-0.251, dz=0.022), linear=True, speed_scale=0.65)
    if into:
        e.move(arm, shift(grasp, dz=0.178), linear=True, speed_scale=0.75)
        e.move(arm, shift(target(), dy=-0.25, dz=0.022), linear=True, speed_scale=0.7)
        e.move(arm, shift(target(), dz=0.022), linear=True, speed_scale=0.65)
    else:
        if not out:
            e.move(arm, shift(grasp, dz=0.19 if arm else 0.095), linear=True)
        e.move(arm, shift(target(), dz=0.19 if arm else 0.095), linear=True, speed_scale=0.7)
    e.payload_contacts[arm] = [shelf if into else table]
    e.move(arm, shift(target(), dz=0.009), linear=True, speed_scale=0.48)
    e.move(arm, shift(target(), dz=seating_margin(s, 0.0008)), linear=True, speed_scale=0.35)
    stop = tcp.pose.sp
    unload_weight(e, arm, 0.55)
    e.payloads[arm] = None
    e.payload_contacts[arm] = []
    e.carried_contents[arm] = []
    e.move(arm, retreat(stop), linear=True, touch=[r])
    if into:
        e.move(arm, shift(retreat(stop), dy=-0.147), linear=True)
    if not e.base.contact(r, shelf if into else table, 0.01) or not e.base.last_facts.slide_in_rack:
        raise PlanningFailure("occupied_carrier_not_supported")


def drying(e):
    from .oven_expert import open_oven, close_oven

    s = e.base.station
    e.operation = "stage_rack"
    wait = place(s, "oven_rest")
    from .oven_expert import checked_transit, _CLOSED_APPROACH

    checked_transit(e, [_CLOSED_APPROACH])
    move_rack(e, wait)
    open_oven(e)
    e.operation = "load_dryer"
    move_rack(e, oven_seat(s), into=True)
    close_oven(e)
    e.operation = "dry_substrate"
    for _ in range(30 * e.base.control_freq):
        if e.base.last_facts.oven_process_complete:
            break
        e.step()
    if not e.base.last_facts.oven_process_complete:
        raise PlanningFailure("incomplete_drying_of_carrier")
    open_oven(e)
    e.operation = "unload_dryer"
    move_rack(e, wait, out=True)
    close_oven(e)
    e.operation = "return_dry_rack"
    move_rack(e, place(s, "rack_transfer"))


def extract(e):
    """Grasp only the x edges in the vertical slot and turn the active face up."""
    s = e.base.station
    g = s.objects["substrate"]
    r = s.objects["slide_rack"]
    tray = s.fixtures["target_rack"]
    e.operation = "retrieve_carrier"
    e.grippers[1] = ENTRY
    e.hold(0.38)
    tcp = e.agents[1].tcp
    grip = g.pose.sp * sapien.Pose([0, 0.0095, 0.01175], pitched(-42))
    over = shift(grip, dz=0.149)
    e.move(1, shift(over, dz=0.140), linear=True)
    e.move(1, over, linear=True)
    e.move(1, grip, linear=True, touch=[g])
    pinch(e, 1, g)
    e.payloads[1] = g
    e.payload_contacts[1] = [r]
    e.move(1, shift(grip, dz=0.021), linear=True, speed_scale=0.42)
    e.payload_contacts[1] = []
    e.move(1, shift(grip, dz=0.223), linear=True, speed_scale=0.72)

    def goal():
        return tray.pose.sp * sapien.Pose([0, 0, 0.011]) * g.pose.sp.inv() * tcp.pose.sp

    above = shift(goal(), dz=0.245)
    above.p = [s.world([0.546, 0, 0])[0], grip.p[1], above.p[2]]
    e.move(1, above, linear=True, speed_scale=0.73)
    e.move(1, shift(goal(), dz=0.245), linear=True, speed_scale=0.75)
    e.move(1, shift(goal(), dz=0.010), linear=True)
    e.payload_contacts[1] = [tray]
    end = shift(goal(), dz=0.0004)
    e.move(1, end, linear=True, speed_scale=0.4)
    release(e, 1)
    e.payload_contacts[1] = []
    e.payloads[1] = None
    e.move(1, shift(end, dz=0.098), linear=True, touch=[g])
    if s.shared_output:
        from .wash_expert import PARK_WASH
        from .oven_expert import checked_transit

        e.operation = "clear_cassette"
        checked_transit(e, [PARK_WASH], arm=1)
        e.hold(0.5)
