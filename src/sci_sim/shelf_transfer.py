"""Reach into a passive FD 56 shelf. Every move is checked with the actual payload."""

import math

import sapien
from scipy.spatial.transform import Rotation

from .edge_tool import ENTRY, pinch
from .edge_tool import release as release_glass
from .planning import PlanningFailure
from .resources.bundled_assets.instruments.chemlab_runtime import oven_sample_pose


def shift(pose, dx=0.0, dy=0.0, dz=0.0):
    return sapien.Pose(pose.p + [dx, dy, dz], pose.q)


def shelf_transfer(expert, *, loading):
    s = expert.base.station
    glass = s.objects["substrate"]
    tray = s.fixtures["source_rack"]
    shelf = s.chem["drying_oven"]["links"]["rack_1"]
    source, dest = (tray, shelf) if loading else (shelf, tray)
    if not expert.base.last_facts.oven_door_open:
        raise PlanningFailure("oven_not_open")
    goal = oven_sample_pose(s) if loading else tray.pose.sp * sapien.Pose([0, 0, 0.011])
    expert.operation = "load_dryer" if loading else "unload_dryer"
    # Angle the jaws forward so the wrist remains outside the shelf above.
    rot = Rotation.from_euler("x", 42, degrees=True) * Rotation.from_quat(
        [math.sqrt(0.5), -math.sqrt(0.5), 0, 0]
    )
    grip = glass.pose.sp * sapien.Pose([0, -0.0074, 0.01175], rot.as_quat(scalar_first=True))
    tcp = expert.agents[0].tcp
    expert.grippers[0] = ENTRY
    expert.hold(0.3)
    if loading:
        expert.move(0, shift(grip, dz=0.11))
    else:
        expert.move(0, shift(grip, dy=-0.17, dz=0.033))
        expert.move(0, shift(grip, dz=0.033), linear=True)
    expert.move(0, grip, linear=True, touch=[glass])
    pinch(expert, 0, glass)
    if not expert.base.is_held(glass):
        raise PlanningFailure("glass_not_grasped")
    expert.payloads[0] = glass
    expert.payload_contacts[0] = [source]
    expert.move(0, shift(grip, dz=0.16 if loading else 0.033), linear=True)
    expert.payload_contacts[0] = []

    def target():
        return goal * glass.pose.sp.inv() * tcp.pose.sp

    if loading:
        expert.move(0, shift(target(), dy=-0.17, dz=0.033), linear=True)
        expert.move(0, shift(target(), dz=0.033), linear=True)
    else:
        expert.move(0, shift(grip, dy=-0.17, dz=0.033), linear=True)
        expert.move(0, shift(target(), dz=0.16), linear=True)
    expert.payload_contacts[0] = [dest]
    release = shift(target(), dz=0.00035)
    expert.move(0, release, linear=True)
    release_glass(expert, 0)
    expert.payloads[0] = None
    expert.payload_contacts[0] = []
    expert.move(0, shift(release, dz=0.032 if loading else 0.105), linear=True, touch=[glass])
    if loading:
        expert.move(0, shift(release, dy=-0.17, dz=0.032), linear=True)
    if not expert.base.contact(glass, dest, threshold=0.005):
        raise PlanningFailure("glass_not_on_shelf" if loading else "glass_not_on_tray")
