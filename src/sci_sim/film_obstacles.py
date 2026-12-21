"""Opt-in disturbance layouts for the connected film experiment only.

Positions are the bottom centres of free-standing vessels, in world metres.
No collision pairs are disabled. All actors are visible to the normal MPlib
planner, and are never moved by this module after reset.
"""

import math

import numpy as np

from .config import TABLE_TOP

# Obstacles are intentionally *not* station.objects: they are neither payloads
# nor part of the chemistry state machine. The planning scene sees all actors.
# (capacity in mL, x, y, yaw). A zero capacity key denotes the 250 mL rinse bottle.
PLACEMENTS = {
    "feed": (250, -0.880, -0.224, 0.4),
    "panel": (0, -1.431, -0.343, 0.0),
    "dose": (25, 0.170, -0.290, 0.45),
    "wet": (100, 0.370, -0.305, 0.4),
}
PARKED = {
    "feed": (250, -1.1, 0.215, 0.4),
    "panel": (0, -1.45, 0.215, 0.0),
    "dose": (25, 0.2, 0.215, 0.45),
    "wet": (100, 0.5, 0.215, 0.4),
}
PRESETS = {
    "none": {},
    # Separate indirect-contact probe: the arm moves a hinged door.
    "door": {"door": (100, -0.384, -0.170, 0.35)},
    # Match the single wet-transfer cylinder. Move only along the table's y axis.
    "wet_clear": {"wet": (100, 0.370, 0.215, 0.4)},
    **{name: {name: spec} for name, spec in PLACEMENTS.items()},
    "combined": PLACEMENTS,
    "parked": PARKED,
}
MIN_FORCE_N = 0.001
TIP_DEG = 60.0


def feed_position(wash):
    """Fit the same 250 mL cylinder after the basket and tray jitter is known.

    Allow the 43 mm foot plus 2 mm clearance on each side. If the loading
    aisle is too narrow, use the crossing from the basket to the shared
    tray, in the permanently free strip between the two trays.
    """
    from .loose_labware import CYLINDERS
    from .substrate_tray import TRAY_SIZE

    ml, x, y, a = PLACEMENTS["feed"]
    margin = CYLINDERS[ml][3] + 0.002
    basket = wash.basket.pose.sp.p
    low = float(wash.fixtures["source_rack"].pose.sp.p[1]) + TRAY_SIZE[1] / 2 + margin
    high = float(basket[1]) - 0.062 - margin
    if low <= high:
        return (ml, x, min(high, max(low, y)), a)
    start = basket[:2] + [0.060, 0.0]
    end = wash.fixtures["target_rack"].pose.sp.p[:2]
    x = -0.752
    t = (x - start[0]) / (end[0] - start[0])
    return (ml, x, float(start[1] + t * (end[1] - start[1])), a)


def pose(spec):
    import sapien

    _, x, y, a = spec
    return sapien.Pose([x, y, TABLE_TOP + 0.00005], [math.cos(a / 2), 0, 0, math.sin(a / 2)])


def tilt_deg(q):
    """Inclination of local +Z from table normal for a unit wxyz quaternion."""
    return math.degrees(
        math.acos(max(-1.0, min(1.0, 1.0 - 2.0 * (float(q[1]) ** 2 + float(q[2]) ** 2))))
    )


class Disturbances:
    """Side channel at every physics tick. Does not affect task termination."""

    def __init__(self, env, profile):
        from .loose_labware import build_loose

        self.on_event = None
        self.profile = profile
        self.specs = PRESETS[profile]
        self.wash = env.stations[0]
        self.actors = {
            key: build_loose(env.scene, key, spec[0], pose(spec))
            for key, spec in self.specs.items()
        }
        self.keys = {actor._bodies[0].entity: key for key, actor in self.actors.items()}
        self.links = {
            link._bodies[0].entity: (i, link.name)
            for i, agent in enumerate(env.agent.agents)
            for link in agent.robot.get_links()
        }
        self.tables = {station.furniture[0]._bodies[0].entity for station in env.stations}
        self.dt = env.scene.px.timestep
        self.ratio = env._sim_steps_per_control

    def reset(self):
        self.ticks = 0
        self.stats = {}
        self.interactions = {}
        self.history = []
        for key, actor in self.actors.items():
            spec = self.specs[key]
            if self.wash.rack_uv:
                # Follow the relocated oven and cleaner. Keep the parked
                # controls away from both the oven and the parked bath lid.
                sites = (
                    {"feed": (-0.8, 0.298), "panel": (-1.32, 0.258)}
                    if self.profile == "parked"
                    else {"door": (-1.784, -0.170), "panel": (-1.177, -0.309)}
                )
                if key in sites:
                    spec = (spec[0], *sites[key], spec[3])
            elif key == "feed" and self.profile != "parked":
                spec = feed_position(self.wash)
            p = pose(spec)
            actor.set_pose(p)
            actor.set_linear_velocity(np.zeros(3, dtype=np.float32))
            actor.set_angular_velocity(np.zeros(3, dtype=np.float32))
            body = actor._bodies[0]
            ml = self.specs[key][0]
            self.stats[key] = {
                "kind": "graduated_cylinder" if ml else "wash_bottle",
                "capacity_ml": ml or 250,
                "mass_kg": float(body.mass),
                "initial_m": p.p.tolist(),
                "initial_wxyz": p.q.tolist(),
                "max_tilt_deg": 0.0,
                "max_xy_mm": 0.0,
                "first_tip": None,
                "first_drop": None,
                "table_support_ticks": 0,
            }

    def sample(self, contacts):
        self.ticks += 1
        tick = self.ticks
        support = set()
        for c in contacts:
            a, b = (body.entity for body in c.bodies)
            if a not in self.keys and b not in self.keys:
                continue
            if a not in self.keys:
                a, b = b, a
            key = self.keys[a]
            impulse = sum(abs(float(p.impulse @ p.normal)) for p in c.points)
            if impulse <= self.dt * MIN_FORCE_N:
                continue
            if b in self.tables:
                support.add(key)
                continue
            arm, part = self.links.get(b, (None, b.name))
            k = (key, arm, part)
            if k not in self.interactions:
                self.interactions[k] = {
                    "item": key,
                    "arm": arm,
                    "body": part,
                    "first_tick": tick,
                    "first_control_step": (tick - 1) // self.ratio + 1,
                    "position_m": max(
                        c.points, key=lambda p: abs(float(p.impulse @ p.normal))
                    ).position.tolist(),
                    "normal_impulse_ns": 0.0,
                    "peak_contact_n": 0.0,
                }
                if getattr(self, "on_event", None):
                    self.on_event("contact", tick, key, part, arm)
            record = self.interactions[k]
            record["normal_impulse_ns"] += impulse
            record["peak_contact_n"] = max(record["peak_contact_n"], impulse / self.dt)
            record["last_tick"] = tick
        for entity, key in self.keys.items():
            p = entity.pose
            angle = tilt_deg(p.q)
            st = self.stats[key]
            st["table_support_ticks"] += int(key in support)
            st["max_tilt_deg"] = max(st["max_tilt_deg"], angle)
            st["max_xy_mm"] = max(st["max_xy_mm"], 1000.0 * math.dist(p.p[:2], st["initial_m"][:2]))
            if angle >= TIP_DEG and st["first_tip"] is None:
                st["first_tip"] = tick
                if getattr(self, "on_event", None):
                    self.on_event("tip", tick, key, None, None)
            if p.p[2] < TABLE_TOP - 0.04 and st["first_drop"] is None:
                st["first_drop"] = tick
            if tick % self.ratio == 0:
                self.history.append(
                    [tick // self.ratio, key, *map(float, p.p), *map(float, p.q), angle]
                )

    def summary(self):
        for entity, key in self.keys.items():
            p = entity.pose
            self.stats[key].update(
                final_m=p.p.tolist(), final_wxyz=p.q.tolist(), final_tilt_deg=tilt_deg(p.q)
            )
        return {
            "profile": self.profile,
            "ticks": self.ticks,
            "physics_hz": round(1 / self.dt),
            "tipping_threshold_deg": TIP_DEG,
            "force_threshold_n": MIN_FORCE_N,
            "bodies": self.stats,
            "contacts": list(self.interactions.values()),
            "robot_contact": any(item["arm"] is not None for item in self.interactions.values()),
            "tipped": any(st["first_tip"] is not None for st in self.stats.values()),
        }
