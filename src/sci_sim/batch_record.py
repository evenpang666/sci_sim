"""Numeric, dense record of a continuous batch. No scene state is replayed here."""

from __future__ import annotations

from dataclasses import asdict
from pathlib import Path
import csv
import json
import time

import numpy as np

from .edge_tool import PAD_SECTIONS
from .rack_evidence import WASH_FLAGS, UV_FLAGS, UV_STATES
from .substrate_tray import SLOTS

SIGNALS = (
    WASH_FLAGS
    + UV_FLAGS
    + (
        "substrate_at_input",
        "rack_aligned",
        "batch_loaded",
        "cover_open",
        "basket_in_bath",
        "grippers_clear",
        "edge_grasp",
        "released",
        "stable",
        "face_up",
        "top_face_contact",
        "stock_contact",
        "stock_disturbed",
        "robot_collision",
        "dropped",
        "oven_power_on",
        "oven_rack_in",
        "pipette_at_source",
        "pipette_held",
        "pipette_returned",
        "plunger_contact",
        "tip_over_sample",
        "substrate_on_chuck",
        "chuck_motion_valid",
        "substrate_following",
        "rotor_stopped",
        "lid_open",
        "lid_closed",
        "start_contact",
        "on_anneal_plate",
        "power_on",
    )
)
EVENTS = UV_STATES + (
    "has_rack_loaded",
    "has_beaker_loaded",
    "bath_loaded",
    "has_cleaned",
    "has_beaker_returned",
    "has_dryer_loaded",
    "input_dry",
    "has_dryer_unloaded",
    "extracted",
    "incoming_dry",
    "running",
    "has_substrate_loaded",
    "has_aspirated",
    "has_dispensed",
    "has_pipette_returned",
    "has_spun",
    "has_spin_reopened",
    "success",
    "failed",
)
MEASURE = (
    "edge_arm",
    "edge_force_n",
    "stock_max_xy_m",
    "cup_tilt_deg",
    "oven_temperature_c",
    "oven_door_angle",
    "oven_dwell",
    "uv_angle",
    "uv_switch_angle",
    "uv_time_m",
    "uv_start_m",
    "chuck_angle",
    "chuck_speed",
    "chuck_alignment",
    "substrate_follow_error",
    "plunger_m",
)
CLOCKS = (
    "uv_minutes",
    "uv_elapsed",
    "uv_dark_s",
    "source_doses",
    "pipette_doses",
    "dose_count",
    "run_dwell",
    "dry_dwell",
    "anneal_dwell",
    "cool_dwell",
)
PHASES = ("bare", "dosed", "wet", "dry", "annealed")


def dump(path: Path, data):
    path.write_text(json.dumps(data, ensure_ascii=False, allow_nan=False, indent=2) + "\n")


def flatten(data):
    return np.concatenate([v[0].numpy() for row in data.values() for v in row.values()])


def fields(data):
    types = {}
    offset = 0
    for category, row in data.items():
        group = types[category] = {}
        for name, v in row.items():
            group[name] = (offset, offset + v.shape[1])
            offset += v.shape[1]
    return types


def pose_row(parts, dest):
    for j, obj in enumerate(parts):
        pose = obj.pose
        dest[j, :3] = pose.p
        dest[j, 3:] = pose.q


OUTPUT_MOVES = ("retrieve_substrate", "park_coating")


class Recorder:
    """The first row of state is the initial state. Row t+1 follows action t."""

    def __init__(self, batch, seed, path, control):
        from .film_batch import entity

        self.base = base = batch.base
        self.batch = batch
        self.folder = path
        self.start_clock = time.monotonic()
        self.ratio = ratio = base._sim_steps_per_control
        self.keys = list(base.agent.agents_dict)
        initial = base.get_state_dict()
        self.states = [flatten(initial)]
        self.steps = []
        self.flags, self.measured, self.outcomes = [], [], []
        self.layers, self.commands, self.edge_pairs = [], [], []
        self.grip, self.support, self.pose_steps, self.poses = [], [], [], []
        self.external = []
        self.interarm = []
        self.shifts = []
        self.chapters = []
        self.short = []
        self.last = None
        self.count = 0
        self.expert = None
        self.seats = np.empty((ratio, 2, len(batch.samples)), dtype=np.float32)
        self.bodies = [entity(batch.inventory[k]) for k in SLOTS]
        arm = base.agent.agents[1]
        self.bodies.extend(
            [
                entity(batch.rack),
                entity(batch.beaker),
                entity(arm.finger1_link),
                entity(arm.finger2_link),
            ]
        )
        self.packet = np.empty((ratio, len(self.bodies), 7), dtype=np.float32)
        # The last pick places each finished sample next to earlier ones.
        # Record the coating bench's edge tool, independently of the wash arm.
        out_arm = base.agent.agents[3]
        self.finish_bodies = [entity(g) for g in batch.glasses]
        self.finish_bodies.extend([entity(out_arm.finger1_link), entity(out_arm.finger2_link)])
        self.finish_packet = np.empty((ratio, len(self.finish_bodies), 7), dtype=np.float32)
        self.finish_steps, self.finish_poses = [], []
        self.report = {
            "version": 1,
            "route": "batch_rack_uv",
            "seed": seed,
            "success": False,
            "physics_hz": round(1 / batch.dt),
            "control_hz": base.control_freq,
            "control": control,
            "privileged_observations": ["actor poses", "contact impulses", "device state"],
            "samples": [
                {**asdict(r), "actor": g.name, "entity": int(entity(g).per_scene_id)}
                for r, g in zip(batch.samples, batch.glasses, strict=True)
            ],
            "inventory": {k: g.name for k, g in batch.inventory.items()},
            "uv_geometry": batch.coat.asset_metadata["auxiliary_instrument"],
            "layout_m": [
                {k: st.world(xyz).tolist() for k, xyz in st.layout.items()} for st in base.stations
            ],
            "actors": {
                "dip": batch.rack.name,
                "cup": batch.beaker.name,
                "basket": batch.wash.basket.name,
                "stock": batch.wash.fixtures["source_rack"].name,
                "transfer": batch.wash.fixtures["target_rack"].name,
                "out": batch.tray.name,
            },
            "controllers": [
                {
                    "name": key,
                    "body": agent.robot.name,
                    "joints": [x.name for x in agent.robot.get_active_joints()],
                    "action": [*agent.arm_joint_names, "gripper_target"],
                }
                for key, agent in base.agent.agents_dict.items()
            ],
            "slices": fields(initial),
            "film_phases": PHASES,
            "flags": [*SIGNALS, *["state." + k for k in EVENTS]],
            "measurements": [*MEASURE, *CLOCKS],
            "geometry": [*SLOTS, "rack", "cup", "pad0", "pad1"],
            "finish_geometry": [*[s.stock for s in batch.samples], "pad0", "pad1"],
            "finger_boxes_mm": PAD_SECTIONS,
            "stock_slot": batch.original_slot,
            "thresholds": {
                "edge_n": 0.02,
                "incidental_n": 0.001,
                "oven_c": batch.wash.drying_oven_state.setpoint_c,
                "oven_s": batch.wash.drying_oven_state.required_s,
                "ultrasound_s": base.task_state.run_required,
                "spin_s": base.lab_config.run_seconds,
                "dry_s": base.task_state.dry_required,
                "anneal_s": base.task_state.anneal_required,
                "cool_s": base.task_state.cool_required,
            },
            "boundaries": self.shifts,
            "segments": self.chapters,
        }
        batch.monitor = self

    def sample(self, batch, edges):
        j = (batch.tick - 1) % self.ratio
        self.seats[j] = batch._support
        if batch.stage != "coat":
            pose_row(self.bodies, self.packet[j])
        elif self.expert.operation in OUTPUT_MOVES:
            pose_row(self.finish_bodies, self.finish_packet[j])

    def boundary(self):
        if not np.array_equal(self.states[-1], flatten(self.base.get_state_dict())):
            raise RuntimeError("Physical discontinuity while changing active sample or bench")
        self.shifts.append(dict(step=self.count, stage=self.batch.stage, sample=self.batch.index))

    def __call__(self, obs, action, reward, terminated, truncated, info):
        b, batch, e = self.base, self.batch, self.expert
        self.count += 1
        t = self.count
        if t != int(b.elapsed_steps.item()) or t * self.ratio != batch.tick:
            raise RuntimeError("Discontinuous batch clock")
        f, z, edge = b.last_facts, b.task_state, b._edge_contacts
        key = batch.stage, batch.index, e.operation
        if key != self.last:
            print(
                "BEGIN", t, *key, "time", round(time.monotonic() - self.start_clock, 1), flush=True
            )
            self.chapters.append(dict(first=t, stage=key[0], sample=key[1], operation=key[2]))
            self.last = key
        self.chapters[-1]["last"] = t
        self.states.append(flatten(b.get_state_dict()))
        self.commands.append(np.stack([action[key] for key in self.keys]))
        self.steps.append(
            (
                batch.stage,
                batch.index,
                e.operation,
                z.phase,
                e.carrying_glass if e.carrying_glass is not None else -1,
            )
        )
        self.outcomes.append(
            (reward.item(), terminated.item(), truncated.item(), info["success"].item())
        )
        self.layers.append([PHASES.index(layer.phase) for layer in batch.visuals])
        self.flags.append([*(getattr(f, k) for k in SIGNALS), *(getattr(z, k) for k in EVENTS)])
        self.measured.append([*(getattr(f, k) for k in MEASURE), *(getattr(z, k) for k in CLOCKS)])
        self.edge_pairs.append(np.asarray([edge.pairs(a) for a in range(2)], dtype=np.float32))
        self.grip.append(
            np.asarray(
                [edge.loads.get(name, [0.0] * self.ratio) for name in ("slide_rack", "di_beaker")],
                dtype=np.float32,
            )
        )
        self.support.append(self.seats.copy())
        if batch.stage != "coat":
            self.pose_steps.append(t)
            self.poses.append(self.packet.copy())
        elif e.operation in OUTPUT_MOVES:
            self.finish_steps.append(t)
            self.finish_poses.append(self.finish_packet.copy())
        for (link, item), force in edge.external.items():
            self.external.append((t, edge.robot_owner[link], link.name, item.name, force))
        for label, force in edge.interarm.items():
            self.interarm.append((t, label, force))
        if t % 1000 == 0:
            print(
                "STEP", t, *key, "time", round(time.monotonic() - self.start_clock, 1), flush=True
            )

    def save(self, success, error=None):
        path, batch = self.folder, self.batch
        self.report.update(
            success=bool(success),
            steps=self.count,
            physics_ticks=batch.tick,
            error=error,
            elapsed_s=time.monotonic() - self.start_clock,
            finished=batch.finished,
            used_doses=batch.used,
            incidents=batch.incidents,
            interarm=self.interarm,
            peak_robot_other_n=batch.peak_neighbor_n,
            peak_glass_glass_n=batch.peak_pair_n,
        )
        dump(path / "report.json", self.report)
        with (path / "contacts.csv").open("w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["step", "arm", "link", "item", "peak_normal_n"])
            w.writerows(self.external)
        if self.steps:
            stage, sample, operation, phase, carrying = zip(*self.steps)
            control = dict(stage=stage, sample=sample, operation=operation, carrying=carrying)
            np.savez_compressed(path / "commands.npz", action=self.commands, **control)
            np.savez_compressed(
                path / "trace.npz",
                **control,
                state=self.states,
                phase=phase,
                flags=np.asarray(self.flags, dtype=bool),
                measured=np.asarray(self.measured, dtype=np.float64),
                outcome=np.asarray(self.outcomes, dtype=np.float32),
                film=np.asarray(self.layers, dtype=np.uint8),
                edges_n=self.edge_pairs,
                loads_n=self.grip,
                supported_n=self.support,
            )
            np.savez_compressed(path / "geometry.npz", steps=self.pose_steps, poses=self.poses)
            if self.finish_steps:
                np.savez_compressed(
                    path / "finish_geometry.npz", steps=self.finish_steps, poses=self.finish_poses
                )
        print("END", self.count, "finished", batch.finished, "success", success, flush=True)
