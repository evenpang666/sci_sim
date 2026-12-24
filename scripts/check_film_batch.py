"""Check a rack batch from numeric trajectories, raw pad readings and physical contacts."""

from __future__ import annotations

import argparse
import csv
import json
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from batch_clearance import GLASS, clearance, minimum, obb


def require(condition, message):
    if not condition:
        raise ValueError(message)


def first(where):
    ii = np.flatnonzero(where)
    require(ii.size, "Required event missing")
    return int(ii[0])


def relative(poses, parents):
    """World poses -> parent-local coordinates, accepting (x,y,z,qw,qx,qy,qz,...)."""
    a = Rotation.from_quat(parents[:, 3:7], scalar_first=True).inv()
    b = Rotation.from_quat(poses[:, 3:7], scalar_first=True)
    return a.apply(poses[:, :3] - parents[:, :3]), (a * b).as_matrix()


def rotation(poses):
    return Rotation.from_quat(poses[:, 3:7], scalar_first=True).as_matrix()


def check_slot(local, rot, label):
    target = np.array([("ABCDE".index(label[0]) - 2) * 0.0303, (int(label[1]) - 2) * 0.0275, 0.011])
    delta = local - target
    extent = np.abs(rot[:, :2, :2]).sum(2) * 0.0125
    require(
        (rot[:, 2, 2] > 0.9999).all()
        and (abs(delta[:, 2]) < 0.00015).all()
        and (abs(delta[:, :2]) + extent <= 0.01320).all(),
        f"Outside pocket {label}",
    )
    return float(np.linalg.norm(delta[-1, :2]) * 1000)


class Run:
    """Zero-based transitions. State row 0 is the initial state, row k follows step k."""

    def __init__(self, path):
        self.path = Path(path)
        self.r = r = json.loads((self.path / "report.json").read_text())
        with np.load(self.path / "trace.npz", allow_pickle=False) as f:
            self.d = d = dict(f)
        self.state = d["state"]
        self.flags = {k: d["flags"][:, j] for j, k in enumerate(r["flags"])}
        self.values = {k: d["measured"][:, j] for j, k in enumerate(r["measurements"])}
        self.segments = r["segments"]
        self.n = len(r["samples"])
        self.t = len(d["operation"])
        self.ratio = r["physics_hz"] // r["control_hz"]
        self.actors = {k: self.state[:, i:j] for k, (i, j) in r["slices"]["actors"].items()}
        self.joints = {k: self.state[:, i:j] for k, (i, j) in r["slices"]["articulations"].items()}
        self.glass = [self.actors[x["actor"]] for x in r["samples"]]

    def actor(self, label):
        return self.actors[self.r["actors"][label]]

    def idx(self, stage, i=0, op=None):
        a = (self.d["stage"] == stage) & (self.d["sample"] == i)
        if op is not None:
            a &= self.d["operation"] == op
        ids = np.flatnonzero(a)
        require(
            len(ids) and ids[-1] - ids[0] + 1 == len(ids),
            f"Non-contiguous or missing {stage}/{i}/{op}",
        )
        return ids

    def all_true(self, rows, keys):
        for k in keys.split():
            require(self.flags[k][rows].all(), f"Missing or interrupted {k}")

    def validate_structure(self):
        d, r = self.d, self.r
        require(
            r["success"] and not r.get("error") and r["route"] == "batch_rack_uv",
            "incomplete batch",
        )
        require(
            not any(r["control"].get(k) for k in ("middle_probe", "gap_probe")),
            "diagnostic episode cannot count as a completed batch",
        )
        require(
            r["finished"] == list(range(self.n)) and r["used_doses"] == self.n,
            "incomplete dose budget",
        )
        require(
            self.t == r["steps"]
            and self.t * self.ratio == r["physics_ticks"]
            and r["physics_hz"] == 240
            and r["control_hz"] == 20,
            "clock mismatch",
        )
        require(
            not r["incidents"]
            and not r["interarm"]
            and r["peak_robot_other_n"] <= 0.001
            and r["peak_glass_glass_n"] <= 0.001,
            "unintended contact",
        )
        for field in ("entity", "actor", "groove", "output", "stock"):
            require(len({k[field] for k in r["samples"]}) == self.n, f"duplicate {field}")
        require(
            len(set(r["inventory"].values())) == len(r["inventory"]) == 15, "not a full stock comb"
        )
        require(
            r["geometry"]
            == [*(x + y for x in "ABCDE" for y in "123"), "rack", "cup", "pad0", "pad1"]
            and r["film_phases"] == ["bare", "dosed", "wet", "dry", "annealed"],
            "incorrect geometry or material decoding",
        )
        require(
            r["finger_boxes_mm"]
            == [
                ["back", [22, 6.35, 27.5], [0, 0, -5]],
                ["neck", [9, 6.35, 5], [0, 0, 11.25]],
                ["blade", [5, 1, 5], [0, -2.675, 16.25]],
            ],
            "unexpected contact tool geometry",
        )
        require(all(r["inventory"][v["stock"]] == v["actor"] for v in r["samples"]), "wrong glass")
        require(
            2 <= self.n <= 5
            and all(type(v["groove"]) is int and 1 <= v["groove"] <= 13 for v in r["samples"])
            and [v["groove"] for v in r["samples"]] == sorted(v["groove"] for v in r["samples"]),
            "extraction order",
        )
        require(self.state.shape[0] == self.t + 1, "dropped world state")
        require(
            d["film"].shape == (self.t, self.n) and d["state"].ndim == 2, "invalid sample columns"
        )
        for name, a in self.d.items():
            if name != "state":
                require(len(a) == self.t, f"short {name}")
            if a.dtype.kind in "fi":
                require(np.isfinite(a).all(), f"nonfinite {name}")
        require(
            d["edges_n"].shape == (self.t, 2, self.ratio, 2)
            and d["loads_n"].shape == (self.t, 2, self.ratio)
            and d["supported_n"].shape == (self.t, self.ratio, 2, self.n),
            "substep data missing",
        )
        require(
            (d["outcome"][:-1] == 0).all() and np.array_equal(d["outcome"][-1], [1, 1, 0, 1]),
            "early or missing episode end",
        )
        for k in (
            "state.failed",
            "top_face_contact",
            "stock_contact",
            "stock_disturbed",
            "dropped",
            "robot_collision",
        ):
            require(not self.flags[k].any(), f"detected {k}")
        sequence = [("insert", i) for i in reversed(range(self.n))] + [("treat", 0)]
        sequence.extend((k, i) for i in range(self.n) for k in ("pick", "coat"))
        prev = 0
        require(len(r["boundaries"]) == len(sequence), "missing hand-off")
        for (stage, i), boundary in zip(sequence, r["boundaries"], strict=True):
            ix = self.idx(stage, i)
            require(
                boundary == dict(step=prev, stage=stage, sample=i) and ix[0] == prev,
                "broken stage boundary",
            )
            prev = int(ix[-1]) + 1
        require(prev == self.t, "incomplete time coverage")
        prev = 0
        for seg in self.segments:
            a, b = seg["first"] - 1, seg["last"]
            require(
                a == prev
                and a < b <= self.t
                and all((d[k][a:b] == seg[k]).all() for k in ("stage", "sample", "operation")),
                "broken segment index",
            )
            prev = b
        require(prev == self.t, "unlabelled control steps")
        with np.load(self.path / "commands.npz", allow_pickle=False) as tape:
            require(
                tape["action"].shape == (self.t, 4, 7) and np.isfinite(tape["action"]).all(),
                "invalid PD commands",
            )
            for k in ("stage", "sample", "operation", "carrying"):
                require(np.array_equal(tape[k], d[k]), f"{k} not synchronized")
        with np.load(self.path / "geometry.npz", allow_pickle=False) as raw:
            s, p = raw["steps"], raw["poses"]
        require(np.array_equal(s, np.flatnonzero(d["stage"] != "coat") + 1), "geometry timebase")
        require(
            p.shape == (len(s), self.ratio, 19, 7) and np.isfinite(p).all(), "geometry corrupted"
        )
        for i, k in enumerate(r["geometry"][:-2]):
            name = (
                r["inventory"][k]
                if k in r["inventory"]
                else r["actors"]["dip" if k == "rack" else "cup"]
            )
            require(
                np.allclose(self.actors[name][s, :7], p[:, -1, i], atol=1e-7, rtol=0), "pose alias"
            )
        return self

    def upright_during_transport(self):
        """Check the whole loaded rack at 240 Hz, including any brief bounce."""
        with np.load(self.path / "geometry.npz", allow_pickle=False) as f:
            steps = f["steps"]
            poses = f["poses"][self.d["stage"][steps - 1] == "treat"]
        tx = self.idx("treat")
        require(
            np.array_equal(steps[self.d["stage"][steps - 1] == "treat"], tx + 1),
            "incomplete loaded transport geometry",
        )
        names = self.r["geometry"]
        pp = poses.reshape(-1, len(names), 7)
        rack = pp[:, names.index("rack")]
        rows = []
        for sample in self.r["samples"]:
            p, m = relative(pp[:, names.index(sample["stock"])], rack)
            error = abs(p + 0.001 * m[:, :, 2] - [0.0, (sample["groove"] - 8) * 0.0038, 0.0153])
            require(
                (error < [0.009, 0.00175, 0.001]).all()
                and (m[:, 2, 1] > 0.98).all()
                and (m[:, 1, 2] < -0.98).all()
                and (m[:, 0, 0] > 0.98).all(),
                f"transient departure from groove {sample['groove']}",
            )
            rows.append(
                dict(
                    stock=sample["stock"],
                    max_abs_offset_mm=(error.max(0) * 1000).tolist(),
                    max_tilt_deg=float(np.degrees(np.arccos(m[:, 2, 1].clip(-1, 1).min()))),
                )
            )
        return dict(shared_ticks=len(pp), slides=rows)

    def stock_and_grips(self):
        # Test all unselected blanks and each selected blank up to its own pickup.
        tray = self.actor("stock")
        largest = 0.0
        starts = {v["stock"]: self.idx("insert", i)[0] for i, v in enumerate(self.r["samples"])}
        for k, name in self.r["inventory"].items():
            j = 3 * "ABCDE".index(k[0]) + int(k[1]) - 1
            end = starts.get(k, self.t) + 1
            pos, rot = relative(self.actors[name][:end], tray[:end])
            ideal = np.array([0.0, (j - 7) * 0.0055 + 0.001, 0.0155])
            deviation = np.linalg.norm(pos - ideal, axis=1)
            require(
                deviation.max() < 0.00025 and rot[:, 2, 1].min() > 0.999,
                f"unselected glass {k} displaced",
            )
            largest = max(largest, float(deviation.max()))
        groups = []
        marked = np.zeros(self.t, dtype=bool)
        for i, sample in enumerate(self.r["samples"]):
            for stage, op, arm in (
                ("insert", "load_carrier", 1),
                ("pick", "retrieve_carrier", 1),
                ("coat", "load_uv", 0),
                ("coat", "handover", 0),
                ("coat", "load_substrate", 1),
                ("coat", "transfer_to_plate", 1),
                ("coat", "retrieve_substrate", 1),
            ):
                ix = self.idx(stage, i, op)
                a = ix[self.d["carrying"][ix] == arm]
                require(len(a) > 1 and np.all(np.diff(a) == 1), f"interrupted pickup {i} {op}")
                marked[a] = True
                force = self.d["edges_n"][a, arm]
                self.all_true(a, "edge_grasp")
                xyz = self.glass[i][a + 1, :3]
                require(
                    force.min() > 0.02
                    and (self.values["edge_arm"][a] == arm).all()
                    and np.allclose(
                        self.values["edge_force_n"][a], force.min(axis=(1, 2)), atol=1e-6
                    )
                    and xyz[:, 2].max() - xyz[0, 2] > 0.02,
                    f"failed edge grip {i} {op}",
                )
                if stage == "insert":
                    require(
                        self.flags["substrate_at_input"][
                            ix[: first(self.d["carrying"][ix] == arm) + 1]
                        ].any(),
                        "did not grasp from stock",
                    )
                groups.append(
                    dict(
                        sample=i,
                        stock=sample["stock"],
                        operation=op,
                        arm=arm,
                        first=int(a[0] + 1),
                        last=int(a[-1] + 1),
                        min_n=float(force.min()),
                        pairs=len(force) * self.ratio,
                    )
                )
        require(np.array_equal(marked, self.d["carrying"] >= 0), "unaccounted carry")
        return dict(
            other_stock_max_deviation_mm=largest * 1000,
            grips=groups,
            paired_edge_ticks=sum(item["pairs"] for item in groups),
        )

    def check_bath(self):
        d, f, v = self.d, self.flags, self.values
        rack, cup = self.actor("dip"), self.actor("cup")
        layout = self.r["layout_m"][0]
        hz = self.r["control_hz"]

        def idx(op):
            return self.idx("treat", 0, op)

        treat = self.idx("treat")
        self.all_true(treat, "rack_aligned state.has_rack_loaded")
        order = [
            "load_beaker",
            "load_cleaner",
            "start_cleaning",
            "return_beaker",
            "remove_rack",
            "clear_wash",
            "stage_rack",
            "open_dryer",
            "load_dryer",
            "close_dryer",
            "dry_substrate",
            "reopen_dryer",
            "unload_dryer",
            "park_dryer",
            "return_dry_rack",
            "present_dry_rack",
        ]
        require(
            [s["operation"] for s in self.segments if s["stage"] == "treat"] == order,
            "expected one shared bath then oven",
        )
        wet = np.arange(idx("load_cleaner")[0], idx("remove_rack")[0])
        self.all_true(wet, "rack_in_beaker water_ready")
        rel, _ = relative(rack[wet + 1], cup[wet + 1])
        require(
            np.linalg.norm(rel[:, :2], axis=1).max() < 0.00515
            and abs(rel[:, 2] - 0.0026).max() < 0.001,
            "rack lifted or displaced while in beaker",
        )
        level_mm = 2.6 + 300e3 / (np.pi * (38.5 - 1.65) ** 2)
        start, end = (
            first(f["state.running"] & (d["stage"] == "treat")),
            first(f["state.has_cleaned"]),
        )
        cleaning = np.arange(start, end)
        self.all_true(
            cleaning,
            "batch_loaded slide_in_rack beaker_in_cleaner basket_in_bath state.running state.bath_loaded",
        )
        require(
            f["button_contact"][start]
            and start in idx("start_cleaning")
            and end in idx("start_cleaning")
            and len(cleaning) == hz * 2
            and (f["state.running"][treat]).sum() == len(cleaning)
            and not f["cup_held"][cleaning].any(),
            "interrupted or untriggered ultrasound",
        )
        expected = np.asarray(layout["instrument"]) + [0.0, 0.0, 0.1717]
        require(
            np.linalg.norm(cup[cleaning + 1, :3] - expected, axis=1).max() < 0.009,
            "beaker not in bath",
        )
        back = idx("remove_rack")[0]
        require(
            np.linalg.norm(cup[back:, :3] - layout["cup_rest"], axis=1).max() < 0.008,
            "beaker not back before rack removal",
        )
        self.all_true(
            idx("remove_rack"), "beaker_on_table state.has_cleaned state.has_beaker_returned"
        )
        baking = idx("dry_substrate")
        oven = np.asarray(layout["drying_oven"]) + [-0.055, -0.098, 0.156]
        self.all_true(
            baking,
            "batch_loaded slide_in_rack oven_door_closed oven_rack_in oven_power_on rack_on_shelf oven_sample_loaded",
        )
        hot = baking[abs(v["oven_temperature_c"][baking] - 60.0) <= 1.0]
        require(
            len(hot) >= hz * 5
            and v["oven_dwell"][baking].max() >= 5 - 1.0e-6
            and f["state.input_dry"][baking[-1]]
            and f["oven_process_complete"][baking[-1]]
            and np.linalg.norm(rack[baking + 1, :3] - oven, axis=1).max() < 0.008
            and np.max(abs(v["oven_door_angle"][baking])) < 0.05,
            "rack not heat-treated or door open",
        )
        for op in ("open_dryer", "close_dryer", "reopen_dryer", "park_dryer"):
            ix = idx(op)
            require(
                f["oven_door_contact"][ix].any() and np.ptp(v["oven_door_angle"][ix]) > 1.0,
                f"missing manual door motion in {op}",
            )
        self.all_true(treat[-1:], "state.has_dryer_unloaded rack_on_table oven_door_closed")
        transfers = {}
        for op in (
            "load_beaker",
            "load_cleaner",
            "return_beaker",
            "remove_rack",
            "stage_rack",
            "load_dryer",
            "unload_dryer",
            "return_dry_rack",
            "present_dry_rack",
        ):
            vessel = op in ("load_cleaner", "return_beaker")
            ix = idx(op)
            xyz = (cup if vessel else rack)[ix + 1, :3]
            bound = (
                f["beaker_in_cleaner"]
                if vessel
                else (f["rack_in_beaker"] | f["rack_on_shelf"] | f["oven_sample_loaded"])
            )
            free = ix[(xyz[:, 2] > 0.762) & ~bound[ix]]
            require(
                np.linalg.norm(xyz[-1] - xyz[0]) > 0.05
                and np.ptp(xyz[:, 2]) > 0.01
                and len(free) > 1,
                f"no airborne transfer {op}",
            )
            self.all_true(free, "cup_held" if vessel else "rack_held")
            forces = d["loads_n"][free, int(vessel)]
            require(forces.min() > 0.02, f"loss of paired support during {op}")
            transfers[op] = dict(pairs=forces.size, min_n=float(forces.min()))
        samples = []
        for i, sample in enumerate(self.r["samples"]):
            a = self.idx("insert", i)[-1]
            pick = np.flatnonzero((d["stage"] == "pick") & (d["sample"] == i))
            b = pick[0] if len(pick) else treat[-1] + 1
            if len(pick) and (d["carrying"][pick] == 1).any():
                b = pick[first(d["carrying"][pick] == 1)]
                # Exclude the squeeze when the fingers can temporarily bear the load.
                with (self.path / "contacts.csv").open() as source:
                    hits = [
                        int(c["step"]) - 1
                        for c in csv.DictReader(source)
                        if c["item"].removeprefix("scene-0_") == sample["actor"]
                        and pick[0] <= int(c["step"]) - 1 <= b
                    ]
                require(hits, "no contact with selected glass")
                b = min(hits)
            glass = self.glass[i]
            seated = np.arange(a + 1, b + 1)
            pos, m = relative(glass[seated], rack[seated])
            center = pos + 0.001 * m[:, :, 2]
            gap = abs(center - [0.0, (sample["groove"] - 8) * 0.0038, 0.0153])
            # The blanks are free in their slots. A short unloading or
            # bounce is possible during transport. Check every 50 ms support
            # window, all geometry, and report gaps at the 240 Hz resolution.
            loads = d["supported_n"][seated - 1, :, 0, i]
            support = loads.mean(axis=1)
            gaps = np.flatnonzero(np.diff(np.r_[0, loads.ravel() <= 0.002, 0]))
            longest = int((gaps[1::2] - gaps[::2]).max(initial=0))
            require(
                (gap < [0.009, 0.00175, 0.001]).all()
                and (m[:, 2, 1] > 0.98).all()
                and (m[:, 1, 2] < -0.98).all()
                and (m[:, 0, 0] > 0.98).all()
                and support.min() > 0.002
                and longest < self.ratio,
                f"lost rack support {sample['stock']}",
            )
            p, q = relative(glass[wet + 1], cup[wet + 1])
            top = (
                p[:, 2]
                + 0.0125 * (abs(q[:, 2, 0]) + abs(q[:, 2, 1]))
                + 0.002 * np.maximum(0, q[:, 2, 2])
            )
            depth = level_mm - top.max() * 1000
            require(depth > 0, "uncovered top edge")
            samples.append(
                dict(
                    stock=sample["stock"],
                    first=int(a + 1),
                    last=int(b),
                    grip_free_supported_steps=len(seated),
                    min_depth_mm=float(depth),
                    max_abs_offset_mm=(gap.max(0) * 1000).tolist(),
                    tilt_deg=float(np.rad2deg(np.arccos(m[:, 2, 1].clip(-1, 1).min()))),
                    min_average_step_support_n=float(support.min()),
                    light_load_gaps=len(gaps) // 2,
                    longest_light_load_ticks=longest,
                )
            )
        return dict(
            samples=samples,
            transfers=transfers,
            ultrasound_s=len(cleaning) / hz,
            di_ml=300,
            min_depth_mm=min(s["min_depth_mm"] for s in samples),
            max_cup_tilt_deg=float(np.max(abs(v["cup_tilt_deg"][wet]))),
            oven_setpoint_c=60,
            oven_observed_peak_c=float(np.max(v["oven_temperature_c"][baking])),
            oven_dwell_s=float(v["oven_dwell"][baking].max()),
        )

    def check_piece(self, i):
        """Independently relate each state transition to bodies and switch motion."""
        f, v, d = self.flags, self.values, self.d
        item = self.r["samples"][i]
        glass = self.glass[i]
        stages = self.idx("coat", i)
        pick = self.idx("pick", i)
        t = int(stages[-1])
        lay = self.r["layout_m"][1]

        def event(name):
            return int(stages[first(f["state." + name][stages])])

        def op(name):
            return self.idx("coat", i, name)

        self.all_true(
            pick, "state.has_cleaned state.input_dry state.has_dryer_unloaded rack_on_table"
        )
        self.all_true(pick[-1:], "state.extracted state.success released stable substrate_target")
        self.all_true(stages, "state.incoming_dry")
        # The receiving pocket and the coating bench use exactly the same rigid body.
        pos, m = relative(glass[stages[:1]], self.actor("transfer")[stages[:1]])
        check_slot(pos, m, "C2")
        motion = np.linalg.norm(np.diff(glass[:, :3], axis=0), axis=1)
        require(
            motion.max() < 0.025 and abs(np.linalg.norm(glass[:, 3:7], axis=1) - 1).max() < 1.0e-5,
            "discontinuous substrate pose",
        )
        events = (
            "uv_opened uv_input_grasp uv_loaded uv_sealed uv_armed uv_running uv_complete "
            "uv_standby uv_switched_off uv_reopened uv_exit_grasp uv_unloaded has_substrate_loaded "
            "has_aspirated has_dispensed has_pipette_returned running has_spun has_spin_reopened"
        )
        hits = {k: event(k) for k in events.split()}
        require((np.diff(list(hits.values())) > 0).all(), "coating events out of order")
        uv = self.joints["station1_novascan_psd_uv4"][1:, 13:17]
        metrics = np.column_stack(
            (-v["uv_angle"], -v["uv_time_m"], -v["uv_start_m"], v["uv_switch_angle"])
        )
        require(
            np.allclose(uv[stages], metrics[stages], atol=1.0e-7, rtol=0),
            "UV telemetry disagreement",
        )
        for op_name in ("open_uv", "close_uv", "reopen_uv", "park_uv"):
            a = op(op_name)
            require(
                f["uv_lid_contact"][a].any() and np.ptp(uv[a, 0]) > 1.0, f"missing manual {op_name}"
            )
        start, off, wait = hits["uv_running"], hits["uv_complete"], hits["uv_standby"]
        chamber = np.asarray(lay["ozone"]) + self.r.get("uv_geometry", {}).get(
            "stage_surface_root_m", [0.0, 0.031, 0.204])
        exposed = np.arange(start, wait + 1)
        self.all_true(exposed, "uv_closed uv_interlock uv_seated uv_power released grippers_clear")
        require(
            (off - start, wait - off) == (300, 100)
            and f["uv_time_pressed"][op("uv_time")].any()
            and f["uv_start_pressed"][start]
            and f["uv_master_contact"][op("uv_power_on")].any()
            and f["uv_master_contact"][op("uv_power_off")].any()
            and uv[exposed, 0].min() > -0.012
            and uv[exposed, 3].min() > 0.09
            and uv[hits["uv_switched_off"], 3] < -0.09
            and not f["uv_power"][hits["uv_reopened"]]
            and (v["uv_minutes"][exposed] == 15).all()
            and np.array_equal(
                np.flatnonzero(f["state.uv_running"] & (d["sample"] == i)), np.arange(start, off)
            )
            and np.allclose(v["uv_elapsed"][exposed], (np.minimum(exposed, off) - start) / 20)
            and np.allclose(v["uv_dark_s"][exposed], np.maximum(exposed - off, 0) / 20)
            and np.linalg.norm(glass[exposed + 1, :3] - chamber, axis=1).max() < 0.005,
            "UV sequence or clock failure",
        )

        take, discharge = hits["has_aspirated"], hits["has_dispensed"]
        pip = self.joints["station1_hand_pipette"][1:, 13]
        require(
            np.allclose(pip[stages], v["plunger_m"][stages], rtol=0, atol=1.0e-7),
            "plunger telemetry disagreement",
        )
        for op_name, extra, stroke in (
            ("press_first_stop_in_air", ~f["pipette_at_source"], (pip >= 0.004) & (pip < 0.0075)),
            ("immerse_pressed_tip", f["pipette_at_source"], pip >= 0.004),
            ("dispense_first_stop", f["tip_over_sample"], (pip >= 0.004) & (pip < 0.0075)),
            ("dispense_blowout", f["tip_over_sample"], pip >= 0.0075),
        ):
            a = op(op_name)
            require(
                (extra & stroke & f["plunger_contact"] & f["pipette_held"])[a].any(),
                f"no manual stroke {op_name}",
            )
        self.all_true(np.arange(take, discharge + 1), "pipette_held substrate_on_chuck lid_open")
        require(
            f["pipette_at_source"][take]
            and pip[take] < 0.001
            and pip[discharge] >= 0.0075
            and f["tip_over_sample"][discharge]
            and f["plunger_contact"][discharge],
            "aspiration or dispense without tip access",
        )
        require(
            np.array_equal(v["source_doses"][stages], self.n - i - (stages >= take).astype(int))
            and np.array_equal(v["pipette_doses"][stages], (stages >= take) & (stages < discharge))
            and np.array_equal(v["dose_count"][stages], stages >= discharge),
            "dose budget discrepancy",
        )

        run, spun = hits["running"], hits["has_spun"]
        rotor = self.joints["station1_ossila_spincoater"][1:, 13:]
        require(
            f["start_contact"][run]
            and np.allclose(rotor[stages, 0], v["chuck_angle"][stages])
            and np.allclose(abs(rotor[stages, 2]), v["chuck_speed"][stages]),
            "chuck telemetry disagreement",
        )
        spin = np.arange(run, spun + 1)
        self.all_true(spin, "pipette_returned power_on lid_closed substrate_on_chuck released")
        valid = spin[1:][(abs(rotor[spin[1:], 2]) >= 2.0) & f["substrate_following"][spin[1:]]]
        require(
            len(valid) == 40
            and (v["substrate_follow_error"][valid] < 0.004).all()
            and (v["chuck_alignment"][valid] > 0.998).all()
            and abs(v["run_dwell"][spun] - 2.0) < 1.0e-6
            and np.ptp(rotor[spin, 0]) > 4.0
            and f["rotor_stopped"][hits["has_spin_reopened"]],
            "failed to follow rotating chuck",
        )
        # Independent orientation check: glass-to-chuck yaw stays constant while spinning.
        mat = rotation(glass[spin + 1])
        glass_yaw = np.unwrap(np.arctan2(mat[:, 1, 0], mat[:, 0, 0]))
        yaw = np.unwrap(rotor[spin, 0].astype(float))
        slip = float(np.max(abs((glass_yaw - glass_yaw[0]) - (yaw - yaw[0]))))
        require(slip < 0.13, "substrate angular slip")
        dry, annealed = (first(d["film"][:, i] == j) for j in (3, 4))
        heat = np.arange(
            first((d["sample"] == i) & (d["stage"] == "coat") & (v["dry_dwell"] > 0)), annealed + 1
        )
        cool = np.arange(
            first((d["sample"] == i) & (d["stage"] == "coat") & (v["cool_dwell"] > 0)), t + 1
        )
        self.all_true(heat, "on_anneal_plate grippers_clear released stable face_up")
        self.all_true(cool, "substrate_target grippers_clear released stable face_up")
        self.all_true(stages[stages >= discharge], "face_up")
        self.all_true(stages[-1:], "state.success state.has_pipette_returned rotor_stopped")
        require(
            dry - hits["has_spin_reopened"] > 0
            and dry - heat[0] + 1 >= 40
            and annealed - dry >= 60
            and len(cool) >= 40
            and v["dry_dwell"][dry] >= 2.0
            and v["anneal_dwell"][annealed] >= 3.0
            and v["cool_dwell"][t] >= 2.0,
            "thermal dwell",
        )
        want = np.searchsorted([discharge, spun, dry, annealed], np.arange(self.t), side="right")
        require(np.array_equal(d["film"][:, i], want), "missing, premature or disappearing film")
        after = np.arange(cool[0], self.t)
        xy, m = relative(glass[after + 1], self.actor("out")[after + 1])
        error = check_slot(xy, m, item["output"])
        support = d["supported_n"][after, -1, 1, i]
        require(support.min() > 0.005, "unsupported glass after deposition")
        return dict(
            stock=item["stock"],
            groove=item["groove"],
            output=item["output"],
            actor=item["actor"],
            first=int(pick[0] + 1),
            last=t + 1,
            events={k: q + 1 for k, q in hits.items()},
            uv_timer_min=15,
            exposure_sim_s=(off - start) / 20,
            dark_sim_s=(wait - off) / 20,
            dose_count=1,
            tracked_spin_s=len(valid) / 20,
            rotor_travel_rad=float(abs(yaw[-1] - yaw[0])),
            max_relative_yaw_deg=float(np.rad2deg(slip)),
            dry_first=int(heat[0] + 1),
            dry_at=dry + 1,
            annealed_at=annealed + 1,
            cool_first=int(cool[0] + 1),
            max_step_mm=float(motion.max() * 1e3),
            output_error_mm=error,
            min_output_support_n=float(support.min()),
            result="annealed",
        )

    def check_contacts(self):
        allow = {}

        def admit(owner, item, ops):
            for op in ops.split():
                allow[(item, op)] = owner

        admit(1, "glass", "load_carrier retrieve_carrier")
        admit(1, "dip_carrier", "load_beaker remove_rack present_dry_rack")
        admit(0, "dip_carrier", "stage_rack load_dryer unload_dryer return_dry_rack")
        admit(1, "di_beaker_500", "load_cleaner return_beaker")
        admit(1, "button_start", "start_cleaning")
        admit(0, "door_handle", "open_dryer close_dryer reopen_dryer park_dryer")
        admit(2, "uv_hood", "open_uv close_uv reopen_uv park_uv")
        admit(2, "uv_master", "uv_power_on uv_power_off")
        admit(2, "uv_time", "uv_time")
        admit(2, "uv_start", "uv_start")
        admit(2, "glass", "load_uv handover")
        admit(3, "glass", "load_substrate transfer_to_plate retrieve_substrate")
        admit(3, "lid_handle", "raise_lid lower_lid reopen_lid")
        admit(3, "button_start", "start_spin")
        admit(
            2,
            "pipette",
            "grasp_pipette withdraw_pipette approach_precursor press_first_stop_in_air "
            "immerse_pressed_tip release_plunger_in_liquid position_over_glass "
            "dispense_first_stop dispense_blowout clear_dispense_area return_pipette",
        )
        admit(
            3,
            "pipette_plunger",
            "press_first_stop_in_air immerse_pressed_tip release_plunger_in_liquid "
            "dispense_first_stop dispense_blowout",
        )
        items = set(self.r["inventory"].values())
        seen, unique = set(), set()
        count = 0
        peak = 0.0
        previous = 0
        with (self.path / "contacts.csv").open() as src:
            for row in csv.DictReader(src):
                t = int(row["step"])
                force = float(row["peak_normal_n"])
                require(
                    1 <= t <= self.t and t >= previous and 0.001 < force < np.inf,
                    "contact record error",
                )
                previous = t
                op = str(self.d["operation"][t - 1])
                i = int(self.d["sample"][t - 1])
                part = row["item"].removeprefix("scene-0_")
                if part in items:
                    require(
                        part == self.r["samples"][i]["actor"], f"touched neighbor {part} at {t}"
                    )
                    part = "glass"
                    peak = max(peak, force)
                part = part.removeprefix("station0_").removeprefix("station1_")
                owner, link = int(row["arm"]), row["link"]
                require(
                    allow.get((part, op)) == owner, f"unplanned contact at {t}, {op} {owner} {part}"
                )
                pads = {"left_inner_finger_pad", "right_inner_finger_pad"}
                if part == "uv_master":
                    pads.add("right_inner_finger")
                require(link in pads, f"{op} unexpected contact {link}")
                key = (t, part, owner, link)
                require(key not in unique, "duplicate pair")
                unique.add(key)
                seen.add((i, part, op))
                count += 1
        for (part, op), owner in allow.items():
            # Subsequent cycles start with an already open coater.
            if part == "pipette" and op not in ("grasp_pipette", "return_pipette"):
                continue
            for i in range(1 if op == "raise_lid" or (owner < 2 and part != "glass") else self.n):
                require((i, part, op) in seen, f"missing tool contact {i} {op} {part}")
        return dict(
            control_step_pairs=count,
            intended_glass_peak_normal_n=peak,
            robot_other_peak_n=self.r["peak_robot_other_n"],
            glass_glass_peak_n=self.r["peak_glass_glass_n"],
        )

    def check_collection(self):
        """Verify the coating arm during collection, including its withdrawal."""
        names = self.r["finish_geometry"]
        samples = self.r["samples"]
        expected = [x["stock"] for x in samples] + ["pad0", "pad1"]
        require(names == expected, "wrong coater jaw or slide order")
        with np.load(self.path / "finish_geometry.npz", allow_pickle=False) as f:
            steps, poses = f["steps"], f["poses"]
        mask = (self.d["stage"] == "coat") & np.isin(
            self.d["operation"], ["retrieve_substrate", "park_coating"]
        )
        require(
            np.array_equal(steps, np.flatnonzero(mask) + 1)
            and poses.shape == (len(steps), self.ratio, len(names), 7)
            and np.isfinite(poses).all(),
            "invalid collection geometry",
        )
        for j, g in enumerate(self.glass):
            require(
                np.allclose(g[steps, :7], poses[:, -1, j], atol=1e-7, rtol=0),
                "finished glass pose alias",
            )
        report = []
        for i, item in enumerate(samples):
            ids = self.d["sample"][steps - 1] == i
            selected = steps[ids]
            require(len(selected) and (np.diff(selected) == 1).all(), "incomplete unloading")
            p = poses[ids].reshape(-1, len(names), 7)
            ticks = ((selected[:, None] - 1) * self.ratio + np.arange(1, self.ratio + 1)).reshape(
                -1
            )
            glass = {s["stock"]: obb(p[:, j], GLASS) for j, s in enumerate(samples[: i + 1])}
            target = {item["stock"]: glass.pop(item["stock"])}
            pads = {
                f"pad{j}_{part}": obb(p[:, names.index(f"pad{j}")], (size, loc))
                for j in (0, 1)
                for part, size, loc in self.r["finger_boxes_mm"]
            }
            a = minimum(pads, glass, ticks, self.ratio)
            b = minimum(target, glass, ticks, self.ratio)
            if i:
                require(a and b and min(a["mm"], b["mm"]) > 0, "geometric contact in output tray")
            report.append(
                dict(
                    stock=item["stock"],
                    output=item["output"],
                    first=int(selected[0]),
                    last=int(selected[-1]),
                    peers=list(glass),
                    pad_output=a,
                    glass_output=b,
                )
            )
        return report

    def validate(self, curves=None):
        self.validate_structure()
        result = dict(
            success=True,
            steps=self.t,
            physics_ticks=self.t * self.ratio,
            seed=self.r["seed"],
            pre_treatment=self.check_bath(),
            transport=self.upright_during_transport(),
            handling=self.stock_and_grips(),
            contact=self.check_contacts(),
            cycles=[self.check_piece(i) for i in range(self.n)],
        )
        gaps = clearance(self.path, curves_path=curves)
        for field in ("pad_stock", "glass_stock", "pad_rack", "glass_rack"):
            rows = [(entry, entry[field]) for entry in gaps if entry.get(field) is not None]
            require(rows and all(x["mm"] > 0 for _, x in rows), f"geometric contact {field}")
        for stage in ("insert", "pick"):
            rows = [x for x in gaps if x["stage"] == stage]
            require(
                len(rows) == self.n and sum(x["pad_rack"] is not None for x in rows) == self.n - 1,
                "missing neighbor pairs",
            )
        if "finish_geometry" in self.r:
            result["collection"] = self.check_collection()
        result["clearances"] = gaps
        return result


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("folder", type=Path)
    ap.add_argument("--curves", type=Path, help="Output CSV of lower bounds per control step")
    ap.add_argument("--output", type=Path)
    args = ap.parse_args()
    result = Run(args.folder).validate(args.curves)
    content = json.dumps(result, indent=2, allow_nan=False)
    if args.output:
        args.output.write_text(content + "\n")
    else:
        print(content)


if __name__ == "__main__":
    main()
