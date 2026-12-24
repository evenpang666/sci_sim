"""One rack, one shared treatment and a series of separate coating cycles.

All the stock items are independent dynamic actors. Changing focus changes
references to them, never the poses, drives, contacts or simulation clock.
"""

from __future__ import annotations

from copy import deepcopy
from pathlib import Path
import json
from dataclasses import dataclass, replace

import numpy as np

from .film import Handoff, make_line
from .film_visual import FilmVisual
from .planning import DualArmExpert, EpisodeComplete, PlanningFailure
from .rack_evidence import verified_uv
from .rack_route import in_groove
from .substrate_tray import SLOTS, in_pocket
from .wash_labware import CHANNELS, DI_LEVEL, groove_fit, usable_grooves


@dataclass(frozen=True)
class Sample:
    stock: str
    groove: int
    output: str

    @property
    def y(self):
        return CHANNELS[self.groove - 1]


def recipe(stock=("C1", "C2", "C3"), grooves=None, outputs=None):
    """Return the queue in processing order, counting grooves from the front."""
    n = len(stock)
    if not 2 <= n <= 5:
        raise ValueError("Select two through five stock slots")
    if grooves is None:
        grooves = tuple(range(2, n + 2))
    if outputs is None:
        outputs = ("C2", "B2", "D2", "A2", "E2")[:n]
    for seq, allowed in ((stock, SLOTS), (outputs, SLOTS), (grooves, range(1, len(CHANNELS) + 1))):
        if len(seq) != n or len(set(seq)) != n or not set(seq) <= set(allowed):
            raise ValueError(f"Need {n} distinct slots within {allowed}")
    if list(grooves) != sorted(grooves):
        raise ValueError("Extract from the exposed front edge towards the post")
    for groove in grooves:
        fit = groove_fit(groove)
        if not fit["fits"]:
            raise ValueError(
                f"Groove {groove} has only {fit['straight_opening_m'] * 1000:.2f} mm "
                f"of straight collision opening for a 25 mm glass; "
                f"nominally compatible grooves are {usable_grooves()}. "
                "Gripper and path clearance still require planning checks."
            )
    return tuple(Sample(*row) for row in zip(stock, grooves, outputs, strict=True))


def gap_diagnostic(samples):
    """Swap only the destinations of the last two placements.

    With five consecutive grooves this fills 6, 5, 4 and 2, then attempts
    to lower the final glass between occupied 2 and 4. Stocks, gripper,
    control parameters and earlier placements are otherwise unchanged.
    """
    if len(samples) < 3 or samples[2].groove - samples[0].groove != 2:
        raise ValueError("Gap probe needs three consecutive front grooves")
    a, b, *rest = samples
    return (replace(a, groove=b.groove), replace(b, groove=a.groove), *rest)


def entity(actor):
    return actor._bodies[0].entity


class Batch:
    def __init__(self, base, samples):
        self.base = base
        self.wash, self.coat = wash, coat = base.stations
        if wash.batch or not wash.rack_uv or base.active_index or base.elapsed_steps.item():
            raise ValueError("Need a fresh connected rack/UV episode")
        self.samples = tuple(samples)
        self.stock = dict(wash.stock)
        self.original = wash.objects["substrate"]
        self.tray = coat.fixtures["target_rack"]
        self.rack = wash.objects["slide_rack"]
        self.beaker = wash.objects["di_beaker"]
        self.original_slot = wash.stock_slot
        self.inventory = {**wash.stock, wash.stock_slot: self.original}
        self.glasses = [self.inventory[x.stock] for x in samples]
        self.labels = {entity(g): k for k, g in self.inventory.items()}
        self.dt = base.scene.px.timestep
        self.visuals = [
            coat.coating_visual if g is self.original else FilmVisual(g) for g in self.glasses
        ]
        self.original_visual = coat.coating_visual
        wash.batch = coat.batch = self
        self.racked = set()
        self.finished = []
        self.stage = "initial"
        self.index = 0
        self.used = 0
        self.last_dose = 0
        self.tick = 0
        self.incidents = []
        self.monitor = None
        self._indices = {entity(g): i for i, g in enumerate(self.glasses)}
        self._support = np.zeros((2, len(self.glasses)), dtype=float)
        self._rack_entity, self._tray_entity = entity(self.rack), entity(self.tray)
        self.peak_neighbor_n = 0.0
        self.peak_pair_n = 0.0
        self.soft_seat = False
        self.insertion_tilt = 6.0
        self.smooth = True
        self.carry_scale = 1.0
        self._previous_drives = {}
        self._ramps = []
        self._seats = {}
        self.select("insert", len(samples) - 1)

    def restore_inventory(self):
        for layer in self.visuals:
            layer.reset()
        self.wash.stock = self.stock
        self.wash.stock_slot = self.original_slot
        self.wash.objects["substrate"] = self.coat.objects["substrate"] = self.original
        self.coat.output_slot = "C2"
        self.coat.coating_visual = self.original_visual
        self.wash.batch = self.coat.batch = None

    @property
    def work_y(self):
        return self.samples[self.index].y

    @property
    def is_last(self):
        return self.stage == "coat" and self.index == len(self.samples) - 1

    def select(self, stage, i):
        self.index, self.stage = i, stage
        self.wash.stock_slot = self.samples[i].stock
        glass = self.glasses[i]
        self.wash.objects["substrate"] = self.coat.objects["substrate"] = glass
        self.coat.output_slot = self.samples[i].output
        self.coat.coating_visual = self.visuals[i]
        if stage == "insert":
            self.wash.stock = {k: g for k, g in self.wash.stock.items() if g is not glass}
        self._seats = {
            entity(g): self.rack if j in self.racked else self.tray
            for j, g in enumerate(self.glasses)
            if j != i and (j in self.racked or j in self.finished)
        }

    def aligned(self, j):
        return in_groove(self.rack, self.glasses[j], self.samples[j].y)

    def supported(self, j):
        return self.aligned(j) and self._support[0, j] > 0.002

    def all_supported(self):
        return all(self.supported(i) for i in range(len(self.glasses)))

    def min_immersion_mm(self):
        frame = self.beaker.pose.sp.inv()
        levels = []
        for g in self.glasses:
            m = (frame * g.pose.sp).to_transformation_matrix()
            top = m[2, 3] + 0.0125 * (abs(m[2, 0]) + abs(m[2, 1])) + max(0, m[2, 2] * 0.002)
            levels.append(float(1000 * (DI_LEVEL - top)))
        return min(levels)

    def prepare_drives(self):
        # A step in shoulder target at 20 Hz shakes the glass along the
        # groove. During shared treatment use a linear target ramp across
        # the twelve servo ticks. Only arm PD position targets are commanded.
        self._ramps.clear()
        if self.stage != "treat" or not self.smooth:
            return
        for arm in self.base.active_agents:
            pd = arm.controller.controllers["arm"]
            q = pd._target_qpos
            prev = self._previous_drives.get(pd, pd._start_qpos)
            if (q != prev).any():
                self._ramps.append((pd, prev, q))
            self._previous_drives[pd] = q.clone()
        self._substep = 0

    def drive_substep(self):
        if self._ramps:
            self._substep += 1
            n = self.base._sim_steps_per_control
            for pd, start, goal in self._ramps:
                u = goal if self._substep == n else start.lerp(goal, self._substep / n)
                pd.set_drive_targets(u)

    def physics(self, contacts, edges):
        self.tick += 1
        # Inspect all raw PhysX pairs, including non-target actors. Forward
        # every robot contact and non-seat stock contact to EdgeContacts.
        # Compute the same net pair forces as ManiSkill in one pass, avoiding
        # a separate traversal of all contacts for every glass on every tick.
        chosen = []
        vector = np.zeros((2, len(self.glasses), 3))
        for c in contacts:
            x, y = c.bodies
            a, b = x.entity, y.entity
            if a in edges.robot or b in edges.robot:
                chosen.append(c)
            elif (a in edges.neighbours or b in edges.neighbours) and edges.seat not in (a, b):
                chosen.append(c)
            if a not in self.labels:
                if b not in self.labels:
                    continue
                a, b = b, a
            if a in self._indices and b in (self._rack_entity, self._tray_entity):
                seat = int(b == self._tray_entity)
                for p in c.points:
                    vector[seat, self._indices[a]] += p.impulse if a == x.entity else -p.impulse
            if b in self.labels:
                kind = "glass_glass"
            elif b in edges.robot and (a != edges.body.entity or self.stage == "treat"):
                kind = "robot_other_glass"
            elif a in self._seats and b != entity(self._seats[a]):
                kind = "parked_glass_disturbed"
            else:
                continue
            impulse = sum(float(np.linalg.norm(p.impulse)) for p in c.points)
            if kind == "glass_glass":
                self.peak_pair_n = max(self.peak_pair_n, impulse / self.dt)
            if kind == "robot_other_glass":
                self.peak_neighbor_n = max(self.peak_neighbor_n, impulse / self.dt)
            if impulse > 0.001 * self.dt:
                self.incidents.append(
                    dict(
                        step=(self.tick - 1) // self.base._sim_steps_per_control + 1,
                        tick=self.tick,
                        stage=self.stage,
                        index=self.index,
                        kind=kind,
                        glass=self.labels[a],
                        partner=self.labels.get(b, b.name),
                        load_n=impulse / self.dt,
                    )
                )

        self._support = np.linalg.norm(vector, axis=-1) / self.dt
        if self.monitor:
            self.monitor.sample(self, edges)
        return chosen

    def control(self, f, state, edges):
        reason = ""
        if self.incidents:
            reason = self.incidents[0]["kind"]
        elif edges.interarm:
            reason = "batch_interarm_contact"
        elif self.stage == "coat" and state.success:
            # A nonfinal task is latched during withdrawal. Keep monitoring
            # its physical postconditions until the next glass is selected.
            if (
                edges.external
                or f.robot_collision
                or f.top_face_contact
                or f.dropped
                or not (
                    f.face_up
                    and f.stable
                    and f.released
                    and f.substrate_target
                    and f.pipette_returned
                    and f.rotor_stopped
                )
            ):
                reason = "coating_station_not_clear"
        elif self.stage in ("insert", "pick"):
            for link, item in edges.external:
                if item != edges.body.entity or link not in edges.pads or edges.pads[link][0] != 1:
                    reason = f"unexpected_contact_{link.name}_with_{item.name}"
        for j in self.racked:
            if j == self.index and self.stage == "pick":
                continue
            if not self.aligned(j):
                reason = f"slide_left_groove_{self.samples[j].groove}"
            elif self.stage != "treat" and not self.supported(j):
                reason = f"slide_lost_support_{self.samples[j].groove}"
        for j in self.finished:
            from .substrate_tray import fits_pocket

            relative = self.tray.pose.sp.inv() * self.glasses[j].pose.sp
            if not fits_pocket(relative, self.samples[j].output) or self._support[1, j] <= 0.005:
                reason = f"finished_glass_displaced_{j}"
        if self.stage == "coat":
            if self.used + state.source_doses + state.pipette_doses + state.dose_count != len(
                self.samples
            ):
                reason = "batch_liquid_not_conserved"
        if reason:
            state.failed, state.success, state.failure_reason = True, False, reason

    def finish_loading(self):
        f = self.base.last_facts
        if not (f.released and f.stable and self.supported(self.index)):
            raise PlanningFailure("incomplete_insertion")
        self.racked.add(self.index)

    def prepare_to_extract(self, i, snapshot, *, probe=False):
        if not (
            snapshot.has_cleaned
            and snapshot.input_dry
            and snapshot.has_dryer_unloaded
            and i in self.racked
            and (probe or len(self.finished) == i)
            and self.supported(i)
        ):
            raise PlanningFailure("unverified_batch_pretreatment")
        self.select("pick", i)
        b = self.base
        b.active_index, b.station, b.task_name = 0, self.wash, self.wash.task
        # Branch the measured rack history at the end of the single drying
        # cycle. Each glass must meet the extraction and hand-off tests anew.
        b.task_state = deepcopy(snapshot)
        b._edge_contacts = None
        b.last_facts = b.measure_facts()
        if not (
            b.last_facts.oven_door_closed
            and b.last_facts.beaker_on_table
            and b.last_facts.rack_on_table
            and b.last_facts.slide_in_rack
        ):
            raise PlanningFailure("rack_not_ready_for_extraction")
        return b.get_obs()

    def handoff(self):
        b, i = self.base, self.index
        g = self.glasses[i]
        source = self.wash.fixtures["target_rack"]
        Handoff.from_wash(
            self.samples[i].stock, b.task_state, b.last_facts, source.pose.sp.inv() * g.pose.sp
        )
        self.racked.remove(i)
        self.select("coat", i)
        b._edge_contacts = None
        obs = b.begin_coating()
        b.task_state.source_doses = len(self.samples) - self.used
        return obs

    def confirm_film(self):
        b, i = self.base, self.index
        state, f = b.task_state, b.last_facts
        if not (
            state.success
            and not state.failed
            and verified_uv(state, f)
            and state.dose_count == 1
            and state.pipette_doses == 0
            and state.has_pipette_returned
            and state.has_spun
            and state.has_spin_reopened
            and state.film_phase == self.visuals[i].phase == "annealed"
            and state.cool_dwell >= state.cool_required
            and f.released
            and f.stable
            and f.face_up
            and f.grippers_clear
            and f.rotor_stopped
            and in_pocket(b, self.glasses[i], self.tray, self.samples[i].output)
        ):
            raise PlanningFailure("incomplete_coating")
        self.used += state.dose_count
        self.finished.append(i)


def _reissue(expert, recorder, tape):
    """Replay PD targets for one physical operation group, never poses or outcomes."""
    base = expert.base
    k = recorder.count
    batch = base.station.batch
    expert.stop_on_success = batch.stage != "coat" or batch.is_last
    first = 2 * base.active_index
    while k < len(tape["stage"]):
        if tape["stage"][k] != batch.stage or tape["sample"][k] != batch.index:
            break
        expert.operation = str(tape["operation"][k])
        arm = int(tape["carrying"][k])
        expert.carrying_glass = None if arm == -1 else arm
        for j, (key, u) in enumerate(zip(expert.keys, tape["action"][k], strict=True)):
            if j in (first, first + 1):
                expert.targets[j - first], expert.grippers[j - first] = u[:6], u[6]
            else:
                expert.stationary[key] = u
        expert.step()
        k += 1


def execute(env, obs, batch, rec, seed, *, tape=None, middle_probe=False, gap_probe=False):
    from . import rack_expert as rack
    from .oven_expert import checked_transit

    b = env.unwrapped
    home = [v[:6] for v in b.hold_action().values()]

    def controller(observation):
        rec.expert = DualArmExpert(env, observation, recorder=rec, seed=seed)
        return rec.expert

    def stage(action, terminal=False):
        rec.boundary()
        current = rec.count
        try:
            if tape is None:
                action()
            else:
                _reissue(rec.expert, rec, tape)
        except EpisodeComplete:
            if not terminal:
                raise PlanningFailure("unexpected_stage_completion")
        if rec.count <= current or terminal != b.task_state.success:
            raise PlanningFailure(f"incomplete_batch_section_{batch.stage}")
        if tape is not None and not np.array_equal(
            rec.commands[current:], tape["action"][current : rec.count]
        ):
            raise RuntimeError("Replay differs from commanded trajectory")

    e = controller(obs)
    for i in reversed(range(len(batch.samples))):
        batch.select("insert", i)

        def place_glass():
            if not rec.count:
                e.operation = "ready"
                e.hold(0.3)
            rack.load_carrier(
                e, tilt=batch.insertion_tilt, setback=0.00072 if batch.soft_seat else 0.00030
            )

        stage(place_glass)
        batch.finish_loading()

    if gap_probe:
        raise PlanningFailure("diagnostic_only_stop_after_gap_placement")
    if not b.task_state.has_rack_loaded or not batch.all_supported():
        raise PlanningFailure("empty_groove_before_treatment")
    batch.select("treat", 0)
    stage(lambda: rack.process_rack(e))
    rec.report["shared_state"] = b.task_state.to_dict()
    snapshot = deepcopy(b.task_state)
    ready = e.targets[1].copy()
    for i in range(len(batch.samples)):
        if middle_probe:
            i = len(batch.samples) // 2
        e = controller(batch.prepare_to_extract(i, snapshot, probe=middle_probe))

        def get_glass():
            if batch.finished:
                e.operation = "return_to_rack"
                checked_transit(e, [ready], arm=1)
            rack.extract(e)

        stage(get_glass, terminal=True)
        if middle_probe:
            raise PlanningFailure("diagnostic_only_stop_after_middle_pick")
        e = controller(batch.handoff())

        def coat():
            e.stop_on_success = batch.is_last
            e.run()
            if not batch.is_last:
                if not b.task_state.success:
                    raise PlanningFailure("coating_cycle_did_not_end")
                # The pipette arm blocks the neighbouring elbow's return.
                # Stow both arms on the active bench before changing benches.
                e.operation = "park_coating"
                checked_transit(e, [home[2]], arm=0)
                checked_transit(e, [home[3]], arm=1)

        stage(coat, terminal=True)
        batch.confirm_film()
        rec.report.setdefault("individual", []).append(b.task_state.to_dict())
        print("completed", batch.samples[i], "at", rec.count, flush=True)
    if not (
        len(batch.finished) == batch.used == len(batch.samples)
        and not batch.racked
        and not batch.incidents
        and not rec.interarm
        and rec.outcomes[-1][3]
        and not any(any(row[1:]) for row in rec.outcomes[:-1])
    ):
        raise PlanningFailure("invalid_batch_termination")
    if tape is not None and rec.count != len(tape["action"]):
        raise PlanningFailure("replay_not_consumed")


def read_commands(path, samples, seed, smooth, carry_scale, soft_seat, insertion_tilt=6):
    """Require a matching run identity before ever commanding a joint."""
    from dataclasses import asdict

    path = Path(path)
    metadata = path.with_name("report.json")
    if not path.is_file() or not metadata.is_file():
        raise ValueError("The NPZ file and its sibling report.json are both required")
    report = json.loads(metadata.read_text())
    ctl = report.get("control", {})
    expected = [asdict(x) for x in samples]
    if (
        report.get("route") != "batch_rack_uv"
        or not report.get("success")
        or report.get("seed") != seed
        or len(report.get("samples", ())) != len(expected)
        or any(
            not row.items() <= item.items()
            for row, item in zip(expected, report["samples"], strict=True)
        )
        or ctl.get("rack_drive") != ("linear_PD_targets" if smooth else "hold_PD_targets")
        or ctl.get("carry_scale") != carry_scale
        or ctl.get("insertion_tilt_deg", 6) != insertion_tilt
        or ctl.get("soft_seat", False) != soft_seat
        or ctl.get("middle_probe")
        or ctl.get("gap_probe")
    ):
        raise ValueError("Replay seed, sample order or motion profile does not match the request")
    with np.load(path, allow_pickle=False) as raw:
        tape = dict(raw)
    n = report.get("steps")
    if (
        not isinstance(n, int)
        or n < 1
        or set(tape) != {"action", "stage", "sample", "operation", "carrying"}
        or any(v.shape != (n,) for k, v in tape.items() if k != "action")
        or tape["action"].shape != (n, 4, 7)
        or tape["action"].dtype.kind != "f"
        or not np.isfinite(tape["action"]).all()
        or not set(tape["carrying"]) <= {-1, 0, 1}
    ):
        raise ValueError("Expected a complete four-arm batch command tape")
    offset = 0
    for seg in report.get("segments", []):
        end = seg["last"]
        if (
            offset != seg["first"] - 1
            or not offset < end <= n
            or any(
                not (tape[k][offset:end] == seg[k]).all() for k in ("stage", "sample", "operation")
            )
        ):
            raise ValueError("Replay does not match the recorded stage boundaries")
        offset = end
    if offset != n:
        raise ValueError("Incomplete stage sequence")
    return tape


def run_batch(
    samples,
    seed,
    output,
    *,
    replay=None,
    middle_probe=False,
    gap_probe=False,
    smooth=True,
    carry_scale=0.6,
    insertion_tilt=6,
    soft_seat=False,
):
    """Run on the same four arms with a single reset and fresh output directory."""
    import traceback
    from .batch_record import Recorder

    samples = tuple(samples)
    samples = recipe(
        *(tuple(getattr(v, k) for v in samples) for k in ("stock", "groove", "output"))
    )
    output = Path(output)
    if not 0.0 <= insertion_tilt <= 15.0:
        raise ValueError("Insertion wrist pitch must be between 0 and 15 degrees")
    if not 0.15 <= carry_scale <= 1.0:
        raise ValueError("Use a carrying factor in [0.15, 1.0]")
    if middle_probe and (len(samples) < 3 or replay):
        raise ValueError("The middle-pick diagnostic requires at least three glasses and planning")
    if gap_probe:
        if middle_probe or replay is not None:
            raise ValueError("Use the gap probe alone and without replay")
        samples = gap_diagnostic(samples)
    tape = None
    if replay is not None:
        tape = read_commands(replay, samples, seed, smooth, carry_scale, soft_seat, insertion_tilt)
    output.mkdir(parents=True, exist_ok=False)
    env = make_line(batch_size=len(samples))
    rec = None
    success, error = False, None
    try:
        obs, _ = env.reset(seed=seed, options={"stock_slot": samples[-1].stock})
        batch = Batch(env.unwrapped, samples)
        batch.smooth = smooth
        batch.carry_scale = carry_scale
        batch.insertion_tilt = insertion_tilt
        batch.soft_seat = soft_seat
        config = dict(
            driver="replay" if tape else "MPlib",
            middle_probe=middle_probe,
            rack_drive="linear_PD_targets" if smooth else "hold_PD_targets",
            insertion_tilt_deg=insertion_tilt,
            insertion_setback_mm=0.72 if soft_seat else 0.30,
            soft_seat=soft_seat,
            carry_scale=carry_scale,
        )
        if gap_probe:
            config["gap_probe"] = True
        rec = Recorder(batch, seed, output, config)
        execute(
            env, obs, batch, rec, seed, tape=tape, middle_probe=middle_probe, gap_probe=gap_probe
        )
        success = True
    except Exception:
        error = traceback.format_exc()
        print(error, flush=True)
    finally:
        env.close()
        if rec:
            rec.save(success, error)
    return success
