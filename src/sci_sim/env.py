"""ManiSkill environments: independent tasks, optionally in a shared multi-table lab."""
import math
import platform

import numpy as np
import sapien
import torch
from mani_skill.envs.sapien_env import BaseEnv
from mani_skill.sensors.camera import CameraConfig
from mani_skill.utils import sapien_utils
from mani_skill.utils.building.ground import build_ground
from mani_skill.utils.registration import register_env
from mani_skill.utils.structs.types import SimConfig

from . import robots as _robots  # noqa: F401 - registration
from .config import (
    LINE_TRAY,
    SPIN_MAX_STEPS,
    STATION_SPACING,
    TABLE_SIZE,
    TABLE_TOP,
    TASK_IDS,
    LabConfig,
    arm_mount_position,
    arm_mount_quaternion,
    asset_root,
    sample_layout,
)
from .scene import CENTRIFUGE_OPEN_ANGLE, RACK_SLOTS, build_station
from .task_state import Facts, TaskState


def array(value):
    if isinstance(value, torch.Tensor):
        return value.detach().cpu().numpy()
    return np.asarray(value)


def xyz(actor):
    return array(actor.pose.p)[0]


def _new_task_state(task, config):
    if task == "rockchip_flash":
        from .rockchip_flash.state import RockchipFlashState

        return RockchipFlashState(scenario=config.rockchip_scenario)
    return TaskState(task, config.mix_seconds, config.run_seconds,
                     flash_required=config.flash_seconds)


class LabEnv(BaseEnv):
    SUPPORTED_ROBOTS = None  # the constructor validates our four registered embodiments
    task_name = "mix_transfer"

    def __init__(self, *args, lab_config=None, film_obstacles="none", **kwargs):
        if lab_config is None or isinstance(lab_config, dict):
            options = dict(lab_config or {})
            if self.task_name in ("slide_cleaning", "spin_coating"):
                options.setdefault("max_steps", SPIN_MAX_STEPS)
            lab_config = LabConfig(**options)
        self.lab_config = lab_config
        if kwargs.get("num_envs", 1) != 1:
            raise ValueError("v0 uses one CPU physics scene per process. Scale with separate workers.")
        if kwargs.get("sim_backend", "cpu") not in ("auto", "cpu", "physx_cpu"):
            raise ValueError("v0 contact-based task predicates require CPU physics")
        path = asset_root() / "robots" / self.lab_config.robot / "robot.urdf"
        if not path.is_file():
            raise FileNotFoundError(f"Missing {path}; first run sci-sim prepare-assets")
        self.station_tasks = list(TASK_IDS) if self.lab_config.layout == "lab" else [self.task_name]
        self.origins = [np.array([i * STATION_SPACING, 0, 0]) for i in range(len(self.station_tasks))]
        self.film_line = self.lab_config.layout == "film_line"
        self.film_obstacles = film_obstacles
        self.disturbances = None
        if film_obstacles != "none":
            from .film_obstacles import PRESETS
            if not self.film_line or film_obstacles not in PRESETS:
                raise ValueError("Unknown preset or not a connected film line")
        if self.film_line:
            if self.task_name != "slide_cleaning":
                raise ValueError("The continuous film line starts at slide_cleaning")
            self.station_tasks = ["slide_cleaning", "spin_coating"]
            self.origins = [np.array([-TABLE_SIZE[0], 0., 0.]), np.zeros(3)]
        self.active_index = self.station_tasks.index(self.task_name)
        from .edge_tool import GLASS_TASKS, ensure_edge_tool
        uid = f"scisim_{self.lab_config.robot}_2f85"
        if any(task in GLASS_TASKS for task in self.station_tasks):
            ensure_edge_tool(self.lab_config.robot)
        uids = tuple(uid + ("_edge" if t in GLASS_TASKS else "")
                     for t in self.station_tasks for _ in range(2))
        self.task_state = _new_task_state(self.task_name, self.lab_config)
        kwargs.setdefault("obs_mode", "rgbd")
        kwargs.setdefault("control_mode", "pd_joint_pos")
        kwargs.setdefault("reward_mode", "sparse")
        # Windows SAPIEN supports Vulkan rendering but not its CUDA tensor export.
        # Host readback still renders on the graphics device and works with CPU PyTorch.
        if platform.system() == "Windows" or not torch.cuda.is_available():
            kwargs.setdefault("render_backend", "cpu")
        kwargs["sim_backend"] = "cpu"
        kwargs["num_envs"] = 1
        # Every station contains glassware or live panels. Use one consistent
        # transparent raster material path for single tables and lab overview.
        for name in ('sensor_configs', 'human_render_camera_configs'):
            configs = dict(kwargs.get(name) or {})
            configs.setdefault('shader_pack', 'default')
            kwargs[name] = configs
        super().__init__(*args, robot_uids=uids, **kwargs)

    @property
    def _default_sim_config(self):
        return SimConfig(sim_freq=self.lab_config.sim_freq, control_freq=self.lab_config.fps)

    def _load_agent(self, options):
        poses = []
        for origin in self.origins:
            for side in (0, 1):
                base = arm_mount_position(side, self.lab_config.robot)
                q = arm_mount_quaternion(side, self.lab_config.robot)
                poses.append(sapien.Pose(origin + base, q))
        super()._load_agent(options, poses)

    def _load_scene(self, options):
        # build_ground's floor_length spans world X. Include every station
        # in the visible floor as well as in its infinite collision plane.
        lab_span = (len(self.station_tasks) - 1) * STATION_SPACING
        floor_length = max(8, math.ceil(lab_span + 4))
        floor_center = (lab_span / 2, 0) if self.lab_config.layout == 'lab' else (2, 0)
        if self.film_line:
            floor_center = (-TABLE_SIZE[0] / 2, 0)
        build_ground(self.scene, floor_width=12, floor_length=floor_length, xy_origin=floor_center,
                     texture_square_len=1)
        self.stations = []
        for i, (task, origin) in enumerate(zip(self.station_tasks, self.origins, strict=True)):
            upstream = self.stations[0] if i == 1 and self.film_line else None
            self.stations.append(
                build_station(
                    self.scene,
                    task,
                    origin,
                    f"station{i}_",
                    self.lab_config.instruments,
                    self.lab_config.plate_alignment_mode,
                    upstream=upstream,
                    rack_uv=self.lab_config.rack_uv,
                )
            )
        self.station = self.stations[self.active_index]
        from .instrument_feedback import build_feedback
        for station in self.stations:
            if station.task == "rockchip_flash":
                from .rockchip_flash.runtime import build_feedback as build_rockchip_feedback

                build_rockchip_feedback(self.scene, station)
            else:
                build_feedback(self.scene, station)
        if self.film_obstacles != "none":
            from .film_obstacles import Disturbances
            self.disturbances = Disturbances(self, self.film_obstacles)

    def _load_lighting(self, options):
        self.scene.set_ambient_light([.45, .45, .45])
        self.scene.add_directional_light([1, 1, -2], [2, 2, 2], shadow=True)

    @property
    def active_agents(self):
        i = self.active_index * 2
        return self.agent.agents[i:i + 2]

    def hold_action(self):
        """Hold all arms at the current joint positions with grippers open."""
        action = {}
        for key, agent in self.agent.agents_dict.items():
            names = [joint.name for joint in agent.robot.get_active_joints()]
            indices = [names.index(name) for name in agent.arm_joint_names]
            action[key] = np.r_[array(agent.robot.get_qpos())[0, indices], 0].astype(np.float32)
        return action

    @property
    def _default_sensor_configs(self):
        configs = []
        cfg = self.lab_config
        for i, origin in enumerate(self.origins):
            prefix = f"station{i}_" if cfg.layout != "single" else ""
            for name, eye in (("frontcam", [0, -.48, 1.85]), ("sidecam", [1.15, -.05, 1.45])):
                pose = sapien_utils.look_at(origin + eye, origin + [0, 0, 0.91])
                configs.append(CameraConfig(prefix + name, pose, cfg.width, cfg.height,
                                            math.radians(65), .02, 4.0))
            for j, side in enumerate(("left", "right")):
                configs.append(CameraConfig(
                    prefix + side + "_wristcam",
                    sapien_utils.look_at([.055, 0, -.075], [0, 0, .08]),
                    cfg.width, cfg.height, math.radians(75), .015, 2.0,
                    mount=self.agent.agents[2 * i + j].tcp))
        return configs

    @property
    def _default_human_render_camera_configs(self):
        n = len(self.origins)
        target = [float(np.mean(self.origins, axis=0)[0]), -.05, .65]
        eye = [target[0] + 1.65, -2.55 - (n - 1) * .9, 2.65 + (n - 1) * .30]
        if n > 5:
            # Keep the added end station and its outer arm inside the overview.
            eye[1] -= (n - 5) * .75
            eye[2] += (n - 5) * .15
        return CameraConfig("overview", sapien_utils.look_at(eye, target), 1600, 1000,
                            math.radians(65), .02, 20)

    def _initialize_episode(self, env_idx, options):
        self._edge_contacts = None
        if self.film_line:
            if self.stations[0].batch:
                self.stations[0].batch.restore_inventory()
            self.active_index = 0
            self.station = self.stations[0]
            self.task_name = self.station.task
        self.task_state = _new_task_state(self.task_name, self.lab_config)
        if self.station.rack_uv and self.task_name == "spin_coating":
            # Separate, explicitly dry input fixture for stand-alone coating.
            self.task_state.incoming_dry = True
        for i, agent in enumerate(self.agent.agents):
            task = self.station_tasks[i // 2]
            if self.lab_config.rack_uv:
                # Fold away from the oven. Leave the seam clear for the wash arm.
                task = (
                    "spin_coating"
                    if task == "slide_cleaning"
                    else "uv_station"
                    if task == "spin_coating"
                    else task
                )
            agent.reset_home(task)
        # ManiSkill seeds this generator in reset(seed=...). Use a local seed in the manifest.
        self.layout_seed = int(self._episode_rng.randint(0, 2**31 - 1))
        rng = np.random.default_rng(self.layout_seed)
        for station in self.stations:
            if station.task == "slide_cleaning":
                from .substrate_tray import DEFAULT_SLOT, SLOTS
                selected = options.get("stock_slot", DEFAULT_SLOT)
                if selected not in SLOTS:
                    raise ValueError(f"Unknown stock slot {selected!r}")
                # Assign one of the 15 dynamic actors as the workpiece at reset.
                # The other 14 retain their own identities throughout execution.
                station.stock_slot = selected
                remaining = (key for key in SLOTS if key != selected)
                station.stock = dict(zip(remaining, station.stock.values(), strict=True))
            station_rng = np.random.default_rng(self.layout_seed) if self.film_line else rng
            layout = sample_layout(station_rng, station.task, self.lab_config.randomize,
                                   station.instrument_size)
            if self.film_line:
                shared_key = "target_rack" if station.shared_output else "source_rack"
                layout[shared_key] = (np.asarray(LINE_TRAY) - station.origin).tolist()
            if station.rack_uv:
                from .rack_route import configure_layout

                configure_layout(station, layout)
            station.set_layout(layout)
            if station.task == "rockchip_flash":
                from .rockchip_flash.runtime import update_feedback as update_rockchip_feedback
                update_rockchip_feedback(
                    station, _new_task_state(station.task, self.lab_config), reset=True
                )
            else:
                from .instrument_feedback import update_feedback
                update_feedback(station, TaskState(station.task), reset=True)
        handoff = options.get("clean_glass")
        if handoff is not None:
            from .film import Handoff
            if self.task_name != "spin_coating" or not isinstance(handoff, Handoff):
                raise ValueError("Expected a glass cassette at the coating station")
            tray = self.station.fixtures["source_rack"].pose.sp
            relative = sapien.Pose(handoff.position_m, handoff.quaternion_wxyz)
            from .substrate_tray import fits_pocket
            if not fits_pocket(relative):
                raise ValueError("Clean glass does not fit the transfer pocket")
            self.station.objects["substrate"].set_pose(tray * relative)
        if self.disturbances is not None:
            self.disturbances.reset()
        self.initial_layout = {s.prefix: s.layout for s in self.stations}

    def begin_coating(self):
        """Change the pair of working arms without rebuilding or moving any actor."""
        if not self.film_line or self.active_index != 0 or not self.task_state.success:
            raise ValueError("A successful wash on the continuous line is required")
        wash, coat = self.stations
        glass = wash.objects["substrate"]
        rack = wash.fixtures["target_rack"]
        from .substrate_tray import in_pocket
        if (glass is not coat.objects["substrate"] or rack is not coat.fixtures["source_rack"]
                or not in_pocket(self, glass, rack) or not self.last_facts.grippers_clear):
            raise ValueError("Transfer tray custody lost")
        dry = (
            self.task_state.input_dry
            and self.task_state.has_cleaned
            and self.task_state.has_dryer_unloaded
            and self.task_state.extracted
        )
        if wash.rack_uv and not dry:
            raise ValueError("Unverified drying or rack extraction")
        self.active_index = 1
        self.station = coat
        self.task_name = coat.task
        self.task_state = TaskState(coat.task, self.lab_config.mix_seconds,
                                    self.lab_config.run_seconds,
                                    flash_required=self.lab_config.flash_seconds)
        self.task_state.incoming_dry = bool(wash.rack_uv and dry)
        self.last_facts = self.measure_facts()
        return self.get_obs()

    def _get_obs_extra(self, info):
        return {"tcp_poses": torch.cat([a.tcp.pose.raw_pose for a in self.active_agents], dim=-1)}

    def contact(self, a, b, threshold=.02):
        pairs = getattr(self, "_measured_pairs", None)
        if pairs is not None and (a._bodies[0].entity, b._bodies[0].entity) not in pairs:
            return False
        force = self.scene.get_pairwise_contact_forces(a, b)
        return bool((torch.linalg.norm(force, dim=-1) > threshold).any().item())

    def is_held(self, obj):
        pairs = getattr(self, "_measured_pairs", None)
        for a in self.active_agents:
            if pairs is not None and any(
                (pad._bodies[0].entity, obj._bodies[0].entity) not in pairs
                for pad in (a.finger1_link, a.finger2_link)
            ):
                continue
            if a.is_grasping(obj, min_force=0.02).item():
                return True
        return False

    def close_to(self, obj, target, xy=.010, z=.010):
        delta = xyz(obj) - target
        upright = float(array(obj.pose.to_transformation_matrix())[0, 2, 2]) > .97
        return np.linalg.norm(delta[:2]) < xy and abs(delta[2]) < z and upright

    def target_position(self, name):
        s = self.station
        if self.task_name == "spin_coating":
            if name == "pipette":
                from .pipette_asset import PIPETTE_REST_HEIGHT
                return s.world(np.asarray(s.layout["pipette"]) + [0, 0, PIPETTE_REST_HEIGHT])
            if name == "substrate":
                if s.batch:
                    from .substrate_tray import slot_pose

                    return slot_pose(s.fixtures["target_rack"], s.output_slot).p
                return s.world(np.asarray(s.layout["target_rack"]) + [0, 0, .011])
            if name == "anneal_plate":
                return s.world(np.asarray(s.layout["anneal_plate"]) + [0, .056, .085])
            if s.rack_uv and name == "uv_stage":
                from .uv_ozone import uv_stage

                return uv_stage(s).p
            if name == "substrate_chuck":
                return s.chem["links"]["chuck"].pose.sp * sapien.Pose([0, 0, .004])
        if self.task_name == "slide_cleaning":
            if name == "cover_rest":
                from .resources.bundled_assets.instruments.chemlab_runtime import cover_rest_pose
                return cover_rest_pose(s).p
            if name == "cover_home":
                from .resources.bundled_assets.instruments.chemlab_runtime import cover_home_pose
                return cover_home_pose(s).p
            if s.rack_uv:
                from .rack_route import place, oven_seat
                from .wash_labware import BASKET_Z, FLOOR

                if name == "substrate":
                    if self.task_state.has_dryer_unloaded:
                        return place(s, "target_rack", 0.011).p
                    return self.target_pose(name).p
                if name == "slide_rack":
                    if self.task_state.has_dryer_unloaded:
                        return place(s, "dip_start" if s.shared_output else "dry_pickup").p
                    if self.task_state.has_cleaned:
                        return oven_seat(s).p
                    return s.objects["di_beaker"].pose.sp.p + [0, 0, FLOOR]
                if name == "di_beaker":
                    if self.task_state.has_cleaned:
                        return place(s, "cup_rest").p
                    return s.basket.pose.sp.p
                if name == "basket_bath":
                    return place(s, "instrument", BASKET_Z)
                if name == "basket_table":
                    raise ValueError("The mesh basket stays in the bath on the rack/UV route")
            if name in ("slide_rack", "substrate"):
                if self.task_state.has_cleaned:
                    return s.world(np.asarray(s.layout["target_rack"]) + [0, 0, .011])
                from .resources.bundled_assets.instruments.chemlab_runtime import (
                    basket_substrate_pose,
                )
                return basket_substrate_pose(s)
            if name == "basket_bath":
                from .resources.bundled_assets.instruments.chemlab_runtime import bath_basket_pose
                return bath_basket_pose(s)
            if name == "basket_table":
                return sapien.Pose(s.world(np.asarray(s.layout["basket_rest"]) + [0, 0, .0012]))
        if name in s.target_local:
            return s.instrument_point(s.target_local[name])
        if self.task_name == "mix_transfer":
            return s.world(np.asarray(s.layout["target_rack"]) + RACK_SLOTS[0])
        if self.task_name == "thermal_cycler":
            return s.instrument_point(s.target_local[name])
        angle = math.pi / 24 + (0 if name == "sample" else math.pi)
        return s.instrument_point([.066 * math.cos(angle), .066 * math.sin(angle), .165])

    def target_pose(self, name):
        s = self.station
        if (
            s.rack_uv
            and self.task_name == "slide_cleaning"
            and name == "substrate"
            and not self.task_state.has_dryer_unloaded
        ):
            from .wash_labware import carrier_glass

            if s.batch:
                return carrier_glass(s.objects["slide_rack"], s.batch.work_y)
            return carrier_glass(s.objects["slide_rack"])
        if name in s.target_pose_local:
            return s.machine.get_links()[0].pose.sp * s.target_pose_local[name]
        return sapien.Pose(self.target_position(name))

    def target_matches(self, name, obj, position_tolerance=.009, angle_tolerance=.35):
        target = self.target_pose(name)
        actual = array(obj.pose.to_transformation_matrix())[0]
        target_matrix = target.to_transformation_matrix()
        position_error = np.linalg.norm(actual[:3, 3] - target_matrix[:3, 3])
        # Centrifuge tubes are rotationally symmetric around their long axis.
        # Compare that axis to the well frame and ignore arbitrary tube yaw.
        actual_axis = actual[:3, 2]
        target_axis = target_matrix[:3, 2]
        cosine = float(np.clip(np.dot(actual_axis, target_axis), -1, 1))
        angle_error = math.acos(cosine)
        return position_error < position_tolerance and angle_error < angle_tolerance

    def _measure_plate_alignment(self, station, plate):
        """Measure the 96-well plate against individually named socket actors.

        The rigid plate remains one dynamic object.  We therefore combine its
        measured pose against the registered 96-grid with actual PhysX contact
        against each socket actor.  This keeps the physics stable while making
        every socket independently observable and reportable.
        """
        from .resources.bundled_assets.labware.geometry import pcr_well_centers

        if station.plate_alignment_mode != "per_well" or not station.socket_actors:
            loaded = self.close_to(plate, self.target_position("plate"), xy=.009)
            return {
                "plate_aligned": bool(loaded),
                "matched_well_count": 96 if loaded else 0,
                "unmatched_well_count": 0 if loaded else 96,
                "wrong_socket_contact_count": 0,
                "socket_contact_count": 0,
                "bottom_contact_count": 0,
                "max_well_xy_error_m": 0.0,
                "plate_seat_depth_m": 0.0,
            }

        plate_matrix = array(plate.pose.to_transformation_matrix())[0]
        rotation = plate_matrix[:3, :3]
        translation = plate_matrix[:3, 3]
        plate_centers = np.asarray([
            translation + rotation @ np.array([x, y, 0.0])
            for x, y in pcr_well_centers()
        ])
        socket_centers = np.asarray([
            station.instrument_point([xy[0], xy[1], 0.0])
            for xy in station.socket_centers_local
        ])
        distances = np.linalg.norm(
            plate_centers[:, None, :2] - socket_centers[None, :, :2], axis=2
        )
        nearest = distances.argmin(axis=1)
        nearest_error = distances[np.arange(96), nearest]
        matched = (nearest == np.arange(96)) & (
            nearest_error <= self.lab_config.plate_well_tolerance_m
        )
        # A resting kinematic socket can have a valid PhysX contact manifold
        # with zero accumulated impulse.  Force-thresholding would therefore
        # report only the subset of wells carrying measurable load.  Use the
        # contact manifold itself for occupancy/contact coverage, while the
        # matched XY error remains the precision criterion.
        plate_entity = plate._bodies[0].entity
        socket_entities = {
            socket._bodies[0].entity: index
            for index, socket in enumerate(station.socket_actors)
        }
        contact_indices = set()
        for contact in self.scene.get_contacts():
            bodies = {body.entity for body in contact.bodies}
            if plate_entity not in bodies:
                continue
            contact_indices.update(
                index for entity, index in socket_entities.items() if entity in bodies
            )
        contact_indices = sorted(contact_indices)
        if station.plate_seated:
            contact_count = station.plate_seated_contact_count
            cached_wrong_contacts = station.plate_seated_wrong_contact_count
        else:
            contact_count = len(contact_indices)
            cached_wrong_contacts = None
        wrong_contacts = (
            cached_wrong_contacts
            if cached_wrong_contacts is not None
            else sum(not matched[index] for index in contact_indices)
        )
        target = self.target_position("plate")
        seat_depth = float(target[2] - translation[2])
        matched_count = int(matched.sum())
        return {
            "plate_aligned": bool(
                matched_count == 96 and contact_count == 96 and wrong_contacts == 0
            ),
            "matched_well_count": matched_count,
            "unmatched_well_count": 96 - matched_count,
            "wrong_socket_contact_count": int(wrong_contacts),
            "socket_contact_count": contact_count,
            # Socket actors currently expose one aggregate contact state. Keep
            # this separate from matched count so diagnostics remain honest.
            "bottom_contact_count": contact_count,
            "max_well_xy_error_m": float(nearest_error.max()),
            "plate_seat_depth_m": seat_depth,
        }

    def measure_facts(self):
        # Broad phase only. Existing force, direction and grasp tests are still
        # required for every pair actually present in this PhysX sample.
        contacts = self.scene.get_contacts()
        if self.station.rack_uv:
            pairs = set()
            for contact in contacts:
                a, b = (body.entity for body in contact.bodies)
                pairs.update(((a, b), (b, a)))
            self._measured_pairs = pairs
        try:
            return self._facts_from_contacts(contacts)
        finally:
            self._measured_pairs = None

    def _facts_from_contacts(self, contacts):
        if self.task_name == "rockchip_flash":
            from .rockchip_flash.runtime import measure_facts as measure_rockchip_facts

            return measure_rockchip_facts(self)
        s = self.station
        objs = list(s.objects.values())
        held = [self.is_held(obj) for obj in objs]
        stable = all(np.linalg.norm(array(obj.linear_velocity)) < .025 and
                     np.linalg.norm(array(obj.angular_velocity)) < .25 for obj in objs)
        # All active robot links are included, not merely the end-effectors.
        left, right = self.active_agents
        left_entities = {link._bodies[0].entity for link in left.robot.get_links()}
        right_entities = {link._bodies[0].entity for link in right.robot.get_links()}
        all_arms = {}
        if self.film_line:
            all_arms = {link._bodies[0].entity: i for i, agent in enumerate(self.agent.agents)
                        for link in agent.robot.get_links()}
        collision = False
        # CPU PhysX returns all contacts in one query. Preserve the same pairwise
        # force criterion without re-reading every contact for every link pair.
        impulses = {}
        for contact in contacts:
            a, b = (body.entity for body in contact.bodies)
            sign = 1
            if all_arms and a in all_arms and b in all_arms and all_arms[a] != all_arms[b]:
                if all_arms[a] > all_arms[b]:
                    a, b, sign = b, a, -1
            elif a in right_entities and b in left_entities:
                a, b = b, a
                sign = -1
            elif not (a in left_entities and b in right_entities):
                continue
            impulses.setdefault((a, b), np.zeros(3))
            impulses[(a, b)] += sign * sum((p.impulse for p in contact.points), np.zeros(3))
        collision = any(np.linalg.norm(v) / self.scene.px.timestep > 2.0
                        for v in impulses.values())
        facts = Facts(grasped=any(held), released=not any(held), stable=stable,
                      dropped=any(xyz(obj)[2] < TABLE_TOP - .04 for obj in objs),
                      robot_collision=collision)
        if self.task_name in ("slide_cleaning", "spin_coating"):
            from .edge_tool import measure_edges
            from .substrate_tray import measure_stock
            measure_edges(self, facts, contacts)
            if s.rack_uv:
                from .wash_labware import check_stock

                check_stock(s.upstream or s, facts)
            else:
                measure_stock(s.upstream or s, facts)
        if self.task_name == 'fpga_test':
            from .fpga_test import measure_fpga_facts
            measure_fpga_facts(self, facts)
        elif self.task_name == "spin_coating":
            from .resources.bundled_assets.instruments.chemlab_runtime import (
                measure_drying_oven_facts,
                spin_facts,
            )
            spin_facts(self, facts)
            if s.rack_uv:
                from .uv_ozone import measure_uv

                measure_uv(self, facts)
            measure_drying_oven_facts(self, facts)
        elif self.task_name == "slide_cleaning":
            from .resources.bundled_assets.instruments.chemlab_runtime import (
                cleaning_facts,
                measure_drying_oven_facts,
            )

            if s.rack_uv:
                from .rack_route import measure_wash

                measure_wash(self, facts)
            else:
                cleaning_facts(self, facts)
            measure_drying_oven_facts(self, facts)
        elif self.task_name == "mix_transfer":
            sample = s.objects["sample"]
            mix_point = s.mixer_local if s.mixer_local is not None else [0, 0, .189]
            facts.on_mixer = (self.close_to(sample, s.instrument_point(mix_point), .012, .009)
                              and self.contact(sample, s.mixer.platform if s.mixer else s.machine))
            facts.placed = self.close_to(sample, self.target_position("sample"))
        else:
            if self.task_name == "centrifuge":
                facts.lid_open = s.lid_angle <= CENTRIFUGE_OPEN_ANGLE
                facts.lid_closed = s.lid_angle >= s.lid_closed_angle - 0.08
            else:
                facts.lid_open = s.lid_angle < -1.25
                facts.lid_closed = s.lid_angle > -.07
            if self.task_name == "centrifuge":
                facts.loaded = all(self.target_matches(name, obj)
                                   for name, obj in s.objects.items())
            else:
                facts.loaded = all(self.close_to(obj, self.target_position(name), xy=.009)
                                   for name, obj in s.objects.items())
            if self.task_name == "thermal_cycler":
                facts.knob_tightened = s.knob_angle >= 1.4
                # Plate yaw must align with the bed, not simply have an upright normal.
                matrix = array(objs[0].pose.to_transformation_matrix())[0]
                facts.loaded = bool(facts.loaded and matrix[0, 0] > .98)
                alignment = self._measure_plate_alignment(s, s.objects["plate"])
                for key, value in alignment.items():
                    setattr(facts, key, value)
                if s.plate_alignment_mode == "per_well":
                    facts.loaded = facts.plate_aligned
            facts.balanced = facts.loaded and self.task_name == "centrifuge"
            if self.task_name == "thermal_cycler":
                active_joints = s.machine.get_active_joints()
                run_joint_index = [joint.name for joint in active_joints].index(
                    s.button_joints["run"].name
                )
                run_joint_position = array(s.machine.get_qpos()).reshape(-1)[
                    run_joint_index
                ]
                run_pressed = run_joint_position < -0.0015
                facts.button_contact = bool(
                    run_pressed
                    and any(
                        self.contact(link, s.button)
                        for a in self.active_agents
                        for link in (a.finger1_link, a.finger2_link)
                    )
                )
            elif self.task_name == "centrifuge":
                active_joints = s.machine.get_active_joints()
                positions = array(s.machine.get_qpos()).reshape(-1)

                def pressed_button(name):
                    joint_index = [joint.name for joint in active_joints].index(
                        s.button_joints[name].name
                    )
                    compressed = positions[joint_index] < -0.0015
                    touched = any(
                        self.contact(link, s.buttons[name])
                        for agent in self.active_agents
                        for link in (agent.finger1_link, agent.finger2_link)
                    )
                    return bool(compressed and touched)

                facts.open_button_contact = pressed_button("open")
                facts.button_contact = pressed_button("start")
                facts.lid_locked = s.lid_locked
                facts.lid_unlocked = not s.lid_locked
                facts.lid_contact = any(
                    self.contact(link, s.lid)
                    for agent in self.active_agents
                    for link in (agent.finger1_link, agent.finger2_link)
                )
            else:
                facts.button_contact = any(self.contact(link, s.button)
                                           for a in self.active_agents
                                           for link in (a.finger1_link, a.finger2_link))
        return facts

    def _before_control_step(self):
        if self.task_name in ("slide_cleaning", "spin_coating"):
            from .edge_tool import EdgeContacts
            self._edge_contacts = EdgeContacts(self)
            if self.station.batch:
                self.station.batch.prepare_drives()

    def _after_simulation_step(self):
        if self._edge_contacts is not None:
            contacts = self.scene.get_contacts()
            edge_contacts = contacts
            if self.station.batch:
                edge_contacts = self.station.batch.physics(contacts, self._edge_contacts)
            self._edge_contacts.sample(edge_contacts)
            if self.disturbances is not None:
                self.disturbances.sample(contacts)

    def _before_simulation_step(self):
        if self.station.batch:
            self.station.batch.drive_substep()
        from .resources.bundled_assets.instruments.vortex_mixer_genie_2.runtime import (
            update_mechanism,
        )

        for station in self.stations:
            if station.mixer is not None:
                update_mechanism(self.scene, station)
            if station.task in ("slide_cleaning", "spin_coating"):
                from .resources.bundled_assets.instruments.chemlab_runtime import (
                    update_drying_oven,
                )
                from .resources.bundled_assets.instruments.chemlab_runtime import (
                    update_mechanism as update_chem_mechanism,
                )
                if station.task == "spin_coating":
                    update_chem_mechanism(
                        station,
                        self.task_state if station is self.station else TaskState(station.task),
                    )
                update_drying_oven(env=self, station=station, dt=self.scene.px.timestep)

    def _after_control_step(self):
        for station in self.stations:
            if station.task == "thermal_cycler":
                lever_angle = station.lever_angle
                station.lever_joint.set_drive_target(-0.94 if lever_angle < -0.75 else 0)
                if station.lid_locked and lever_angle < -0.75:
                    station.lid_locked = False
                    station.lid_opened_since_unlock = False
                    station.lid_joint.set_drive_properties(
                        stiffness=0, damping=0.2, force_limit=1000
                    )
                elif not station.lid_locked:
                    if station.lid_angle < -0.12:
                        station.lid_opened_since_unlock = True
                    elif station.lid_opened_since_unlock and station.lid_angle > -0.07:
                        station.lid_locked = True
                        station.lid_opened_since_unlock = False
                        station.lid_joint.set_drive_properties(
                    stiffness=10000, damping=100, force_limit=1000
                        )
                        station.lid_joint.set_drive_target(0)
        facts = self.measure_facts()
        station = self.station
        if station.task == "centrifuge":
            for joint in station.button_joints.values():
                joint.set_drive_target(0)
            if station.lid_locked and facts.open_button_contact and not self.task_state.running:
                station.lid_locked = False
                station.lid_opened_since_unlock = False
                station.lid_pop_assist_active = True
                station.lid_joint.set_drive_properties(
                    stiffness=35, damping=2, force_limit=80
                )
                station.lid_joint.set_drive_target(1.30)
            elif not station.lid_locked:
                if station.lid_pop_assist_active and station.lid_angle < 1.35:
                    station.lid_pop_assist_active = False
                    station.lid_joint.set_drive_properties(
                        stiffness=0, damping=0.2, force_limit=1000
                    )
                if station.lid_angle < 1.53:
                    station.lid_opened_since_unlock = True
                elif (station.lid_opened_since_unlock
                      and station.lid_angle >= station.lid_closed_angle - 0.02
                      and facts.lid_contact):
                    station.lid_locked = True
                    station.lid_opened_since_unlock = False
                    station.lid_pop_assist_active = False
                    station.lid_joint.set_drive_properties(
                        stiffness=10000, damping=100, force_limit=1000
                    )
                    station.lid_joint.set_drive_target(station.lid_closed_angle)
            facts.lid_locked = station.lid_locked
            facts.lid_unlocked = not station.lid_locked
        self.last_facts = facts
        self.task_state.update(facts, self.control_timestep)
        if station.batch:
            station.batch.control(facts, self.task_state, self._edge_contacts)
        if self.task_name == "rockchip_flash":
            from .rockchip_flash.runtime import update_feedback as update_rockchip_feedback
            update_rockchip_feedback(self.station, self.task_state, facts, self.control_timestep)
            return
        if self.task_name == "spin_coating":
            self.station.coating_visual.sync(self.task_state.film_phase)
            if self.station.rack_uv:
                self.station.chem["uv"]["lights"].sync(
                    facts.uv_power, self.task_state.uv_minutes, self.task_state.uv_running
                )
        from .instrument_feedback import update_feedback
        update_feedback(self.station, self.task_state, facts, self.control_timestep)
        if self.task_name == 'fpga_test':
            from .fpga_test import update_visuals
            update_visuals(self.station, self.task_state)

    def evaluate(self):
        state = self.task_state
        complete = state.success and not (self.film_line and self.active_index == 0)
        if self.station.batch:
            complete = complete and self.station.batch.is_last
        success = torch.tensor([complete], device=self.device)
        failed = torch.tensor([state.failed], device=self.device)
        device_info = ({"board_result": state.board_result, "result_reason": state.result_reason,
                        "scenario": state.scenario}
                       if self.task_name == "rockchip_flash" else {})
        if self.lab_config.interactive:
            # Keep the raw task facts observable while preventing ManiSkill's
            # BaseEnv.step() from terminating the interactive session. The
            # normal benchmark path remains unchanged when interactive=False.
            return {
                "success": torch.zeros_like(success),
                "fail": torch.zeros_like(failed),
                "task_success": success,
                "task_failed": failed,
                "phase": state.phase,
                "failure_reason": state.failure_reason,
                **device_info,
            }
        return {"success": success, "fail": failed,
                "phase": state.phase, "failure_reason": state.failure_reason, **device_info}

    def compute_dense_reward(self, obs, action, info):
        raise NotImplementedError("v0 benchmark defines sparse success rewards only")


@register_env(TASK_IDS["mix_transfer"], max_episode_steps=5000)
class MixTransferEnv(LabEnv):
    task_name = "mix_transfer"


@register_env(TASK_IDS["thermal_cycler"], max_episode_steps=5000)
class ThermalCyclerEnv(LabEnv):
    task_name = "thermal_cycler"


@register_env(TASK_IDS["centrifuge"], max_episode_steps=5000)
class CentrifugeEnv(LabEnv):
    task_name = "centrifuge"


@register_env(TASK_IDS["slide_cleaning"], max_episode_steps=SPIN_MAX_STEPS)
class ElmasonicS60HCleaningEnv(LabEnv):
    task_name = "slide_cleaning"


@register_env(TASK_IDS["spin_coating"], max_episode_steps=SPIN_MAX_STEPS)
class OssilaSpinCoatingEnv(LabEnv):
    task_name = "spin_coating"


@register_env(TASK_IDS["fpga_test"], max_episode_steps=8000)
class FPGATestEnv(LabEnv):
    task_name = "fpga_test"


@register_env(TASK_IDS["rockchip_flash"], max_episode_steps=8000)
class RockchipFlashEnv(LabEnv):
    task_name = "rockchip_flash"
