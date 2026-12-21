import os
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

SPIN_MAX_STEPS = 11000  # Per glass bench, including manual door and tool handling.
# Compact FD 56. All installed shelves are fixed during the run.
OVEN_SCALE = 0.8
OVEN_SIZE_M = tuple(d * OVEN_SCALE for d in (0.560324, 0.565404, 0.625602))
OVEN_RACK_TRAVEL = 0.0
OVEN_RACK_SITE = tuple(d * OVEN_SCALE for d in (-.030, -.175, .195))
OVEN_XY = (-.32, .18)

TASK_IDS = {
    "mix_transfer": "SciSim-MixTransfer-v0",
    "thermal_cycler": "SciSim-ThermalCycler-v0",
    "centrifuge": "SciSim-Centrifuge-v0",
    # Keep the original task keys and public Gym IDs for compatibility with
    # the existing CLI, benchmark configs, and experiment-sim skill.
    "slide_cleaning": "SciSim-SlideCleaning-v0",
    "spin_coating": "SciSim-SpinCoating-v0",
    "fpga_test": "SciSim-FPGATest-v0",
    "rockchip_flash": "SciSim-RockchipFlash-v0",
}
LEGACY_INSTRUCTIONS = {
    "rockchip_flash": (
        "Place the LubanCat-4 board on the test bench. Connect its USB OTG cable and, "
        "while holding MR, connect power. Release MR after the host reports a MASKROM "
        "device, start the Debian update.img flash from the host, wait for the first-boot "
        "configuration and automatic reboot, then disconnect the cables and sort the "
        "board into the pass or fail area according to the host and board status."
    ),
    "fpga_test": "Seat the FPGA carrier in the test socket, insert the power and JTAG plugs while powered off, switch on, configure the FPGA, run the functional test, then switch off after PASS.",
    "spin_coating": "Dry the incoming glass in the FD 56, take it from the fixed oven shelf, load the Ossila chuck, use the plunger to aspirate precursor from the beaker, dispense it on the glass and return the pipette. Use the selected program, close the lid, press Start and wait for the chuck to stop. Transfer the coated glass to the thermal stage, then cool it on the output tray.",
    "mix_transfer": "Pick the sample tube, vortex mix it, then place it in the destination rack.",
    "thermal_cycler": "Open the thermal cycler, insert the PCR plate, close the lid, tighten the knob and press start on the screen.",
    "centrifuge": "Open the centrifuge, load sample and balance tubes into opposite slots, close and start.",
    "slide_cleaning": "Remove and park the Elmasonic cover, load the 25 mm square glass onto the raised seat in the basket, lower the basket into the bath, replace the cover, and start the timed cleaning demonstration. After it finishes, remove the cover, return the basket, and place the glass on the output tray.",
}
RACK_UV_INSTRUCTIONS = {
    "slide_cleaning": (
        "Insert an upright glass in the round carrier. Dip the loaded carrier in deionized water, "
        "lower the whole beaker into the ultrasound bath and press Start. Return the beaker, "
        "lift the rack out, dry the loaded rack on the lower shelf, remove it, then extract "
        "the dry slide by its edges and place it face up in the transfer tray."
    ),
    "spin_coating": (
        "Open the PSD-UV4, seat the dry glass, close the hood and operate the rear power rocker, "
        "Time and Start. After exposure and the closed wait, switch off and retrieve the glass. "
        "Load the Ossila chuck, pipette a dose with the manual plunger, spin, heat and cool on the tray."
    ),
}
INSTRUCTIONS = {**LEGACY_INSTRUCTIONS, **RACK_UV_INSTRUCTIONS}
ROBOTS = ("ur7e", "ur5e", "franka", "xarm6")
CAMERAS = ("frontcam", "sidecam", "left_wristcam", "right_wristcam")
TABLE_TOP = 0.76
TABLE_SIZE = (1.40, 0.90, 0.045)
STATION_SPACING = 2.25
# Back-to-back edges of two 1.40 m benches share a passive transfer tray.
# The coating bench is the world reference. Both workspaces face -Y.
LINE_TRAY = (-.622, -.322, TABLE_TOP)
ARM_BASES = ((-0.245, -0.74, 1.43), (0.245, -0.74, 1.43))
STAND_TUBE_DIAMETER = .18
STAND_CROSSBAR_Z = ARM_BASES[0][2]
# The supplied collision meshes extend below their nominal local-Z=0 base plane.
# Compensate along the mount normal (measured STL/convex-mesh lower bounds).
MOUNT_MESH_OFFSETS = {'ur7e': 0., 'ur5e': 0., 'franka': .0000335, 'xarm6': .000533}


def arm_mount_position(side, robot='ur7e'):
    normal = np.array([-1 if side == 0 else 1, 0, -1]) / np.sqrt(2)
    return np.asarray(ARM_BASES[side]) + normal * MOUNT_MESH_OFFSETS[robot]


def arm_mount_quaternion(side, robot='ur7e'):
    """Base +Z points outward and 45 degrees below horizontal (wxyz)."""
    angle = (-1 if side == 0 else 1) * 3 * np.pi / 4
    tilt = np.array([np.cos(angle / 2), 0, np.sin(angle / 2), 0])
    if robot.startswith('ur'):
        return tilt
    # Panda/xArm's neutral arm heading is +X; rotate it toward the table (+Y).
    w, x, y, z = tilt
    c = np.sqrt(.5)
    return np.array([w*c-z*c, x*c+y*c, y*c-x*c, z*c+w*c])
UR_JOINTS = (
    "shoulder_pan_joint", "shoulder_lift_joint", "elbow_joint",
    "wrist_1_joint", "wrist_2_joint", "wrist_3_joint",
)
ARM_JOINTS = {
    "ur7e": UR_JOINTS, "ur5e": UR_JOINTS,
    "franka": tuple(f"panda_joint{i}" for i in range(1, 8)),
    "xarm6": tuple(f"joint{i}" for i in range(1, 7)),
}
HOME = {
    "ur7e": (1.5708, -1.5708, 1.5708, -1.5708, -1.5708, 0),
    "ur5e": (1.5708, -1.5708, 1.5708, -1.5708, -1.5708, 0),
    "franka": (0, -0.5, 0, -2.3, 0, 1.8, 0.7854),
    "xarm6": (0, 0.22, -1.23, 0, 1.01, 0),
}


def asset_root() -> Path:
    """Writable robot/generated assets, independent of the launch directory."""
    if root := os.environ.get("SCI_SIM_ASSET_DIR"):
        return Path(root).expanduser().resolve()
    project = Path(__file__).resolve().parents[2]
    if (project / "pyproject.toml").is_file() and (project / "src/sci_sim").is_dir():
        return project / "assets"
    cache = Path(os.environ.get("XDG_CACHE_HOME", Path.home() / ".cache"))
    return (cache / "sci-sim/assets").expanduser().resolve()


def bundled_asset_root() -> Path:
    """Read-only assets shipped in both the source distribution and wheel."""
    return Path(__file__).resolve().parent / "resources/bundled_assets"


def instrument_asset_root() -> Path:
    # An explicit complete local import may override the bundled instruments.
    local = asset_root() / "instruments"
    if (local / "manifest.json").is_file():
        # Older source checkouts may still contain the pre-URDF copies.
        # An explicitly selected asset directory keeps its original priority.
        current = ("vortex_mixer_genie_2/vortex.urdf", "thermal_cycler_biorad_c1000/c1000.urdf",
                   "centrifuge_eppendorf_5430/centrifuge.urdf")
        if os.environ.get("SCI_SIM_ASSET_DIR") or all((local / path).is_file() for path in current):
            return local
    return bundled_asset_root() / "instruments"


def labware_asset_root() -> Path:
    local = asset_root() / "labware"
    return local if (local / "manifest.json").is_file() else bundled_asset_root() / "labware"


@dataclass(frozen=True)
class LabConfig:
    robot: str = "ur7e"
    layout: str = "single"
    width: int = 640
    height: int = 480
    fps: int = 20
    sim_freq: int = 240
    randomize: bool = True
    max_steps: int = 8000
    mix_seconds: float = 2.0
    run_seconds: float = 2.0
    flash_seconds: float = 2.0
    rockchip_scenario: str = "success"
    instruments: str = 'bundled'
    # ``coarse`` preserves the original whole-plate placement predicate.
    # ``per_well`` enables the 96-socket precision contact model.
    plate_alignment_mode: str = 'per_well'
    plate_well_tolerance_m: float = 0.0005
    # Interactive teleoperation keeps task facts live for diagnostics but
    # masks benchmark terminal signals so a user can inspect a failed contact
    # without having to reset the entire scene.
    interactive: bool = False
    # True selects the revised vertical rack and UV/ozone workflow.
    rack_uv: bool = True

    def __post_init__(self):
        if self.robot not in ROBOTS:
            raise ValueError(f"robot must be one of {ROBOTS}")
        if self.layout not in ("single", "lab", "film_line"):
            raise ValueError("layout must be single, lab or film_line")
        if self.instruments == 'atombridge':  # Compatibility with saved configurations.
            object.__setattr__(self, 'instruments', 'bundled')
        if self.instruments not in ('bundled', 'procedural'):
            raise ValueError('instruments must be bundled or procedural')
        if self.rockchip_scenario not in (
            "success", "not_recognized", "flash_failure", "boot_failure"
        ):
            raise ValueError(
                "rockchip_scenario must be success, not_recognized, flash_failure, or boot_failure"
            )
        if self.plate_alignment_mode not in ('coarse', 'per_well'):
            raise ValueError("plate_alignment_mode must be coarse or per_well")
        if self.plate_well_tolerance_m <= 0:
            raise ValueError("plate_well_tolerance_m must be positive")
        if min(self.width, self.height, self.fps, self.sim_freq, self.max_steps) <= 0:
            raise ValueError("image sizes, frequencies and horizon must be positive")
        if self.sim_freq % self.fps:
            raise ValueError("sim_freq must be divisible by fps")
        if min(self.mix_seconds, self.run_seconds, self.flash_seconds) <= 0:
            raise ValueError("task dwell times must be positive")

    def to_dict(self):
        return asdict(self)


def episode_seed(seed: int, attempt: int, split: str) -> int:
    """Disjoint integer ranges, independent of Python's randomized hash()."""
    if not 0 <= seed < 1_000_000 or not 0 <= attempt < 1_000_000:
        raise ValueError("seed and attempt must lie in [0, 1000000)")
    offsets = {"train": 0, "validation": 1_000_000_000, "test": 2_000_000_000}
    if split not in offsets:
        raise ValueError(f"invalid split {split}")
    return offsets[split] + (seed + attempt) % 1_000_000_000


def sample_layout(rng: np.random.Generator, task: str, randomize: bool = True,
                  instrument_size=None) -> dict:
    """Bounded fixture jitter with rejection of overlapping footprints.

    Coordinates are station-local, metres; objects inherit their fixture's transform.
    Rotations are kept at zero in v0 to retain tube/plate insertion clearance.
    """
    if task == "rockchip_flash":
        from .rockchip_flash.runtime import sample_layout as sample_rockchip_layout

        return sample_rockchip_layout(rng, randomize, instrument_size)
    nominal = {
        "source_rack": (-0.33, -0.14), "target_rack": (0.33, -0.14),
        "instrument": (0.00, -.22 if task == 'centrifuge' else -.18), "beaker": (0.52, 0.24),
    }
    if task == "centrifuge":
        nominal.update(
            source_rack=(-0.50, -0.14),
            target_rack=(0.55, -0.14),
            instrument=(0.05, -0.10),
        )
    sizes = {"source_rack": (0.112, 0.072), "target_rack": (0.112, 0.072),
             "instrument": {"mix_transfer": (0.122, 0.165),
                            "thermal_cycler": (0.26, 0.47),
                            "centrifuge": (0.24, 0.39),
                            "slide_cleaning": (0.331, 0.2465), "spin_coating": (.171, .23395),
                            "fpga_test": (.32, .34)}[task], "beaker": (0.08, 0.08)}
    if task == 'thermal_cycler':
        sizes.update(source_rack=(.16, .10), target_rack=(.16, .10))
    if task == 'slide_cleaning':
        nominal = {'source_rack': (.50, -.34), 'target_rack': (.29, -.34),
                   'instrument': (0., -.14), 'cover_rest': (-.43, -.17),
                   'basket_rest': (.41, -.12)}
        sizes.update(source_rack=(.1651, .099), target_rack=(.1651, .099))
        sizes.update(cover_rest=(.33, .19), basket_rest=(.31, .13))
    if task == 'spin_coating':
        nominal = {'source_rack': (-.541, -.302), 'handover': (.12, -.38), 'target_rack': (.607, -.347),
                   'instrument': (.515, -.133), 'drying_oven': OVEN_XY,
                   'pipette': (.28, -.38), 'precursor': (.25, -.26),
                   'anneal_plate': (.285, -.066)}
        sizes.update(source_rack=(.1651, .099), target_rack=(.1651, .099))
        sizes.update(instrument=(.171, .234), drying_oven=OVEN_SIZE_M[:2],
                     handover=(.11, .09), pipette=(.090, .090), precursor=(.05, .05), anneal_plate=(.160, .270))
    if task == 'fpga_test':
        nominal = {'source_rack': (-.32, -.18), 'target_rack': (.32, -.18),
                   'instrument': (0., -.16), 'controller': (.32, .16)}
        sizes.update(source_rack=(.12, .10), target_rack=(.12, .20), controller=(.22, .18))
    if instrument_size is not None:
        sizes['instrument'] = instrument_size[:2]
    # Clamp nominal centres before jitter. The imported 5430 is deeper than
    # the procedural 5425, so its old y=-.22 nominal violated the table margin
    # even with randomization disabled.
    table_limit = np.asarray(TABLE_SIZE[:2]) / 2 - .015
    nominal = {
        key: np.clip(pos, -table_limit + np.asarray(sizes[key]) / 2,
                     table_limit - np.asarray(sizes[key]) / 2)
        for key, pos in nominal.items()
    }
    # Front of a T100 is at y=-0.115; side racks stay clear of its body.
    for _ in range(500):
        fixed_keys = {"drying_oven"}
        if task == "spin_coating":
            # The coater, holders and pipette form one front-row workcell.
            # Keep this group deterministic; random jitter near the table
            # edge can push the coater back toward the robot and break IK.
            fixed_keys.update(("source_rack", "target_rack", "instrument", "pipette", "handover"))
        poses = {
            k: np.array(v) + (
                np.zeros(2)
                if k in fixed_keys
                else (rng.uniform(-0.018, 0.018, 2) if randomize else 0)
            )
            for k, v in nominal.items()
        }
        valid = True
        keys = list(poses)
        for i, a in enumerate(keys):
            half = np.array(sizes[a]) / 2
            if np.any(np.abs(poses[a]) + half > table_limit):
                valid = False
            for b in keys[i + 1:]:
                if np.all(np.abs(poses[a] - poses[b]) <
                          (np.array(sizes[a]) + sizes[b]) / 2 + 0.012):
                    valid = False
        if valid:
            result = {k: [float(x), float(y), TABLE_TOP] for k, (x, y) in poses.items()}
            if task == "spin_coating":
                # The fixture and the dynamic pipette share one tabletop datum.
                result["pipette_stand"] = list(result["pipette"])
            return result
    raise RuntimeError("Could not sample a non-overlapping scene")
