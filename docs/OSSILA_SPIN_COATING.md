# Ossila spin coating demonstration

Task ID: `spin_coating`
Gym environment: `SciSim-SpinCoating-v0`

The scene uses the MBZUAI ChemLab-Assets Ossila Spin Coater Standard V3 model pinned at revision `3b67020dcccb22e60be3235f32b39d03da5959ab`. The source mesh, URDF, panel UI description, geometry manifest, collision proxies and interaction contract are bundled under `src/sci_sim/resources/bundled_assets/instruments/ossila_spincoater/`. The task-only `model.sim.urdf` uses a continuous chuck joint and removes the substrate link so the robot can load and retrieve it; the source `model.urdf` remains unmodified.

The [Ossila manual](https://www.ossila.com/pages/spin-coater-user-manual) describes a vacuum-free design. The simulated motor drives the holder only. Four shallow edges locate the 25 mm square glass. No constraint couples the slide to the rotor. The control loop measures contact, translation and rotation. The robot grasps the lid handle and presses Start for the operator-selected program. The menu is not a complete instrument emulator.

The default [continuous workflow](RACK_UV.md) dries the complete rack in the upstream FD 56 oven. The coating station receives the dry glass face up. In single-station mode, a clean, dry glass on that tray is an initial condition.

The robot opens the hinged Novascan PSD-UV4 hood, transfers the slide to the pre-adjusted stage and closes the hood. The rear rocker and both front buttons require physical contact. Exposure and the subsequent closed wait use a compressed clock. The robot switches off, reopens the chamber and transfers the treated slide via a second tray to the stopped Ossila holder. The model does not compute gas concentrations or UV dose. A separate IKA RCT digital plate provides a preheated contact surface for drying the wet film and annealing.

The archived `film --legacy` route places a single bare slide in the FD 56 on the coating bench and omits the UV/ozone step.

## Substrate and fixtures

Both stations share one unmodified 25 × 25 × 2 mm dynamic glass. The 1 mm PASCAL blade inserts are mounted on the fingers. The wrist aligns with the measured glass angle after braking. The input and output trays each have 15 indexed positions and a 0.011 m support height. See [substrate handling](SUBSTRATE_HANDLING.md) for sources and dimensions. The pipette is stored vertically. Two arms coordinate the first-stop stroke, immersion, spring release and two-stage dispensing. The fork and the beaker are stationary. Task-specific geometry lives in `resources/bundled_assets/instruments/chemlab_runtime.py`.

The source references retained for the substrate adaptation are:

- Ossila Standard Spin Coater product page: `https://www.ossila.com/products/spin-coater?variant=10683976385`
- Ossila Standard Version 3 manual: `https://downloads.ossila.com/manuals/spin-coater.pdf`
- The local geometry manifest's chuck reference and 25 × 25 mm substrate entry remain the dimensional source for the instrument model.

See the [workflow and limitations](RACK_UV.md) for prerequisites, physical checks and how to interpret failed runs.

## Run

```bash
sci-sim demo --task spin_coating --robot ur7e --seed 42
sci-sim render --task spin_coating --layout single --seed 42 --output outputs/spin_coating.png
```

## Source and license

ChemLab-Assets by Zirui Song, Jiadong Zhang, Jiahao Zhang, Xiaosong Ma, Xiaojun Chang and Xiuying Chen, dataset release 1.5.0. Source asset files are licensed CC BY-NC 4.0. Attribution and license metadata are in `src/sci_sim/resources/bundled_assets/instruments/third_party/ChemLab-Assets/`. Local URDF, substrate and collision adaptations are documented in `src/sci_sim/resources/bundled_assets/instruments/CHEMLAB_ASSETS.md`.
