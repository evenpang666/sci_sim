# ChemLab-Assets instruments

Six robot-operation-oriented instrument models from [MBZUAI/ChemLab-Assets](https://huggingface.co/datasets/MBZUAI/ChemLab-Assets), imported from dataset revision `3b67020dcccb22e60be3235f32b39d03da5959ab` (2026-12-10). The original URDF, GLB, mesh/material/texture files, Blender source, collision proxies, geometry manifests, and interaction contracts are retained in each model directory. The source URDF/GLB SHA-256 values match the hashes declared in the corresponding asset contracts.

## Additional bundled models

The four models below are bundled from the source dataset. The IKA and Esco models have no Sci-Sim runtime integration; BINDER VD 56 is included as auxiliary geometry in the Ossila scene, but has no dedicated task ID.

| Directory | Main arm interaction | Rationale and limits |
|---|---|---|
| `ika_plate_rctdigital/` | Rotate the speed and temperature knobs; press menu, timer, lock and power controls; place a vessel on the plate. | Compact bench instrument (about 160 mm wide × 270 mm deep × 85 mm high; the source gives dimensions as W × H × D). URDF exposes revolute knob joints and prismatic button joints. The source contract marks behavior coverage as a subset. |
| `ika_rv10/` | Move the lift carriage; rotate the spindle; operate the drive and bath controls; place/remove vessels. | Distinct prismatic lift and continuous rotation joints. Glassware, clamps and the heating bath require careful collision handling; an external vacuum source is part of the real setup. Nominal 500 × 440 × 430 mm dimensions exclude the separate glass assembly envelope. |
| `esco_efa5uduvw/` | Grasp and slide the sash; turn the water/gas valves; press panel controls. | Long-travel prismatic sash plus revolute valves and prismatic controls. Fixed, room-scale equipment (cabinet about 1.525 m wide × 0.900 m deep × 1.406 m high; exhaust collar raises it to about 1.521 m, and the sash can reach 1.603 m open); model it as a mounted fixture with approach space, not a tabletop appliance. Source contract contains documented approximations and an estimated 270 kg simulation mass. |
| `binder_vd56/` | Open the front door and turn vacuum/vent valves; use the task adapter's sample, power, pump and Start/Stop semantics. | BINDER VD 56, 638 × 461 × 815 mm, source URDF and collision proxies. Added as auxiliary geometry in the Ossila station, rotated 90° to keep the door sweep on the table. The task adapter provides deterministic temperature/pressure process proxies and interlocks, but no calibrated heater, external pump hardware, CFD or full RD4 panel runtime. The contract's 96 kg whole-unit mass is concentrated on the fixed base because component masses are unknown. |

The affordances in this table are derived from the shipped URDF joint definitions and source contracts. No grasp points, force limits, collision clearances, or robot trajectories have been calibrated or tested for these four models. They are not independently validated manipulation tasks. Keep the source collision proxies and interface geometry intact while building task-specific contact/grasp poses.

## Provenance and licence

Source: Zirui Song, Jiadong Zhang, Jiahao Zhang, Xiaosong Ma, Xiaojun Chang, and Xiuying Chen, *ChemLab-Assets: Simulation-Ready Chemistry Laboratory Instruments with Executable Behaviour Contracts*, dataset release 1.5.0 (2026-10-25), MBZUAI. Source revision pinned above. The model assets and associated data are licensed **CC BY-NC 4.0**. The original asset licence notice and citation metadata are copied under `third_party/ChemLab-Assets/`. This is a non-commercial licence; do not assume the surrounding Sci-Sim code licence replaces it. See the upstream [asset licence](https://creativecommons.org/licenses/by-nc/4.0/) and dataset record for terms and attribution requirements.

The other two models, `elmasonic_s60h/` and `ossila_spincoater/`, are integrated into Sci-Sim tasks. Their upstream URDF and GLB remain intact; `model.sim.urdf` is a Sci-Sim adaptation that separates the movable cleaning basket and spin-coater substrate for task manipulation. The runtime adapter uses the source interaction geometry and timed task-state proxies; it does not claim measured cleaning or film-formation results. Both new task IDs route through the Sci-Sim scene, planner, state and collection interfaces. The imported assets are not yet calibrated on physical robots.


## Task-specific interactions

| Directory | Task ID | Robot interaction and process boundary |
|---|---|---|
| `elmasonic_s60h/` | `elmasonic_cleaning` | Load the graspable slide carrier into the ChemLab basket, move it into the bath, slide the cover, press start, then retrieve the carrier. Cleaning is a timed task-state proxy. |
| `ossila_spincoater/` | `ossila_coating` | Load a 25 mm square substrate, dispense with the pipette, tap two program keys, operate the hinged lid and start/stop the chuck cycle, then retrieve the substrate. Solvent-property templates are not treated as a validated coating recipe or measured film curve. |
| `binder_vd56/` | auxiliary to `ossila_coating` | Configure the task-level thermal/vacuum proxy, load the substrate onto the lower shelf, close the door, and start/stop through the outer control-button contact regions. The adapter reports temperature, pressure, completion and interlock failure, but the current Ossila expert sequence does not transfer material into the oven. |

The assets and scene were imported from revision `3b67020dcccb22e60be3235f32b39d03da5959ab`. Local modifications are the derived `model.sim.urdf`, Sci-Sim collision/handling adapters and task-state/trajectory integration.
