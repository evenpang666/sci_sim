# ChemLab-Assets instruments

Seven robot-operation-oriented instrument models from [MBZUAI/ChemLab-Assets](https://huggingface.co/datasets/MBZUAI/ChemLab-Assets), imported from dataset revision `3b67020dcccb22e60be3235f32b39d03da5959ab` (2026-12-10). The original URDF, GLB, mesh/material/texture files, Blender source, collision proxies, geometry manifests, and interaction contracts are retained in each model directory. The source URDF/GLB SHA-256 values match the hashes declared in the corresponding asset contracts.

## Additional bundled models

The five models below are bundled from the source dataset. The IKA, Esco and BINDER VD 56 models are retained for reference; BINDER FD 56 is the shared drying asset in both workflow scenes.

| Directory | Main arm interaction | Rationale and limits |
|---|---|---|
| `ika_plate_rctdigital/` | Rotate the speed and temperature knobs; press menu, timer, lock and power controls; place a vessel on the plate. | Compact bench instrument (about 160 mm wide × 270 mm deep × 85 mm high; the source gives dimensions as W × H × D). URDF exposes revolute knob joints and prismatic button joints. The source contract marks behavior coverage as a subset. |
| `ika_rv10/` | Move the lift carriage; rotate the spindle; operate the drive and bath controls; place/remove vessels. | Distinct prismatic lift and continuous rotation joints. Glassware, clamps and the heating bath require careful collision handling; an external vacuum source is part of the real setup. Nominal 500 × 440 × 430 mm dimensions exclude the separate glass assembly envelope. |
| `esco_efa5uduvw/` | Grasp and slide the sash; turn the water/gas valves; press panel controls. | Long-travel prismatic sash plus revolute valves and prismatic controls. Fixed, room-scale equipment (cabinet about 1.525 m wide × 0.900 m deep × 1.406 m high; exhaust collar raises it to about 1.521 m, and the sash can reach 1.603 m open); model it as a mounted fixture with approach space, not a tabletop appliance. Source contract contains documented approximations and an estimated 270 kg simulation mass. |
| `binder_vd56/` | Open the front door and turn vacuum/vent valves; use the task adapter's sample, power, pump and Start/Stop semantics. | BINDER VD 56, 638 × 461 × 815 mm, source URDF and collision proxies. Added as auxiliary geometry in the Ossila station, rotated 90° to keep the door sweep on the table. The task adapter provides deterministic temperature/pressure process proxies and interlocks, but no calibrated heater, external pump hardware, CFD or full RD4 panel runtime. The contract's 96 kg whole-unit mass is concentrated on the fixed base because component masses are unknown. |
| `binder_fd056/` | Open the front door and load the lower rack; use the R4 controller adapter for a task-level drying proxy. | BINDER FD 56 forced-convection oven, about 560 × 565 × 626 mm, source URDF and collision proxies. Shared by `slide_cleaning` and `spin_coating`; the adapter does not claim calibrated airflow, humidity, solvent safety or evaporation physics. |

The affordances in this table are derived from the shipped URDF joint definitions and source contracts. No grasp points, force limits, collision clearances, or robot trajectories have been calibrated or tested for these four models. They are not independently validated manipulation tasks. Keep the source collision proxies and interface geometry intact while building task-specific contact/grasp poses.

## Provenance and licence

Source: Zirui Song, Jiadong Zhang, Jiahao Zhang, Xiaosong Ma, Xiaojun Chang, and Xiuying Chen, *ChemLab-Assets: Simulation-Ready Chemistry Laboratory Instruments with Executable Behaviour Contracts*, dataset release 1.5.0 (2026-10-25), MBZUAI. Source revision pinned above. The model assets and associated data are licensed **CC BY-NC 4.0**. The original asset licence notice and citation metadata are copied under `third_party/ChemLab-Assets/`. This is a non-commercial licence; do not assume the surrounding Sci-Sim code licence replaces it. See the upstream [asset licence](https://creativecommons.org/licenses/by-nc/4.0/) and dataset record for terms and attribution requirements.

The other two models, `elmasonic_s60h/` and `ossila_spincoater/`, are integrated into Sci-Sim tasks. Their upstream URDF and GLB remain intact; `model.sim.urdf` is a Sci-Sim adaptation that separates the movable cleaning basket and spin-coater substrate for task manipulation. The runtime adapter uses the source interaction geometry and timed task-state proxies; it does not claim measured cleaning or film-formation results. Both new task IDs route through the Sci-Sim scene, planner, state and collection interfaces. The imported assets are not yet calibrated on physical robots.

The Ossila task also uses the bundled `labware/digital_micropipette/` visual model. It is a CC0 source mesh with a simplified elongated barrel collision proxy chosen for stable Robotiq 2F-85 pinching; the visual shoulder and disposable tip remain part of the render model. The task adds a low, shallow `pipette_stand` with end stops so the gripper can approach the exposed barrel from above without the tool rolling off. The stand and model improve visual and grasp geometry only; aspiration and dispensing remain task-level state facts rather than fluid simulation.


## Task-specific interactions

| Directory | Task ID | Robot interaction and process boundary |
|---|---|---|
<<<<<<< HEAD
| `elmasonic_s60h/` | `elmasonic_cleaning` | Park the removable cover, load the slide carrier into the basket, lower the basket into the bath, replace the cover and press start. After the timer finishes, remove the cover and retrieve the basket and carrier. Cleaning is a timed task-state proxy. |
| `ossila_spincoater/` | `ossila_coating` | Load a 25 mm square substrate, dispense with the pipette, tap two program keys, operate the hinged lid and start/stop the chuck cycle, then retrieve the substrate. Solvent-property templates are not treated as a validated coating recipe or measured film curve. |
=======
| `elmasonic_s60h/` | `slide_cleaning` | Load the 25 mm square substrate into the ChemLab basket, move it into the bath, slide the cover, press start, then retrieve the substrate toward the shared dryer. Cleaning is a timed task-state proxy. |
| `ossila_spincoater/` | `spin_coating` | Load a 25 mm square substrate, dispense with the pipette, tap two program keys, operate the hinged lid and start/stop the chuck cycle, then retrieve the substrate. Solvent-property templates are not treated as a validated coating recipe or measured film curve. |
| `binder_fd056/` | shared auxiliary to both tasks | Configure the task-level forced-convection proxy, load the square substrate onto the lower shelf, close the door, and use the R4 controller adapter. The adapter reports temperature, completion and interlock failure, but the current expert trajectories do not yet execute the full cross-scene transfer. |
>>>>>>> 15ecca81efc9f8b2c85f5b4b165a1601e5785f2b

The assets and scene were imported from revision `3b67020dcccb22e60be3235f32b39d03da5959ab`. Local modifications are the derived `model.sim.urdf`, Sci-Sim collision/handling adapters and task-state/trajectory integration.
