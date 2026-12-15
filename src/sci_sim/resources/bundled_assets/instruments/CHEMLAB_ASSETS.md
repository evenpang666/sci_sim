# ChemLab-Assets instruments

Seven robot-operation-oriented instrument models from [MBZUAI/ChemLab-Assets](https://huggingface.co/datasets/MBZUAI/ChemLab-Assets), imported from dataset revision `3b67020dcccb22e60be3235f32b39d03da5959ab` (2026-12-10). The original URDF, GLB, mesh/material/texture files, Blender source, collision proxies, geometry manifests, and interaction contracts are retained in each model directory. The source URDF/GLB SHA-256 values match the hashes declared in the corresponding asset contracts.

## Additional bundled models

The five models below are bundled from the source dataset. The IKA RV 10, Esco and BINDER VD 56 models are retained for reference. The coating scene uses the BINDER FD 56 and IKA RCT digital.

| Directory | Main arm interaction | Rationale and limits |
|---|---|---|
| `ika_plate_rctdigital/` | Place the glass on the preheated contact surface and retrieve it. Knob operation is outside the film task. | Compact bench instrument (about 160 mm wide × 270 mm deep × 85 mm high; the source gives dimensions as W × H × D). URDF exposes revolute knob joints and prismatic button joints. The source contract marks behavior coverage as a subset. |
| `ika_rv10/` | Move the lift carriage; rotate the spindle; operate the drive and bath controls; place/remove vessels. | Distinct prismatic lift and continuous rotation joints. Glassware, clamps and the heating bath require careful collision handling; an external vacuum source is part of the real setup. Nominal 500 × 440 × 430 mm dimensions exclude the separate glass assembly envelope. |
| `esco_efa5uduvw/` | Grasp and slide the sash; turn the water/gas valves; press panel controls. | Long-travel prismatic sash plus revolute valves and prismatic controls. Fixed, room-scale equipment (cabinet about 1.525 m wide × 0.900 m deep × 1.406 m high; exhaust collar raises it to about 1.521 m, and the sash can reach 1.603 m open); model it as a mounted fixture with approach space, not a tabletop appliance. Source contract contains documented approximations and an estimated 270 kg simulation mass. |
| `binder_vd56/` | Open the front door and turn vacuum and vent valves. | BINDER VD 56, 638 × 461 × 815 mm, source URDF and collision proxies. This reference vacuum chamber is separate from the FD 56 loaded in the Ossila station. The film workflow uses no vacuum drying chamber. The contract's 96 kg whole-unit mass is concentrated on the fixed base because component masses are unknown. |
| `binder_fd056/` | Place the glass on the fixed lower shelf and retrieve it after a closed-door drying cycle. | BINDER FD 56 forced-convection oven, about 560 × 565 × 626 mm at source scale. The scene uses 0.8× scale (nominal body 448 × 452 × 500 mm). The adapter models a temperature ramp and timed dwell. Airflow, humidity, residual moisture and evaporation are outside the model. |

The three reference models have no independently validated manipulation tasks. Their grasp points, force limits, collision clearances and robot trajectories have not been calibrated.

The FD 56 uses its original hinges and fixed shelves. The adapter splits the solid collision box between the guides into two rails. Only gripper contact moves the passive door. The temperature controller starts in operator-selected constant mode. The separate IKA heating plate is assumed preheated.

## Provenance and licence

Source: Zirui Song, Jiadong Zhang, Jiahao Zhang, Xiaosong Ma, Xiaojun Chang, and Xiuying Chen, *ChemLab-Assets: Simulation-Ready Chemistry Laboratory Instruments with Executable Behaviour Contracts*, dataset release 1.5.0 (2026-10-25), MBZUAI. Source revision pinned above. The model assets and associated data are licensed **CC BY-NC 4.0**. The original asset licence notice and citation metadata are copied under `third_party/ChemLab-Assets/`. This is a non-commercial licence; do not assume the surrounding Sci-Sim code licence replaces it. See the upstream [asset licence](https://creativecommons.org/licenses/by-nc/4.0/) and dataset record for terms and attribution requirements.

The other two models, `elmasonic_s60h/` and `ossila_spincoater/`, are integrated into Sci-Sim tasks. Their upstream URDF and GLB remain intact; `model.sim.urdf` is a Sci-Sim adaptation that separates the movable cleaning basket and spin-coater substrate for task manipulation. The runtime adapter uses the source interaction geometry and timed task-state proxies; it does not claim measured cleaning or film-formation results. Both new task IDs route through the Sci-Sim scene, planner, state and collection interfaces. The imported assets are not yet calibrated on physical robots.

The digital micropipette source mesh is retained as a reference. The working task uses a vertical pipette with matching primitive collision geometry and a slotted support. The well has a solid base and rim and an illustrative liquid surface. No fluid solver or calibrated volume is implied.

## Task-specific interactions

| Directory | Task ID | Robot interaction and process boundary |
|---|---|---|
| `elmasonic_s60h/` | `slide_cleaning` | Park the cover, load 25 mm glass onto the basket seat, lower the basket into the bath, replace the cover and press start. Remove the cover and retrieve the basket and glass. Cleaning is a timed proxy. |
| `binder_fd056/` | `spin_coating` | Open and close the passive door with the gripper. Dry the sample on the fixed lower shelf, reopen and retrieve it. |
| `ossila_spincoater/` | `spin_coating` | Two-arm tray transfer, physical recess, manual pipette, lid and Start key. The motor drives the holder only. |
| `ika_plate_rctdigital/` | `spin_coating` | Passive sample contact on a preheated surface. External dwell timers track drying and annealing. |

The assets and scene were imported from revision `3b67020dcccb22e60be3235f32b39d03da5959ab`. Local modifications are the derived `model.sim.urdf`, Sci-Sim collision/handling adapters and task-state/trajectory integration.

### Local glass-handling geometry

The film line uses a single bare 25 × 25 × 2 mm substrate from a 15-position tray.
The glass, the basket seat, the transfer tray, and the blade mounts are local
fixtures. The 1 mm plate geometry comes from PASCAL and carries its own MIT
license in `../labware/pascal/`. The robot pads hold the plate inserts. No
clamps travel with the substrate. See the repository's
[handling notes](../../../../../docs/SUBSTRATE_HANDLING.md) and
[third-party notices](../../../../../THIRD_PARTY_NOTICES.md).
