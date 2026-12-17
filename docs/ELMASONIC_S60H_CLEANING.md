# Elmasonic S60H slide cleaning demonstration

Task ID: `slide_cleaning`
Gym environment: `SciSim-SlideCleaning-v0`

The scene uses the MBZUAI ChemLab-Assets Elmasonic S60H model pinned at revision `3b67020dcccb22e60be3235f32b39d03da5959ab`. The source mesh, URDF, geometry manifest, collision proxies and interaction contract are bundled under `src/sci_sim/resources/bundled_assets/instruments/elmasonic_s60h/`. The source `model.urdf` remains unmodified. The local `model.sim.urdf` omits the optional removable cover and fixed basket; the task creates both as independent rigid bodies. GLB component meshes are extracted by `scripts/build_elmasonic_task_parts.py`, while simplified collision proxies support grasping and contact.

## Default demonstration

1. Pick one upright 25 × 25 × 2 mm substrate from the 15-slot stock comb. Insert it vertically in the circular carrier, release it and withdraw above the post.
2. Grasp the offset post. Lower the whole carrier into the 500 mL beaker that already contains deionized water. The beaker wall, post and glass have separate collision shapes and free-body states.
3. Pick up the beaker by the wall. Seat it in the submerged basket, release and press Start. The water outside the beaker provides coupling. The removable cover starts on the bench because the carrier handle projects past the rim.
4. Lift out the entire beaker and set it back on the bench. Only then lift the loaded rack from the beaker and place the rack on the FD 56 lower shelf. The robot opens and closes the passive oven door.
5. Remove the whole dry rack. Lift the slide by its edges, rotate it face up and place it in the handoff tray. The [downstream station](OSSILA_SPIN_COATING.md) applies UV/ozone treatment before coating.

See [rack geometry, evidence and limitations](RACK_UV.md) for the source photographs, dimensional assumptions, timed proxies, controller checks and full-line commands. The single-station task ends on the dry transfer tray. The connected line keeps the same glass and tray during handoff.

## Legacy basket demonstration

Use `python -m sci_sim film --legacy` to reproduce the following archived route.

1. Grasp the cover handle, remove the cover from the bath and park it on the clear tabletop area to the left of the instrument.
2. Use the 1 mm parallel blades to lift one 25 mm square glass from the indexed 3 × 5 tray. Set it between the passive stops on the raised basket seat. The other 14 pieces remain in their own pockets.
3. Pick up the loaded basket and place it in the bath.
4. Retrieve the cover from its parking area and place it back on the bath; press Start and wait for the task timer.
5. Remove and park the cover again, remove the basket, retrieve the square substrate and place it in the output rack. On the continuous [film line](FILM_WORKFLOW.md), retract both arms from the shared tray before switching control to the next pair.

Success requires the substrate to be loaded, the basket to be placed in the bath, the cover to be seated during the run, a completed timed cycle, and the substrate returned to the output rack. The cover and basket must remain stable when released. Dropping an object or inter-arm collision remains a failure. Both grippers must clear the glass before the settling timer starts.

The [coating station](OSSILA_SPIN_COATING.md) shares the exact tray and glass bodies on the continuous line. A separate diagnostic mode can recreate the handoff in a second scene. The coating robot loads the glass into the BINDER FD 56 oven. Once drying is complete the robot picks the glass from the fixed lower shelf and hands it over via a tray for placement in the recessed spin coater holder. Time spent on either tray does not count toward drying.

The run timer is an operation demonstration proxy. It does not simulate acoustic fields, cavitation, liquid flow, temperature, or cleaning efficiency. The basket seat and bridge are passive Sci-Sim adapters fixed to the basket. See [substrate handling](SUBSTRATE_HANDLING.md) for the blade CAD, the tray layout and test coverage.

## Run the default cleaning station

```bash
sci-sim demo --task slide_cleaning --robot ur7e --seed 42
sci-sim render --task slide_cleaning --layout single --seed 42 --output outputs/slide_cleaning.png
```

## Source and license

ChemLab-Assets by Zirui Song, Jiadong Zhang, Jiahao Zhang, Xiaosong Ma, Xiaojun Chang and Xiuying Chen, dataset release 1.5.0. Source asset files are licensed CC BY-NC 4.0. Attribution and license metadata are in `src/sci_sim/resources/bundled_assets/instruments/third_party/ChemLab-Assets/`. Local URDF, carrier and collision adaptations are documented in `src/sci_sim/resources/bundled_assets/instruments/CHEMLAB_ASSETS.md`.
