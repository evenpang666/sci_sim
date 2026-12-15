# Ossila spin coating demonstration

Task ID: `spin_coating`
Gym environment: `SciSim-SpinCoating-v0`

The scene uses the MBZUAI ChemLab-Assets Ossila Spin Coater Standard V3 model pinned at revision `3b67020dcccb22e60be3235f32b39d03da5959ab`. The source mesh, URDF, panel UI description, geometry manifest, collision proxies and interaction contract are bundled under `src/sci_sim/resources/bundled_assets/instruments/ossila_spincoater/`. The task-only `model.sim.urdf` uses a continuous chuck joint and removes the substrate link so the robot can load and retrieve it; the source `model.urdf` remains unmodified. After loading, the runtime records the substrate-to-chuck relative pose and explicitly follows the chuck while spinning. Contact friction is not used as the rotation mechanism.

The station uses the same BINDER FD 56 forced-convection drying-oven asset as the cleaning scene. It is a full enclosed oven with a hinged door, lower/upper racks and R4 controller; the source `model.urdf` and collision proxies are bundled under `instruments/binder_fd056/`. The Ossila unit, source holder and target holder remain arranged along the front row, while the oven occupies the rear-left. The current Ossila expert trajectory still focuses on the coater; oven door/panel manipulation is exposed by the adapter but requires a separate validated transfer trajectory.

## Substrate input/output holder

The Ossila task uses a dedicated shallow square-substrate cassette for both `source_rack` and `target_rack`. It is not the generic round-hole tube rack. The Elmasonic scene now uses the same 25 mm square substrate geometry, so the stage boundary is a substrate transfer rather than a long-slide-to-square-substrate conversion.

The design is a Sci-Sim handling approximation informed by the Ossila Standard Spin Coater product page and manual references, which show interchangeable polypropylene/PTFE multi-substrate chucks and square substrates being placed directly into the chuck. The holder is therefore modeled as a low solvent-resistant bench cassette rather than as a vendor accessory claim. It has three 25 mm-class horizontal pockets, a flat support floor, raised rear/side stops, and low segmented front lips. The substrate remains a separate dynamic actor so the robot can remove one square piece at a time.

The source references used for this adaptation are:

- Ossila Standard Spin Coater product page: `https://www.ossila.com/products/spin-coater?variant=10683976385`
- Ossila Standard Version 3 manual: `https://downloads.ossila.com/manuals/spin-coater.pdf`
- The local geometry manifest's chuck reference and 25 × 25 mm substrate entry remain the dimensional source for the instrument model.

The holder geometry is implemented in `src/sci_sim/resources/bundled_assets/labware/model.py` as `draw_substrate_rack()`, with dimensions and slot height in `labware/geometry.py`. Its collision is deliberately made from simple boxes; the visual rack does not replace the substrate's own collision or task-level pose checks.

The hotplate has a separate task-level process adapter. A substrate is considered loaded when it is stably placed on the heating-plate datum, and the adapter exposes native `hotplate_*` facts plus the old `oven_*` aliases for compatibility with the unfinished Ossila controller. The default setpoint is `120 °C`, matching the common Ossila PEDOT:PSS post-spin hotplate example; the thermal response and dwell are deterministic process proxies, not calibrated heat transfer, solvent evaporation, or film-thickness models. The physical power switch and temperature key are reserved as future start/stop contacts, but the Xbox and expert interaction path is intentionally not retuned in this layout pass.

## Demonstration sequence

1. Open the lid and place the square substrate on the chuck.
2. Pick up the pipette from its two-saddle stand and position it above the substrate to dispense the demonstration sample; return it to the stand.
3. Tap the minimum panel protocol in order: `key_menu_0` rising edge, then `key_menu_1` rising edge. Close the lid and press Start.
4. Wait for the timed spin cycle, open the lid and place the substrate in the output rack.

Success requires a substrate on the chuck, a pipette tip at the source and above the sample for the required dwell, the ordered panel protocol, a powered unit, a closed lid during the cycle, measured chuck motion, substrate-follow error within tolerance, a completed run and the substrate returned to the output rack. A held key emits one panel event until released. Dropping an object, inter-arm collision, opening the lid, pressing Stop or losing power during the cycle remains a failure.

The liquid dose and run are task-state proxies. The task does not claim validated fluid dynamics, film thickness, or a scientifically validated recipe. The dataset solvent templates report reference properties and explicitly provide no measured spin-coating curves. The panel adapter intentionally implements only the minimum ordered protocol needed by this task, not the complete user/program/step editor.

## Run

```bash
sci-sim demo --task spin_coating --robot ur7e --seed 42
sci-sim render --task spin_coating --layout single --seed 42 --output outputs/spin_coating.png
```

## Source and license

ChemLab-Assets by Zirui Song, Jiadong Zhang, Jiahao Zhang, Xiaosong Ma, Xiaojun Chang and Xiuying Chen, dataset release 1.5.0. Source asset files are licensed CC BY-NC 4.0. Attribution and license metadata are in `src/sci_sim/resources/bundled_assets/instruments/third_party/ChemLab-Assets/`. Local URDF, substrate and collision adaptations are documented in `src/sci_sim/resources/bundled_assets/instruments/CHEMLAB_ASSETS.md`.
