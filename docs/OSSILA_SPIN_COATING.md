# Ossila spin coating demonstration

Task ID: `ossila_coating`
Gym environment: `SciSim-OssilaCoating-v0`

The scene uses the MBZUAI ChemLab-Assets Ossila Spin Coater Standard V3 model pinned at revision `3b67020dcccb22e60be3235f32b39d03da5959ab`. The source mesh, URDF, panel UI description, geometry manifest, collision proxies and interaction contract are bundled under `src/sci_sim/resources/bundled_assets/instruments/ossila_spincoater/`. The task-only `model.sim.urdf` uses a continuous chuck joint and removes the substrate link so the robot can load and retrieve it; the source `model.urdf` remains unmodified. After loading, the runtime records the substrate-to-chuck relative pose and explicitly follows the chuck while spinning. Contact friction is not used as the rotation mechanism.

The station also includes the BINDER VD 56 vacuum drying chamber from the same pinned ChemLab-Assets revision. It uses the source `model.urdf`, including the front door and vacuum/vent valve joints, and remains in the planning collision scene. The oven is rotated 90° so the door opens across the table instead of past its front edge. The layout sampler reserves its rotated 461 × 638 mm footprint and a conservative 620 × 740 mm door-sweep area, then places the Ossila unit and input/output racks to the right. The Ossila-near right arm handles the lid and substrate; the other arm handles the pipette and panel.

The VD 56 now has a separate task-level process adapter. Its door is manually operable, the substrate actor can be recognized on the lower shelf, and the runtime exposes `oven_door_open`, `oven_door_closed`, `oven_sample_loaded`, `oven_power_on`, `oven_pump_connected`, `oven_ready`, `oven_running`, `oven_process_complete`, temperature, pressure, and a failure reason through `Facts`. A configured run requires power, a closed door, a loaded and released substrate, and (for vacuum mode) an explicitly connected external pump. Opening the door, removing the sample, losing power, or losing the pump aborts the run. The two outer collision regions of the source control-button link are adapted as rising-edge Stop/Start contacts; the complete five-key RD4 menu is not inferred from the aggregate source link. Temperature and pressure are deterministic process proxies for task validation; they are not calibrated heater, vacuum, CFD, evaporation, or film-thickness models. A controller or future robot task can configure the runtime (`configure_drying_oven`) and then use the physical Start/Stop contact regions, or call the explicit command boundary (`start_drying_oven`, `stop_drying_oven`) when it owns the panel protocol.

## Demonstration sequence

1. Open the lid and place the square substrate on the chuck.
2. Pick up the pipette and position it above the substrate to dispense the demonstration sample; return it to the output area.
3. Tap the minimum panel protocol in order: `key_menu_0` rising edge, then `key_menu_1` rising edge. Close the lid and press Start.
4. Wait for the timed spin cycle, open the lid and place the substrate in the output rack.

Success requires a substrate on the chuck, a pipette tip at the source and above the sample for the required dwell, the ordered panel protocol, a powered unit, a closed lid during the cycle, measured chuck motion, substrate-follow error within tolerance, a completed run and the substrate returned to the output rack. A held key emits one panel event until released. Dropping an object, inter-arm collision, opening the lid, pressing Stop or losing power during the cycle remains a failure.

The liquid dose and run are task-state proxies. The task does not claim validated fluid dynamics, film thickness, or a scientifically validated recipe. The dataset solvent templates report reference properties and explicitly provide no measured spin-coating curves. The panel adapter intentionally implements only the minimum ordered protocol needed by this task, not the complete user/program/step editor.

## Run

```bash
sci-sim demo --task ossila_coating --robot ur7e --seed 42
sci-sim render --task ossila_coating --layout single --seed 42 --output outputs/ossila_coating.png
```

## Source and license

ChemLab-Assets by Zirui Song, Jiadong Zhang, Jiahao Zhang, Xiaosong Ma, Xiaojun Chang and Xiuying Chen, dataset release 1.5.0. Source asset files are licensed CC BY-NC 4.0. Attribution and license metadata are in `src/sci_sim/resources/bundled_assets/instruments/third_party/ChemLab-Assets/`. Local URDF, substrate and collision adaptations are documented in `src/sci_sim/resources/bundled_assets/instruments/CHEMLAB_ASSETS.md`.
