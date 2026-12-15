# Ossila spin coating demonstration

Task ID: `ossila_coating`
Gym environment: `SciSim-OssilaCoating-v0`

The scene uses the MBZUAI ChemLab-Assets Ossila Spin Coater Standard V3 model pinned at revision `3b67020dcccb22e60be3235f32b39d03da5959ab`. The source mesh, URDF, panel UI description, geometry manifest, collision proxies and interaction contract are bundled under `src/sci_sim/resources/bundled_assets/instruments/ossila_spincoater/`. `model.sim.urdf` separates the substrate from the chuck so the robot can load and retrieve it; the source `model.urdf` remains unmodified.

The station also includes the BINDER VD 56 vacuum drying chamber from the same pinned ChemLab-Assets revision. It uses the source `model.urdf`, including the front door and vacuum/vent valve joints. The oven is rotated 90° so the door opens across the table instead of past its front edge. The layout sampler reserves its rotated 461 × 638 mm footprint and a conservative 620 × 740 mm door-sweep area, then places the Ossila unit and input/output racks to the right. It checks these bounds against the 1.40 × 0.90 m table and rejects overlaps. The current expert sequence does not transfer the substrate into the oven: the oven is present as a scene asset, while vacuum generation, heating, and drying remain unmodeled.

## Demonstration sequence

1. Open the lid and place the square substrate on the chuck.
2. Pick up the pipette and position it above the substrate to dispense the demonstration sample; return it to its upright holder.
3. Tap two program keys, close the lid and press Start.
4. Wait for the timed spin cycle, open the lid and place the substrate in the output rack.

Success requires a substrate on the chuck, a pipette dispense gesture, return of the pipette to its holder, two panel key contacts, a closed lid during the cycle, a completed run and the substrate returned to the output rack. Dropping an object or inter-arm collision remains a failure.

The liquid dose and run are task-state proxies. The task does not claim validated fluid dynamics, film thickness, or a scientifically validated recipe. The dataset solvent templates report reference properties and explicitly provide no measured spin-coating curves.

## Run

```bash
sci-sim demo --task ossila_coating --robot ur7e --seed 42
sci-sim render --task ossila_coating --layout single --seed 42 --output outputs/ossila_coating.png
```

## Source and license

ChemLab-Assets by Zirui Song, Jiadong Zhang, Jiahao Zhang, Xiaosong Ma, Xiaojun Chang and Xiuying Chen, dataset release 1.5.0. Source asset files are licensed CC BY-NC 4.0. Attribution and license metadata are in `src/sci_sim/resources/bundled_assets/instruments/third_party/ChemLab-Assets/`. Local URDF, substrate and collision adaptations are documented in `src/sci_sim/resources/bundled_assets/instruments/CHEMLAB_ASSETS.md`.
