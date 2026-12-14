# Elmasonic S60H slide cleaning demonstration

Task ID: `slide_cleaning`
Gym environment: `SciSim-SlideCleaning-v0`

The scene uses the MBZUAI ChemLab-Assets Elmasonic S60H model pinned at revision `3b67020dcccb22e60be3235f32b39d03da5959ab`, plus the same BINDER FD 56 forced-convection drying-oven asset used by `spin_coating`. The source mesh, URDF, geometry manifest, collision proxies and interaction contract are bundled under `src/sci_sim/resources/bundled_assets/instruments/elmasonic_s60h/` and `instruments/binder_fd056/`. The source `model.urdf` remains unmodified. The local `model.sim.urdf` omits the optional removable cover and fixed basket; the task creates both as independent rigid bodies. GLB component meshes are extracted by `scripts/build_elmasonic_task_parts.py`, while simplified collision proxies support grasping and contact.

## Demonstration sequence

1. Grasp the cover handle, remove the cover from the bath and park it on the clear tabletop area behind the instrument.
2. Pick up the 25 mm square substrate and place it into the basket.
3. Pick up the loaded basket and place it in the bath.
4. Retrieve the cover from its parking area and place it back on the bath; press Start and wait for the task timer.
5. Remove and park the cover again, remove the basket, retrieve the square substrate and place it in the output rack. The next scene loads the same substrate specification from the FD 56 lower rack into the Ossila chuck.

Success requires the substrate to be loaded, the basket to be placed in the bath, the cover to be seated during the run, a completed timed cycle, and the substrate returned to the output rack. The cover and basket must remain stable when released. Dropping an object or inter-arm collision remains a failure. The FD 56 is present as the stage-1 drying destination; its detailed door/panel expert trajectory is not yet part of this cleaning demo.

The run timer is an operation demonstration proxy. It does not simulate acoustic fields, cavitation, liquid flow, temperature, or cleaning efficiency. The square-substrate handling and basket grasp rails are Sci-Sim handling adapters. The shared FD 56 process is a timed temperature proxy, not a CFD, humidity, evaporation or solvent-safety model.

## Run

```bash
sci-sim demo --task slide_cleaning --robot ur7e --seed 42
sci-sim render --task slide_cleaning --layout single --seed 42 --output outputs/slide_cleaning.png
```

## Source and license

ChemLab-Assets by Zirui Song, Jiadong Zhang, Jiahao Zhang, Xiaosong Ma, Xiaojun Chang and Xiuying Chen, dataset release 1.5.0. Source asset files are licensed CC BY-NC 4.0. Attribution and license metadata are in `src/sci_sim/resources/bundled_assets/instruments/third_party/ChemLab-Assets/`. Local URDF, carrier and collision adaptations are documented in `src/sci_sim/resources/bundled_assets/instruments/CHEMLAB_ASSETS.md`.
