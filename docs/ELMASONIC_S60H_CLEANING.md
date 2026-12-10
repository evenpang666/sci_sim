# Elmasonic S60H slide cleaning demonstration

Task ID: `elmasonic_cleaning`
Gym environment: `SciSim-ElmasonicCleaning-v0`

The scene uses the MBZUAI ChemLab-Assets Elmasonic S60H model pinned at revision `3b67020dcccb22e60be3235f32b39d03da5959ab`. The source mesh, URDF, geometry manifest, collision proxies and interaction contract are bundled under `src/sci_sim/resources/bundled_assets/instruments/elmasonic_s60h/`. `model.sim.urdf` is a local adapter that makes the basket a separately handled object; the source `model.urdf` remains unmodified.

## Demonstration sequence

1. Open the sliding cover.
2. Pick up the slide carrier and place it into the basket.
3. Pick up the loaded basket and place it in the bath.
4. Close the cover, press Start and wait for the task timer.
5. Open the cover, remove the basket, retrieve the carrier and place it in the output rack.

Success requires the carrier to be loaded, the basket to be placed in the bath, the cover to be closed during the run, a completed timed cycle, and the carrier returned to the output rack. Dropping an object or inter-arm collision remains a failure.

The run timer is an operation demonstration proxy. It does not simulate acoustic fields, cavitation, liquid flow, temperature, or cleaning efficiency. The slide carrier and basket grasp rails are Sci-Sim handling adapters.

## Run

```bash
sci-sim demo --task elmasonic_cleaning --robot ur7e --seed 42
sci-sim render --task elmasonic_cleaning --layout single --seed 42 --output outputs/elmasonic_cleaning.png
```

## Source and license

ChemLab-Assets by Zirui Song, Jiadong Zhang, Jiahao Zhang, Xiaosong Ma, Xiaojun Chang and Xiuying Chen, dataset release 1.5.0. Source asset files are licensed CC BY-NC 4.0. Attribution and license metadata are in `src/sci_sim/resources/bundled_assets/instruments/third_party/ChemLab-Assets/`. Local URDF, carrier and collision adaptations are documented in `src/sci_sim/resources/bundled_assets/instruments/CHEMLAB_ASSETS.md`.
