# Asset Architecture

`src/sci_sim/resources/bundled_assets/` is the canonical location for versioned
laboratory models, their source meshes, and model-specific Python behavior.

| Directory | Contents |
| --- | --- |
| `instruments/` | Bundled instrument/device meshes and metadata, including the LubanCat-4 board and its task tooling; instrument assembly, animation, display, and procedural station modules |
| `labware/` | Consumable meshes, geometry, common labware builders, slide-cleaning and drying station modules |
| `furniture/` | Table and robot-support assembly and crossbar geometry |
| `fixtures/` | FPGA test-fixture model and interaction module |

`src/sci_sim/asset_runtime/` contains shared SAPIEN primitives and reusable
geometry helpers. `scene.py` owns the `Station` contract and scene composition.
It still contains procedural fallback construction for Vortex, T100, and 5425.
Top-level asset-related modules remain import-compatible forwarding modules.
`assets/` remains the writable location for downloaded robot descriptions and
rebuildable runtime caches.

Instrument and labware manifests continue to select local data overrides. The
Python implementation always comes from the installed package. The
`prepare-instruments` command copies data and manifests while excluding Python
modules. Legacy flat labware mesh paths remain supported.

Construction dimensions, collision shapes, link names, joint ordering,
interaction points, and task success logic are behavior contracts. Asset
changes require scene reset and physics checks. Do not interpret display-only
animation as physical motion or alter task success predicates to compensate for
asset changes.

Some procedural station modules still combine model construction with task
facts and expert operations. This migration relocated those modules without
changing their function bodies. A later task-adapter extraction should preserve
the current function signatures and task behavior.

The current migration preserves GLB, OBJ, and JSON data byte-for-byte. It does
not add URDF assets or convert existing meshes. Top-level `assets/robots/`,
`assets/upstream/`, generated caches, and robot download behavior are outside
this asset migration.

## Migration Verification

The directory migration is accepted when package resources resolve from an
installed wheel, legacy top-level Python imports continue to work, writable
asset preparation copies data without Python modules, scene layouts reset, and
existing task behavior remains stable. The checks completed for this migration
are:

- `scripts/validate_asset_layout.py` passes for compatibility imports, package
  data selection, and the preparation command.
- The built wheel loads its Python modules and GLB/OBJ data outside the source
  checkout.
- 48 bundled-asset static-physics cases pass across `ur7e`, `ur5e`, `franka`,
  and `xarm6`, six tasks, and seeds 42 and 43. Each case runs 100 hold-action
  steps, stays below 25 mm object drift, and avoids a task failure.
- All six tasks pass the four-camera RGB-D checks on `ur7e` with seed 42. RGB
  images are nonblank, every camera has more than 1% valid depth, and maximum
  object drift is about 1 mm. Results are in the local ignored directory
  `.agents/validation/refactor-final/render/`.
- Twelve expert trajectories across six tasks and seeds 42 and 43 match the
  pre-migration baseline in success state, step count, and object positions.
  The thermal-cycler trajectory fails in both baseline and migrated code at the
  same step count, so this is a regression comparison rather than a successful
  task completion claim.

These checks establish packaging and behavior preservation for the tested
configurations. They do not establish physical fidelity, parameter accuracy,
visual equivalence across renderers, or successful performance for all seeds.
Procedural fallback models for Vortex, T100, and 5425 remain in `scene.py`.
Separating procedural station construction from task-specific facts and expert
operations remains a follow-up architecture task. No GLB-to-URDF/STL conversion
or new mass, inertia, or friction estimates are part of this migration.

LubanCat-4 data lives in `instruments/lubancat4/`; its independent process adapter
and state live in `src/sci_sim/rockchip_flash/`. Editable `.blend` projects, runtime
meshes, textures, collision definitions, and provenance are versioned. One-off
model construction scripts, validation output, and pre-rendered previews are kept
in the maintainer's local archive. Validation commands write fresh reports to a
caller-selected output directory.
