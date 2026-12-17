# Third-party components

Robot meshes are downloaded on demand, not claimed as original project assets.
Keep all LICENSE, NOTICE and attribution files in `assets/upstream/` when redistributing.

- Universal Robots ROS2 Description, pinned commit `0eb1a861f7772fceb38510d90fa2f98ec668070c`: upstream licenses apply separately to code and meshes. See its retained LICENSE files.
- ManiSkill-XArm6 v0.1.1: xArm6 and Robotiq geometry; see retained upstream licenses.
- ManiSkill 3.0.1: packaged Panda geometry and agent interfaces. `robots.py` adapts the Robotiq closure constraint coordinates from ManiSkill's `XArm6Robotiq` (Apache-2.0 project). Upstream traces these coordinates to its CVPR 2022 tutorial.
- Instrument names identify reference products. Procedural approximations are not vendor CAD, endorsed digital twins, or certified operating models.
- Default instrument visuals are reconstructed from the user-provided AtomBridge project's MJCF and OBJ/PNG assets: `vortex_mixer_genie_2`, `thermal_cycler_biorad_c1000`, and `centrifuge_eppendorf_5430`. Generated GLBs embed the original appearance and textures; they are local derived assets, not original Sci-Sim or manufacturer-certified CAD. Source-relative file names and SHA256 hashes are recorded in `src/sci_sim/resources/bundled_assets/instruments/manifest.json`. The existing derived copies are now bundled for standalone deployment; no original source checkout or plugins are required. No instrument redistribution license was recorded at import time; bundling does not grant additional redistribution rights.
- The cabinet/cylindrical T-support geometry in `scene.py` and the 45-degree end-cut mesh in `stand_geometry.py` were built for this project from the user's photograph and subsequent shape corrections, with assumed dimensions documented in README. The photograph is a shape reference, not a dimensional engineering drawing.
- PCR plate and tube visuals in `src/sci_sim/resources/bundled_assets/labware/` are local derivatives of AtomBridge container meshes, fitted to documented benchmark collision dimensions. Source paths and hashes are in `src/sci_sim/resources/bundled_assets/labware/manifest.json`; these bundled files carry no new redistribution permission. Racks, guide sleeves and the plate nest are procedural task fixtures.

Software dependencies keep their own licenses. This file does not grant rights beyond those licenses.

## PASCAL substrate gripper insert

The file `src/sci_sim/resources/bundled_assets/labware/pascal/20210630_1mm_Finger.STL`
is an unmodified copy of the Fenning Research Group PASCAL project's
[1 mm Finger](https://github.com/fenning-research-group/PASCAL/blob/c4e8273edef5a81b116f31ac1637f1bedcf8220e/3DP/Grippers/v2%20Linear%20Shafts/20210630%201mm%20Finger.STL)
at revision `c4e8273edef5a81b116f31ac1637f1bedcf8220e`. Copyright (c) 2020 rishi.
The MIT license text accompanies the STL in `pascal/LICENSE` and is copied beside
the cached URDF insert. The mounting block, countersunk fasteners and tray meshes
are local designs. See [the handling notes](docs/SUBSTRATE_HANDLING.md).

## Upright glass and UV/ozone models

The circular carrier is an original procedural approximation based on two
user-supplied photographs. The comb, tall beaker and UV enclosure were built
locally using public product specifications and operating instructions.
See [model references and assumptions](docs/RACK_UV.md) for Ossila E102,
Borosil 1070024 and Novascan PSD-UV4. Source photographs, vendor brochures
and manual pages are not distributed. No manufacturer CAD or additional
licence to redistribute third-party materials is implied. The ChemLab basket,
ultrasonic bath, oven and coater retain their original [asset notices](src/sci_sim/resources/bundled_assets/instruments/CHEMLAB_ASSETS.md).
