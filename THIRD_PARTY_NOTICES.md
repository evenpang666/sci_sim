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
- LubanCat-4 board assets in `src/sci_sim/resources/bundled_assets/instruments/lubancat4/` derive from official Embedfire (野火电子) STEP and DXF downloads retrieved on 2026-12-16. The target revision is `EBF410116V1R2_20251107`, but the STEP PCB part is named `LubanCat 4-PCB-20230612`, the R1/R2 directories reuse identical STEP bytes, and the selected independent underside DXF still says `EBF410116V1R1` / `20241026`. The larger archive's identically hashed TOP/BOT DXF filenames were inspected: both contain only top-side layers, not a combined two-sided drawing. These local derivatives are provisional review assets, not a manufacturer-certified or revision-exact digital twin. Source URLs, file hashes, known differences and a consistency matrix are recorded in the fixture's `sources.json`; its README documents editing the retained Blender sources and the export conventions.
- Embedfire's official copyright page reserves the project's copyright. No explicit redistribution license for the downloaded board CAD or derived board meshes/silk artwork has been established. Original sources and intermediate caches remain in the ignored local reference directory. Local implementation and engineering review continue while this provenance gap is recorded; sharing or publishing the CAD-derived deliverables requires clarification of applicable rights. This is not a legal authorization finding, and bundling or generating a derivative supplies no new permission. The two USB-C-sized operating plugs are original procedural models; their geometry, estimated physical properties and independent collision proxies are documented separately in `asset_contract.json`. Their original status does not change the rights in the official board sources.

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
