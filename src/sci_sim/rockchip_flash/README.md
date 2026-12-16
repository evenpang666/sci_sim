# Independent LubanCat-4 runtime

`runtime.py` uses only the board's `asset_contract.json`, common scene primitives,
SAPIEN, and this package's `state.py`. It does not import the old FPGA fixture,
state, feedback or expert workflow. Deleting the old task therefore does not
remove this task's model or process implementation.

The scene contains a free board, two free rigid plugs, an open test tray, source
tray, separate pass/fail trays, cable rests, and a separate host-side upgrade key.
The workbench additionally loads an original shallow guide nest with opposing 23 mm extraction openings and an open connector side. Its editable source, visual GLB, independent convex pieces and dimensions are in the LubanCat-4 asset directory. It assists placement but has no reliable passive capture guarantee; see docs/LUBANCAT4_TEST_NEST.md.

The source tray and workbench use four open 12 mm collars around the actual mounting holes to support the PCB clear of bottom components. Collar dimensions are original fixture design assumptions. The board origin is the contract's PCB centre. Socket positions are outer mouth
centres, so the seated foremost tip target is mouth minus outward axis times
insertion depth. No update function snaps board or plug actors into position.
Only `reset_station` assigns rigid object poses. Cables, screen labels, screen
texture and LED overlays are collision-free feedback actors.

`measure_facts` uses actual actor poses, physical contact points, velocity and
robot grasp detection. A connection requires actual board/plug contact
(separation at most 5 micrometres or impulse above 1e-8 N s), the correct insertion
depth, axial alignment within 8 degrees, and the recorded transverse orientation.
Speculative PhysX contacts at a positive gap do not count. A perfectly centred
held plug may occupy the mating envelope while still lacking mechanical contact;
the local tests separately record the real supporting contact after release. MR requires
an actual fingertip contact in the real board's MR collision region. The host
upgrade key is a different collision object. Sorting requires the whole PCB
footprint inside its tray with upright orientation and real supporting contact.
The state machine additionally requires continuous stability and release.

Default numerical thresholds are implementation tolerances, not manufacturer
measurements. Contract `lateral_tolerance_m` and `axial_tolerance_m` may explicitly
override the mating predicate. The runtime never widens geometric colliders to
make a predicate pass. Default friction is a documented simulation estimate
(static 0.55, dynamic 0.45, restitution 0), used only when the asset contract does
not specify friction. Dynamic actor damping is 0.15; solver settings are 16
position and 4 velocity iterations. Contact offsets are 0.15 mm, rest offset 0.

PWR stays on while powered. SYS stays off until final boot success, then displays two pulses per second during [0,.12) and [.24,.36); these exact durations are visual proxy timings. Earlier SYS patterns are not simulated.

The official workflow's recognition, flash duration, first boot, automatic
reboot, final system result and LEDs are deterministic simulation proxies.
`rockchip_scenario` selects `success`, `not_recognized`, `flash_failure`, or
`boot_failure` and is recorded in configuration and task state. A device failure
correctly disconnected and sorted into the fail area is successful task handling.
`demo` and automatic `collect` are explicitly unsupported without an expert.

Useful commands, from the repository root:

```sh
PYTHONPATH=src .venv/bin/python scripts/validate_rockchip_state.py
PYTHONPATH=src .venv/bin/python scripts/validate_rockchip_runtime.py --output .agents/validation/rockchip-runtime
PYTHONPATH=src .venv/bin/python scripts/validate_rockchip_contacts.py --output .agents/validation/rockchip-contacts
PYTHONPATH=src .venv/bin/python scripts/validate_rockchip_contacts.py --action usb --socket power --output .agents/validation/rockchip-wrong-port
PYTHONPATH=src .venv/bin/python scripts/validate_scenes.py --physics-only --task rockchip_flash --seed 42 --steps 100 --output .agents/validation/rockchip-scene
PYTHONPATH=src .venv/bin/python -m sci_sim.cli view --task rockchip_flash
```

The runtime validator reports asset loading, reset consistency, collision-free
feedback invariants and separate 10-second source-tray and workbench rest drift after settling, complete loaded task triangle budget (excluding robot/table), and collision-file/contract agreement. It explicitly does
not claim grasp, insertion, button press or expert execution. The state validator
covers deterministic logical paths only. Physical operation evidence must be
collected separately; assigning a test pose is not an executed insertion.

The separate contact validator executes a physical two-pad board grasp/lift/release,
both plug insertion/release/regrasp/withdrawal operations, and an MR contact press.
It also verifies the separate host Start key using a compliant dynamic laboratory
tip substituted for one diagnostic fingertip reference, then restores it. The
production fact query records press/release edges while MR remains false; this
does not establish the actual UR7e fingertip path.
It uses initial diagnostic placement, followed by kinematic laboratory probes and
actual dynamic body motion. Connection retention is measured for 10 seconds after
probe release. It records pair contact forces, penetration, pose trajectories,
seed and asset hashes. These probes do not establish UR7e reachability, connector
detent forces, switch travel or a complete task episode. The runtime validator
also checks all four board-result/tray routing pairs using actual supporting
contacts from separate diagnostic placements; those are not robot transfers.
