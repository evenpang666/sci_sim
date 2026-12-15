"""Task progression is driven solely by measured scene facts, once per control step."""
from dataclasses import asdict, dataclass


@dataclass
class Facts:
    grasped: bool = False
    on_mixer: bool = False
    placed: bool = False
    lid_open: bool = False
    lid_closed: bool = False
    lid_locked: bool = False
    lid_unlocked: bool = False
    lid_contact: bool = False
    loaded: bool = False
    balanced: bool = False
    button_contact: bool = False
    open_button_contact: bool = False
    dropped: bool = False
    robot_collision: bool = False
    released: bool = False
    stable: bool = False
    knob_tightened: bool = False
    rack_in_beaker: bool = False
    beaker_in_cleaner: bool = False
    beaker_on_table: bool = False
    rack_on_table: bool = False
    water_ready: bool = False
    tip_immersed: bool = False
    tip_over_slide: bool = False
    pipette_returned: bool = False
    spinning: bool = False
    dryer_open: bool = False
    dryer_closed: bool = False
    beaker_in_dryer: bool = False
    flash_lid_open: bool = False
    flash_lid_closed: bool = False
    flash_loaded: bool = False
    flash_button_contact: bool = False
    chip_seated: bool = False
    power_connected: bool = False
    jtag_connected: bool = False
    power_button_contact: bool = False
    program_button_contact: bool = False
    rack_in_basket: bool = False
    basket_in_bath: bool = False
    basket_on_table: bool = False
    cover_open: bool = False
    cover_closed: bool = False
    cleaned: bool = False
    substrate_on_chuck: bool = False
    tip_over_sample: bool = False
    menu_contact: bool = False
    stop_contact: bool = False
    substrate_target: bool = False
    carrier_target: bool = False
    pipette_at_source: bool = False
    plate_aligned: bool = False
    matched_well_count: int = 0
    unmatched_well_count: int = 0
    wrong_socket_contact_count: int = 0
    socket_contact_count: int = 0
    bottom_contact_count: int = 0
    max_well_xy_error_m: float = 0.0
    plate_seat_depth_m: float = 0.0
    power_on: bool = False
    start_contact: bool = False
    menu_key_edges: tuple = ()
    chuck_angle: float = 0.0
    chuck_speed: float = 0.0
    chuck_motion_valid: bool = False
    substrate_following: bool = False
    substrate_follow_error: float = 0.0
    rotor_stopped: bool = False
    oven_door_open: bool = False
    oven_door_closed: bool = False
    oven_sample_loaded: bool = False
    oven_power_on: bool = False
    oven_pump_connected: bool = False
    oven_start_contact: bool = False
    oven_stop_contact: bool = False
    oven_start_edge: bool = False
    oven_stop_edge: bool = False
    oven_ready: bool = False
    oven_running: bool = False
    oven_process_complete: bool = False
    oven_temperature_c: float = 25.0
    oven_pressure_kpa: float = 101.3
    oven_failure_reason: str = ""
    hotplate_sample_loaded: bool = False
    hotplate_power_on: bool = False
    hotplate_start_contact: bool = False
    hotplate_stop_contact: bool = False
    hotplate_start_edge: bool = False
    hotplate_stop_edge: bool = False
    hotplate_ready: bool = False
    hotplate_running: bool = False
    hotplate_process_complete: bool = False
    hotplate_temperature_c: float = 25.0
    hotplate_setpoint_c: float = 80.0
    hotplate_failure_reason: str = ""


@dataclass
class TaskState:
    task: str
    mix_required: float = 2
    run_required: float = 2
    mix_dwell: float = 0
    has_mixed: bool = False
    has_opened: bool = False
    has_unlocked: bool = False
    has_loaded: bool = False
    running: bool = False
    run_dwell: float = 0
    settle_dwell: float = 0
    success: bool = False
    failed: bool = False
    failure_reason: str = ""
    phase: str = "approach"
    has_rack_loaded: bool = False
    has_beaker_loaded: bool = False
    has_cleaned: bool = False
    has_beaker_returned: bool = False
    has_aspirated: bool = False
    has_dispensed: bool = False
    has_pipette_returned: bool = False
    aspirate_dwell: float = 0
    dispense_dwell: float = 0
    drop_age: float = 0
    dose_count: int = 0
    has_dryer_opened: bool = False
    has_dryer_loaded: bool = False
    has_spun: bool = False
    has_spin_reopened: bool = False
    has_flash_opened: bool = False
    has_flash_loaded: bool = False
    flash_running: bool = False
    flash_dwell: float = 0
    flash_required: float = 2
    powered: bool = False
    configuring: bool = False
    configured: bool = False
    configure_dwell: float = 0
    configure_required: float = 1
    has_tested: bool = False
    previous_power_contact: bool = False
    previous_program_contact: bool = False
    previous_test_contact: bool = False
    has_basket_loaded: bool = False
    has_basket_returned: bool = False
    has_substrate_loaded: bool = False
    has_configured: bool = False
    config_taps: int = 0
    previous_menu_contact: bool = False
<<<<<<< HEAD
=======
    previous_start_contact: bool = False
    config_sequence_index: int = 0
    spin_invalid_dwell: float = 0.0

    def __post_init__(self):
        # The task decision is that reset represents an already powered unit;
        # the hard rear switch is still exposed through Facts.power_on.
        if self.task == "spin_coating":
            self.powered = True
>>>>>>> 15ecca81efc9f8b2c85f5b4b165a1601e5785f2b

    def update(self, facts: Facts, dt: float):
        self._advance(facts, dt)
        # Terminal states must not leave motors or running indicators latched.
        if self.failed or self.success:
            self.running = self.flash_running = self.configuring = False
        if self.failed and self.task == 'fpga_test':
            self.powered = self.configured = False

    def _advance(self, facts: Facts, dt: float):
        if self.failed or self.success:
            return
        if facts.dropped or facts.robot_collision:
            self.failed = True
            self.failure_reason = "object_dropped" if facts.dropped else "inter_arm_collision"
            return
        if self.task == "fpga_test":
            complete = self._update_fpga(facts, dt)
        elif self.task == "mix_transfer":
            self.mix_dwell = self.mix_dwell + dt if facts.grasped and facts.on_mixer else 0
            self.has_mixed |= self.mix_dwell >= self.mix_required
            self.phase = "place" if self.has_mixed else "mix" if facts.grasped else "grasp"
            complete = self.has_mixed and facts.placed and facts.released and facts.stable
        elif self.task == "slide_cleaning":
            # For Elmasonic, open means the detached cover is parked; closed means it is seated.
            self.has_rack_loaded |= facts.rack_in_basket and facts.released and facts.stable
            ready = self.has_rack_loaded and facts.rack_in_basket and facts.basket_in_bath
            self.has_basket_loaded |= ready and facts.cover_open and facts.released and facts.stable
            if self.running and not self.has_cleaned:
                if not ready or not facts.cover_closed:
                    self.failed, self.failure_reason = True, "cleaning_load_or_cover_changed_during_run"
                    return
                self.run_dwell += dt
                if self.run_dwell >= self.run_required:
                    self.has_cleaned = True
                    self.running = False
            elif self.has_basket_loaded and ready and facts.cover_closed and facts.button_contact:
                self.running = True
            self.has_basket_returned |= self.has_cleaned and facts.basket_on_table and facts.released and facts.stable
            self.phase = (
                "retrieve_carrier" if self.has_basket_returned else
                "remove_cover" if self.has_cleaned and not facts.cover_open and not facts.basket_on_table else
                "return_basket" if self.has_cleaned else
                "clean" if self.running else
                "start_cleaning" if self.has_basket_loaded and facts.cover_closed else
                "replace_cover" if self.has_basket_loaded else
                "load_bath" if self.has_rack_loaded else
                "load_carrier" if facts.cover_open else "remove_cover"
            )
            complete = self.has_cleaned and self.has_basket_returned and facts.carrier_target and facts.released and facts.stable
        elif self.task == "spin_coating":
            self.has_opened |= facts.lid_open
            self.has_substrate_loaded |= self.has_opened and facts.lid_open and facts.substrate_on_chuck and facts.released
            self.has_loaded = self.has_substrate_loaded
<<<<<<< HEAD
            self.has_aspirated |= self.has_loaded and facts.pipette_at_source
            self.has_dispensed |= self.has_aspirated and facts.tip_over_sample and facts.substrate_on_chuck
            self.has_pipette_returned |= self.has_dispensed and facts.pipette_returned
            if self.has_pipette_returned and facts.menu_contact and not self.previous_menu_contact:
                self.config_taps += 1
            self.previous_menu_contact = facts.menu_contact
            self.has_configured |= self.config_taps >= 2
            ready = (self.has_substrate_loaded and self.has_dispensed and self.has_configured
                     and facts.lid_closed and facts.substrate_on_chuck and facts.released
                     and facts.pipette_returned and not facts.stop_contact)
            if self.running:
                if not ready:
                    self.failed, self.failure_reason = True, "spin_interlock_opened_during_run"
                    return
                self.run_dwell += dt
                if self.run_dwell >= self.run_required:
                    self.has_spun = True
                    self.running = False
            elif ready and facts.button_contact and not self.has_spun:
=======
            self.powered = bool(facts.power_on)
            self.aspirate_dwell = self.aspirate_dwell + dt if facts.pipette_at_source else 0.0
            self.has_aspirated |= self.aspirate_dwell >= 0.20
            self.dispense_dwell = (
                self.dispense_dwell + dt
                if self.has_aspirated and facts.tip_over_sample else 0.0
            )
            self.has_dispensed |= self.dispense_dwell >= 0.30

            # The minimum panel protocol is intentionally explicit.  It
            # mirrors the expert sequence and prevents arbitrary key presses
            # from satisfying configuration.
            panel_sequence = ("key_menu_0", "key_menu_1")
            for key in facts.menu_key_edges:
                expected = panel_sequence[self.config_sequence_index]
                if key == expected:
                    self.config_sequence_index += 1
                    self.config_taps = self.config_sequence_index
                else:
                    self.config_sequence_index = 0
                    self.config_taps = 0
                if self.config_sequence_index == len(panel_sequence):
                    self.has_configured = True
                    break

            start_edge = facts.start_contact and not self.previous_start_contact
            self.previous_start_contact = facts.start_contact
            self.previous_menu_contact = facts.menu_contact
            if not facts.power_on and self.running:
                self.failed, self.failure_reason = True, "power_lost_during_run"
                self.running = False
                return
            if self.running and (not facts.lid_closed or facts.stop_contact):
                self.failed, self.failure_reason = True, (
                    "stop_pressed_during_run" if facts.stop_contact
                    else "interlock_opened_during_run"
                )
                self.running = False
                return
            if self.running:
                if facts.chuck_motion_valid and facts.substrate_following:
                    self.run_dwell += dt
                    self.spin_invalid_dwell = 0.0
                else:
                    self.spin_invalid_dwell += dt
                if self.spin_invalid_dwell > 1.0:
                    self.failed, self.failure_reason = True, (
                        "substrate_not_following" if not facts.substrate_following
                        else "chuck_not_rotating"
                    )
                    self.running = False
                    return
                if (self.run_dwell >= self.run_required
                        and facts.chuck_motion_valid
                        and facts.substrate_following):
                    self.has_spun = True
                    self.running = False
            elif (self.has_dispensed and self.has_configured and facts.lid_closed
                  and facts.power_on and not facts.stop_contact
                  and facts.substrate_on_chuck and start_edge and not self.has_spun):
>>>>>>> 15ecca81efc9f8b2c85f5b4b165a1601e5785f2b
                self.running = True
                self.run_dwell = 0
                self.spin_invalid_dwell = 0.0
            elif start_edge and not self.has_spun and not (
                self.has_dispensed and self.has_configured and facts.lid_closed
                and facts.power_on and not facts.stop_contact and facts.substrate_on_chuck
            ):
                self.failure_reason = "start_precondition_failed"
            self.has_spin_reopened |= self.has_spun and facts.lid_open
            self.phase = (
                "retrieve_substrate" if self.has_spin_reopened else
                "reopen_lid" if self.has_spun else
                "spin" if self.running else
                "start_spin" if self.has_configured and facts.lid_closed else
                "close_lid" if self.has_configured else
                "configure_program" if self.has_pipette_returned else
                "return_pipette" if self.has_dispensed else
                "dispense_sample" if self.has_aspirated else
                "aspirate_sample" if self.has_substrate_loaded else
                "load_substrate" if facts.lid_open else "open_lid"
            )
            complete = self.has_spin_reopened and facts.substrate_target and facts.released and facts.stable
        else:
            if self.task == "centrifuge":
                self.has_unlocked |= facts.open_button_contact and facts.lid_unlocked
                self.has_opened |= self.has_unlocked and facts.lid_open
            else:
                self.has_opened |= facts.lid_open
            self.has_loaded |= self.has_opened and facts.loaded and facts.released
            valid_load = facts.loaded and (self.task != "centrifuge" or facts.balanced)
            closed_loaded = (self.has_loaded and valid_load and facts.released
                             and facts.lid_closed
                             and (self.task != "centrifuge" or facts.lid_locked))
            ready = closed_loaded and (self.task != 'thermal_cycler' or facts.knob_tightened)
            if self.running and not ready:
                self.failed, self.failure_reason = True, "interlock_opened_during_run"
                return
            if ready and facts.button_contact:
                self.running = True
            if self.running:
                self.run_dwell += dt
            self.phase = ("run" if self.running else "start" if ready else
                          "tighten" if closed_loaded else
                          "close" if self.has_loaded and valid_load else
                          "load" if self.has_opened else
                          "open" if self.task != "centrifuge" or self.has_unlocked else "unlock")
            complete = self.running and self.run_dwell >= self.run_required and facts.stable
        self.settle_dwell = self.settle_dwell + dt if complete else 0
        self.success = self.settle_dwell >= .3
        if self.success:
            self.phase = "complete"

    def to_dict(self):
        # Facts can contain NumPy scalar booleans from vectorized contact tests.
        # Normalize them so CLI/validation JSON remains portable.
        return {
            key: value.item() if hasattr(value, "item") else value
            for key, value in asdict(self).items()
        }

    def _update_fpga(self, facts, dt):
        """Contact edges drive the fixture's latched power/configure/test controls.

        Configuration and functional testing are timed protocol proxies, not HDL
        execution. Removing or grasping a connected part under power aborts.
        """
        power_edge = facts.power_button_contact and not self.previous_power_contact
        program_edge = facts.program_button_contact and not self.previous_program_contact
        test_edge = facts.button_contact and not self.previous_test_contact
        self.previous_power_contact = facts.power_button_contact
        self.previous_program_contact = facts.program_button_contact
        self.previous_test_contact = facts.button_contact
        connected = (facts.chip_seated and facts.power_connected and facts.jtag_connected
                     and facts.released and not facts.grasped)
        if self.powered and not connected:
            self.failed, self.failure_reason = True, 'fpga_connection_changed_under_power'
            self.running = self.configuring = self.powered = False
            return False
        if power_edge:
            if self.powered:
                self.powered = self.configured = False
                self.configure_dwell = 0
                if self.running or self.configuring:
                    self.failed, self.failure_reason = True, 'fpga_power_interrupted'
                    self.running = self.configuring = False
                    return False
            elif connected and facts.stable and not self.has_tested:
                self.powered = True
            else:
                self.failed, self.failure_reason = True, 'fpga_power_on_without_connections'
                return False
        # Separate presses are necessary: an out-of-order held button never
        # becomes a valid request just because a previous stage finishes.
        if self.configuring:
            self.configure_dwell += dt
            if self.configure_dwell >= self.configure_required:
                self.configured, self.configuring = True, False
        elif program_edge and self.powered and not self.configured and not power_edge:
            self.configuring = True
        if self.running:
            self.run_dwell += dt
            if self.run_dwell >= self.run_required and facts.stable:
                self.has_tested, self.running = True, False
        elif (test_edge and self.powered and self.configured and not self.has_tested
              and not program_edge and not power_edge):
            self.running = True
        self.has_loaded |= facts.chip_seated and facts.released and facts.stable
        self.phase = ('power_off' if self.has_tested else
                      'testing_fpga' if self.running else
                      'start_fpga_test' if self.configured else
                      'programming_fpga' if self.configuring else
                      'configure_fpga' if self.powered else
                      'seat_fpga' if not facts.chip_seated else
                      'connect_power' if not facts.power_connected else
                      'connect_jtag' if not facts.jtag_connected else 'power_on')
        return self.has_tested and not self.powered and connected and facts.stable
