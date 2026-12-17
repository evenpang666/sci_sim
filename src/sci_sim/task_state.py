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
    rack_route: bool = False
    uv_angle: float = 0.0
    uv_open: bool = False
    uv_closed: bool = False
    uv_lid_contact: bool = False
    uv_interlock: bool = False
    uv_switch_angle: float = 0.0
    uv_master_contact: bool = False
    uv_power: bool = False
    uv_time_m: float = 0.0
    uv_time_pressed: bool = False
    uv_start_m: float = 0.0
    uv_start_pressed: bool = False
    uv_seated: bool = False
    batch_loaded: bool = True
    rack_aligned: bool = False
    slide_in_rack: bool = False
    rack_held: bool = False
    rack_on_shelf: bool = False
    rack_at_handover: bool = False
    cup_held: bool = False
    cup_tilt_deg: float = 0.0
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
    face_up: bool = False
    substrate_at_input: bool = False
    on_anneal_plate: bool = False
    substrate_on_chuck: bool = False
    tip_over_sample: bool = False
    menu_contact: bool = False
    stop_contact: bool = False
    substrate_target: bool = False
    carrier_target: bool = False
    grippers_clear: bool = False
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
    chuck_alignment: float = 0.0
    chuck_motion_valid: bool = False
    substrate_following: bool = False
    substrate_follow_error: float = 0.0
    rotor_stopped: bool = False
    substrate_held: bool = False
    edge_grasp: bool = False
    edge_arm: int = -1
    edge_force_n: float = 0.
    top_face_contact: bool = False
    stock_disturbed: bool = False
    stock_contact: bool = False
    stock_max_xy_m: float = 0.
    pipette_held: bool = False
    plunger_contact: bool = False
    plunger_m: float = 0.
    oven_door_contact: bool = False
    oven_grasp_at_shelf: bool = False
    oven_rack_in: bool = False
    oven_rack_out: bool = False
    oven_rack_position: float = 0.
    oven_door_angle: float = 0.
    oven_dwell: float = 0.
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
    start_grasp: bool = False
    dip_lift: bool = False
    cup_lift: bool = False
    bath_loaded: bool = False
    cup_withdrawn: bool = False
    rack_removed: bool = False
    ready_to_dry: bool = False
    shelf_pinched: bool = False
    extracted: bool = False
    incoming_dry: bool = False
    uv_open_touch: bool = False
    uv_opened: bool = False
    uv_input_grasp: bool = False
    uv_loaded: bool = False
    uv_close_touch: bool = False
    uv_sealed: bool = False
    uv_power_touch: bool = False
    uv_armed: bool = False
    uv_minutes: int = 0
    last_uv_time: bool = False
    last_uv_start: bool = False
    uv_running: bool = False
    uv_elapsed: float = 0.0
    uv_complete: bool = False
    uv_dark_s: float = 0.0
    uv_standby: bool = False
    uv_off_touch: bool = False
    uv_switched_off: bool = False
    uv_reopen_touch: bool = False
    uv_reopened: bool = False
    uv_exit_grasp: bool = False
    uv_unloaded: bool = False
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
    previous_start_contact: bool = False
    config_sequence_index: int = 0
    spin_invalid_dwell: float = 0.0
    film_phase: str = "bare"
    door_open_touch: bool = False
    door_close_touch: bool = False
    door_reopen_touch: bool = False
    plunger_primed: bool = False
    immersed_pressed: bool = False
    first_stop: bool = False
    oven_cycle_seen: bool = False
    dryer_reopened: bool = False
    has_dryer_unloaded: bool = False
    input_dry: bool = False
    input_dwell: float = 0.0
    dry_required: float = 2.0
    dry_dwell: float = 0.0
    anneal_required: float = 3.0
    anneal_dwell: float = 0.0
    cool_required: float = 2.0
    cool_dwell: float = 0.0
    # One abstract dose. No concentration, thickness or conversion implied.
    source_doses: int = 1
    pipette_doses: int = 0

    def __post_init__(self):
        # The task decision is that reset represents an already powered unit;
        # the hard rear switch is still exposed through Facts.power_on.
        if self.task == "spin_coating":
            self.powered = True
            self.configured = True

    def update(self, facts: Facts, dt: float):
        self._advance(facts, dt)
        # Terminal states must not leave motors or running indicators latched.
        if self.failed or self.success:
            self.uv_running = self.running = self.flash_running = self.configuring = False
        if self.failed and self.task == 'fpga_test':
            self.powered = self.configured = False

    def _advance(self, facts: Facts, dt: float):
        if self.failed or self.success:
            return
        if facts.stock_disturbed or facts.top_face_contact:
            self.failed = True
            self.failure_reason = "stock_disturbed" if facts.stock_disturbed else "glass_top_contact"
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
        elif self.task == "slide_cleaning" and facts.rack_route:
            from .rack_route import advance_wash

            complete = advance_wash(self, facts, dt)
        elif self.task == "slide_cleaning":
            # The detached cover must be parked before loading. A start
            # contact held from an earlier step is not a new button press.
            parked = facts.cover_open and facts.basket_on_table
            settled = facts.released and facts.stable
            self.has_rack_loaded |= parked and facts.rack_in_basket and settled
            ready = self.has_rack_loaded and facts.rack_in_basket and facts.basket_in_bath
            self.has_basket_loaded |= ready and facts.cover_open and settled
            start_edge = facts.button_contact and not self.previous_start_contact
            self.previous_start_contact = facts.button_contact
            if self.running:
                if not ready or not facts.cover_closed or not facts.released:
                    self.failed, self.failure_reason = True, "cleaning_load_or_cover_changed_during_run"
                    return
                self.run_dwell += dt
                if self.run_dwell >= self.run_required:
                    self.has_cleaned = True
                    self.running = False
            elif (not self.has_cleaned and self.has_basket_loaded and ready
                  and facts.cover_closed and settled and start_edge):
                self.running = True
            self.has_basket_returned |= self.has_cleaned and parked and facts.rack_in_basket and settled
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
            complete = (
                self.has_cleaned and self.has_basket_returned and parked
                and facts.substrate_target and facts.grippers_clear and settled
            )
        elif self.task == "spin_coating":
            complete = self._update_film(facts, dt)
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

    def _update_film(self, f: Facts, dt: float) -> bool:
        """Ordered single-dose route with accelerated process timers (simulation seconds)."""
        resting = f.released and f.stable and f.face_up
        if f.rack_route:
            from .uv_ozone import advance_uv

            if not advance_uv(self, f, dt):
                return False
        else:
            # Track contact separately on each traverse of the passive door.
            if f.oven_door_contact:
                if self.input_dry:
                    self.door_reopen_touch = True
                elif self.has_dryer_loaded:
                    self.door_close_touch = True
                else:
                    self.door_open_touch = True
            accessible = self.door_open_touch and f.oven_door_open and f.oven_rack_in
            supported = f.oven_sample_loaded and resting and f.grippers_clear
            enclosed = f.oven_door_closed and f.oven_rack_in and supported
            if not self.has_dryer_unloaded:
                self.has_dryer_opened |= accessible
                self.has_dryer_loaded |= accessible and supported
                if f.oven_failure_reason and self.oven_cycle_seen:
                    self.failed, self.failure_reason = True, f.oven_failure_reason
                    return False
                if (
                    self.has_dryer_loaded
                    and self.door_close_touch
                    and enclosed
                    and f.oven_running
                    and f.oven_power_on
                ):
                    self.oven_cycle_seen = True
                if self.oven_cycle_seen and not self.input_dry:
                    if (
                        not enclosed
                        or not f.oven_power_on
                        or not (f.oven_running or f.oven_process_complete)
                    ):
                        self.failed, self.failure_reason = True, "oven_cycle_interrupted"
                        return False
                    self.input_dwell = f.oven_dwell
                    self.input_dry = f.oven_process_complete and not f.oven_running
                self.dryer_reopened |= (
                    self.input_dry and self.door_reopen_touch and accessible and supported
                )
                self.has_dryer_unloaded |= (
                    self.dryer_reopened
                    and accessible
                    and f.substrate_held
                    and f.oven_grasp_at_shelf
                    and f.oven_process_complete
                    and not f.released
                )
        self.has_opened |= f.lid_open
        seated = resting and f.substrate_on_chuck and f.rotor_stopped
        prepared = self.uv_unloaded if f.rack_route else self.has_dryer_unloaded
        self.has_substrate_loaded |= prepared and f.lid_open and seated
        self.has_loaded = self.has_substrate_loaded
        self.powered = bool(f.power_on)
        ready = self.has_loaded and seated and f.lid_open
        # A manual piston requires a physical first-stop stroke in air, immersion
        # while depressed, then spring return in the liquid. Time alone cannot dose.
        tool_ready = ready and f.pipette_held
        if not self.has_aspirated:
            if not tool_ready or f.plunger_m >= .0075:
                self.plunger_primed = self.immersed_pressed = False
            elif not f.pipette_at_source:
                self.immersed_pressed = False
                self.plunger_primed = f.plunger_contact and .004 <= f.plunger_m < .0075
            elif self.plunger_primed:
                self.immersed_pressed |= f.plunger_m >= .004 and f.plunger_contact
                if self.immersed_pressed and f.plunger_m < .001 and self.source_doses:
                    self.source_doses -= 1
                    self.pipette_doses += 1
                    self.has_aspirated = True
        elif not self.has_dispensed:
            if not tool_ready or not f.tip_over_sample:
                self.first_stop = False
                if f.plunger_contact and f.plunger_m >= .004:
                    self.failed, self.failure_reason = True, "off_target_dispense"
                    return False
            elif f.plunger_m < .001:
                self.first_stop = False
            elif f.plunger_contact:
                if .004 <= f.plunger_m < .0075:
                    self.first_stop = True
                elif f.plunger_m >= .0075 and self.first_stop and self.pipette_doses:
                    self.pipette_doses -= 1
                    self.dose_count += 1
                    self.has_dispensed = True
                    self.film_phase = "dosed"
        self.has_pipette_returned |= self.has_dispensed and f.pipette_returned and f.plunger_m < .001
        # The selected user program is an explicit operator preset. User arrows
        # change profiles, and cannot be counted as programming speed and time.
        if f.menu_key_edges:
            self.configured = False
        self.has_configured = self.has_pipette_returned and self.configured and f.power_on
        start = f.start_contact and not self.previous_start_contact
        self.previous_start_contact = f.start_contact
        if self.has_dispensed and not f.face_up:
            self.failed, self.failure_reason = True, "coated_face_inverted"
            return False
        if self.running:
            for invalid, reason in (
                (not f.power_on, "power_lost_during_run"),
                (not f.pipette_returned, "pipette_removed_during_run"),
                (f.stop_contact, "stop_pressed_during_run"),
                (not f.lid_closed, "interlock_opened_during_run"),
                (not f.substrate_on_chuck or not f.released, "substrate_unseated"),
            ):
                if invalid:
                    self.failed, self.failure_reason = True, reason
                    return False
            if f.chuck_motion_valid and f.substrate_following:
                self.run_dwell += dt
                self.spin_invalid_dwell = 0.
            else:
                self.spin_invalid_dwell += dt
            if self.spin_invalid_dwell > 1.:
                self.failed = True
                self.failure_reason = "substrate_not_following" if not f.substrate_following else "chuck_not_rotating"
                return False
            if self.run_dwell >= self.run_required:
                self.has_spun, self.running, self.film_phase = True, False, "wet"
        elif start and not self.has_spun:
            if (self.has_loaded and self.dose_count == 1 and self.has_configured
                    and self.has_pipette_returned and f.pipette_returned and seated
                    and f.power_on and f.lid_closed and not f.stop_contact):
                self.failure_reason = ""
                self.running = True
            else:
                self.failure_reason = "start_precondition_failed"
        # Verify the entire opening stroke, not just the moment the latch clears.
        # After verified standstill, contact while lifting out the glass can
        # nudge the passive holder. A spinning rotor is still disallowed.
        if self.has_spun and not f.lid_closed and not f.rotor_stopped and (
            not self.has_spin_reopened or f.chuck_motion_valid
        ):
            self.failed, self.failure_reason = True, "spin_opened_before_rotor_stopped"
            return False
        self.has_spin_reopened |= self.has_spun and f.rotor_stopped and f.lid_open and f.substrate_on_chuck
        on_plate = self.has_spin_reopened and resting and f.on_anneal_plate
        if self.film_phase in ("wet", "dry"):
            if on_plate and f.grippers_clear:
                if self.film_phase == "wet":
                    self.dry_dwell += dt
                    if self.dry_dwell >= self.dry_required:
                        self.film_phase = "dry"
                else:
                    self.anneal_dwell += dt
                    if self.anneal_dwell >= self.anneal_required:
                        self.film_phase = "annealed"
            elif self.dry_dwell > 0:
                self.failed, self.failure_reason = True, "thermal_cycle_interrupted"
                return False
        at_output = resting and f.grippers_clear and f.substrate_target
        if self.film_phase == "annealed":
            self.cool_dwell = self.cool_dwell + dt if at_output else 0.
        self.phase = (
            "cool_film" if self.cool_dwell else
            "retrieve_substrate" if self.film_phase == "annealed" else
            "anneal_film" if self.film_phase == "dry" else
            "dry_film" if self.dry_dwell else
            "transfer_to_plate" if self.has_spin_reopened else
            "reopen_lid" if self.has_spun else
            "spin" if self.running else
            "start_spin" if self.has_configured and f.lid_closed else
            "close_lid" if self.has_configured else
            "configure_program" if self.has_pipette_returned else
            "return_pipette" if self.has_dispensed else
            "dispense_sample" if self.has_aspirated else
            "aspirate_sample" if self.has_substrate_loaded else
            ("load_substrate" if f.lid_open else "open_lid") if f.rack_route else
            "open_dryer" if not self.has_dryer_opened else
            "load_dryer" if not self.has_dryer_loaded else
            "close_dryer" if not self.oven_cycle_seen else
            "dry_substrate" if not self.input_dry else
            "reopen_dryer" if not self.dryer_reopened else
            "unload_dryer" if not self.has_dryer_unloaded else
            "load_substrate" if f.lid_open else "open_lid"
        )
        return (self.film_phase == "annealed" and self.dose_count == 1 and at_output
                and self.cool_dwell >= self.cool_required)
