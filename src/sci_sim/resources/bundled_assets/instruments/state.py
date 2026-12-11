"""Renderer-independent instrument display and motion state."""

from dataclasses import dataclass


@dataclass(frozen=True)
class DisplayState:
    mode: str = "off"
    progress: int = 0  # ten reproducible progress bins; no fictitious sensor values
    moving: bool = False


def feedback_state(kind, state, facts=None):
    """One place defines off/run/complete/fault priority for every instrument."""
    if state.failed:
        return DisplayState("fault")
    if kind == "slide_drying":
        return DisplayState()  # Loading the oven is not a request to heat it.
    if kind == "fpga_test":
        if not state.powered:
            return DisplayState()
        if state.has_tested:
            return DisplayState("complete", 10)
        if state.configuring:
            return DisplayState(
                "configuring",
                min(10, int(10 * state.configure_dwell / max(0.001, state.configure_required))),
            )
        if not state.running:
            return DisplayState("ready" if state.configured else "powered")
    if kind == "mix_transfer":
        active = bool(facts and facts.grasped and facts.on_mixer and not state.success)
        return DisplayState("run" if active else "ready", moving=active)
    if kind == "flash":
        running, elapsed, required = state.flash_running, state.flash_dwell, state.flash_required
        complete = state.success
    else:
        running, elapsed, required = state.running, state.run_dwell, state.run_required
        complete = (
            state.has_cleaned
            if kind == "elmasonic_cleaning"
            else state.has_spun
            if kind == "ossila_coating"
            else state.success
        )
    if complete:
        return DisplayState("complete", 10)
    if running:
        return DisplayState("run", min(10, int(10 * elapsed / max(required, 0.001))), True)
    return DisplayState()
