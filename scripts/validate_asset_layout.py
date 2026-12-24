"""Check packaged asset imports, local data overrides, and preparation output."""
import os
import tempfile
from pathlib import Path

from sci_sim import (
    asset_geometry,
    flash_evaporation,
    fpga_test,
    instrument_assets,
    instrument_feedback,
    instrument_state,
    instruments,
    labware_geometry,
    slide_drying,
    stand_geometry,
)
from sci_sim.bundled_assets import prepare_instruments
from sci_sim.config import bundled_asset_root, instrument_asset_root, labware_asset_root
from sci_sim.resources.bundled_assets import instruments as packaged_instruments
from sci_sim.resources.bundled_assets.furniture import geometry as packaged_furniture_geometry
from sci_sim.resources.bundled_assets.instruments import (
    animation,
    assembly,
    feedback,
    state,
)
from sci_sim.resources.bundled_assets.labware import geometry as packaged_labware_geometry
from sci_sim.scene import Station


def main():
    assert instruments.build_instrument is assembly.build_instrument
    assert instrument_assets.split_moving_visual is animation.split_moving_visual
    assert instrument_feedback.build_feedback is feedback.build_feedback
    assert instrument_state.feedback_state is state.feedback_state
    assert labware_geometry.tube_rack is packaged_labware_geometry.tube_rack
    assert stand_geometry.crossbar_geometry is packaged_furniture_geometry.crossbar_geometry
    assert asset_geometry.chamfered_box.__module__ == "sci_sim.asset_runtime.geometry"
    assert flash_evaporation.build_flash_evaporator.__module__.endswith("instruments.flash_evaporation")
    assert fpga_test.build_fpga_test.__module__.endswith("fixtures.fpga_test")
    assert slide_drying.build_dryer.__module__.endswith("labware.slide_drying")
    from sci_sim.resources.bundled_assets.instruments.chemlab_runtime import INSTRUMENTS
    assert set(INSTRUMENTS) == {"slide_cleaning", "spin_coating"}
    assert hasattr(Station, "set_layout")
    assert packaged_instruments.__file__
    from sci_sim.rockchip_flash.runtime import ASSET_DIRECTORY, load_contract
    assert ASSET_DIRECTORY == bundled_asset_root() / "instruments/lubancat4"
    assert load_contract()["geometry"]["pcb_size_m"] == [0.085, 0.056, 0.0016]

    with tempfile.TemporaryDirectory(prefix="sci-sim-assets-") as temporary:
        target = Path(temporary)
        roots = prepare_instruments(target)
        assert Path(roots["instruments"], "manifest.json").is_file()
        assert Path(roots["instruments"], "thermal_cycler_biorad_c1000", "model.json").is_file()
        for asset in ("elmasonic_s60h", "ossila_spincoater"):
            assert Path(roots["instruments"], asset, "model.sim.urdf").is_file()
            assert Path(roots["instruments"], asset, "asset.contract.json").is_file()
        assert Path(roots["labware"], "plate.obj").is_file()
        lubancat = Path(roots["instruments"], "lubancat4")
        assert (lubancat / "asset_contract.json").is_file()
        assert (lubancat / "board.glb").is_file()
        assert (lubancat / "lubancat4.blend").is_file()
        assert not (lubancat / "previews").exists()
        assert not (lubancat / "validation").exists()
        novascan = Path(roots["instruments"], "novascan_psd_uv4")
        for name in ("model.blend", "model.glb", "model.sim.urdf", "interaction.json"):
            assert (novascan / name).is_file()
        assert not list(target.rglob("*.py"))

        previous = os.environ.get("SCI_SIM_ASSET_DIR")
        os.environ["SCI_SIM_ASSET_DIR"] = temporary
        try:
            assert instrument_asset_root() == target / "instruments"
            assert labware_asset_root() == target / "labware"
            assert assembly.__file__.endswith("resources/bundled_assets/instruments/assembly.py")
        finally:
            if previous is None:
                os.environ.pop("SCI_SIM_ASSET_DIR", None)
            else:
                os.environ["SCI_SIM_ASSET_DIR"] = previous

    print("asset layout validation passed")


if __name__ == "__main__":
    main()
