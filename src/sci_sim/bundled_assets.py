"""Install a writable copy of the packaged instruments without external sources."""

import json
import shutil
from pathlib import Path

from .config import asset_root, bundled_asset_root


def load_asset_contract(relative: str) -> dict:
    """Read provenance for an implementation supplied by this package.

    These procedural builders do not load geometry from the writable asset
    overrides, so their contracts must come from the same package as the code.
    """
    return json.loads((bundled_asset_root() / relative / "asset.contract.json").read_text())


def prepare_instruments(root: Path | None = None) -> dict:
    """Copy the shipped assets; generated animation meshes remain in the cache."""
    target = Path(root) if root is not None else asset_root()
    for name in ("instruments", "labware"):
        shutil.copytree(
            bundled_asset_root() / name,
            target / name,
            dirs_exist_ok=True,
            ignore=shutil.ignore_patterns("*.py", "__pycache__"),
        )
    return {name: str((target / name).resolve()) for name in ("instruments", "labware")}
