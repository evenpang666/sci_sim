"""Compare a successful batch and its independent PD action replay."""

from __future__ import annotations

import argparse
import hashlib
import json
from pathlib import Path

import numpy as np

from check_film_batch import Run, require


def compare(a, b):
    x, y = Run(a), Run(b)
    require(y.r["control"]["driver"] == "replay", "second trajectory must be a replay")
    for u in (x, y):
        u.validate_structure()
        u.check_bath()
        u.check_contacts()
        u.stock_and_grips()
        for i in range(u.n):
            u.check_piece(i)
    for k in (
        "seed",
        "route",
        "samples",
        "controllers",
        "segments",
        "measurements",
        "flags",
        "layout_m",
        "slices",
        "thresholds",
        "inventory",
        "individual",
        "boundaries",
    ):
        require(x.r[k] == y.r[k], f"metadata mismatch for {k}")
    stats = {}
    for archive in ("commands", "trace", "geometry"):
        with (
            np.load(x.path / f"{archive}.npz", allow_pickle=False) as f,
            np.load(y.path / f"{archive}.npz", allow_pickle=False) as g,
        ):
            require(set(f) == set(g), "different archive contents")
            for key in f:
                a0, b0 = f[key], g[key]
                require(
                    a0.shape == b0.shape and a0.dtype == b0.dtype and np.array_equal(a0, b0),
                    f"replay mismatch at {archive}.{key}",
                )
                stats[f"{archive}.{key}"] = dict(
                    shape=a0.shape,
                    dtype=str(a0.dtype),
                    sha256=hashlib.sha256(a0.tobytes()).hexdigest(),
                )
    # CSV collection order may differ between physics contexts. Compare actual pairs.
    require(
        sorted((x.path / "contacts.csv").read_text().splitlines())
        == sorted((y.path / "contacts.csv").read_text().splitlines()),
        "external contacts changed",
    )
    output = y.check_collection() if "finish_geometry" in y.r else None
    if "finish_geometry" in x.r:
        require(output == x.check_collection(), "output check mismatch")
        with (
            np.load(x.path / "finish_geometry.npz", allow_pickle=False) as f,
            np.load(y.path / "finish_geometry.npz", allow_pickle=False) as g,
        ):
            require(
                set(f) == set(g) and all(np.array_equal(f[k], g[k]) for k in f),
                "different collection poses",
            )
    return dict(
        collection=output,
        identical=True,
        reference=x.path.name,
        replay=y.path.name,
        seed=x.r["seed"],
        steps=x.t,
        physics_ticks=x.r["physics_ticks"],
        command_streams=len(x.r["controllers"]),
        max_world_state_error=0.0,
        contact_sets_equal=True,
        arrays=stats,
    )


if __name__ == "__main__":
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("original", type=Path)
    p.add_argument("replay", type=Path)
    ns = p.parse_args()
    print(json.dumps(compare(ns.original, ns.replay), indent=2))
