"""Offline checks for the two actual 2F-85 pads and all 25 x 25 x 2 mm blanks.

Box local dimensions are millimetres. The separating axis projections are
conservative lower bounds. Refine the global minimum using vertex/face and
all edge pairs. Never use centre-to-centre distance as the clearance.
"""

from __future__ import annotations

import itertools
import json
from pathlib import Path

import numpy as np
from scipy.optimize import lsq_linear
from scipy.spatial.transform import Rotation


GLASS = ((25, 25, 2), (0, 0, 1))
CORNERS = np.array(list(itertools.product((-1, 1), repeat=3)))
START, END = np.where(np.triu((CORNERS[:, None] != CORNERS[None]).sum(-1) == 1))


def obb(poses, spec):
    """World centre, local axes as rows, and XYZ half extents, all in mm."""
    size, center = spec
    axes = Rotation.from_quat(poses[:, 3:7], scalar_first=True).as_matrix().transpose(0, 2, 1)
    origins = poses[:, :3].astype(float) * 1000 + np.einsum("j,njk->nk", center, axes)
    return origins, axes, np.asarray(size) / 2


def projection(a, b):
    """Largest gap on a face normal axis. A positive value proves separation."""
    ac, ax, ah = a
    bc, bx, bh = b
    rot = ax @ bx.transpose(0, 2, 1)
    delta = ac - bc
    first = abs(np.einsum("nij,nj->ni", ax, delta)) - ah - np.einsum("nij,j->ni", abs(rot), bh)
    second = abs(np.einsum("nij,nj->ni", bx, delta)) - bh - np.einsum("nji,j->ni", abs(rot), ah)
    return np.maximum(first.max(1), second.max(1))


def exact(a, b):
    """Euclidean surface distance for two convex boxes, zero on overlap."""
    ac, ax, ah = a
    bc, bx, bh = b
    cross = np.cross(ax[:, None], bx).reshape(-1, 3)
    dirs = np.concatenate([ax, bx, cross])
    gap = abs(dirs @ (ac - bc)) - abs(dirs @ ax.T) @ ah - abs(dirs @ bx.T) @ bh
    if gap.max() <= 1e-11:
        return 0.0
    va = ac + (CORNERS * ah) @ ax
    vb = bc + (CORNERS * bh) @ bx
    # All edge endpoints clipped on the other solid cover the constrained
    # minima and parallel edges. Check the interior of nonparallel edges, too.
    da = np.maximum(0, abs((vb - ac) @ ax.T) - ah)
    db = np.maximum(0, abs((va - bc) @ bx.T) - bh)
    best = min((da * da).sum(-1).min(), (db * db).sum(-1).min())
    u = (va[END] - va[START])[:, None, :]
    v = vb[END] - vb[START]
    w = va[START, None, :] - vb[START]
    uu, vv, uv = (u * u).sum(-1), (v * v).sum(-1), (u * v).sum(-1)
    uw, vw = (u * w).sum(-1), (v * w).sum(-1)
    denom = (np.cross(u, v) ** 2).sum(-1)
    valid = denom > 1e-18 * uu * vv
    denom[~valid] = 1
    t = (uv * vw - vv * uw) / denom
    s = (uu * vw - uv * uw) / denom
    valid &= (t > 0) & (t < 1) & (s > 0) & (s < 1)
    if valid.any():
        residual = w + t[:, :, None] * u - s[:, :, None] * v
        best = min(best, (residual[valid] ** 2).sum(-1).min())
    return float(np.sqrt(best))


def one(box, index):
    return box[0][index], box[1][index], box[2]


def closest(a, b):
    """Return one pair of closest points via independent bounded least squares."""
    ca, ax, ah = a
    cb, bx, bh = b
    limits = np.r_[ah, bh]
    fit = lsq_linear(
        np.column_stack((ax.T, -bx.T)),
        cb - ca,
        bounds=(-limits, limits),
        method="bvls",
        tol=1.0e-12,
    )
    if not fit.success:
        raise ValueError("box witness failed")
    return np.array([ca + fit.x[:3] @ ax, cb + fit.x[3:] @ bx])


def resolve(a, b, gap, best=np.inf):
    """Only pairs that can beat the smallest known exact gap need refinement."""
    which = None
    lower = gap.copy()
    # Distant storage slots can have thousands of similarly loose face
    # bounds. Any unit vector is a valid separation axis. A witness from
    # a nearby tick tightens the bounds cheaply for the whole trajectory.
    for _ in range(12):
        i = int(np.argmin(lower))
        if lower[i] >= best - 1e-9:
            return which, best
        x, y = one(a, i), one(b, i)
        dist = exact(x, y)
        if dist < best:
            which, best = i, dist
        if best == 0:
            return which, best
        lower[i] = np.inf
        if np.count_nonzero(lower < best - 1e-9) < 12:
            break
        p, q = closest(x, y)
        norm = np.linalg.norm(p - q)
        if norm < 1e-12:
            break
        n = (p - q) / norm
        plane = abs((a[0] - b[0]) @ n) - abs(a[1] @ n) @ a[2] - abs(b[1] @ n) @ b[2]
        np.maximum(lower, plane, out=lower)
    for i in np.argsort(lower):
        if lower[i] >= best - 1e-9:
            break
        dist = exact(one(a, i), one(b, i))
        if dist < best:
            which, best = i, dist
            if best == 0:
                break
    return which, best


def minimum(parts, peers, ticks, ratio, curve=None):
    found = None
    best = np.inf
    for name, a in parts.items():
        for stock, b in peers.items():
            gap = projection(a, b)
            if curve is not None:
                np.minimum(curve, gap, out=curve)
            if gap.min() >= best:
                continue
            i, dist = resolve(a, b, gap, best)
            if i is None:
                continue
            tick = int(ticks[i])
            best = dist
            found = dict(
                mm=dist, tick=tick, step=(tick - 1) // ratio + 1, part=name, neighbor=stock
            )
    return found


def clearance(folder, *, curves_path=None):
    folder = Path(folder)
    r = json.loads((folder / "report.json").read_text())
    with np.load(folder / "geometry.npz", allow_pickle=False) as raw:
        poses, steps = raw["poses"], raw["steps"]
    names = r["geometry"]
    ratio = r["physics_hz"] // r["control_hz"]
    if poses.shape != (len(steps), ratio, len(names), 7):
        raise ValueError("Missing substep geometry")
    samples = r["samples"]
    stock = list(r["inventory"])
    result = []
    curves = []
    inserted = set()
    others = set(stock)
    for segment in r["segments"]:
        stage, ix = segment["stage"], segment["sample"]
        op = segment["operation"]
        if op not in ("load_carrier", "retrieve_carrier") and stage != "treat":
            continue
        focus = samples[ix]["stock"]
        row = {**segment, "stock": focus if stage != "treat" else None}
        idx = np.flatnonzero((steps >= segment["first"]) & (steps <= segment["last"]))
        if not np.array_equal(steps[idx], np.arange(segment["first"], segment["last"] + 1)):
            raise ValueError(f"Missing geometry at {segment}")
        ticks = ((steps[idx] - 1)[:, None] * ratio + np.arange(1, ratio + 1)).reshape(-1)
        p = poses[idx].reshape(-1, len(names), 7)
        slides = {k: obb(p[:, names.index(k)], GLASS) for k in stock}
        data = np.full((4, len(ticks)), np.inf)
        if stage != "treat":
            inserted.discard(focus)
            others.discard(focus)
            peers = {k: slides[k] for k in sorted(inserted)}
            pads = {
                f"pad{j}_{name}": obb(p[:, names.index(f"pad{j}")], (size, loc))
                for j in (0, 1)
                for name, size, loc in r["finger_boxes_mm"]
            }
            row["peers"] = sorted(inserted)
            row["pad_rack"] = minimum(pads, peers, ticks, ratio, data[0])
            row["glass_rack"] = minimum({focus: slides[focus]}, peers, ticks, ratio, data[1])
            # Inspect both the tool and the moving blank against every
            # unused blank. The active piece changes at each physical pick.
            blanks = {k: slides[k] for k in sorted(others)}
            row["pad_stock"] = minimum(pads, blanks, ticks, ratio, data[2])
            row["glass_stock"] = minimum({focus: slides[focus]}, blanks, ticks, ratio, data[3])
            if stage == "insert":
                inserted.add(focus)
        else:
            best = None
            for k1, k2 in itertools.combinations(sorted(inserted), 2):
                g = minimum({k1: slides[k1]}, {k2: slides[k2]}, ticks, ratio, data[1])
                if best is None or best["mm"] > g["mm"]:
                    best = g
            row["glass_rack"] = best
        result.append(row)
        if curves_path:
            curves.append(np.column_stack((steps[idx], data.reshape(4, len(idx), ratio).min(-1).T)))
    if curves_path:
        values = np.concatenate(curves)
        np.savetxt(
            curves_path,
            values,
            fmt=("%d", "%.9g", "%.9g", "%.9g", "%.9g"),
            delimiter=",",
            header="step,pad_rack_bound_mm,glass_rack_bound_mm,pad_stock_bound_mm,glass_stock_bound_mm",
            comments="",
        )
    return result


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("folder", type=Path)
    parser.add_argument("--curves", type=Path)
    args = parser.parse_args()
    print(json.dumps(clearance(args.folder, curves_path=args.curves), indent=2))
