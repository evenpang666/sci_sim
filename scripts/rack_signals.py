"""Map recorded contact and joint channels to displayed video frames.

The CSV contains both initial snapshots, even though they represent only
one time instant at the handoff. A blank is an unavailable measurement,
not a zero reading. The viewer reads the CSV and never unpickles a trace.
"""

from __future__ import annotations

import csv
import math


def write_signals(folder, report, trace):
    import numpy as np

    fields = [
        "stage",
        "local_step",
        "control_step",
        "simulation_s",
        "task_phase",
        "operation",
        "film",
        "glass_above_table_mm",
        "face_tilt_deg",
        "carrying_local_arm",
        "cup_tilt_deg",
        "custody",
        "oven_door_deg",
        "oven_temp_proxy_c",
        "oven_dwell_s",
        "hood_deg",
        "uv_signals",
        "uv_events",
        "exposure_s",
        "closed_wait_s",
        "time_key_mm",
        "start_key_mm",
        "rocker_deg",
        "plunger_mm",
    ]
    containers = ("slide_rack", "di_beaker")
    # At each substep the edge monitor stores the weaker pad of the best
    # opposing pair. Absence from a captured support_n dict denotes no load.
    count = report["stages"][0]["physics_hz"] // report["stages"][0]["control_hz"]
    fields.extend(f"{c}_weaker_n_{i + 1}" for c in containers for i in range(count))
    with (folder / "custody.csv").open("w", newline="", encoding="utf-8") as stream:
        out = csv.writer(stream)
        out.writerow(fields)
        for k, (st, record) in enumerate(zip(report["stages"], trace["stages"], strict=True)):
            bench = st["layout_m"]["source_rack"][2]
            for f in record["frames"]:
                step = st["initial_control_step"] + f["step"]
                state = f["state"]["actors"][st["entity"]][0].numpy().astype(np.float64)
                w, x, y, z = state[3:7] / np.linalg.norm(state[3:7])
                normal = 1 - 2 * (x * x + y * y)
                tilt = math.degrees(math.acos(float(np.clip(normal, -1, 1))))
                height = (state[2] - bench) * 1000 + normal  # actor origin on the lower face
                row = [
                    k,
                    f["step"],
                    step,
                    round(step / st["control_hz"], 6),
                    f["task_phase"],
                    f["operation"],
                    f["phase"],
                    round(float(height), 4),
                    round(tilt, 4),
                    f.get("carrying"),
                ]
                oven = f.get("oven")
                if oven:
                    row += [
                        round(f["cup_tilt_deg"], 5),
                        " ".join(f["custody"]),
                        round(math.degrees(oven["door_rad"]), 3),
                        round(oven["temperature_c"], 3),
                        round(oven["dwell_s"], 4),
                    ]
                else:
                    row += [None] * 5
                u = f.get("uv")
                if u:
                    row += [
                        round(math.degrees(u["hood_rad"]), 3),
                        " ".join(u["signals"]),
                        " ".join(u["events"]),
                        round(u["elapsed_s"], 4),
                        round(u["wait_s"], 4),
                        round(u["time_mm"], 5),
                        round(u["start_mm"], 5),
                        round(math.degrees(u["rocker_rad"]), 4),
                        round(f["plunger_m"] * 1000, 5),
                    ]
                else:
                    row += [None] * 9
                for c in containers:
                    if "support_n" in f:
                        row.extend(f["support_n"].get(c, [0] * count))
                    else:
                        row.extend([None] * count)
                if len(row) != len(fields):
                    raise ValueError(f"Wrong channel count at step {step}")
                out.writerow(row)


def read_signals(folder, report):
    """Store only displayed quantities. All mappings come from the recorded flags."""
    path = folder / "custody.csv"
    if not path.is_file():
        return None
    labels = {}
    rows = []

    def key(s):
        return labels.setdefault(s, len(labels))

    def value(row, name):
        x = float(row[name])
        if not math.isfinite(x):
            raise ValueError(f"Nonfinite {name}")
        return x

    with path.open(newline="", encoding="utf-8") as stream:
        entries = csv.DictReader(stream)
        for stage, st in enumerate(report["stages"]):
            for i in range(st["steps"] + 1):
                r = next(entries, None)
                if (
                    not r
                    or int(r["stage"]) != stage
                    or int(r["local_step"]) != i
                    or int(r["control_step"]) != st["initial_control_step"] + i
                    or float(r["simulation_s"]) != int(r["control_step"]) / st["control_hz"]
                ):
                    raise ValueError(f"Out of sequence at stage {stage}, tick {i}")
                arm = r["carrying_local_arm"]
                height = value(r, "glass_above_table_mm")
                tilt = value(r, "face_tilt_deg")
                common = [
                    height,
                    tilt,
                    key(r["film"]),
                    key(r["task_phase"]),
                    int(arm) if arm else None,
                ]
                if i == 0:
                    rows.append(common)
                elif stage == 0:
                    f = set(r["custody"].split())

                    def support(pairs):
                        return key("、".join(v for k, v in pairs if k in f) or "无接触信号")

                    rack = support(
                        [
                            ("rack_on_table", "台面"),
                            ("rack_held", "夹爪"),
                            ("rack_in_beaker", "杯底"),
                            ("rack_on_shelf", "搁架"),
                        ]
                    )
                    cup = support(
                        [
                            ("beaker_on_table", "台面"),
                            ("cup_held", "夹爪"),
                            ("beaker_in_cleaner", "网篮"),
                        ]
                    )
                    rows.append(
                        common
                        + [
                            rack,
                            cup,
                            "slide_in_rack" in f,
                            value(r, "cup_tilt_deg"),
                            "water_ready" in f,
                            value(r, "oven_door_deg"),
                            value(r, "oven_dwell_s"),
                        ]
                    )
                else:
                    signals = set(r["uv_signals"].split())
                    rows.append(
                        common
                        + [
                            value(r, "hood_deg"),
                            "uv_interlock" in signals,
                            "uv_power" in signals,
                            "uv_seated" in signals,
                            value(r, "exposure_s"),
                            value(r, "closed_wait_s"),
                            value(r, "plunger_mm"),
                        ]
                    )
        if next(entries, None) is not None:
            raise ValueError("Unexpected extra custody frames")
    return {"rows": rows, "labels": list(labels)}
