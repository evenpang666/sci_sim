"""Small JSON recorder for waypoints and collision events."""

from __future__ import annotations

import json
import time
from pathlib import Path


def _json_default(value):
    if hasattr(value, "item"):
        return value.item()
    if hasattr(value, "tolist"):
        return value.tolist()
    raise TypeError(f"cannot serialize {type(value)!r}")


class TeleopRecorder:
    def __init__(self, root: Path | None):
        self.root = Path(root) if root is not None else None
        self.started_at = time.time()
        self.waypoints: list[dict] = []
        self.collisions: list[dict] = []
        if self.root is not None:
            self.root.mkdir(parents=True, exist_ok=True)

    @property
    def enabled(self) -> bool:
        return self.root is not None

    def add_waypoint(self, controller, env) -> dict:
        entry = {
            "time_s": time.time() - self.started_at,
            "controller": controller.status_dict(),
            "task": {
                "name": env.task_name,
                "state": env.task_state.to_dict(),
            },
        }
        if self.enabled:
            self.waypoints.append(entry)
        return entry

    def add_collision(self, event, controller, env) -> dict:
        entry = {
            "time_s": time.time() - self.started_at,
            "collision": event.to_dict(),
            "controller": controller.status_dict(True),
            "task": {
                "name": env.task_name,
                "state": env.task_state.to_dict(),
            },
        }
        if self.enabled:
            self.collisions.append(entry)
        return entry

    def close(self, session: dict) -> None:
        if not self.enabled:
            return
        session = dict(session)
        session["started_at_unix"] = self.started_at
        session["waypoint_count"] = len(self.waypoints)
        session["collision_count"] = len(self.collisions)
        (self.root / "session.json").write_text(
            json.dumps(session, ensure_ascii=False, indent=2, default=_json_default) + "\n",
            encoding="utf-8",
        )
        (self.root / "waypoints.json").write_text(
            json.dumps(self.waypoints, ensure_ascii=False, indent=2, default=_json_default) + "\n",
            encoding="utf-8",
        )
        with (self.root / "collisions.jsonl").open("w", encoding="utf-8") as handle:
            for entry in self.collisions:
                handle.write(json.dumps(entry, ensure_ascii=False, default=_json_default) + "\n")
