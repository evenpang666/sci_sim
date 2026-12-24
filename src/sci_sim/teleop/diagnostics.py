"""Collision and terminal-state diagnostics for interactive sessions."""

from __future__ import annotations

from dataclasses import dataclass

import numpy as np


@dataclass(frozen=True)
class CollisionEvent:
    severity: str
    body_a: str
    body_b: str
    impulse: float
    force: float
    contact_points: int

    def to_dict(self) -> dict:
        return {
            "severity": self.severity,
            "body_a": self.body_a,
            "body_b": self.body_b,
            "impulse": self.impulse,
            "force": self.force,
            "contact_points": self.contact_points,
        }


def _name(body) -> str:
    # PhysX articulation link names include the owning robot. Entity names
    # alone repeat across arms and would merge unrelated contact pairs.
    if getattr(body, "name", None):
        return str(body.name)
    entity = getattr(body, "entity", body)
    return str(getattr(entity, "name", repr(entity)))


class CollisionTracker:
    """Emit an event when any scene robot enters a new contact pair."""

    def __init__(self, severe_force: float = 2.0):
        self.severe_force = float(severe_force)
        self._active_pairs: set[tuple[str, str]] = set()

    def update(self, env) -> list[CollisionEvent]:
        robot_entities = {
            link._bodies[0].entity
            for agent in env.agent.agents
            for link in agent.robot.get_links()
        }
        current: set[tuple[str, str]] = set()
        events: list[CollisionEvent] = []
        timestep = float(env.scene.px.timestep)
        for contact in env.scene.get_contacts():
            bodies = list(contact.bodies)
            if len(bodies) != 2:
                continue
            if not any(body.entity in robot_entities for body in bodies):
                continue
            names = tuple(sorted((_name(bodies[0]), _name(bodies[1]))))
            current.add(names)
            if names in self._active_pairs:
                continue
            impulse_vector = sum((np.asarray(point.impulse) for point in contact.points), np.zeros(3))
            impulse = float(np.linalg.norm(impulse_vector))
            force = impulse / max(timestep, 1e-9)
            events.append(CollisionEvent(
                severity="high" if force >= self.severe_force else "contact",
                body_a=names[0],
                body_b=names[1],
                impulse=impulse,
                force=force,
                contact_points=len(contact.points),
            ))
        self._active_pairs = current
        return events


def facts_summary(env) -> dict:
    state = env.task_state
    return {
        "success": bool(state.success),
        "failed": bool(state.failed),
        "phase": state.phase,
        "failure_reason": state.failure_reason,
    }


def pose_snapshot(controller) -> dict:
    return controller.status_dict()


def compact_status(controller, collision_events: list[CollisionEvent], env) -> str:
    status = controller.status(bool(collision_events))
    state = env.task_state
    collision = "collision=" + ",".join(
        f"{event.body_a}<->{event.body_b}:{event.severity}" for event in collision_events
    ) if collision_events else "collision=none"
    return (
        f"arm={controller.arm_label} state={status.state.value} frame={status.frame} "
        f"ik={status.ik_status} err={status.target_position_error_m:.4f}m "
        f"phase={state.phase} task_failed={state.failed} {collision}"
    )
