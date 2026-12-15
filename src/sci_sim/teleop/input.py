"""SDL/pygame input adapter used by the Xbox teleoperation command.

The module deliberately has no SAPIEN dependency.  That keeps the input
normalization and dead-zone behavior unit-testable on machines without the
simulation stack or a connected controller.
"""

from __future__ import annotations

from dataclasses import dataclass, field
from typing import Any, ClassVar

BUTTON_NAMES = {
    0: "A",
    1: "B",
    2: "X",
    3: "Y",
    4: "LB",
    5: "RB",
    6: "BACK",
    7: "START",
    8: "GUIDE",
    9: "LS",
    10: "RS",
}


@dataclass(frozen=True)
class RawInput:
    """A device-independent snapshot of a conventional Xbox layout."""

    left_x: float = 0.0
    left_y: float = 0.0
    right_x: float = 0.0
    right_y: float = 0.0
    left_trigger: float = -1.0
    right_trigger: float = -1.0
    buttons: frozenset[str] = field(default_factory=frozenset)
    hat: tuple[int, int] = (0, 0)
    escape: bool = False
    collision_view_toggle: bool = False
    quit_requested: bool = False
    connected: bool = True


def _axis(joystick: Any, index: int, default: float = 0.0) -> float:
    try:
        return float(joystick.get_axis(index))
    except (IndexError, RuntimeError):
        return default


class XboxInput:
    """Read one SDL joystick using the common Xbox axis/button layout."""

    # SDL's conventional Xbox mapping is left X/Y, LT, right X/Y, RT.
    AXES: ClassVar[dict[str, int]] = {
        "left_x": 0,
        "left_y": 1,
        "left_trigger": 2,
        "right_x": 3,
        "right_y": 4,
        "right_trigger": 5,
    }

    @staticmethod
    def require_dependency():
        try:
            import pygame
        except ImportError as error:  # pragma: no cover - exercised by CLI smoke tests
            raise RuntimeError(
                "Xbox support requires the optional teleop dependency; "
                "install with `uv pip install -e '.[sim,planning,teleop]'`."
            ) from error
        return pygame

    def __init__(self, device_index: int = 0):
        pygame = self.require_dependency()
        self.pygame = pygame
        pygame.init()
        pygame.joystick.init()
        count = pygame.joystick.get_count()
        if count == 0:
            raise RuntimeError("No joystick detected; connect an Xbox controller first")
        if not 0 <= device_index < count:
            raise RuntimeError(f"controller index {device_index} is outside [0, {count})")
        self.device_index = device_index
        self.joystick = pygame.joystick.Joystick(device_index)
        self.joystick.init()
        self.instance_id = getattr(self.joystick, "get_instance_id", lambda: None)()
        self._closed = False

    @classmethod
    def probe(cls) -> list[dict[str, Any]]:
        """Return static information for every detected SDL joystick."""
        pygame = cls.require_dependency()
        pygame.init()
        pygame.joystick.init()
        result = []
        try:
            for index in range(pygame.joystick.get_count()):
                joystick = pygame.joystick.Joystick(index)
                joystick.init()
                result.append({
                    "index": index,
                    "name": joystick.get_name(),
                    "axes": joystick.get_numaxes(),
                    "buttons": joystick.get_numbuttons(),
                    "hats": joystick.get_numhats(),
                    "instance_id": getattr(joystick, "get_instance_id", lambda: None)(),
                    "axis_values": [float(joystick.get_axis(i))
                                    for i in range(joystick.get_numaxes())],
                    "button_names": {
                        str(i): BUTTON_NAMES.get(i, f"button_{i}")
                        for i in range(joystick.get_numbuttons())
                    },
                })
                joystick.quit()
        finally:
            pygame.quit()
        return result

    def _buttons(self) -> frozenset[str]:
        pressed = set()
        count = self.joystick.get_numbuttons()
        for index in range(count):
            if self.joystick.get_button(index):
                pressed.add(BUTTON_NAMES.get(index, f"button_{index}"))
        return frozenset(pressed)

    def poll(self) -> RawInput:
        if self._closed:
            return RawInput(connected=False)
        escape = False
        collision_view_toggle = False
        quit_requested = False
        removed = False
        for event in self.pygame.event.get():
            event_type = getattr(event, "type", None)
            if event_type == self.pygame.KEYDOWN and getattr(event, "key", None) == self.pygame.K_ESCAPE:
                escape = True
            elif event_type == self.pygame.KEYDOWN and getattr(event, "key", None) == getattr(
                self.pygame, "K_c", object()
            ):
                collision_view_toggle = True
            elif event_type == self.pygame.QUIT:
                quit_requested = True
            elif event_type == getattr(self.pygame, "JOYDEVICEREMOVED", object()):
                instance = getattr(event, "instance_id", None)
                removed |= instance is None or instance == self.instance_id
        if removed:
            return RawInput(
                escape=escape,
                collision_view_toggle=collision_view_toggle,
                quit_requested=quit_requested,
                connected=False,
            )

        hats = self.joystick.get_numhats()
        hat = tuple(int(x) for x in self.joystick.get_hat(0)) if hats else (0, 0)
        # A few Linux joystick drivers expose the D-pad as axes 7/8 instead of
        # a Hat.  Use that only when no Hat is advertised.
        if not hats and self.joystick.get_numaxes() >= 8:
            hat = (
                round(max(-1.0, min(1.0, _axis(self.joystick, 7)))),
                round(max(-1.0, min(1.0, _axis(self.joystick, 6)))),
            )
        return RawInput(
            left_x=_axis(self.joystick, self.AXES["left_x"]),
            left_y=_axis(self.joystick, self.AXES["left_y"]),
            right_x=_axis(self.joystick, self.AXES["right_x"]),
            right_y=_axis(self.joystick, self.AXES["right_y"]),
            left_trigger=_axis(self.joystick, self.AXES["left_trigger"], -1.0),
            right_trigger=_axis(self.joystick, self.AXES["right_trigger"], -1.0),
            buttons=self._buttons(),
            hat=hat,
            escape=escape,
            collision_view_toggle=collision_view_toggle,
            quit_requested=quit_requested,
            connected=True,
        )

    def close(self) -> None:
        if not self._closed:
            self._closed = True
            self.joystick.quit()
            self.pygame.joystick.quit()
            self.pygame.quit()
