"""Small supervisor HUD drawn over the Webots 3D view.

Webots exposes ``Supervisor.setLabel(id, text, x, y, size, color, ...)``.
The HUD is intentionally optional and GUI-only: in ``--batch`` the calls are
harmless, and any failure disables the HUD instead of stopping the car.
"""

from __future__ import annotations

import sys

FIRST_ID = 10


class SupervisorHud:
    """Stack of supervisor labels in the top-left corner of the 3D view."""

    def __init__(self, robot, config: dict):
        self.robot = robot
        self.cfg = config
        self.ids: list[int] = []
        self.enabled = bool(config.get("enabled", True)) and hasattr(robot, "setLabel")
        self._warned = False

    def show(self, lines: list[str], warning: bool = False) -> None:
        if not self.enabled:
            return
        try:
            colour = int(self.cfg["warning_color"] if warning else self.cfg["color"])
            x = float(self.cfg["x"])
            y = float(self.cfg["y"])
            gap = float(self.cfg["line_spacing"])
            size = float(self.cfg["size"])
            transparency = float(self.cfg["transparency"])
            font = str(self.cfg["font"])
            for index, text in enumerate(lines):
                label_id = FIRST_ID + index
                self.robot.setLabel(label_id, text, x, y + index * gap,
                                    size, colour, transparency, font)
                if label_id not in self.ids:
                    self.ids.append(label_id)
        except Exception as exc:
            if not self._warned:
                print(f"[hud] disabled after Webots label error: {exc!r}",
                      file=sys.stderr)
                self._warned = True
            self.enabled = False

    def clear(self) -> None:
        if not self.ids or not hasattr(self.robot, "setLabel"):
            return
        try:
            for label_id in self.ids:
                self.robot.setLabel(label_id, "", 0.0, 0.0, 0.0, 0, 1.0)
        except Exception:
            pass
        self.ids.clear()
