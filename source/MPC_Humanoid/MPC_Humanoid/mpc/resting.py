"""Detects a sole that rests on its roll edge at a small, steady tilt (no Isaac imports).

A servo with stiction stops inside its friction band, so after a disturbance a sole can stay tilted by a fraction of
a degree without ever crossing zero, which is the contact monitor's only way back to flat.
"""

from __future__ import annotations


class RestingRoll:
    """update() is True once the roll stayed within `span` for `hold` seconds on an edge, below `limit` [rad]."""

    def __init__(self, hold: float, span: float, limit: float):
        self.hold, self.span, self.limit = hold, span, limit
        self._hist: list[tuple[float, float]] = []

    def update(self, t: float, roll: float, on_edge: bool) -> bool:
        if not on_edge:
            self._hist = []
            return False
        self._hist.append((t, roll))
        while self._hist[0][0] < t - self.hold - 1e-9:
            self._hist.pop(0)
        rolls = [r for _, r in self._hist]
        return (
            t - self._hist[0][0] >= self.hold - 1e-9 and max(rolls) - min(rolls) < self.span and max(map(abs, rolls)) < self.limit
        )
