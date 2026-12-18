"""Маршрут, абсолютні координати, перевірка досягнення точок."""
import math
from typing import List, Sequence, Tuple

Point = Tuple[float, float]


def to_absolute(start: Point, rel: Point, sign: float = -1.0) -> Point:
    """x_target = x0 + sign*dx; y_target = y0 + sign*dy (за (3)-(4) sign=-1)."""
    return (start[0] + sign * rel[0], start[1] + sign * rel[1])


def build_route(start: Point, xs: Sequence[float], ys: Sequence[float],
                sign: float = -1.0) -> List[Point]:
    if len(xs) != len(ys):
        raise ValueError('waypoints_x and waypoints_y must have equal length')
    if len(xs) < 4:
        raise ValueError('route must contain at least 4 waypoints (FR-4)')
    return [to_absolute(start, (x, y), sign) for x, y in zip(xs, ys)]


def distance(a: Point, b: Point) -> float:
    return math.hypot(a[0] - b[0], a[1] - b[1])


def is_reached(pos: Point, target: Point, tolerance: float) -> bool:
    return distance(pos, target) <= tolerance


class RouteTracker:
    """Зберігає послідовність точок і поточну ціль."""

    def __init__(self, points: List[Point]):
        self.points = list(points)
        self.index = 0

    @property
    def finished(self) -> bool:
        return self.index >= len(self.points)

    @property
    def current(self) -> Point:
        return self.points[self.index]

    def advance(self) -> None:
        self.index += 1
