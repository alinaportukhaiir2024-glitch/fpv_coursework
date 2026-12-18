"""Формування команд швидкості для руху за шляхом."""
import math
from typing import List, Optional, Tuple

Point = Tuple[float, float]


class PathFollower:
    def __init__(self, max_speed: float, min_speed: float, slowdown_radius: float,
                 lookahead: float, speed_gain: float):
        self.max_speed = max_speed
        self.min_speed = min_speed
        self.slowdown_radius = slowdown_radius
        self.lookahead = lookahead
        self.gain = speed_gain
        self.path: List[Point] = []
        self.idx = 0

    def set_path(self, path: List[Point]) -> None:
        self.path = list(path)
        self.idx = 1 if len(path) > 1 else 0

    def clear(self) -> None:
        self.path = []
        self.idx = 0

    def has_path(self) -> bool:
        return bool(self.path)

    def compute(self, pos: Point) -> Optional[Tuple[float, float]]:
        """Повертає (vx, vy) у системі координат карти."""
        if not self.path:
            return None
        goal = self.path[-1]
        while self.idx < len(self.path) - 1 and \
                math.hypot(self.path[self.idx][0] - pos[0],
                           self.path[self.idx][1] - pos[1]) < self.lookahead:
            self.idx += 1
        tx, ty = self.path[self.idx]
        dx, dy = tx - pos[0], ty - pos[1]
        d = math.hypot(dx, dy)
        if d < 1e-6:
            return (0.0, 0.0)
        dist_goal = math.hypot(goal[0] - pos[0], goal[1] - pos[1])
        speed = self.max_speed
        if dist_goal < self.slowdown_radius:
            speed = min(speed, max(self.min_speed, self.gain * dist_goal))
        speed = min(speed, self.max_speed)
        return (speed * dx / d, speed * dy / d)
