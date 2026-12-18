"""Карта, перетворення координат, роздування перешкод. Без залежностей від ROS."""
import math
from typing import Optional, Tuple

import numpy as np

Cell = Tuple[int, int]


class GridMap:
    def __init__(self, data: np.ndarray, resolution: float,
                 origin_x: float, origin_y: float,
                 unknown_is_blocked: bool = False, occupied_threshold: int = 50):
        """data: 2D масив int8 [row, col], -1 невідомо, 0..100 імовірність."""
        self.data = np.asarray(data)
        self.resolution = float(resolution)
        self.origin_x = float(origin_x)
        self.origin_y = float(origin_y)
        self.height, self.width = self.data.shape
        occ = self.data >= occupied_threshold
        if unknown_is_blocked:
            occ |= self.data < 0
        self.occupied = occ
        self.blocked = occ.copy()
        self.blocked_check = occ.copy()

    @classmethod
    def from_msg(cls, msg, unknown_is_blocked=False):
        data = np.array(msg.data, dtype=np.int8).reshape(msg.info.height, msg.info.width)
        return cls(data, msg.info.resolution,
                   msg.info.origin.position.x, msg.info.origin.position.y,
                   unknown_is_blocked)

    def world_to_cell(self, x: float, y: float) -> Cell:
        return (int(math.floor((x - self.origin_x) / self.resolution)),
                int(math.floor((y - self.origin_y) / self.resolution)))

    def cell_to_world(self, cell: Cell) -> Tuple[float, float]:
        return (self.origin_x + (cell[0] + 0.5) * self.resolution,
                self.origin_y + (cell[1] + 0.5) * self.resolution)

    def in_bounds(self, cell: Cell) -> bool:
        return 0 <= cell[0] < self.width and 0 <= cell[1] < self.height

    def _dilate(self, radius_m: float) -> np.ndarray:
        r = int(math.ceil(radius_m / self.resolution))
        out = self.occupied.copy()
        if r > 0 and self.occupied.any():
            padded = np.pad(self.occupied, r, constant_values=False)
            h, w = self.occupied.shape
            for dy in range(-r, r + 1):
                for dx in range(-r, r + 1):
                    if dx * dx + dy * dy <= r * r:
                        out |= padded[r + dy:r + dy + h, r + dx:r + dx + w]
        return out

    def inflate(self, radius_m: float, check_radius_m: float = None) -> None:
        """blocked - для планування; blocked_check (менший радіус) - для перевірки шляху."""
        self.blocked = self._dilate(radius_m)
        self.blocked_check = self.blocked if check_radius_m is None else self._dilate(check_radius_m)

    def _cell_blocked(self, cell: Cell, check: bool = False) -> bool:
        if not self.in_bounds(cell):
            return True
        arr = self.blocked_check if check else self.blocked
        return bool(arr[cell[1], cell[0]])

    def is_blocked(self, cell: Cell) -> bool:
        if not self.in_bounds(cell):
            return True
        return bool(self.blocked[cell[1], cell[0]])

    def nearest_free(self, cell: Cell, radius_m: float) -> Optional[Cell]:
        if self.in_bounds(cell) and not self.is_blocked(cell):
            return cell
        rmax = int(math.ceil(radius_m / self.resolution))
        best, best_d = None, None
        for dy in range(-rmax, rmax + 1):
            for dx in range(-rmax, rmax + 1):
                c = (cell[0] + dx, cell[1] + dy)
                d = dx * dx + dy * dy
                if d <= rmax * rmax and not self.is_blocked(c):
                    if best_d is None or d < best_d:
                        best, best_d = c, d
        return best

    def clear_disc(self, cell: Cell, radius_m: float) -> None:
        """Звільняє околицю клітини (старт дрона не повинен бути «у стіні»)."""
        r = int(math.ceil(radius_m / self.resolution))
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                c = (cell[0] + dx, cell[1] + dy)
                if dx * dx + dy * dy <= r * r and self.in_bounds(c):
                    self.blocked[c[1], c[0]] = False
                    self.blocked_check[c[1], c[0]] = False

    def line_free(self, a: Cell, b: Cell, check: bool = False) -> bool:
        """Алгоритм Брезенхема; всі клітини відрізка мають бути вільними."""
        x0, y0 = a
        x1, y1 = b
        dx, dy = abs(x1 - x0), abs(y1 - y0)
        sx = 1 if x0 < x1 else -1
        sy = 1 if y0 < y1 else -1
        err = dx - dy
        while True:
            if self._cell_blocked((x0, y0), check):
                return False
            if (x0, y0) == (x1, y1):
                return True
            e2 = 2 * err
            if e2 > -dy:
                err -= dy
                x0 += sx
            if e2 < dx:
                err += dx
                y0 += sy

    def path_free(self, points_xy) -> bool:
        """Перевірка ламаної у світових координатах на актуальній карті."""
        cells = [self.world_to_cell(x, y) for x, y in points_xy]
        for i in range(len(cells) - 1):
            if not self.line_free(cells[i], cells[i + 1], check=True):
                return False
        return True
