"""Контроль безпеки: тайм-аути даних і перешкода перед дроном."""
import math
from typing import Dict, Optional, Sequence


def obstacle_ahead(ranges: Sequence[float], angle_min: float, angle_inc: float,
                   rel_angle: float, half_cone: float, stop_distance: float,
                   range_min: float = 0.0, range_max: float = float('inf')) -> bool:
    """True, якщо у секторі rel_angle±half_cone є точка ближче за stop_distance.
    rel_angle — напрям руху в системі координат дрона."""
    for i, r in enumerate(ranges):
        if not math.isfinite(r) or r < range_min or r > range_max:
            continue
        a = angle_min + i * angle_inc
        diff = math.atan2(math.sin(a - rel_angle), math.cos(a - rel_angle))
        if abs(diff) <= half_cone and r < stop_distance:
            return True
    return False


class SafetyMonitor:
    def __init__(self, timeouts: Dict[str, float]):
        self.timeouts = dict(timeouts)
        self.stamps: Dict[str, Optional[float]] = {k: None for k in timeouts}

    def feed(self, name: str, now: float) -> None:
        self.stamps[name] = now

    def seen(self, name: str) -> bool:
        return self.stamps.get(name) is not None

    def stale(self, name: str, now: float) -> bool:
        t = self.stamps.get(name)
        return t is None or (now - t) > self.timeouts[name]

    def first_stale(self, now: float) -> Optional[str]:
        for name in self.timeouts:
            if self.stale(name, now):
                return name
        return None
