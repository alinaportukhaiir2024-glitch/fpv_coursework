"""Журналювання подій, телеметрії та підсумків експерименту."""
import csv
import json
import os
import time


class MissionLogger:
    def __init__(self, log_dir: str, run_id: str):
        base = os.path.join(os.path.expanduser(log_dir), run_id)
        os.makedirs(base, exist_ok=True)
        self.dir = base
        self._ev = open(os.path.join(base, 'events.csv'), 'w', newline='')
        self._tm = open(os.path.join(base, 'telemetry.csv'), 'w', newline='')
        self._ev_w = csv.writer(self._ev)
        self._tm_w = csv.writer(self._tm)
        self._ev_w.writerow(['t', 'level', 'event', 'details'])
        self._tm_w.writerow(['t', 'x', 'y', 'z', 'vx_cmd', 'vy_cmd', 'speed_cmd', 'state', 'wp_index'])
        self.summary = {'replans': 0, 'waypoints_reached': [], 'distance_flown': 0.0,
                        'result': 'unknown'}
        self._last_xy = None
        self._t0 = time.time()

    def _t(self):
        return round(time.time() - self._t0, 3)

    def event(self, event: str, details: str = '', level: str = 'INFO') -> None:
        self._ev_w.writerow([self._t(), level, event, details])
        self._ev.flush()

    def telemetry(self, x, y, z, vx, vy, state, wp_index) -> None:
        if self._last_xy is not None:
            dx, dy = x - self._last_xy[0], y - self._last_xy[1]
            self.summary['distance_flown'] += (dx * dx + dy * dy) ** 0.5
        self._last_xy = (x, y)
        sp = (vx * vx + vy * vy) ** 0.5
        self._tm_w.writerow([self._t(), round(x, 3), round(y, 3), round(z, 3),
                             round(vx, 3), round(vy, 3), round(sp, 3), state, wp_index])

    def waypoint_reached(self, idx: int, error: float) -> None:
        self.summary['waypoints_reached'].append(
            {'index': idx, 't': self._t(), 'error_m': round(error, 3)})
        self.event('WAYPOINT_REACHED', f'idx={idx} error={error:.3f}')

    def replan(self) -> None:
        self.summary['replans'] += 1

    def close(self, result: str) -> None:
        self.summary['result'] = result
        self.summary['mission_time'] = self._t()
        self.summary['distance_flown'] = round(self.summary['distance_flown'], 3)
        with open(os.path.join(self.dir, 'summary.json'), 'w') as f:
            json.dump(self.summary, f, indent=2, ensure_ascii=False)
        self._ev.close()
        self._tm.close()
