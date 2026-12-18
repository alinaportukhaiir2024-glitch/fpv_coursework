#!/usr/bin/env python3
import glob, json, os
rows = []
for f in sorted(glob.glob(os.path.expanduser('~/uav_logs/*/summary.json'))):
    d = json.load(open(f))
    errs = [w['error_m'] for w in d.get('waypoints_reached', [])]
    rows.append((os.path.basename(os.path.dirname(f)), d['result'],
                 d.get('mission_time', 0), d.get('distance_flown', 0),
                 d.get('replans', 0), len(errs), sum(errs) / len(errs) if errs else 0))
print(f"{'run':<12}{'result':<16}{'time,s':>8}{'dist,m':>8}{'replans':>8}{'wps':>5}{'err,m':>8}")
for r in rows:
    print(f"{r[0]:<12}{r[1]:<16}{r[2]:>8.1f}{r[3]:>8.2f}{r[4]:>8}{r[5]:>5}{r[6]:>8.3f}")
