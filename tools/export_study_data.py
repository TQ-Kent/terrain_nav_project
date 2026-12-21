#!/usr/bin/env python3
"""Copy the small, shareable part of study results (git-ignored results/) into one folder:

    python3 tools/export_study_data.py data/final_study python=results/final_python/all unity=results/final_unity

For each label=folder: runs_<label>.csv (every trip), seeds_<label>.csv (what each seed drew: goal and every mover's
start offset and speed) and paths_<label>.tar.gz (the driven path of every trip).
"""
import csv
import glob
import json
import os
import shutil
import sys

out = sys.argv[1]
os.makedirs(out, exist_ok=True)
for item in sys.argv[2:]:
    label, folder = item.split('=')
    rows = []
    for path in sorted(glob.glob(os.path.join(folder, 'runs*.csv'))):
        with open(path) as f:
            rows += list(csv.DictReader(f))
    with open(os.path.join(out, f'runs_{label}.csv'), 'w', newline='') as f:
        writer = csv.DictWriter(f, rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    with open(os.path.join(out, f'seeds_{label}.csv'), 'w', newline='') as f:
        writer = csv.writer(f)
        writer.writerow(['seed', 'map', 'goal_x', 'goal_y', 'mover', 'start_offset_s', 'speed_m_s'])
        for path in sorted(glob.glob(os.path.join(folder, 'maps', 'trip*', '*.json')), key=lambda p: (int(p.split('trip')[-1].split('/')[0]), p)):
            world = json.load(open(path))
            for i, m in enumerate(world['movers'], 1):
                writer.writerow([path.split('trip')[-1].split('/')[0], os.path.basename(path)[:-5], world['goal']['x'],
                                 world['goal']['y'], i, m.get('t0', 0.0), m['speed']])
    shutil.make_archive(os.path.join(out, f'paths_{label}'), 'gztar', folder, 'paths')
    print(label, len(rows), 'trips')
