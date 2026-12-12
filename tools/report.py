#!/usr/bin/env python3
"""Turn benchmark rows into Markdown tables.   python3 tools/report.py [results/runs.csv ...]"""
import csv
import os
import sys
from collections import defaultdict


def mean(rows, key):
    values = [float(r[key]) for r in rows if r.get(key) not in (None, '')]
    return sum(values) / len(values) if values else None


def fmt(value, spec):
    return '-' if value is None else format(value, spec)


def tables(rows):
    out = []
    for sim in sorted({r['sim'] for r in rows}):
        mine = [r for r in rows if r['sim'] == sim]
        pairs = defaultdict(list)
        for r in mine:
            label = f' [{r["variant"]}]' if r.get('variant') else ''
            pairs[(r['planner'], r['controller'] + label)].append(r)
        out += [f'## {sim} simulator', '',
                '| Planner | Controller | Runs | Reached | Time (s) | Path (m) | Closest (m) | Collisions per run |'
                ' Planning (ms) |', '|---|---|---|---|---|---|---|---|---|']
        for (planner, controller), group in sorted(pairs.items()):
            ok = [r for r in group if r['reached'] == '1']
            out.append(f'| {planner} | {controller} | {len(group)} | {100 * len(ok) / len(group):.0f} % |'
                       f' {fmt(mean(ok, "time_s"), ".1f")} | {fmt(mean(ok, "path_m"), ".2f")} |'
                       f' {fmt(mean(group, "min_clearance_m"), ".2f")} | {fmt(mean(group, "collisions"), ".1f")} |'
                       f' {fmt(mean(group, "planning_ms"), ".0f")} |')
        names = sorted({r['scenario'] for r in mine})
        out += ['', 'Goals reached / runs, by scenario:', '',
                '| Planner + controller | ' + ' | '.join(names) + ' |', '|---' * (len(names) + 1) + '|']
        for (planner, controller), group in sorted(pairs.items()):
            cells = []
            for name in names:
                here = [r for r in group if r['scenario'] == name]
                cells.append(f'{sum(r["reached"] == "1" for r in here)}/{len(here)}' if here else '-')
            out.append(f'| {planner} + {controller} | ' + ' | '.join(cells) + ' |')
        out.append('')
    return '\n'.join(out)


def main():
    root = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    rows = []
    for path in sys.argv[1:] or [os.path.join(root, 'results', 'runs.csv')]:
        with open(path) as f:
            rows += list(csv.DictReader(f))
    if not rows:
        sys.exit('no rows: run tools/benchmark.py first')
    print('Time and path are means of the successful runs only.\n')
    print(tables(rows))


if __name__ == '__main__':
    main()
