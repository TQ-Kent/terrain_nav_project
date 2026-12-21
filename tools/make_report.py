#!/usr/bin/env python3
"""Charts, tables and a PDF report from a Unity study folder.

    python3 tools/make_report.py results/unity_study        # after sourcing ros2_ws/install/setup.bash

Reads runs*.csv (runs_1.csv ... from benchmark --shard), paths/, maps/, maps_img/, routes.json and findings.md (the written conclusions) in that folder.
All numbers in the charts and tables are computed here from runs.csv.
"""
import csv
import glob
import itertools
import json
import math
import os
import sys
from collections import defaultdict

import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.patches import Circle, Rectangle
from reportlab.lib import colors
from reportlab.lib.pagesizes import A4
from reportlab.lib.styles import getSampleStyleSheet
from reportlab.pdfbase import pdfmetrics
from reportlab.pdfbase.ttfonts import TTFont
from reportlab.platypus import Image, KeepTogether, PageBreak, Paragraph, SimpleDocTemplate, Spacer, Table, TableStyle

from terrain_nav_bringup import nav_config, scenario

CONTROLLERS = ['DWB', 'RPP', 'MPPI', 'Graceful', 'AdaptiveHybrid', 'VO_TTC', 'StopWait', 'VFH', 'APF', 'PurePursuit']   # load() keeps those in runs.csv
COLOR = {'DWB': '#257de0', 'RPP': '#f47230', 'MPPI': '#00b894', 'Graceful': '#f2a600', 'AdaptiveHybrid': '#7a52cc',
         'VO_TTC': '#d6336c', 'StopWait': '#8c6d46', 'VFH': '#1c9bb8', 'APF': '#6b7280', 'PurePursuit': '#111111'}
KIND_COLOR = {'static': '#257de0', 'moving': '#f47230'}
INK, GREY = '#191919', '#666666'
MAX_SPEED = 0.5  # see config/nav.yaml
plt.rcParams.update({'font.size': 9, 'axes.spines.top': False, 'axes.spines.right': False, 'text.color': INK,
                     'axes.labelcolor': GREY, 'xtick.color': GREY, 'ytick.color': GREY, 'axes.edgecolor': '#cccccc',
                     'legend.frameon': False, 'figure.dpi': 200, 'savefig.bbox': 'tight'})


def shortest_length(world):
    return scenario.shortest_route(world)[0]


def wilson(k, n, z=1.96):
    """95 % range for a share of k out of n."""
    p, d = k / n, 1 + z * z / n
    mid, half = (p + z * z / (2 * n)) / d, z * math.sqrt(p * (1 - p) / n + z * z / (4 * n * n)) / d
    return max(0.0, mid - half), min(1.0, mid + half)


def shortlist(rows):
    """The agreed rule, per planner and per kind of controller (Nav2's own / the teammate's, which use the map).

    Most clean trips leads. Every controller whose 95 % range overlaps the leader's is tied with it.
    Tied controllers are ordered by mean time to the goal. Returns table rows.
    """
    table = [['Planner', 'Controller group', 'Controller', 'Clean', '95 % range', 'Time (s)', 'Shortlist']]
    for planner in sorted({r['planner'] for r in rows}):
        for group, names in (('Nav2', [c for c in CONTROLLERS if c not in nav_config.TEAM_CONTROLLERS]),
                             ('Teammate', [c for c in CONTROLLERS if c in nav_config.TEAM_CONTROLLERS])):
            stats = {}
            for c in names:
                mine = [r for r in rows if r['planner'] == planner and r['controller'] == c]
                arrived = [r['time_s'] for r in mine if r['reached']]
                if mine:
                    k = sum(r['clean'] for r in mine)
                    stats[c] = (k, len(mine), *wilson(k, len(mine)), np.mean(arrived) if arrived else math.inf)
            if not stats:
                continue
            leader = max(stats.values(), key=lambda v: v[0] / v[1])
            tied = sorted((c for c, v in stats.items() if v[3] >= leader[2]), key=lambda c: stats[c][4])
            for c in sorted(stats, key=lambda c: (c not in tied, tied.index(c) if c in tied else 0, -stats[c][0])):
                k, n, lo, hi, t = stats[c]
                table.append([planner, group, c, f'{k}/{n}', f'{lo * 100:.0f}-{hi * 100:.0f} %', f'{t:.1f}',
                              f'{tied.index(c) + 1}' if c in tied else ''])
    return table


def exact_p(a, b):
    """Two-sided exact p-value for 'a trips went one way and b the other, by chance 50/50' (McNemar)."""
    n = a + b
    return 1.0 if n == 0 else min(1.0, 2 * sum(math.comb(n, k) for k in range(min(a, b) + 1)) / 2 ** n)


def paired(rows):
    """For each planner and pair of controllers, on the trips both drove (same map, same seed): how many trips only
    the first was clean, how many only the second, the exact p-value (Holm-corrected over the table) and the mean
    time difference (first minus second) on trips where both arrived."""
    by = {(r['planner'], r['controller'], r['scenario'], r['seed']): r for r in rows}
    table = []
    for planner in sorted({r['planner'] for r in rows}):
        for x, y in itertools.combinations([c for c in CONTROLLERS if any(r['controller'] == c and r['planner'] == planner for r in rows)], 2):
            both = [(by[planner, x, m, t], by[planner, y, m, t]) for (p, c, m, t) in by
                    if p == planner and c == x and (planner, y, m, t) in by]
            a = sum(1 for u, v in both if u['clean'] and not v['clean'])
            b = sum(1 for u, v in both if v['clean'] and not u['clean'])
            times = [u['time_s'] - v['time_s'] for u, v in both if u['reached'] and v['reached']]
            table.append([planner, x, y, len(both), a, b, exact_p(a, b), sum(times) / len(times) if times else float('nan')])
    order = sorted(range(len(table)), key=lambda i: table[i][6])      # Holm: smallest p is multiplied by the most
    running = 0.0
    for rank, i in enumerate(order):
        running = max(running, min(1.0, table[i][6] * (len(table) - rank)))
        table[i][6] = running
    return [['Planner', 'A', 'B', 'Same trips', 'Only A clean', 'Only B clean', 'p (Holm)', 'Time A-B (s)']] + \
           [[pl, x, y, str(n), str(a), str(b), f'{p:.3f}', f'{d:+.1f}'] for pl, x, y, n, a, b, p, d in table]


def load(folder):
    worlds = {}
    for path in glob.glob(os.path.join(folder, 'maps', 'trip*', '*.json')):
        worlds[os.path.basename(path)[:-5]] = scenario.load(path)
    shortest = {}
    rows = []
    for path in sorted(glob.glob(os.path.join(folder, 'runs*.csv'))):   # runs_1.csv, runs_2.csv ... from --shard
        with open(path) as f:
            rows += list(csv.DictReader(f))
    for r in rows:
        for key in ('time_s', 'path_m', 'min_clearance_m', 'avg_speed', 'near_pct', 'stopped_s', 'accel', 'turn_accel'):
            r[key] = float(r[key])
        for key in ('trial', 'reached', 'collisions', 'recoveries', 'seed', 'solvable'):
            r[key] = int(r[key])
        trip = os.path.join(folder, 'maps', f'trip{r["trial"]}', r['scenario'] + '.json')
        if trip not in shortest:      # every trip has its own goal
            shortest[trip] = shortest_length(scenario.load(trip))
        best = shortest[trip]
        with open(os.path.join(folder, 'paths', f'{r["planner"]}_{r["controller"]}_{r["scenario"]}_{r["trial"]}.csv')) as f:
            r['loop'] = int(scenario.looped([(float(p['x']), float(p['y'])) for p in csv.DictReader(f)]))
        r['clean'] = int(r['reached'] and not r['collisions'] and not r['loop'])
        r['spl'] = r['reached'] * best / max(r['path_m'], best)
        r['time_eff'] = min(1.0, best / MAX_SPEED / r['time_s']) if r['reached'] else 0.0
        r['kind'] = 'moving' if worlds[r['scenario']]['movers'] else 'static'
    maps = sorted(worlds, key=lambda n: (bool(worlds[n]['movers']), n))
    CONTROLLERS[:] = [c for c in CONTROLLERS if any(r['controller'] == c for r in rows)]
    return rows, worlds, maps, {n: shortest_length(w) for n, w in worlds.items()}


def mean(rows, key, ok_only=False):
    values = [r[key] for r in rows if r['reached'] or not ok_only]
    return sum(values) / len(values) if values else float('nan')


def grid_axes(n, size=(7.2, 2.0)):
    cols = 2
    fig, axes = plt.subplots(math.ceil(n / cols), cols, figsize=(size[0], size[1] * math.ceil(n / cols)))
    return fig, list(np.atleast_1d(axes).flat)


def draw_world(ax, world):
    for b in world['boxes']:
        ax.add_patch(Rectangle((b['x'] - b['w'] / 2, b['y'] - b['h'] / 2), b['w'], b['h'], color='#9a9a9a', lw=0))
    for key, color in (('circles', '#9a9a9a'), ('unmapped', '#ec4647')):
        for c in world[key]:
            ax.add_patch(Circle((c['x'], c['y']), c['r'], color=color, lw=0))
    for m in world['movers']:
        ax.plot([m['x0'], m['x1']], [m['y0'], m['y1']], color='#555555', lw=1, ls=':')
    ax.add_patch(Circle((0, 0), scenario.RANGE_MAX, fc='#257de0', alpha=0.10, ec='#257de0', lw=0.8, ls='--'))   # what the lidar sees from the start
    ax.plot(0, 0, 's', color=INK, ms=4)
    ax.plot(world['goal']['x'], world['goal']['y'], '*', color='#008a17', ms=9)
    b = world['bounds']
    ax.set(xlim=(b['x_min'], b['x_max']), ylim=(b['y_min'], b['y_max']), aspect='equal', xticks=[], yticks=[])


def chart_clean(rows, path):
    fig, ax = plt.subplots(figsize=(7.2, 3.0))
    for i, kind in enumerate(('static', 'moving')):
        for j, c in enumerate(CONTROLLERS):
            here = [r for r in rows if r['controller'] == c and r['kind'] == kind]
            if not here:
                continue
            k, n = sum(r['clean'] for r in here), len(here)
            lo, hi = wilson(k, n)
            x = j + (i - 0.5) * 0.36
            ax.bar(x, 100 * k / n, 0.32, color=KIND_COLOR[kind], label=f'{kind} maps' if j == 0 else None)
            ax.errorbar(x, 100 * k / n, [[max(0, 100 * (k / n - lo))], [max(0, 100 * (hi - k / n))]], color=INK, lw=0.8, capsize=2)
            ax.text(x, 3, f'{k}/{n}', ha='center', fontsize=8, color=INK, bbox=dict(fc='white', ec='none', pad=1))
    ax.set(xticks=range(len(CONTROLLERS)), xticklabels=CONTROLLERS, ylim=(0, 105), ylabel='clean trips (%)')
    ax.legend(loc='upper center', bbox_to_anchor=(0.5, 1.12), ncol=2)
    fig.savefig(path)
    plt.close(fig)


def chart_per_map(rows, maps, key, label, path, ok_only=True):
    """One small panel per map, a bar per controller: map values differ too much to share an axis."""
    fig, axes = grid_axes(len(maps), (7.2, 1.45))
    for ax, name in zip(axes, maps):
        values = [mean([r for r in rows if r['scenario'] == name and r['controller'] == c], key, ok_only)
                  for c in CONTROLLERS]
        ax.bar([c.replace('Adaptive', '') for c in CONTROLLERS], np.nan_to_num(values), 0.6, color=[COLOR[c] for c in CONTROLLERS])
        top = np.nanmax(values) if not all(np.isnan(values)) else 1
        low = min(0, np.nanmin(values)) if not all(np.isnan(values)) else 0     # a gap below 0 is an overlap
        for i, v in enumerate(values):
            ax.text(i, 0 if np.isnan(v) else v, 'none' if np.isnan(v) else f'{v:.2f}' if abs(top) < 3 else f'{v:.0f}',
                    ha='center', va='top' if v < 0 else 'bottom', fontsize=7)
        ax.set_title(name, fontsize=9)
        ax.set_ylim(low * 1.6, max(top, -low) * 1.25 or 1)
        ax.axhline(0, color='#cccccc', lw=0.8)
        ax.set_yticks([])
        ax.spines['left'].set_visible(False)
        ax.tick_params(length=0, labelsize=7)
    fig.suptitle(label, fontsize=10)
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def chart_paths(folder, rows, worlds, maps, path):
    fig, axes = grid_axes(len(maps), (7.2, 2.35))
    for ax, name in zip(axes, maps):
        draw_world(ax, worlds[name])
        for r in (r for r in rows if r['scenario'] == name):
            trace = os.path.join(folder, 'paths', f'{r["planner"]}_{r["controller"]}_{name}_{r["trial"]}.csv')
            with open(trace) as f:
                t = list(csv.DictReader(f))
            ax.plot([float(p['x']) for p in t], [float(p['y']) for p in t], color=COLOR[r['controller']], lw=0.8,
                    alpha=0.85, ls=(0, (2, 1.5)) if r['loop'] else '-')
            hits = [p for i, p in enumerate(t) if float(p['gap']) <= 0.005 and (i == 0 or float(t[i - 1]['gap']) > 0.005)]
            ax.plot([float(p['x']) for p in hits], [float(p['y']) for p in hits], 'x', color='#c00000', ms=6, mew=1.5)
        ax.set_title(name, fontsize=9)
    handles = [plt.Line2D([], [], color=COLOR[c], label=c) for c in CONTROLLERS]
    handles.append(plt.Line2D([], [], color='#c00000', marker='x', ls='', label='collision'))
    handles.append(plt.Line2D([], [], color='#666666', ls=(0, (2, 1.5)), label='looped'))
    fig.legend(handles=handles, loc='upper center', ncol=len(handles), bbox_to_anchor=(0.5, 1.03))
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def chart_routes(routes, worlds, maps, path):
    style = {'NavFn': ('#257de0', '-'), 'Smac2D': ('#f47230', '--'), 'SmacHybrid': ('#00b894', '-.'),
             'ThetaStar': ('#f2a600', ':')}
    fig, axes = grid_axes(len(maps), (7.2, 2.35))
    for ax, name in zip(axes, maps):
        draw_world(ax, worlds[name])
        for planner, (color, ls) in style.items():
            route = routes.get(name, {}).get(planner)
            if route:
                ax.plot(*zip(*route['points']), color=color, ls=ls, lw=1.3)
        ax.set_title(name, fontsize=9)
    fig.legend(handles=[plt.Line2D([], [], color=c, ls=s, label=p) for p, (c, s) in style.items()],
               loc='upper center', ncol=4, bbox_to_anchor=(0.5, 1.03))
    fig.tight_layout()
    fig.savefig(path)
    plt.close(fig)


def route_stats(routes, worlds):
    """Per planner: (maps with a route, mean length, mean closest gap to a mapped obstacle, median ms)."""
    out = {}
    for planner in ('NavFn', 'Smac2D', 'SmacHybrid', 'ThetaStar'):
        lengths, gaps, times = [], [], []
        for name, found in routes.items():
            route = found.get(planner)
            if not route:
                continue
            pts = np.array(route['points'])
            static = dict(worlds[name], movers=[], unmapped=[])
            lengths.append(float(np.hypot(*np.diff(pts, axis=0).T).sum()))
            gaps.append(float(scenario.distance_to_obstacles(static, 0.0, pts[:, 0], pts[:, 1]).min()))
            times.append(route['ms'])
        if lengths:
            out[planner] = (len(lengths), np.mean(lengths), np.mean(gaps), np.median(times))
        else:
            out[planner] = (0, float('nan'), float('nan'), float('nan'))
    return out


def build(folder):
    rows, worlds, maps, shortest = load(folder)
    charts = os.path.join(folder, 'charts')
    os.makedirs(charts, exist_ok=True)
    png = lambda name: os.path.join(charts, name + '.png')
    with open(os.path.join(folder, 'looped_runs.csv'), 'w', newline='') as f:   # the bad runs, to look at one by one
        out = csv.writer(f)
        out.writerow(['planner', 'controller', 'scenario', 'trial', 'arrived', 'collisions'])
        out.writerows([r['planner'], r['controller'], r['scenario'], r['trial'], r['reached'], r['collisions']]
                      for r in rows if r['loop'])
    chart_clean(rows, png('clean'))
    chart_per_map(rows, maps, 'time_s', 'Time to the goal (s), trips that arrived', png('time'))
    chart_per_map(rows, maps, 'avg_speed', 'Average speed (m/s), trips that arrived', png('speed'))
    chart_per_map(rows, maps, 'min_clearance_m', 'Closest gap to an obstacle (m), mean of all trips', png('gap'), False)
    chart_paths(folder, rows, worlds, maps, png('paths'))
    routes = {}
    if os.path.exists(os.path.join(folder, 'routes.json')):
        with open(os.path.join(folder, 'routes.json')) as f:
            routes = json.load(f)
        chart_routes(routes, worlds, maps, png('routes'))

    font = '/usr/share/fonts/truetype/dejavu/DejaVuSans'
    pdfmetrics.registerFont(TTFont('DV', font + '.ttf'))
    pdfmetrics.registerFont(TTFont('DVB', font + '-Bold.ttf'))
    pdfmetrics.registerFontFamily('DV', normal='DV', bold='DVB', italic='DV', boldItalic='DVB')
    styles = getSampleStyleSheet()
    for s in styles.byName.values():
        s.fontName = 'DVB' if s.name.startswith(('Title', 'Heading')) else 'DV'
    body = styles['BodyText']
    body.fontSize, body.leading = 9.5, 13
    story = []

    def text(t, style='BodyText'):
        story.append(Paragraph(t, styles[style]))

    def table(data, widths=None):
        t = Table(data, colWidths=widths, repeatRows=1)
        t.setStyle(TableStyle([('LEFTPADDING', (0, 0), (-1, -1), 3), ('RIGHTPADDING', (0, 0), (-1, -1), 3),
                               ('FONT', (0, 0), (-1, -1), 'DV', 7.5), ('FONT', (0, 0), (-1, 0), 'DVB', 7.5),
                               ('LINEBELOW', (0, 0), (-1, 0), 0.8, colors.black),
                               ('LINEBELOW', (0, 1), (-1, -1), 0.25, colors.lightgrey),
                               ('ALIGN', (1, 0), (-1, -1), 'RIGHT'), ('VALIGN', (0, 0), (-1, -1), 'MIDDLE')]))
        story.append(t)
        story.append(Spacer(1, 8))

    def picture(path, width=510, max_height=700):
        from PIL import Image as Pil
        w, h = Pil.open(path).size
        scale = min(width / w, max_height / h)
        return Image(path, w * scale, h * scale)

    # findings.md: "## Heading", "- bullet", "| table |" rows and paragraphs
    with open(os.path.join(folder, 'findings.md')) as f:
        blocks = f.read().split('\n\n')
    for block in blocks:
        block = block.strip()
        if block.startswith('# '):
            text(block[2:], 'Title')
        elif block.startswith('## '):
            text(block[3:], 'Heading2')
        elif block.startswith('- '):
            for item in block[2:].split('\n- '):
                story.append(Paragraph(item.replace('\n', ' '), body, bulletText='•'))
        elif block.startswith('|'):
            cell = styles['BodyText'].clone('cell', fontSize=7.5, leading=9.5)
            data = [[Paragraph(c.strip(), cell) for c in line.strip('|').split('|')] for line in block.split('\n')]
            table(data, [510 / len(data[0])] * len(data[0]))
        elif block == '[shortlist]':
            text('Shortlist', 'Heading2')
            text('Rule (set before the results): the most clean trips leads; controllers whose 95 % range overlaps the '
                 "leader's are tied and are ordered by time. Nav2's controllers and the teammate's are listed apart. "
                 'A number in the last column means shortlisted.')
            data = shortlist(rows)
            for line in data:
                print('  '.join(f'{c:>12}' for c in line))
            table(data, [60, 70, 90, 50, 70, 60, 60])
        elif block == '[paired]':
            text('Same trips, controller against controller', 'Heading2')
            text('Every controller drives the same trips (map and seed fix the goal, the movers\' start points and speeds). '
                 'A and B differ on the trips where only one of them was clean; the exact two-sided p-value says whether '
                 'that split is more lopsided than chance, corrected for the number of rows in this table.')
            data = paired(rows)
            for line in data:
                print('  '.join(f'{c:>12}' for c in line))
            table(data, [60, 70, 70, 50, 55, 55, 55, 60])
        elif block == '[charts]':
            story.append(PageBreak())
            text('Results by controller', 'Heading2')
            text('A trip is <b>clean</b> when the robot arrived, touched nothing and did not <b>loop</b> (its path came back within 0.3 m of a place it had left 2 m of driving earlier: circling or going back and forth). Path efficiency (SPL) is the '
                 'shortest possible length divided by the length driven; time efficiency is the shortest possible time '
                 'at 0.5 m/s divided by the time taken. Both count a failed trip as 0. Gap is the closest the robot came '
                 '(below 0 means it overlapped an obstacle); Near is the share of time closer than 10 cm; Stop is time '
                 'standing still; Recov. counts Nav2 recovery actions.')
            head = ['Controller', 'Maps', 'Trips', 'Arrived', 'Clean', 'Looped', 'Collisions', 'Time (s)', 'Speed (m/s)',
                    'Gap (m)', 'Near (%)', 'Stop (s)', 'SPL', 'T. eff.', 'Recov.']
            data = [head]
            for kind in ('static', 'moving', 'all'):
                for c in CONTROLLERS:
                    here = [r for r in rows if r['controller'] == c and kind in (r['kind'], 'all')]
                    data.append([c, kind, len(here), sum(r['reached'] for r in here), sum(r['clean'] for r in here),
                                 sum(r['loop'] for r in here), sum(r['collisions'] for r in here), f'{mean(here, "time_s", True):.1f}',
                                 f'{mean(here, "avg_speed", True):.2f}', f'{mean(here, "min_clearance_m"):.2f}',
                                 f'{mean(here, "near_pct"):.1f}', f'{mean(here, "stopped_s"):.1f}',
                                 f'{mean(here, "spl"):.2f}', f'{mean(here, "time_eff"):.2f}',
                                 f'{mean(here, "recoveries"):.1f}'])
            table(data)
            text('Time and speed are means over trips that arrived, so controllers that fail hard maps can look '
                 'faster. Compare them map by map (below).')
            story.append(picture(png('clean')))
            text('Bars: share of clean trips. Lines: 95 % range (Wilson). Overlapping ranges mean the difference may '
                 'be chance.')
            data = [['Controller', 'Smoothness: speed change (m/s²)', 'Turning change (rad/s²)']]
            for c in CONTROLLERS:
                here = [r for r in rows if r['controller'] == c]
                data.append([c, f'{mean(here, "accel"):.3f}', f'{mean(here, "turn_accel"):.3f}'])
            table(data)
            story.append(PageBreak())
            text('Results by map', 'Heading2')
            data = [['Map', 'Kind', 'Shortest (m)'] + [c.replace('Adaptive', '') + ': clean' for c in CONTROLLERS]]
            for name in maps:
                here = [r for r in rows if r['scenario'] == name]
                data.append([name, here[0]['kind'], f'{shortest[name]:.1f}'] +
                            [f'{sum(r["clean"] for r in here if r["controller"] == c)}/'
                             f'{sum(r["controller"] == c for r in here)}' for c in CONTROLLERS])
            table(data)
            for key in ('time', 'speed', 'gap'):
                story.append(picture(png(key), 510, 330))
            story.append(PageBreak())
            story.append(KeepTogether([Paragraph('Where the robot drove', styles['Heading2']),
                                       picture(png('paths'), 510, 640),
                                       Paragraph('Square: start. Star: goal. Grey: on the map. Red circles: not on '
                                                 'the map. Dotted lines: tracks of moving obstacles. Crosses: the '
                                                 'first moment of each contact.', body)]))
            if routes:
                story.append(PageBreak())
                text('Side question: how the planners\' routes differ', 'Heading2')
                text('Each planner was asked for a route from the start; the robot did not drive.')
                data = [['Planner', 'Maps solved', 'Mean length (m)', 'Mean closest gap of route (m)', 'Median time (ms)']]
                for planner, (n, length, gap, ms) in route_stats(routes, worlds).items():
                    data.append([planner, f'{n}/{len(maps)}', f'{length:.1f}', f'{gap:.2f}', f'{ms:.0f}'])
                table(data)
                text('Lengths and gaps are means over the maps that planner solved. The gap is from the route (a '
                     'line) to the nearest mapped obstacle, not from the robot\'s body.')
                story.append(picture(png('routes'), 510, 600))
        elif block == '[maps]':
            cells, row = [], []
            for name in maps:
                shot = os.path.join(folder, 'maps_img', name + '.png')
                if os.path.exists(shot):
                    kind = 'moving' if worlds[name]['movers'] else 'static'
                    row.append([picture(shot, 245), Paragraph(f'{name} ({kind})', body)])
                if len(row) == 2:
                    cells.append(row)
                    row = []
            if row:
                cells.append(row + [''])
            if cells:
                story.append(Table(cells, colWidths=[255, 255]))
        elif block:
            text(block.replace('\n', ' '))

    out = os.path.join(folder, 'report.pdf')
    SimpleDocTemplate(out, pagesize=A4, leftMargin=42, rightMargin=42, topMargin=40, bottomMargin=40,
                      title='Controller benchmark in Unity').build(story)
    print(f'{len(rows)} trips -> {out}')


if __name__ == '__main__':
    if len(sys.argv) != 2:
        sys.exit(__doc__)
    build(sys.argv[1])
