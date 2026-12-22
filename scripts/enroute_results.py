"""Summarize observer samples and draw the two moving-review runs on the V3 map."""
import json
import math
import re
import sys
from pathlib import Path

import matplotlib.pyplot as plt
import numpy as np
from matplotlib.lines import Line2D

root = Path(__file__).resolve().parents[1]
folder = Path(sys.argv[1]) if len(sys.argv) > 1 else root / 'evidence/enroute'
runs = {}
for path in sorted(folder.glob('*/events.jsonl')):
    log = [json.loads(line) for line in path.read_text(encoding='utf-8').splitlines()]
    status = {r['status']: r['t'] for r in log if r['kind'] == 'mission'}
    start = status['PATROL_STARTED patrol']
    main = status.get('SUCCEEDED patrol')
    end = status.get('RECHECK_FINISHED recheck main')
    events = [r['status'] for r in log if r['kind'] == 'anomaly']
    result = next((e.split()[0] for e in events if e.startswith(('CLEARED ', 'PERSISTS ', 'INSUFFICIENT '))), '-')
    scheduled = any(e.startswith('RECHECK_SCHEDULED ') for e in events)
    if 'RECHECK_SKIPPED patrol' in status and result == 'CLEARED' and not scheduled:
        end = main
    samples = [r for r in log if r['kind'] == 'sample']
    times = [r['t'] for r in samples]
    xy = np.array([r['robot'][:2] for r in samples])

    def track(stop):
        t = [start] + [v for v in times if start < v < stop] + [stop]
        return np.array([np.interp(t, times, axis) for axis in xy.T]).T

    def metrics(stop):
        if stop is None:
            return '-'
        pts = track(stop)
        distance = sum(math.dist(a, b) for a, b in zip(pts, pts[1:]))
        return f'{stop-start:.1f} s / {distance:.2f} m'

    terminal = next((s for s in status if s.endswith(' patrol') and
                     s.split()[0] in ('BLOCKED', 'CANCELED', 'ABORTED', 'SUCCEEDED')), None)
    if main is None and terminal:
        print(f'| {path.parent.name} | {terminal.split()[0]} {metrics(status[terminal])} | - | - | - |')
    else:
        print(f'| {path.parent.name} | {metrics(main)} | {result} | {int(scheduled)} | {metrics(end)} |')
    if not end or scheduled or not path.parent.name.startswith('clear-'):
        continue
    det = next(e for e in events if e.startswith('DETECTED main'))
    event = [float(v) for v in re.search(r'x=(\S+) y=(\S+)', det).groups()]
    system = path.with_name('system.log').read_text(encoding='utf-8', errors='replace')
    stamp = float(re.search(r'VIEW SCAN main .*stamp=([\d.]+).* streak=4', system)[1])
    view = [np.interp(stamp, times, axis) for axis in xy.T]
    plans = [r['points'] for r in log if r['kind'] == 'plan' and r['points']
             and r['points'][0][0] > 3 and math.dist(r['points'][-1], [-3.6, 2.45]) < .1]
    runs[path.parent.name[6]] = track(end), event, view, plans, stamp-start

if 'B' in runs and 'C' in runs:
    grid = plt.imread(root / 'src/hospital_bringup/maps/hospital_dynamic.pgm')
    extent = [-5.95, -5.95+.05*grid.shape[1], -3.99, -3.99+.05*grid.shape[0]]
    fig, axes = plt.subplots(1, 2, figsize=(11, 4.7))
    for ax, policy in zip(axes, 'BC'):
        pts, event, view, plans, elapsed = runs[policy]
        ax.imshow(grid, extent=extent, cmap='gray', vmin=-80, vmax=255, interpolation='nearest')
        for plan in plans:
            ax.plot(*zip(*plan), '--', lw=1.5, color='#8957af')
        ax.plot(*pts.T, color='#006a89', lw=2.2)
        ax.scatter(*event, marker='X', s=95, color='#cc421f', zorder=4)
        ax.scatter(*view, marker='o', s=75, color='#f4bb30', edgecolor='#333', zorder=5)
        ax.text(-4.9, .35, f'{elapsed:.1f} s', fontsize=10)
        ax.scatter(*pts[-1], marker='s', color='#006a89', s=52, zorder=4)
        ax.set_title(f'{policy}  /  '+('En-route review' if policy == 'B' else 'Budgeted route selection'))
        ax.set_xlabel('x (m)')
    axes[0].set_ylabel('y (m)')
    handles = [Line2D([], [], color=c, ls=style, marker=marker, label=label) for c, style, marker, label in [
        ('#006a89', '-', 's', 'Measured path / end'), ('#8957af', '--', '', 'Return candidates'),
        ('#cc421f', '', 'X', 'Detected location'), ('#eaa515', '', 'o', 'Fourth clear scan')]]
    fig.legend(handles=handles, loc='lower center', ncol=4, frameon=False)
    fig.tight_layout(rect=(0, .08, 1, 1))
    fig.savefig(folder / 'routes.png', dpi=180, bbox_inches='tight')
