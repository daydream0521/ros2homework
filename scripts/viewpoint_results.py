"""Summarize recorded observer data. No ROS or simulator required."""
import csv
import json
import re
import sys
from pathlib import Path

import matplotlib.pyplot as plt
from matplotlib import font_manager
from matplotlib.lines import Line2D
import numpy as np

root = Path(__file__).resolve().parents[1]
folder = Path(sys.argv[1]) if len(sys.argv) > 1 else root / 'evidence/viewpoint'
grid = plt.imread(root / 'src/hospital_bringup/maps/hospital_dynamic.pgm')
extent = [-5.95, -5.95 + .05*grid.shape[1], -3.99, -3.99 + .05*grid.shape[0]]
for font in ['Microsoft YaHei', 'Noto Sans CJK SC', 'SimHei']:
    if font in {f.name for f in font_manager.fontManager.ttflist}:
        plt.rcParams['font.family'] = font
        break
plt.rcParams['axes.unicode_minus'] = False


def length(points):
    return np.linalg.norm(np.diff(points, axis=0), axis=1).sum()


def read(directory):
    rows = [json.loads(line) for line in (directory/'events.jsonl').read_text(encoding='utf8').splitlines()]
    mission = {r['status']: r['t'] for r in rows if r['kind'] == 'mission'}
    samples = [r for r in rows if r['kind'] == 'sample']
    t = np.array([r['t'] for r in samples])
    xy = np.array([r['robot'][:2] for r in samples])

    def track(start, stop):
        if start is None or stop is None:
            return np.empty((0, 2))
        times = np.r_[start, t[(t > start) & (t < stop)], stop]
        return np.array([np.interp(times, t, axis) for axis in xy.T]).T

    start = mission['PATROL_STARTED patrol']
    east = next((v for k, v in mission.items() if k.startswith('ARRIVED patrol ') and k.endswith('hall_east')), None)
    main = mission.get('SUCCEEDED patrol')
    end = mission.get('RECHECK_FINISHED recheck main')
    state = next((k.split()[0] for k in mission if k.endswith(' patrol') and k.split()[0] in
                  ('SUCCEEDED', 'CANCELED', 'ABORTED', 'BLOCKED', 'NO_ROUTE_INFORMATION')), 'INCOMPLETE')
    events = [r['status'] for r in rows if r['kind'] == 'anomaly']
    scheduled = any(e.startswith('RECHECK_SCHEDULED') for e in events)
    outcome = next((e.split()[0] for e in reversed(events) if e.startswith(('CLEARED ', 'PERSISTS ', 'INSUFFICIENT '))), '')
    if 'RECHECK_SKIPPED patrol' in mission and outcome == 'CLEARED' and not scheduled:
        end = main
    det = next((e for e in events if e.startswith('DETECTED main')), '')
    event = [float(v) for v in re.findall(r' [xy]=([-\d.]+)', det)]
    decisions = [r['status'] for r in rows if r['kind'] == 'decision']
    local = next((e for e in decisions if e.startswith('LOCAL x=')), '')
    point = [float(v) for v in re.findall(r' [xy]=([-\d.]+)', local)]
    clear = next((e for e in events if 'enroute stamp=' in e), '')
    scan = float(re.search(r'stamp=(\S+)', clear)[1]) if clear else None
    plans = [np.array(r['points']) for r in rows if r['kind'] == 'plan' and r['points'] and
             east is not None and abs(r['t']-east) < 1. and np.linalg.norm(np.array(r['points'][-1])-[-3.6, 2.45]) < .1]
    north = next((p for p in plans if p[0, 0] > 3 and min(p[:,1][abs(p[:,0]) < .1]) > 2), None)
    changed = next((p for p in plans if p[0, 0] < 0), None)
    measured = track(east, main)
    result = dict(run=directory.name, state=state, event_xy=str(event), result=outcome,
                  recheck=int(scheduled), view_xy=str(point), accepted=int(local.endswith('accepted')),
                  clear_s=round(scan-start, 3) if scan else '',
                  return_m=round(length(measured), 3) if len(measured) else '')
    for label, stop in [('main', main), ('total', end)]:
        result[label+'_s'] = round(stop-start, 1) if stop is not None else ''
        result[label+'_m'] = round(length(track(start, stop)), 3) if stop is not None else ''
    for key in ['LOCAL base_window=', 'LOCAL x=', 'OBSERVE policy=', 'north length=']:
        result[key.split()[0]+'_'+key.split()[1].strip('=')] = next(
            (e for e in reversed(decisions) if e.startswith(key)), '')
    for label, status in [('sent', 'DETOUR_WAYPOINT @view'), ('reached', 'DETOUR_REACHED @view')]:
        result[label+'_s'] = round(mission[status]-start, 2) if status in mission else ''
    result['east_s'] = round(east-start, 2) if east else ''
    result['from_east_s'] = round(end-east, 2) if end and east else ''
    result['from_east_m'] = round(length(track(east, end)), 3) if end and east else ''
    result['stop_s'] = round(mission[state+' patrol']-start, 2) if state+' patrol' in mission else ''
    result['stop_m'] = round(length(track(start,mission[state+' patrol'])), 3) if state+' patrol' in mission else ''
    print(directory.name, state, outcome, result["total_s"], result["total_m"], local)
    return result, dict(north=north, changed=changed, measured=measured, event=event, point=point,
                        clear=track(scan, scan)[0] if scan else None, revisit=track(main, end) if scheduled else [])


runs = {}
with (folder/'summary.csv').open('w', encoding='utf-8-sig', newline='') as stream:
    for path in sorted(folder.glob('*/events.jsonl')):
        row, data = read(path.parent)
        if not runs:
            table = csv.DictWriter(stream, fieldnames=row.keys())
            table.writeheader()
        table.writerow(row)
        runs[path.parent.name] = data

def plot(scene, names):
    data = runs[names[-1]]
    fig, axes = plt.subplots(1, 2, figsize=(12, 5), gridspec_kw={'width_ratios': [1.4, 1]})
    colors = ['#657182', '#cd7926', '#007867']
    for ax in axes:
        ax.imshow(grid, extent=extent, cmap='gray', vmin=-75, vmax=255, interpolation='nearest')
        for name, color in zip(names, colors):
            run = runs[name]
            ax.plot(*run['measured'].T, color=color, lw=2, alpha=.9)
            if len(run['revisit']):
                ax.plot(*run['revisit'].T, color=color, ls=':', lw=2.5)
            if run['clear'] is not None:
                ax.scatter(*run['clear'], color=color, edgecolor='white', s=65, zorder=6)
        ax.plot(*data['north'].T, color='#1b2540', lw=1.3, ls='--')
        if data['changed'] is not None:
            ax.plot(*data['changed'].T, color='#a33798', lw=1.6, ls='--')
        if data['point']:
            ax.scatter(*data['point'], marker='D', s=55, color='#a33798', zorder=5)
        ax.scatter(*data['event'], marker='X', color='#c83d30', s=80, zorder=5)
        ax.set_xlabel('x (m)')
        ax.set_ylabel('y (m)')
        ax.spines[['top', 'right']].set_visible(False)
    axes[0].set(xlim=(-4.45, 4.8), ylim=(-1.3, 3.8), title='东端至物资区及后续复检')
    axes[1].set(xlim=(-3.98, -1.05), ylim=(1.35, 3.26), title='北侧通道西端放大')
    if data['clear'] is not None:
        axes[0].plot(*zip(data['clear'], data['event']), ':', lw=1.5, color='#007867')
    legend = [Line2D([], [], color=c, lw=2.5, label=n[1]+' 实际轨迹') for c, n in zip(colors, names)]
    for c, ls, marker, label in [('#1b2540','--','','D 原规划'),('#a33798','--','D','D 调整规划与途经点'),
             ('#c83d30','','X','D 登记位置'), ('#007867','','o','在途第四帧（按组着色）'),
             ('#657182',':','','专程回访')]:
        legend.append(Line2D([], [], color=c, ls=ls, marker=marker, label=label))
    if not any(len(runs[n]['revisit']) for n in names):
        legend.pop()
    fig.legend(handles=legend, loc='lower center', ncol=4, frameon=False)
    fig.tight_layout(rect=(0,.13,1,1))
    fig.savefig(folder/(scene+'-routes.png'), dpi=190, bbox_inches='tight')
    plt.close(fig)


if all(name in runs for name in ['CB3','CC','CD2']):
    plot('C', ['CB3','CC','CD2'])

if all(name in runs for name in ['EB','EC','ED2']):
    plot('E', ['EB','EC','ED2'])
