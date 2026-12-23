"""Run with Python 3 and matplotlib from any working directory."""
import csv
import json
from pathlib import Path
from statistics import median

import matplotlib.pyplot as plt
from matplotlib import font_manager

ROOT = Path(__file__).resolve().parent
for font in ['Microsoft YaHei', 'Noto Sans CJK SC', 'SimHei']:
    if font in font_manager.get_font_names():
        plt.rcParams['font.family'] = font
        break
plt.rcParams['axes.unicode_minus'] = False


def sustained(records, start):
    since = None
    for x in records:
        if x['stamp'] < start:
            continue
        if x['v'] <= .18:
            if since is None:
                since = x['stamp']
            if x['stamp'] - since >= .2:
                return since - start
        else:
            since = None


def analyse(folder):
    events = [json.loads(line) for line in (folder/'events.jsonl').read_text().splitlines()]
    trial = (folder/'trial.log').read_text().splitlines()
    trigger = next(line.split() for line in trial if 'INPUT start' in line)
    params = dict(token.split('=') for token in trigger[4:])
    start = float(params['sim'])
    begin = start - float(trigger[0])
    status = trial[-1].split()
    end = events[-1]['t'] if status[0] == 'TRIAL_TIMEOUT' else begin + float(status[0])

    def series(kind):
        return [x for x in events if x['kind'] == kind and start <= x.get('stamp', x['t']) <= end]

    frames = series('vision')
    valid = [x for x in frames if x['valid'] and x['scan'] >= start]
    extra = [x for x in frames if x['action'] == 'predict']
    old = next((x['published'] for x in frames if x['base']), None)
    first = extra[0]['published'] if extra else None
    samples = series('sample')
    odom = series('odom')
    stopped = sum(b['stamp']-a['stamp'] for a, b in zip(odom, odom[1:]) if abs(a['v']) < .02)
    moving_end = next((x['t'] for x in series('scenario') if x['status'] == 'AT_END'), end)
    moving = [x for x in valid if x['scan'] < moving_end]
    encounter = [x for x in samples if x['t'] < moving_end]
    row = dict(case=folder.name, trigger_s=start, x=float(params['x']), y=float(params['y']),
               v=float(params['v']), detection_hz=(len(frames)-1)/(frames[-1]['image']-frames[0]['image']),
               moving_s=moving_end-start, valid_moving=len(moving),
               moving_min_center_m=min(x['center_distance'] for x in encounter),
               moving_min_d_star_m=min((x['d_star'] for x in moving), default=None),
               moving_stopped_s=sum(b['stamp']-a['stamp'] for a, b in zip(odom, odom[1:])
                                    if abs(a['v']) < .02 and b['stamp'] <= moving_end),
               separating=sum(x['closing'] < -.05 for x in moving),
               first_valid_s=valid[0]['scan']-start if valid else None,
               warmup_s=valid[0]['span'] if valid else None, n=valid[0]['n'] if valid else None,
               risk_moving=sum(x['risk'] for x in moving), extra_frames=len(extra),
               extra_moving=sum(x['action']=='predict' for x in moving),
               first_extra_s=first-start if first else None,
               first_range_m=extra[0]['distance'] if extra else None,
               margin_m=extra[0]['distance']-1.8 if extra else None,
               first_d_star_m=extra[0]['d_star'] if extra else None,
               old_s=old-start if old else None, lead_s=old-first if old and first and old > first else None,
               slowdown_s=sustained(odom, start), min_center_m=min(x['center_distance'] for x in samples),
               stopped_s=stopped, paused=sum(x['status'].startswith('PAUSED ') for x in series('mission')),
               task_s=end-begin, result=status[1] if len(status)>1 else status[0])
    for x in extra[:1]:
        for kind in ['cmd_vel_nav', 'cmd_vel', 'odom']:
            records = series(kind)
            time = lambda p: p.get('stamp', p['t'])
            before = [p['v'] for p in records if first-.4 <= time(p) < first]
            after = next((p for p in records if first <= time(p) < (old or end) and p['v'] <= .10), None)
            print(folder.name, kind, 'prior median', median(before) if before else None, 'first <=0.10', after)
    return row, (start, frames, odom, series('limit'))


def plot(pairs):
    fig, axes = plt.subplots(3, 1, sharex=True, figsize=(10, 7), height_ratios=[2, 2, 1.25])
    for mode, color, style in [('P0', '#17659a', '-'), ('P1', '#b73d13', '--')]:
        start, frames, odom, limits = pairs['approach-'+mode]
        axes[0].plot([x['scan']-start for x in frames],
                     [x['distance'] for x in frames], style, marker='o', ms=4, c=color, label=mode)
        axes[1].plot([x['stamp']-start for x in odom], [x['v'] for x in odom], style, c=color, label=mode)
        axes[2].step([x['t']-start for x in limits], [x['value'] for x in limits],
                     where='post', ls=style, c=color, label=mode)
        active = [x for x in frames if x['action']=='predict']
        if active:
            first = active[0]['published']-start
            for ax in axes:
                ax.axvline(first, color='#6e4989', lw=1.4, ls=':')
            axes[2].text(first+.08, .025, f'P1 预测开始 +{first:.2f} s', color='#6e4989')
    for value in (1.8, 1.3):
        axes[0].axhline(value, color='0.5', ls=':', lw=1)
        axes[0].text(5.25, value+.04, f'{value:.2f} m', color='0.35')
    for ax, label in zip(axes, ['雷达表面距离 (m)', '里程计前向速度 (m/s)', '限速 (m/s)']):
        ax.set_ylabel(label)
        ax.grid(alpha=.17)
        ax.legend(loc='upper right', ncol=2)
        ax.spines[['top', 'right']].set_visible(False)
    axes[2].set(xlim=(0, 6), ylim=(-.01, .16), yticks=[0, .09], xlabel='距行人启动命令的仿真时间 (s)')
    fig.suptitle('医院走廊迎面接近  |  P0 距离策略与 P1 预测增强', fontsize=16)
    fig.text(.1, .025, '上图仅显示当前视觉匹配的雷达点，缺测断线。中图来自 /odom。下图为 /speed_limit 接收值，0 表示解除限速。', fontsize=9)
    fig.tight_layout(rect=(0, .06, 1, .98))
    fig.savefig(ROOT/'approach.png', dpi=190)


if __name__ == '__main__':
    rows, pairs = [], {}
    for scene in ['approach', 'away', 'crossing']:
        for mode in ['P0', 'P1']:
            folder = ROOT / f'{scene}-{mode}'
            row, pairs[folder.name] = analyse(folder)
            rows.append({k: round(v, 4) if isinstance(v, float) else v for k, v in row.items()})
    with (ROOT/'summary.csv').open('w', newline='', encoding='utf-8-sig') as file:
        writer = csv.DictWriter(file, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    plot(pairs)
