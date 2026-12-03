#!/usr/bin/env python3
"""Plot observed V3 trajectory, speed, decisions and the configured memory cost."""
import argparse
import json
import math
from pathlib import Path
import re

import matplotlib.pyplot as plt


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('events', type=Path)
    parser.add_argument('output', type=Path)
    parser.add_argument('--decay', type=float, default=110.)
    args = parser.parse_args()
    with args.events.open(encoding='utf-8') as stream:
        log = [json.loads(line) for line in stream]

    start = next(row['t'] for row in log if row['kind'] == 'mission' and row['status'].startswith('SENT '))
    samples = [row for row in log if row['kind'] == 'sample' and row['t'] >= start]
    timeline = [row['t'] - start for row in samples]
    x, y, _ = zip(*(row['robot'] for row in samples))
    speed = [abs(row['speed']) for row in samples]
    decision = [(row['t'] - start, row['status'].split()[1]) for row in log
                if row['kind'] == 'decision' and row['status'].startswith('SELECTED ')]
    memory = []
    for row in log:
        if row['kind'] != 'memory' or not row['status'].startswith('main '):
            continue
        item = row['status']
        if 'CLEARED' in item:
            memory.append((row['t'], 0.))
        elif values := re.search(r'observations=(\d+) t=\S+ wait=([\d.]+)', item):
            memory.append((row['t'], 18. + 5. * int(values[1]) + float(values[2])))
    estimate = []
    latest = (start, 0.)
    events = iter(memory)
    update = next(events, None)
    for row in samples:
        while update is not None and update[0] <= row['t']:
            latest = update
            update = next(events, None)
        estimate.append(latest[1] * math.exp(-(row['t'] - latest[0]) / args.decay))

    fig, (track, velocity, costs) = plt.subplots(3, 1, figsize=(11, 9), layout='constrained')
    fig.suptitle('Hospital V3 | live Gazebo trial', fontsize=17)
    dots = track.scatter(x, y, c=timeline, s=8, cmap='viridis', label='Robot')
    fig.colorbar(dots, ax=track, location='right', label='Simulation time (s)')
    track.set(title='Observed trajectory', ylabel='Map y (m)', xlabel='Map x (m)', aspect='equal', anchor='C')
    for ax in (velocity, costs):
        ax.set_xlim(0., timeline[-1])
        ax.grid(alpha=.2)
    velocity.plot(timeline, speed, color='#0865a7', linewidth=1., label='Measured odometry')
    velocity.set(title='Robot speed', ylabel='Speed (m/s)')
    velocity.legend(loc='upper right', frameon=False)
    costs.plot(timeline, estimate, color='#805222', linestyle='--', label='Memory cost from observed updates')
    for position, lane in decision:
        costs.axvline(position, color='#46708b', alpha=.65, linewidth=1.)
        costs.annotate(lane, (position, .92), xycoords=('data', 'axes fraction'),
                       xytext=(3, 0), textcoords='offset points', fontsize=9)
    costs.set(title='Main corridor memory and published selections', ylim=(-1, max(36, max(estimate) + 4)),
              ylabel='Time cost (s)', xlabel='Simulation time since first goal (s)')
    costs.legend(loc='center right', frameon=False)
    fig.savefig(args.output, dpi=160)


if __name__ == '__main__':
    main()
