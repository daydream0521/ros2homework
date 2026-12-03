#!/usr/bin/env python3
"""Summarize observed simulation time, trajectory and obstacle metrics."""
import argparse
import json
from pathlib import Path


def summarize(folder):
    with (folder / 'events.jsonl').open() as log:
        data = [json.loads(line) for line in log]
    commands = [e for e in data if e['kind'] == 'mission']
    first = next((e['t'] for e in commands if e['status'].startswith(('SENT ', 'PAUSED '))), None)
    terminal = [e for e in commands if e['status'].split()[0] in
                ('SUCCEEDED', 'ABORTED', 'CANCELED', 'CANCELED_SUSPENDED', 'BLOCKED',
                 'NO_CANDIDATE_PATH', 'NO_ROUTE_INFORMATION', 'REJECTED_BY_NAV2',
                 'REJECTED_NAV_UNAVAILABLE') or e['status'].startswith('FAILED_')]
    if terminal:
        last = terminal[-1]
        ongoing = any(e['t'] > last['t'] and e['status'].startswith('SENT ') for e in commands)
    else:
        ongoing = True
    end = terminal[-1]['t'] if not ongoing else data[-1]['t']
    samples = [e for e in data if e['kind'] == 'sample' and
               (first is None or first <= e['t'] <= end)]
    close = [e for e in samples if 'center_distance' in e]
    near_scan = [e for e in close if e.get('scan_in_person_bearing') is not None and
                 abs(e['center_distance'] - e['scan_in_person_bearing'] - .22) < .14]
    entries = 0
    in_zone = False
    for row in close:
        if row['center_distance'] < 1.2 and not in_zone:
            entries += 1
            in_zone = True
        elif row['center_distance'] > 1.3:
            in_zone = False
    waits = []
    paused = None
    for row in data:
        if row['t'] > end:
            break
        if row['kind'] == 'decision' and row['status'].endswith('due_to_hold'):
            if paused is not None:
                waits.append(row['t'] - paused)
                paused = None
        if row['kind'] != 'mission':
            continue
        state = row['status'].split()[0]
        if state == 'PAUSED':
            paused = row['t']
        elif paused is not None and (state in ('RESUMING', 'DETOUR_STARTED') or row in terminal):
            waits.append(row['t'] - paused)
            paused = None
    if paused is not None:
        waits.append(end - paused)
    return dict(
        result=terminal[-1]['status'] if not ongoing else 'no final mission terminal observed',
        terminal_results=[e['status'] for e in terminal],
        completed_tasks=sum(e['status'].startswith('SUCCEEDED ') for e in terminal),
        duration_s=round(end-first, 2) if first is not None and not ongoing else None,
        min_center_distance_m=min((round(e['center_distance'], 3) for e in close), default=None),
        approx_min_surface_gap_m=min(
            (round(e['center_distance'] - .23 - .22, 3) for e in close), default=None),
        entries_within_1_2m=entries,
        traffic_decisions=[e['status'] for e in data if e['kind'] == 'decision'],
        memory_updates=[e['status'] for e in data if e['kind'] == 'memory'],
        lidar_agreement_samples=len(near_scan),
        lethal_grid_samples=sum(e.get('local_cost_near_person') == 100 for e in near_scan),
        person_x_span_m=round(max(e['person'][0] for e in close)-min(e['person'][0] for e in close), 3)
        if close else None,
        person_y_span_m=round(max(e['person'][1] for e in close)-min(e['person'][1] for e in close), 3)
        if close else None,
        pauses=sum(e['status'].startswith('PAUSED ') for e in commands),
        resumes=sum(e['status'].startswith('RESUMING ') for e in commands),
        detour_restarts=sum(e['status'].startswith('DETOUR_STARTED ') for e in commands) +
        sum(e['kind'] == 'decision' and e['status'].endswith('due_to_hold') for e in data),
        waiting_s=round(sum(waits), 2),
        detour_completed=any(e['status'].startswith('DETOUR_COMPLETED ') for e in commands),
        north_connector_samples=sum(abs(e['robot'][0]) < .35 and e['robot'][1] > 2.1 for e in samples),
        camera_person_frames=sum(e['kind'] == 'vision' and any(
            d['class'] == 'person' for d in e['detections']) for e in data),
    )


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('folders', nargs='+', type=Path)
    args = parser.parse_args()
    for folder in args.folders:
        print(json.dumps({'trial': folder.name, **summarize(folder)}, ensure_ascii=False))


if __name__ == '__main__':
    main()
