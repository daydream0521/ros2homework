#!/usr/bin/env python3
"""Cut a short presentation video from the real camera recordings and event times."""
import argparse
import json
from pathlib import Path
from subprocess import run
from tempfile import TemporaryDirectory

import cv2


def load(folder):
    with (folder / 'events.jsonl').open() as log:
        entries = [json.loads(line) for line in log]
    first = next(row['t'] for row in entries
                 if row['kind'] == 'sample' and row.get('vision_image_stamp') is not None)
    return entries, first


def clip(writer, folder, title, event, before, duration):
    entries, first = load(folder)
    mark = next(row for row in entries if row.get('status', '').startswith(event))
    offset = max(0., mark['t'] - first - before)
    camera = cv2.VideoCapture(str(folder / 'camera.avi'))
    fps = camera.get(cv2.CAP_PROP_FPS)
    if fps <= 0:
        raise RuntimeError(f'Cannot read real camera recording in {folder}')
    camera.set(cv2.CAP_PROP_POS_FRAMES, round(offset * fps))
    written = 0
    try:
        for _ in range(round(duration * fps)):
            success, frame = camera.read()
            if not success:
                break
            canvas = cv2.copyMakeBorder(frame, 62, 0, 0, 0, cv2.BORDER_CONSTANT, value=(40, 31, 19))
            cv2.putText(canvas, title, (13, 25), cv2.FONT_HERSHEY_SIMPLEX,
                        .69, (235, 245, 255), 1, cv2.LINE_AA)
            if offset + written / fps + first >= mark['t']:
                detail = mark['status'].split(' ticket=', 1)[0]
                cv2.putText(canvas, detail[:90], (13, 50), cv2.FONT_HERSHEY_SIMPLEX,
                            .47, (173, 222, 255), 1, cv2.LINE_AA)
            writer.write(canvas)
            written += 1
    finally:
        camera.release()
    if not written:
        raise RuntimeError(f'Empty clip for {event} in {folder}')
    print(f'{folder.name}: {mark["status"]}, clip {offset:.1f}–{offset + written / fps:.1f}s')
    return written / fps


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--crossing', type=Path, required=True)
    parser.add_argument('--detour', type=Path, required=True)
    parser.add_argument('--priority', type=Path, required=True)
    parser.add_argument('--resume', type=Path)
    parser.add_argument('--handoff', type=Path, required=True)
    parser.add_argument('--ffmpeg', default='ffmpeg')
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with TemporaryDirectory() as temp:
        source = Path(temp) / 'edited.avi'
        writer = cv2.VideoWriter(str(source), cv2.VideoWriter_fourcc(*'MJPG'), 5., (640, 542))
        try:
            durations = [
                clip(writer, args.crossing, '1  Pedestrian crossing', 'start crossing', 1., 10.),
                clip(writer, args.detour, '2  Stop and wait', 'PAUSED ', 2., 11.),
                clip(writer, args.detour, '3  Navigate through the north connector',
                     'DETOUR_REACHED north_west', 1., 8.),
            ]
            if args.resume:
                durations.append(clip(writer, args.resume, 'Passage clears and navigation resumes',
                                      'RESUMING ', 2., 6.))
            durations += [
                clip(writer, args.priority, '4  Urgent delivery interrupts patrol',
                     'TASK_SUSPENDED ', 1., 7.),
                clip(writer, args.priority, '5  Resume patrol at ward B',
                     'TASK_RESTORED ', 1., 7.),
                clip(writer, args.handoff, '6  Ward staff confirms delivery',
                     'CONFIRMATION_ACCEPTED ', 2., 8.),
            ]
        finally:
            writer.release()
        print(f'Duration: {sum(durations):.1f}s')
        run([args.ffmpeg, '-hide_banner', '-loglevel', 'error', '-y', '-i', str(source),
             '-an', '-c:v', 'libx264', '-threads', '1', '-pix_fmt', 'yuv420p',
             '-movflags', '+faststart', str(args.output)], check=True)


if __name__ == '__main__':
    main()
