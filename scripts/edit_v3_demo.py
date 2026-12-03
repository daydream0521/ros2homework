#!/usr/bin/env python3
"""Edit observed Gazebo and nurse-console footage, keeping event provenance."""
import argparse
from pathlib import Path
from subprocess import run
from tempfile import TemporaryDirectory

import cv2
import numpy as np

from edit_v2_demo import clip


def panel(writer, source, seconds, title, movie=False):
    if movie:
        capture = cv2.VideoCapture(str(source))
    else:
        still = cv2.imread(str(source))
    count = 0
    for _ in range(seconds * 5):
        valid, frame = capture.read() if movie else (still is not None, still)
        if not valid:
            break
        h, w = frame.shape[:2]
        scale = min(640 / w, 490 / h)
        frame = cv2.resize(frame, (round(w * scale), round(h * scale)))
        canvas = np.full((542, 640, 3), (39, 32, 21), dtype=np.uint8)
        x = (640 - frame.shape[1]) // 2
        y = 49 + (490 - frame.shape[0]) // 2
        canvas[y:y+frame.shape[0], x:x+frame.shape[1]] = frame
        cv2.putText(canvas, title, (15, 31), cv2.FONT_HERSHEY_SIMPLEX,
                    .68, (236,247,255), 1, cv2.LINE_AA)
        writer.write(canvas)
        count += 1
    if movie:
        capture.release()
    if not count:
        raise RuntimeError(f'Cannot open real capture {source}')


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--appearance', type=Path, required=True)
    parser.add_argument('--door', type=Path)
    parser.add_argument('--story', type=Path)
    parser.add_argument('--show-recheck', action='store_true')
    parser.add_argument('--console', type=Path, required=True)
    parser.add_argument('--memory', type=Path)
    parser.add_argument('--ffmpeg', default='ffmpeg')
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    if not (args.door or args.story):
        parser.error('provide --door or --story')
    if args.show_recheck and not args.story:
        parser.error('--show-recheck requires --story')
    with TemporaryDirectory() as temp:
        source = Path(temp) / 'v3.avi'
        writer = cv2.VideoWriter(str(source),cv2.VideoWriter_fourcc(*'MJPG'),5.,(640,542))
        try:
            if args.story:
                panel(writer, args.appearance/'hospital_v3.png', 4, 'Gazebo | hospital layout')
                panel(writer, args.console, 5, 'Nurse console | live ROS 2 map and camera', movie=True)
                steps = [
                    ('Patrol detects the corridor obstruction', 'DETECTED main', 2., 7.),
                    ('Patrol paused safely; urgent task starts', 'TASK_SUSPENDED ', 2., 7.),
                    ('Traffic memory selects the north passage', 'SELECTED north lowest_feasible_cost', 1., 5.),
                    ('LiDAR clears the moving door', 'DOOR_CLEAR_SCAN ', 1., 7.),
                    ('Ward B accepts delivery', 'CONFIRMATION_ACCEPTED ', 2., 6.),
                    ('Nurse station reached; patrol restored', 'TASK_RESTORED ', 2., 7.),
                ]
                if args.show_recheck:
                    steps.append(('New LiDAR observations clear the incident', 'CLEARED main t=', 3., 6.))
                for title, event, before, length in steps:
                    clip(writer, args.story, title, event, before, length)
            else:
                panel(writer, args.appearance/'hospital_dynamic.png', 3, 'Gazebo | V2 hospital')
                panel(writer, args.appearance/'hospital_v3.png', 4, 'Gazebo | V3 hospital')
                clip(writer, args.appearance, 'Camera and scan confirm pedestrian yield', 'PAUSED ', 2., 12.)
                clip(writer, args.door, 'Door clears and robot crosses', 'DOOR_CLEAR_SCAN ', 2., 13.)
                if args.memory:
                    clip(writer, args.memory, 'Traffic memory informs the next task',
                         'SELECTED north lowest_feasible_cost', 3., 9.)
                panel(writer, args.console, 9, 'Nurse console | live ROS 2 map and path', movie=True)
        finally:
            writer.release()
        run([args.ffmpeg,'-v','error','-y','-i',str(source),'-an','-c:v','libx264',
             '-threads','1','-pix_fmt','yuv420p','-movflags','+faststart',str(args.output)],check=True)


if __name__ == '__main__':
    main()
