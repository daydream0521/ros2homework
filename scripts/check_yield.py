"""Deterministic odom-frame inputs, no simulator."""
import sys
from pathlib import Path
import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'src/hospital_vision/scripts'))
from yield_track import SurfaceTrack, conflict

for case, speed in [('approach', -.42), ('away', .50), ('stationary', 0.)]:
    track = SurfaceTrack()
    v = np.array([.26, 0.])
    for t in [1., 1.35, 1.65]:
        robot = v*t
        relative = np.array([2.95+speed*t, 0.])-robot
        result = track.observe(t, robot+relative, robot, v)
    print(case, result)
    assert result['valid'] and result['risk'] == (case == 'approach')
    assert abs(result['state'][2]-speed) < .04

for t, why in [(1.65, 'duplicate_or_old'), (1.4, 'duplicate_or_old'), (2.7, 'gap'), (3., 'jump')]:
    info = track.observe(t, np.array([1. if t == 3. else 3., 0.]), robot, v)
    print(t, info)
    assert not info['valid'] and not info['risk'] and info['reason'] == why

for case, u, expected in [('cross', [-.6, -.3], True), ('mistimed', [-.6, -1.4], False),
                          ('matched', [0., 0.], False)]:
    result = conflict(np.array([2., 1.]), np.array(u))
    print(case, result)
    assert result['risk'] == expected
