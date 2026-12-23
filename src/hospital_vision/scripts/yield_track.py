"""Single fresh laser surface track in odom. Adapted from ar_dcbf_mpc_nav/core."""

import numpy as np


def conflict(r, u):
    # Radial time to the buffer, plus simultaneous closest approach over 4 s.
    closing = -float(r @ u) / max(float(np.linalg.norm(r)), 1e-6)
    ttc = max(0., (float(np.linalg.norm(r)) - .75) / closing) if closing > .05 else None
    closest = float(np.clip(-(r @ u) / (u @ u), 0., 4.)) if u @ u > 1e-6 else 0.
    gap = float(np.linalg.norm(r + u * closest))
    return dict(closing=closing, ttc=ttc, t_star=closest, d_star=gap,
                risk=ttc is not None and ttc <= 4. and gap < 1.10)


class SurfaceTrack:
    def __init__(self):
        self.last = None

    def observe(self, t, point, robot, velocity):
        if self.last is not None and t <= self.last:
            return dict(valid=False, risk=False, reason='duplicate_or_old')
        dt = t - self.last if self.last is not None else 0.
        self.last = t
        # CV model and acceleration noise from _KFTrack, measured in metres.
        reset = 'first' if not dt else 'gap' if dt > .8 else ''
        if not reset:
            f = np.eye(4)
            f[:2, 2:] = dt * np.eye(2)
            predicted = f @ self.state
            residual = point - predicted[:2]
            if np.linalg.norm(residual) > .28 + .9 * dt:
                reset = 'jump'
        if reset:
            self.state = np.r_[point, 0., 0.]
            self.cov = np.diag([.01, .01, .60, .60])
            self.first, self.n = t, 1
        else:
            g = np.vstack([np.eye(2) * dt**2 / 2, np.eye(2) * dt])
            p = f @ self.cov @ f.T + .9**2 * (g @ g.T)
            k = np.linalg.solve(p[:2, :2] + .06**2 * np.eye(2), p[:2]).T
            self.state = predicted + k @ residual
            self.cov = p - k @ p[:2]
            self.n += 1
        valid = self.n >= 3 and t-self.first >= .35
        data = dict(valid=valid, risk=False, reason=reset or ('tracked' if valid else 'warming'),
                    n=self.n, span=t-self.first, measurement=point.tolist(), state=self.state.tolist(),
                    robot=robot.tolist(), velocity=velocity.tolist())
        if valid:
            data.update(conflict(self.state[:2]-robot, self.state[2:]-velocity))
        return data
