"""Relative, anchored two-arm retargeting. Poses are xyz metres + xyzw."""
import math
from time import monotonic

import numpy as np
from scipy.spatial.transform import Rotation

SIDES = ("left", "right")


def pose(values):
    a = np.asarray(values, dtype=float)
    if a.shape != (7,) or not np.isfinite(a).all() or abs(np.linalg.norm(a[3:]) - 1) > .01:
        raise ValueError("invalid pose")
    return a


class Control:
    def __init__(self, axes=None, clock=monotonic):
        self.axes = Rotation.from_matrix(np.eye(3) if axes is None else axes)
        self.clock = clock
        self.tracked = None
        self.seen = -math.inf
        self.anchor = None
        self.last = None
        self.reason = "Waiting for both markers"

    def hold(self, reason):
        self.anchor = None
        self.reason = reason

    def observe(self, hands):
        if self.clock() - self.seen > .35:
            self.hold("Camera timeout")
        self.tracked = None
        self.tracked = {s: pose(hands[s]) for s in SIDES} if hands else None
        self.seen = self.clock()
        if self.tracked is None:
            self.hold("Tracking lost")

    def engage(self, measured):
        if self.tracked is None or self.clock() - self.seen > .35:
            raise ValueError("Both markers must be visible")
        self.last = {s: pose(measured[s]) for s in SIDES}
        self.anchor = (self.tracked.copy(), self.last.copy())
        self.reason = "Following"

    def targets(self, dt):
        if self.clock() - self.seen > .35:
            self.hold("Camera timeout")
        if self.anchor is None:
            return None
        targets = {}
        for s in SIDES:
            hand, start = (part[s] for part in self.anchor)
            current = self.tracked[s]
            delta = self.axes.apply(current[:3] - hand[:3])
            if np.linalg.norm(delta) > .30:
                self.hold("Workspace limit")
                return None
            prev = self.last[s]
            step = start[:3] + delta - prev[:3]
            xyz = prev[:3] + step * min(1., .10 * dt / max(np.linalg.norm(step), 1e-12))
            orientation = Rotation.from_quat
            relative = orientation(current[3:]) * orientation(hand[3:]).inv()
            target = self.axes * relative * self.axes.inv() * orientation(start[3:])
            diff = (target * orientation(prev[3:]).inv()).as_rotvec()
            turn = Rotation.from_rotvec(diff * min(1., .5 * dt / max(np.linalg.norm(diff), 1e-12)))
            targets[s] = np.r_[xyz, (turn * orientation(prev[3:])).as_quat()]
        self.last = targets
        return {s: p.tolist() for s, p in targets.items()}
