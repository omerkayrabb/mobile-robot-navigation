#!/usr/bin/env python3
"""Local scan matching for exploration only; does not publish or replace ROS TF."""
import math
from collections import deque
import numpy as np
try:
    from scipy.spatial import cKDTree
except ImportError:
    cKDTree = None


def rot(a):
    return np.array([[math.cos(a), -math.sin(a)], [math.sin(a), math.cos(a)]])


def wrap(a):
    return math.atan2(math.sin(a), math.cos(a))


def compose(a, b):
    return np.r_[a[:2] + rot(a[2]) @ b[:2], wrap(a[2] + b[2])]


def between(a, b):
    return np.r_[rot(-a[2]) @ (b[:2] - a[:2]), wrap(b[2] - a[2])]


class ScanMotion:
    def __init__(self):
        self.pose = np.zeros(3)
        self.raw = None
        self.key = None
        self.key_pose = None
        self.tree = None
        self.last_key = 0.
        self.last_stamp = None
        self.good_stamp = None
        self.history = deque(maxlen=150)
        self.accepted = 0
        self.rejected = 0
        self.bad_streak = 0
        self.error = float('inf')

    def nearest(self, points):
        if self.tree is not None:
            return self.tree.query(points)
        # NumPy-only fallback: bounded 180 x 180 correspondence matrix.
        square = np.sum((points[:, None, :] - self.key[None, :, :]) ** 2, axis=2)
        ids = np.argmin(square, axis=1)
        return np.sqrt(square[np.arange(len(points)), ids]), ids

    def update(self, scan, raw, laser_pose, stamp):
        ids = np.arange(0, len(scan.ranges), 2)
        r = np.asarray(scan.ranges)[ids]
        valid = np.isfinite(r) & (r >= max(.15, scan.range_min)) & (r < min(10., scan.range_max))
        angle = scan.angle_min + ids[valid]*scan.angle_increment + laser_pose[2]
        points = np.c_[r[valid]*np.cos(angle)+laser_pose[0], r[valid]*np.sin(angle)+laser_pose[1]]
        return self.update_points(points, raw, stamp)

    def update_points(self, points, raw, stamp):
        if self.last_stamp is not None and stamp <= self.last_stamp:
            return False
        self.last_stamp = stamp
        if len(points) < 45 or not np.isfinite(points).all() or not np.isfinite(raw).all():
            self.rejected += 1
            self.bad_streak += 1
            return False
        raw = np.asarray(raw, dtype=float)
        if self.raw is None:
            self.raw = raw
            self.set_key(points, stamp)
            self.good_stamp = stamp
            self.history.append((stamp, self.pose.copy()))
            self.error = 0.
            return True
        prior = compose(self.pose, between(self.raw, raw))
        p = between(self.key_pose, prior)
        self.raw = raw
        for _ in range(25):
            transformed = points @ rot(p[2]).T + p[:2]
            distances, ids = self.nearest(transformed)
            keep = distances < min(.40, np.quantile(distances, .85) + 1e-9)
            if np.count_nonzero(keep) < 45:
                break
            a, b = transformed[keep], self.key[ids[keep]]
            ac, bc = a.mean(0), b.mean(0)
            u, _, vt = np.linalg.svd((a-ac).T @ (b-bc))
            rotation = vt.T @ u.T
            if np.linalg.det(rotation) < 0:
                vt[-1] *= -1
                rotation = vt.T @ u.T
            translation = bc - rotation @ ac
            angle = math.atan2(rotation[1, 0], rotation[0, 0])
            p[:2] = rotation @ p[:2] + translation
            p[2] += angle
            if np.linalg.norm(translation) < .0002 and abs(angle) < .0002:
                break
        distances, _ = self.nearest(points @ rot(p[2]).T + p[:2])
        self.error = float(np.median(distances))
        fit = compose(self.key_pose, p)
        correction = between(prior, fit)
        good = (self.error < .08 and np.mean(distances < .15) > .70
                and np.linalg.norm(correction[:2]) < .15 and abs(correction[2]) < .30)
        self.pose = fit if good else prior
        if not good:
            self.rejected += 1
            self.bad_streak += 1
            return False
        self.accepted += 1
        self.bad_streak = 0
        self.good_stamp = stamp
        self.history.append((stamp, self.pose.copy()))
        delta = between(self.key_pose, self.pose)
        if np.linalg.norm(delta[:2]) > .35 or abs(delta[2]) > .30 or stamp-self.last_key > 5.:
            self.set_key(points, stamp)
        return True

    def set_key(self, points, stamp):
        self.key, self.key_pose = points.copy(), self.pose.copy()
        self.tree = cKDTree(points) if cKDTree is not None else None
        self.last_key = stamp

    def at(self, stamp):
        # Only short interpolation/nearest-sample use, never unbounded extrapolation.
        entries = tuple(self.history)
        if not entries or stamp < entries[0][0]-.25 or stamp > entries[-1][0]+.25:
            return None
        for (ta, pa), (tb, pb) in zip(entries, entries[1:]):
            if ta <= stamp <= tb:
                if tb-ta > .5:
                    return None
                fraction = (stamp-ta)/(tb-ta)
                return np.r_[pa[:2]+fraction*(pb[:2]-pa[:2]),
                             wrap(pa[2]+fraction*wrap(pb[2]-pa[2]))]
        return (entries[0][1] if stamp < entries[0][0] else entries[-1][1]).copy()

    def predict(self, raw):
        if self.raw is None:
            return None
        return compose(self.pose, between(self.raw, np.asarray(raw, dtype=float)))
