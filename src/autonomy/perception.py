"""How much free floor is in front of the rover, from one camera.

The rover has no distance sensors, so obstacles are found the way a person
would with one eye: the floor right in front of the rover is assumed to be
clear, and anything that doesn't look like it is an obstacle. (This is
"appearance-based obstacle detection", Ulrich & Nourbakhsh, 2000.)

For each column of the image, the detector looks up from the bottom edge until
the floor stops, and turns that image row into a distance on the ground with
the camera's height and field of view. Objects YOLO recognises (chairs,
people, bags...) are added too: the bottom edge of each box is where it
touches the floor.

The result is a Clearance: one distance per direction across the camera's
view, which the explore mode and the follower's obstacle guard steer by.

Works well on plain floors (carpet, lino, concrete) and gets cautious on busy
patterned ones (patterns look like obstacles), which is the safe way to fail.
If something is right up against the camera, the "floor" sample is the
obstacle itself, everything else looks like an obstacle, and the rover turns
away. Needs only numpy.
"""
import math
from dataclasses import dataclass, field

import numpy as np


@dataclass
class Clearance:
    """Free distance (metres) in each direction across the camera's view, left to right."""
    time: float
    ranges: list
    hfov_deg: float = 66.0
    blind: float = 0.45  # anything closer than this reads as this (the camera can't see the floor nearer)
    max_range: float = 3.0
    source: str = "vision"
    obstacles: list = field(default_factory=list)  # (bin, distance) of the closest thing in each blocked bin

    def bearings(self):
        """Bearing (degrees, + right) of the middle of each range bin."""
        n = len(self.ranges)
        half = math.tan(math.radians(self.hfov_deg / 2))
        return [math.degrees(math.atan((2 * (k + 0.5) / n - 1) * half)) for k in range(n)]

    def bin_of_x(self, x):
        """Range bin for an image x (fraction of the width)."""
        return max(0, min(len(self.ranges) - 1, int(x * len(self.ranges))))

    def ahead(self, half_width_bins=2, exclude=None):
        """Closest range in the bins straight ahead, optionally ignoring some bins (e.g. the person followed)."""
        mid = len(self.ranges) // 2
        picks = [self.ranges[k] for k in range(mid - half_width_bins, mid + half_width_bins)
                 if 0 <= k < len(self.ranges) and not (exclude and k in exclude)]
        return min(picks) if picks else self.max_range


@dataclass
class CameraGeometry:
    hfov_deg: float = 66.0
    height: float = 0.20  # camera lens height above the floor (m)
    horizon: float = 0.5  # where the horizon sits in the image, as a fraction from the top (0.5 = level camera)
    aspect: float = 16 / 9

    def row_to_distance(self, y, max_range):
        """Ground distance (m) for an image row y (fraction from the top); max_range above the horizon."""
        tan_v = math.tan(math.radians(self.hfov_deg / 2)) / self.aspect
        below = (y - self.horizon) * 2 * tan_v
        if below <= 1e-6:
            return max_range
        return min(max_range, self.height / below)

    def distance_to_row(self, d):
        """Image row (fraction from the top) where the floor d metres away appears."""
        tan_v = math.tan(math.radians(self.hfov_deg / 2)) / self.aspect
        return self.horizon + self.height / max(d, 1e-3) / (2 * tan_v)


class FloorFreeSpace:
    def __init__(self, geometry=None, bins=32, max_range=3.0, sample_step=8):
        self.geo = geometry or CameraGeometry()
        self.bins = bins
        self.max_range = max_range
        self.step = sample_step  # look at every n-th pixel: plenty for this and fast
        self.model = None  # learned floor appearance (mean, std), updated while the way ahead is clear
        self.last_mask = None  # obstacle mask of the last frame (for debugging/overlays)

    @property
    def blind(self):
        return self.geo.row_to_distance(1.0, self.max_range)

    @staticmethod
    def features(rgb):
        """Per pixel: red and green share of the colour (ignores shading) and brightness."""
        f = rgb.astype(np.float32) + 1.0
        total = f.sum(axis=2)
        return np.stack([f[..., 0] / total, f[..., 1] / total, total / (3 * 256)], axis=2)

    def estimate(self, rgb, time, detections=(), ignore=None):
        """Clearance from an RGB frame (H x W x 3 uint8) and optional YOLO detections (fractions of the frame).

        ignore: a detection not to count as an obstacle (e.g. the person being followed)."""
        small = rgb[::self.step, ::self.step]
        h, w, _ = small.shape
        feats = self.features(small)
        # Reference: the floor just in front of the rover (bottom middle of the image).
        ref = feats[int(h * 0.85):, int(w * 0.35):int(w * 0.65)].reshape(-1, 3)
        mean, std = ref.mean(axis=0), ref.std(axis=0)
        blocked_ahead = False
        if self.model is None:
            self.model = (mean, std)
        else:
            m_mean, m_std = self.model
            # If the reference patch looks nothing like the floor learned so far, something is right in front.
            gap = np.abs(mean - m_mean) / (m_std * 3 + np.array([0.02, 0.02, 0.12]))
            if gap.max() > 1.0:
                blocked_ahead = True
                mean, std = m_mean, m_std
        tol = np.maximum(std * 3.0, np.array([0.025, 0.025, 0.18]))
        obstacle = (np.abs(feats - mean) > tol).any(axis=2)
        self.last_mask = obstacle

        # Look up each column from the bottom for the first obstacle (two rows in a row, to ignore specks).
        horizon_row = int(math.ceil(self.geo.horizon * h))
        pair = obstacle[1:] & obstacle[:-1]  # pair[r] -> rows r and r+1 both obstacle
        pair[:max(0, horizon_row - 1)] = False
        any_hit = pair.any(axis=0)
        first_from_bottom = (h - 2) - np.argmax(pair[::-1], axis=0)  # lowest such row
        rows = np.where(any_hit, first_from_bottom + 1, -1)
        col_dist = np.array([self.geo.row_to_distance((r + 0.5) / h, self.max_range) if r >= 0 else self.max_range
                             for r in rows])

        ranges = [self.max_range] * self.bins
        for c in range(w):
            k = min(self.bins - 1, c * self.bins // w)
            ranges[k] = min(ranges[k], col_dist[c])
        if blocked_ahead:
            mid = self.bins // 2
            for k in range(mid - self.bins // 8, mid + self.bins // 8):
                ranges[k] = self.blind
        else:
            # Only learn the floor's look while the way ahead is clear.
            self.model = (self.model[0] * 0.95 + mean * 0.05, self.model[1] * 0.95 + std * 0.05)
        ranges = add_detections(ranges, detections, self.geo, self.max_range, ignore)
        ranges = [max(self.blind, r) for r in ranges]
        return Clearance(time, ranges, self.geo.hfov_deg, self.blind, self.max_range)


def add_detections(ranges, detections, geometry, max_range, ignore=None, min_conf=0.4):
    """Lower the ranges where detected objects stand: a box's bottom edge is where it meets the floor."""
    ranges = list(ranges)
    n = len(ranges)
    for d in detections:
        if d is ignore or d.conf < min_conf:
            continue
        dist = geometry.row_to_distance(d.y2, max_range)
        for k in range(max(0, int(d.x1 * n)), min(n, int(math.ceil(d.x2 * n)))):
            ranges[k] = min(ranges[k], dist)
    return ranges
