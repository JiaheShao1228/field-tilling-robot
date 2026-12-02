#!/usr/bin/python
# -*- coding: utf-8 -*-
"""Ground-plane extraction for a downward facing RGB-D camera."""
from __future__ import division
from collections import deque
import math
import random

import numpy as np


def acceptable(normal, height):
    return (abs(normal[0]) < .30 and normal[1] < -.65 and
            -.75 < normal[2] < -.12 and .08 < height < .70)


def fit_floor(points, seed=4):
    points = np.asarray(points, dtype=float).reshape((-1, 3))
    points = points[np.isfinite(points).all(axis=1)]
    points = points[(points[:, 2] > .45) & (points[:, 2] < 2.5)]
    if len(points) < 100:
        return None
    rng = random.Random(seed)
    indexes = list(range(len(points)))
    best = None
    for _ in range(80):
        sample = points[rng.sample(indexes, 3)]
        normal = np.cross(sample[1]-sample[0], sample[2]-sample[0])
        length = np.linalg.norm(normal)
        if length < 1e-6:
            continue
        normal /= length
        if normal[1] > 0:
            normal = -normal
        height = -np.dot(normal, sample[0])
        if not acceptable(normal, height):
            continue
        error = np.abs(points.dot(normal)+height)
        inliers = error < .018
        score = int(inliers.sum())
        if best is None or score > best[0]:
            best = (score, normal, height, inliers)
    if best is None or best[0] < max(35, len(points)*.12):
        return None
    # Refine the normal using all floor inliers, then validate it again.
    floor = points[best[3]]
    centroid = floor.mean(axis=0)
    _, _, vectors = np.linalg.svd(floor-centroid, full_matrices=False)
    normal = vectors[-1]
    if normal[1] > 0:
        normal = -normal
    height = -np.dot(normal, centroid)
    if not acceptable(normal, height):
        return None
    return normal, float(height), int(best[0]), len(points)


class FloorTracker(object):
    def __init__(self):
        self.planes = deque(maxlen=7)

    def update(self, fit):
        if fit is None:
            self.planes.clear()
            return None
        normal, height = fit[:2]
        self.planes.append((normal, height))
        if len(self.planes) < 5:
            return None
        normals = np.asarray([p[0] for p in self.planes])
        heights = np.asarray([p[1] for p in self.planes])
        middle = np.median(normals, axis=0)
        middle /= np.linalg.norm(middle)
        if (np.max(np.arccos(np.clip(normals.dot(middle), -1, 1))) > .20 or
                heights.max()-heights.min() > .12):
            return None
        return middle, float(np.median(heights))


def raised_points(points, plane, camera_xy, min_height=.08, min_ahead=.13):
    """Return body-frame temporary obstacles, with height above floor in z.

    min_height/min_ahead 可调：小鸡较矮时需降低离地阈值；相机下俯后
    近距离可见，可把 ahead 下界调小。默认保持历史值以兼容旧测试。
    """
    points = np.asarray(points, dtype=float).reshape((-1, 3))
    points = points[np.isfinite(points).all(axis=1)]
    if not len(points):
        return np.empty((0, 3))
    normal, offset = plane
    # Camera optical z points ahead; project it onto the measured floor.
    forward = np.asarray([0., 0., 1.])-normal[2]*normal
    forward /= np.linalg.norm(forward)
    left = np.cross(normal, forward)
    height = points.dot(normal)+offset
    ahead = points.dot(forward)+camera_xy[0]
    across = points.dot(left)+camera_xy[1]
    valid = ((height >= min_height) & (height <= .40) &
             (ahead >= min_ahead) & (ahead <= 2.4) &
             (np.abs(across) <= 1.1))
    result = np.column_stack((ahead[valid], across[valid], height[valid]))
    if not len(result):
        return result
    # Require spatial support; isolated IR noise must never become an obstacle.
    cells = np.floor(result[:, :2]/.04).astype(int)
    _, inverse, counts = np.unique(cells, axis=0, return_inverse=True,
                                   return_counts=True)
    result = result[counts[inverse] >= 3]
    return result[:3000]
