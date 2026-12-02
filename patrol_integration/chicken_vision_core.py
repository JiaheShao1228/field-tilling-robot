#!/usr/bin/python
# -*- coding: utf-8 -*-
"""Chicken vision core: detect yellow chicks in an RGB frame.

NumPy reference detector for offline tests and OpenCV detector for the robot.
OpenCV convention: hue 0..179, saturation 0..255, value 0..255.
"""
from __future__ import division
import numpy as np


CHICKEN_VISION_STOPS = {
    'CHICKEN': 'BRAKE_CHICKEN_VISION',
    'CLEARING': 'WAIT_CHICKEN_CLEAR',
    'STALE': 'WAIT_CHICKEN_CAMERA',
}
OBSTACLE_EVIDENCE_GAP = 2.2
# Cover the one-second clearance check plus normal frame delivery jitter.
# Confirmed clearance and stale frames still end this permission immediately.
RETREAT_MISS_GRACE = 1.10


class VisionClearance(object):
    """Require consecutive processed frames before granting camera clearance."""

    def __init__(self, stale_after, release_hold):
        self.stale_after = stale_after
        self.release_hold = release_hold
        self.invalidate()

    def invalidate(self):
        self.last_stamp = None
        self.last_detection = None
        self.obstacle_since = None
        self.reset_frame_state()

    def reset_frame_state(self):
        self.visible = False
        self.clear_since = None
        self.clear_frames = 0
        self.visible_since = None

    def observe(self, stamp, visible):
        if self.last_stamp is not None and stamp <= self.last_stamp:
            return
        continuous = (self.last_stamp is not None and
                      stamp - self.last_stamp <= self.stale_after)
        recent_detection = (self.last_detection is not None and
                            stamp - self.last_detection <= OBSTACLE_EVIDENCE_GAP)
        self.last_stamp = stamp
        self.visible = visible
        if visible:
            if not continuous or self.visible_since is None:
                self.visible_since = stamp
            if self.obstacle_since is None or (not continuous and not recent_detection):
                self.obstacle_since = stamp
            self.last_detection = stamp
            self.clear_since = None
            self.clear_frames = 0
        else:
            self.visible_since = None
            if not continuous or self.clear_since is None:
                self.clear_since = stamp
                self.clear_frames = 1
                if not continuous and not recent_detection:
                    self.obstacle_since = None
            else:
                self.clear_frames += 1
                if self.retreat_clear():
                    self.obstacle_since = None

    def visible_seconds(self):
        if self.visible_since is None:
            return 0.
        return self.last_stamp - self.visible_since

    def blocked_seconds(self):
        if not self.visible or self.obstacle_since is None:
            return 0.
        return self.last_stamp-self.obstacle_since

    def retreat_clear(self):
        return (self.clear_frames >= 4 and
                self.last_stamp-self.clear_since >= self.release_hold)

    def status(self, now):
        if self.last_stamp is None or now < self.last_stamp - .2:
            self.invalidate()
            return 'STALE'
        if now - self.last_stamp > self.stale_after:
            # No stale frame can authorize motion. Keep the episode timestamp
            # only for a fresh detection that returns within the clear window.
            self.reset_frame_state()
            return 'STALE'
        if self.visible:
            return 'CHICKEN'
        return 'CLEAR_CONFIRMED' if self.retreat_clear() else 'CLEARING'


def vision_brake_reason(enabled, status, status_at, now,
                        backoff_started=False, retreat_clear=False,
                        retreat_recent=False):
    if not enabled:
        return None
    if status_at is None or not 0 <= now - status_at <= .5:
        return 'WAIT_CHICKEN_CAMERA'
    if backoff_started and status in ('CLEARING', 'CLEAR_CONFIRMED'):
        if status == 'CLEARING' and retreat_recent and not retreat_clear:
            return 'BRAKE_CHICKEN_VISION'
        return None if retreat_clear else 'WAIT_CHICKEN_CLEAR'
    if status == 'CLEAR_CONFIRMED':
        return None
    return CHICKEN_VISION_STOPS.get(status, 'WAIT_CHICKEN_CAMERA')


def rgb_to_hsv(rgb):
    """Convert an (H, W, 3) uint8 RGB image to HSV (OpenCV ranges)."""
    a = np.asarray(rgb, dtype=np.float32) / 255.0
    r, g, b = a[:, :, 0], a[:, :, 1], a[:, :, 2]
    mx = np.maximum(np.maximum(r, g), b)
    mn = np.minimum(np.minimum(r, g), b)
    diff = mx - mn
    v = mx

    h = np.zeros_like(mx)
    nz = diff > 1e-6
    # 互斥分支，按 OpenCV 优先级：mx==r 优先（覆盖 r==g 的黄色边界）。
    r_case = nz & (mx == r)
    h[r_case] = ((g[r_case] - b[r_case]) / diff[r_case]) % 6.0
    g_case = nz & (mx == g) & ~r_case
    h[g_case] = (b[g_case] - r[g_case]) / diff[g_case] + 2.0
    b_case = nz & (mx == b) & ~g_case & ~r_case
    h[b_case] = (r[b_case] - g[b_case]) / diff[b_case] + 4.0
    h = h * 30.0  # 扇区(0..6) -> OpenCV hue(0..179)。纯黄=30。

    s = np.zeros_like(mx)
    s[mx > 1e-6] = diff[mx > 1e-6] / mx[mx > 1e-6]
    s *= 255.0
    v *= 255.0
    return h, s, v


def sampled_roi(image, roi_top, stride):
    cut = int(image.shape[0] * roi_top)
    return np.ascontiguousarray(image[cut::stride, ::stride, :])


def yellow_mask(rgb, h_min=20, h_max=36, s_min=90, v_min=90,
                roi_top=0.25, stride=1):
    """Return boolean mask of 'yellow chick' pixels.

    roi_top: ignore the top fraction of the frame (usually wall / bright
    ceiling / the operator's white card), reducing false positives.

    stride: subsample the ROI by this factor before the HSV conversion. HSV
    over a full 640x480 frame costs ~0.6 s on the Jetson Nano, which is longer
    than the vision freshness window: every frame was then thrown away after
    processing and the gate sat in WAIT_CHICKEN_CAMERA forever. Sampling every
    Nth pixel keeps the hue/saturation of the sampled pixels exactly (no
    blending), and shrinks the work by stride^2.
    """
    a = sampled_roi(np.asarray(rgb), roi_top, max(1, int(stride)))
    h, s, v = rgb_to_hsv(a)
    return (h >= h_min) & (h <= h_max) & (s >= s_min) & (v >= v_min)


def _component_shape_ok(area, box, max_aspect, min_fill):
    """Reject thin/elongated blobs (floor tape, cable, skirting line).

    A chick is compact: its bounding box is roughly as tall as it is wide,
    and its pixels fill a good part of that box. A strip of yellow tape is
    either long and narrow (bad aspect) or diagonal (small fill ratio).
    """
    if box is None:
        return False
    left, top, right, bottom = box
    width = right - left + 1
    height = bottom - top + 1
    if width <= 0 or height <= 0:
        return False
    long_side = max(width, height)
    short_side = min(width, height)
    if long_side > max_aspect * short_side:
        return False
    if area < min_fill * width * height:
        return False
    return True


def _largest_component(mask, min_area, max_aspect=2.2, min_fill=0.42):
    """Largest 8-connected component that also looks like a chick.

    Iterates only over True pixels, so it stays fast on sparse masks. Every
    component is measured, not just the first one above min_area: a long
    yellow floor tape must be skipped even when it is larger than a real
    chick elsewhere in the frame.

    Returns (accepted_area, accepted_box, raw_area, raw_box) where the raw
    pair is the largest blob regardless of shape, so callers can log what was
    rejected and tune max_aspect/min_fill on the spot.
    """
    h, w = mask.shape
    visited = np.zeros((h, w), dtype=bool)
    ys, xs = np.nonzero(mask)
    best = 0
    best_box = None
    raw = 0
    raw_box = None
    stack = []
    for y0, x0 in zip(ys, xs):
        if visited[y0, x0]:
            continue
        visited[y0, x0] = True
        stack.append((int(y0), int(x0)))
        area = 0
        left = right = int(x0)
        top = bottom = int(y0)
        while stack:
            y, x = stack.pop()
            area += 1
            if x < left:
                left = x
            elif x > right:
                right = x
            if y < top:
                top = y
            elif y > bottom:
                bottom = y
            for dy in (-1, 0, 1):
                ny = y + dy
                if ny < 0 or ny >= h:
                    continue
                for dx in (-1, 0, 1):
                    if dx == 0 and dy == 0:
                        continue
                    nx = x + dx
                    if nx < 0 or nx >= w:
                        continue
                    if mask[ny, nx] and not visited[ny, nx]:
                        visited[ny, nx] = True
                        stack.append((ny, nx))
        if area < min_area:
            continue
        box = (left, top, right, bottom)
        if area > raw:
            raw = area
            raw_box = box
        if area > best and _component_shape_ok(area, box, max_aspect,
                                               min_fill):
            best = area
            best_box = box
    return best, best_box, raw, raw_box


def _shape_metrics(area, box, step):
    width = height = 0
    aspect = 0.
    fill = 0.
    if box is not None:
        left, top, right, bottom = box
        width = (right - left + 1) * step
        height = (bottom - top + 1) * step
        if width and height:
            aspect = max(width, height) / float(min(width, height))
            fill = area / float((right - left + 1) * (bottom - top + 1))
    return width, height, aspect, fill


def detect(rgb, h_min=20, h_max=36, s_min=90, v_min=90,
           min_area=150, roi_top=0.25, stride=1,
           max_aspect=2.2, min_fill=0.42):
    """Detect chicken-sized yellow blobs.

    Returns dict(chicken, area, pixels, width, height, aspect, fill).
    'chicken' is True when a connected yellow blob reaches the area
    threshold *and* is compact enough to be a standing chick; long thin
    yellow floor tape is ignored by the aspect/fill test.
    `min_area` is always the full-resolution pixel count: with stride=N the
    threshold is divided by N^2 so the physical size demanded stays the same.
    """
    step = max(1, int(stride))
    scaled_min = max(1, int(round(min_area / float(step * step))))
    mask = yellow_mask(rgb, h_min, h_max, s_min, v_min, roi_top, step)
    pixels = int(mask.sum())
    area, box, raw, raw_box = (
        _largest_component(mask, scaled_min, max_aspect, min_fill)
        if pixels >= scaled_min else (0, None, 0, None))
    width, height, aspect, fill = _shape_metrics(area, box, step)
    raw_width, raw_height, raw_aspect, raw_fill = _shape_metrics(
        raw, raw_box, step)
    return {'chicken': bool(box is not None and area >= scaled_min),
            'area': int(area) * step * step,
            'pixels': pixels * step * step,
            'min_area': scaled_min,
            'width': int(width), 'height': int(height),
            'aspect': round(aspect, 2), 'fill': round(fill, 2),
            'raw_area': int(raw) * step * step,
            'raw_width': int(raw_width), 'raw_height': int(raw_height),
            'raw_aspect': round(raw_aspect, 2), 'raw_fill': round(raw_fill, 2)}


def detect_bgr(bgr, h_min=20, h_max=36, s_min=90, v_min=90,
               min_area=150, roi_top=0.25, stride=1,
               max_aspect=2.2, min_fill=0.42):
    """Same color, ROI, area and compactness rules, run in OpenCV."""
    import cv2
    step = max(1, int(stride))
    scaled_min = max(1, int(round(min_area / float(step*step))))
    roi = sampled_roi(bgr, roi_top, step)
    hsv = cv2.cvtColor(roi, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, (h_min, s_min, v_min), (h_max, 255, 255))
    pixels = cv2.countNonZero(mask)
    area = 0
    box = None
    raw = 0
    raw_box = None
    if pixels >= scaled_min:
        _, _, stats, _ = cv2.connectedComponentsWithStats(mask, connectivity=8)
        for idx in range(1, stats.shape[0]):
            candidate = int(stats[idx, cv2.CC_STAT_AREA])
            if candidate < scaled_min:
                continue
            left = int(stats[idx, cv2.CC_STAT_LEFT])
            top = int(stats[idx, cv2.CC_STAT_TOP])
            width = int(stats[idx, cv2.CC_STAT_WIDTH])
            height = int(stats[idx, cv2.CC_STAT_HEIGHT])
            candidate_box = (left, top, left + width - 1, top + height - 1)
            if candidate > raw:
                raw = candidate
                raw_box = candidate_box
            if candidate > area and _component_shape_ok(
                    candidate, candidate_box, max_aspect, min_fill):
                area = candidate
                box = candidate_box
    width, height, aspect, fill = _shape_metrics(area, box, step)
    raw_width, raw_height, raw_aspect, raw_fill = _shape_metrics(
        raw, raw_box, step)
    return {'chicken': box is not None,
            'area': area*step*step,
            'pixels': pixels*step*step,
            'min_area': scaled_min,
            'width': int(width), 'height': int(height),
            'aspect': round(aspect, 2), 'fill': round(fill, 2),
            'raw_area': raw*step*step,
            'raw_width': int(raw_width), 'raw_height': int(raw_height),
            'raw_aspect': round(raw_aspect, 2), 'raw_fill': round(raw_fill, 2)}
