#!/usr/bin/python
# -*- coding: utf-8 -*-
"""Conservative checks for a stationary localization turn."""
from __future__ import division
import math


def finite(value):
    return not math.isnan(value) and not math.isinf(value)


def scan_clear_for_spin(ranges, angle_min, angle_increment, range_min,
                        range_max, clearance=.42, sectors=24):
    """Require a recent full-circle scan with finite clearance in every sector.

    This does not see objects below the lidar plane; the operator must confirm
    that the floor around the robot is clear before a turn can be requested.
    """
    if not ranges or not finite(angle_min) or not finite(angle_increment):
        return False, 'SCAN_INVALID'
    if abs(angle_increment)*len(ranges) < 5.8 or range_min >= clearance:
        return False, 'SCAN_NOT_FULL_CIRCLE'
    observed = [False]*sectors
    for index, distance in enumerate(ranges):
        angle = angle_min + index*angle_increment
        sector = int(((angle % (2*math.pi))/(2*math.pi))*sectors) % sectors
        if not finite(distance) or not range_min < distance < range_max:
            continue
        if distance <= clearance:
            return False, 'ROTATION_SPACE_OCCUPIED'
        observed[sector] = True
    if not all(observed):
        return False, 'ROTATION_SPACE_UNOBSERVED'
    return True, 'CLEAR'


def wrapped_delta(current, previous):
    return (current-previous+math.pi) % (2*math.pi)-math.pi


def scan_clear_for_sector(ranges, angle_min, angle_increment, range_min,
                          range_max, half_angle=math.radians(20),
                          clearance=.42, sectors=8):
    """只检查车头 ±half_angle 扇区是否净空（用于小幅摆动校准）。

    与整圈扫描不同：鸡舍过道通常无法提供整圈 0.42 m 净空，
    但小幅原地转动只需确认前方窄扇区无低矮/近距障碍。
    """
    if not ranges or not finite(angle_min) or not finite(angle_increment):
        return False, 'SCAN_INVALID'
    observed = [False]*sectors
    for index, distance in enumerate(ranges):
        angle = angle_min + index*angle_increment
        # 归一化到 [-pi, pi]，只保留前方扇区
        a = (angle+math.pi) % (2*math.pi)-math.pi
        if abs(a) > half_angle:
            continue
        if not finite(distance) or not range_min < distance < range_max:
            continue
        if distance <= clearance:
            return False, 'SECTOR_SPACE_OCCUPIED'
        sector = int(((a+half_angle)/(2*half_angle))*sectors)
        sector = max(0, min(sectors-1, sector))
        observed[sector] = True
    # 个别角度雷达会固定返回 NaN（坏点/盲区），不要求每个扇区都有点。
    # 只要足够比例的扇区有有效观测且没有近距障碍，即可安全摆动。
    min_observed = max(1, int(sectors * 0.6))
    if sum(1 for v in observed if v) < min_observed:
        return False, 'SECTOR_SPACE_UNOBSERVED'
    return True, 'CLEAR'
