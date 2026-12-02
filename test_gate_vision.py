import sys
from pathlib import Path

import pytest
import numpy as np

sys.path.insert(0, str(Path(__file__).parent / 'patrol_integration'))
from patrol_integration.chicken_vision_core import vision_brake_reason
from patrol_integration.gate_core import (BackoffBudget, FrontClearance,
                                         chicken_backoff_clear,
                                         rear_lidar_observation)


@pytest.mark.parametrize('status,at,expected', [
    ('CHICKEN', 10., 'BRAKE_CHICKEN_VISION'),
    ('CLEARING', 10., 'WAIT_CHICKEN_CLEAR'),
    ('CLEAR_CONFIRMED', 10., None),
    ('CLEAR_CONFIRMED', 9., 'WAIT_CHICKEN_CAMERA'),
    ('CLEAR_CONFIRMED', None, 'WAIT_CHICKEN_CAMERA'),
    ('STALE', 10., 'WAIT_CHICKEN_CAMERA'),
    ('CLEAR', 10., 'WAIT_CHICKEN_CAMERA'),
])
def test_vision_brake_reason(status, at, expected):
    assert vision_brake_reason(True, status, at, 10.2) == expected


def test_disabled_vision_leaves_lidar_in_control():
    assert vision_brake_reason(False, 'CHICKEN', 10., 10.2) is None


def test_backoff_waits_for_stable_clearance_and_fresh_camera():
    assert vision_brake_reason(True, 'CLEAR_CONFIRMED', 10., 10.2,
                               backoff_started=True) == 'WAIT_CHICKEN_CLEAR'
    assert vision_brake_reason(True, 'CLEAR_CONFIRMED', 10., 10.2, True, True) is None
    assert vision_brake_reason(True, 'CLEARING', 10., 10.2, False, True) == 'WAIT_CHICKEN_CLEAR'
    assert vision_brake_reason(True, 'CLEAR_CONFIRMED', 10., 10.6, True, True) == 'WAIT_CHICKEN_CAMERA'
    assert vision_brake_reason(True, 'CLEARING', 10., 10.2, True, False,
                               retreat_recent=True) == 'BRAKE_CHICKEN_VISION'
    assert vision_brake_reason(True, 'CLEARING', 10., 10.2, False, False,
                               retreat_recent=True) == 'WAIT_CHICKEN_CLEAR'
    assert vision_brake_reason(True, 'STALE', 10., 10.2, True, False,
                               retreat_recent=True) == 'WAIT_CHICKEN_CAMERA'


def test_backoff_budget_preserves_remaining_motion_during_camera_pause():
    budget = BackoffBudget()
    budget.record_output(10., -.05)
    budget.record_output(10.1, 0.)
    assert not budget.exhausted_at(18.)
    assert budget.distance == pytest.approx(.005)
    assert budget.remaining_at(18.) == pytest.approx(.295)
    for i in range(40):
        budget.record_output(18.+i*.1, -.05)
    # 40 拍 = 3.9 s * 0.05 m/s = 0.195 m，还没用完 0.30 m 预算。
    assert not budget.exhausted_at(22.05)
    for i in range(25):
        budget.record_output(22.1+i*.1, -.05)
    assert budget.exhausted_at(24.6)


def test_backoff_budget_counts_the_selected_reverse_speed():
    budget = BackoffBudget()
    for i in range(81):
        budget.record_output(10.+i*.1, -.03)
    budget.record_output(18., 0.)
    assert budget.remaining_at(20.) == pytest.approx(.06)
    assert not budget.exhausted_at(20.)


def test_chicken_backoff_requires_rear_observation_and_a_clear_swept_path():
    observed = [True]*72
    stationary = (0., 0., 0.)
    assert chicken_backoff_clear([(.18, 0.)], observed, stationary, .1)
    assert not chicken_backoff_clear([(-.18, .06)], observed, stationary, .1)
    # 0.5 s 内的数据仍可用；再老就停车等待。
    assert chicken_backoff_clear([], observed, stationary, .4)
    assert not chicken_backoff_clear([], observed, stationary, .6)
    assert not chicken_backoff_clear([], observed, (.06, 0., 0.), .1)
    # 里程计静止噪声（麦轮横移零漂 / 轻微转向）不应永久挡住倒车。
    assert chicken_backoff_clear([], observed, (0., .025, .08), .1)
    assert not chicken_backoff_clear([], observed, (0., .05, 0.), .1)
    observed[0] = False
    assert not chicken_backoff_clear([], observed, stationary, .1)


def test_backoff_swept_check_accounts_for_the_faster_reverse_speed():
    observed = [True]*72
    assert chicken_backoff_clear([], observed, (-.05, 0., 0.), .1)
    assert not chicken_backoff_clear([(-.225, 0.)], observed, (-.05, 0., 0.), .1)
    stationary = (0., 0., 0.)
    assert not chicken_backoff_clear([(-.25, 0.)], observed, stationary, .1)
    assert chicken_backoff_clear([(-.25, 0.)], observed, stationary, .1, .05)


def test_slow_backoff_accepts_shorter_clear_space_without_ignoring_rear_obstacles():
    observed = [True]*72
    stationary = (0., 0., 0.)
    points = [(-.218, 0.)]
    assert not chicken_backoff_clear(points, observed, stationary, .1)
    assert chicken_backoff_clear(points, observed, stationary, .1, .03, True)
    assert not chicken_backoff_clear(points, observed, (-.05, 0., 0.), .1, .03, True)
    assert not chicken_backoff_clear([(-.184, 0.)], observed, stationary, .1, .03, True)
    assert not chicken_backoff_clear(points, observed, stationary, .6, .03, True)
    observed[0] = False
    assert not chicken_backoff_clear(points, observed, stationary, .1, .03, True)


def test_slow_backoff_moves_away_from_a_return_just_outside_the_front_bumper():
    observed = [True]*72
    stationary = (0., 0., 0.)
    points = [(.148, 0.)]
    assert not chicken_backoff_clear(points, observed, stationary, .1)
    assert chicken_backoff_clear(points, observed, stationary, .1, .03, True)
    assert not chicken_backoff_clear([(.13, 0.)], observed, stationary, .1, .03, True)
    assert not chicken_backoff_clear(points+[(-.184, 0.)], observed, stationary, .1,
                                    .03, True)


def test_full_scan_validates_rear_and_ignores_front_returns_for_backoff():
    step = 2*np.pi/720
    ranges = np.full(720, 1.4)
    ranges[360] = .2
    def rear():
        return rear_lidar_observation(ranges, -np.pi, step, .15, 16.,
                                      (0., 0., .1755), np.eye(3))

    observed, points = rear()
    assert sum(observed) == 20 and not points
    assert chicken_backoff_clear(points, observed, (0.,0.,0.), .1)
    ranges[0] = .185
    observed, points = rear()
    np.testing.assert_allclose(points, [(-.185, 0.)], atol=1e-6)
    assert not chicken_backoff_clear(points, observed, (0.,0.,0.), .1)
    # 量程内无回波（inf）表示这一段没有物体，不能据此拒绝倒车。
    ranges[:13] = np.inf
    observed, points = rear()
    assert not points
    assert chicken_backoff_clear(points, observed, (0.,0.,0.), .1)
    # 真正的盲区（该扇区根本没有波束）仍然要停车。
    blind = list(observed)
    blind[:10] = [False]*10
    assert not chicken_backoff_clear(points, blind, (0.,0.,0.), .1)


def test_front_clearance_uses_distinct_frames_and_tolerates_unrelated_blind_sectors():
    proof = FrontClearance()
    observed = [True]*72
    for sector in (29, 30, 42):
        observed[sector] = False
    assert proof.observe(True, 10., observed, True, {36}) == (True, False)
    assert proof.observe(True, 10.1, observed, False, {36}) == (True, False)
    assert proof.observe(True, 10.1, observed, False, {36}) == (True, False)
    assert proof.observe(True, 10.2, observed, False, {36}) == (True, True)
    assert proof.observe(False, 10.2, observed, False, {36}) == (False, False)
    for sector in (35, 36, 37):
        observed[sector] = False
    assert proof.observe(True, 10.3, observed, False, {36}) == (False, False)
