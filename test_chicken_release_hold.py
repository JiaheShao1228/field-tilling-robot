from patrol_integration.chicken_vision_core import VisionClearance


def test_release_requires_continuous_distinct_clear_frames():
    vision = VisionClearance(.5, 1.)
    assert vision.status(10.) == 'STALE'
    vision.observe(10., True)
    assert vision.status(10.) == 'CHICKEN'
    for stamp in (10.25, 10.5, 10.75, 11.):
        vision.observe(stamp, False)
        assert vision.status(stamp) == 'CLEARING'
    vision.observe(11.25, False)
    assert vision.status(11.25) == 'CLEAR_CONFIRMED'
    vision.observe(11.25, False)
    assert vision.status(11.76) == 'STALE'


def test_gap_restarts_clear_window_and_one_chicken_frame_reengages_stop():
    vision = VisionClearance(.5, 1.5)
    for stamp in (10., 10.25, 10.5, 10.75, 11.):
        vision.observe(stamp, False)
    vision.observe(11.75, False)
    assert vision.status(11.75) == 'CLEARING'
    for stamp in (12., 12.25, 12.5, 12.75, 13., 13.25):
        vision.observe(stamp, False)
    assert vision.status(13.25) == 'CLEAR_CONFIRMED'
    vision.observe(13.5, True)
    assert vision.status(13.5) == 'CHICKEN'
    vision.invalidate()
    assert vision.status(13.6) == 'STALE'
    vision.observe(13.75, False)
    assert vision.status(13.75) == 'CLEARING'


def test_chicken_duration_only_advances_with_consecutive_positive_frames():
    vision = VisionClearance(.8, 1.5)
    for i in range(11):
        vision.observe(10. + i*.5, True)
    assert vision.visible_seconds() == 5.
    assert vision.status(15.5) == 'CHICKEN'
    assert vision.visible_seconds() == 5.
    vision.observe(16., True)
    assert vision.visible_seconds() == 0.
    vision.observe(16.5, True)
    vision.observe(16.75, False)
    assert vision.visible_seconds() == 0.


def test_backoff_clear_counts_only_distinct_fresh_frames():
    vision = VisionClearance(.5, 1.5)
    vision.observe(10., True)
    vision.observe(10.1, False)
    vision.observe(10.1, False)
    assert vision.clear_frames == 1
    vision.observe(10.2, False)
    assert vision.clear_frames == 2
    assert vision.status(10.2) == 'CLEARING'
    vision.observe(10.3, True)
    assert vision.clear_frames == 0
    vision.observe(10.4, False)
    assert vision.status(11.) == 'STALE'
    assert vision.clear_frames == 0


def test_backoff_clear_rejects_flicker_shorter_than_one_second():
    vision = VisionClearance(.8, 1.)
    vision.observe(10., True)
    for i in range(9):
        stamp = 10.1+i*.1
        vision.observe(stamp, False)
    assert vision.status(stamp) == 'CLEARING'
    assert not vision.retreat_clear()
    vision.observe(11.05, True)
    assert not vision.retreat_clear()
    for i in range(12):
        stamp = 11.1+i*.1
        vision.observe(stamp, False)
    assert vision.retreat_clear()


def test_obstacle_clock_survives_detector_flicker_only_until_confirmed_clearance():
    vision = VisionClearance(.8, 1.)
    for i in range(57):
        stamp = 10.+i*.1
        vision.observe(stamp, i%14 < 7)
    assert vision.status(stamp) == 'CHICKEN'
    assert vision.visible_seconds() == 0.
    assert vision.blocked_seconds() > 5.
    for i in range(12):
        stamp = 15.7+i*.1
        vision.observe(stamp, False)
    assert vision.status(stamp) == 'CLEAR_CONFIRMED'
    vision.observe(stamp+.1, True)
    assert vision.blocked_seconds() == 0.


def test_short_frame_gap_pauses_motion_without_restarting_obstacle_clock():
    vision = VisionClearance(.8, 1.5)
    for i in range(9):
        vision.observe(10. + i*.5, True)
    assert vision.status(14.9) == 'STALE'
    assert vision.blocked_seconds() == 0.
    vision.observe(15.1, True)
    assert vision.status(15.1) == 'CHICKEN'
    assert vision.blocked_seconds() > 5.
    assert vision.visible_seconds() == 0.
    assert vision.status(17.5) == 'STALE'
    vision.observe(17.6, True)
    assert vision.blocked_seconds() == 0.
