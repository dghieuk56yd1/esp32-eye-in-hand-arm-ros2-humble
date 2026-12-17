from arm_vision.target_selector import TargetSelector, Track


def _t(i, cx=320, cy=240, conf=0.9):
    return Track(i, "cup", conf, cx, cy, 50, 50)


def test_locks_best_and_keeps_id():
    s = TargetSelector(640, 480, lost_timeout=1.0)
    assert s.update([_t(1, cx=50), _t(2)], 0.0).track_id == 2
    # better-looking object appears: still keep the lock
    assert s.update([_t(2, cx=600, conf=0.5), _t(3)], 0.1).track_id == 2


def test_lost_then_relock_after_timeout():
    s = TargetSelector(640, 480, lost_timeout=1.0)
    s.update([_t(1)], 0.0)
    assert s.update([_t(5)], 0.5) is None      # still waiting for id 1
    assert s.update([_t(5)], 1.6).track_id == 5


def test_empty():
    assert TargetSelector(640, 480).update([], 0.0) is None
