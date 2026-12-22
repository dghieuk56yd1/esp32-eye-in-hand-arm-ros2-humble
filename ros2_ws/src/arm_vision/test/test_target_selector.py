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
    two_far = [_t(5, cx=600, cy=440), _t(6, cx=40, cy=40, conf=0.5)]
    assert s.update(two_far, 0.5) is None   # two far candidates: still waiting for id 1
    assert s.update(two_far, 1.6).track_id == 5


def test_empty():
    assert TargetSelector(640, 480).update([], 0.0) is None


def test_new_id_same_object_keeps_lock():
    s = TargetSelector(640, 480, lost_timeout=2.0)
    a = Track(1, "bottle", 0.8, 300, 200, 80, 40)
    assert s.update([a], 0.0).track_id == 1
    # tracker re-numbers the same bottle (moved 10 px); another bottle far away
    b = Track(7, "bottle", 0.5, 310, 205, 80, 40)
    far = Track(8, "bottle", 0.9, 600, 450, 80, 40)
    got = s.update([far, b], 0.1)
    assert got.track_id == 7 and s.locked_id == 7
    # a different class at the same place does not take over
    s2 = TargetSelector(640, 480, lost_timeout=2.0)
    s2.update([a], 0.0)
    assert s2.update([Track(9, "cup", 0.9, 300, 200, 80, 40)], 0.1) is None


def test_only_one_of_class_moved_far_relocks_now():
    s = TargetSelector(640, 480, lost_timeout=2.0)
    s.update([_t(1, cx=100, cy=100)], 0.0)
    assert s.update([_t(9, cx=600, cy=440)], 0.1).track_id == 9
