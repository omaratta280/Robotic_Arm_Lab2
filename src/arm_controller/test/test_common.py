"""Unit tests for arm_controller.common (run: colcon test, or python3 -m pytest)."""
import math
import os
import sys

import pytest

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..'))

from arm_controller.common import (JOINT_LIMITS, JOINT_NAMES, PRESETS,  # noqa: E402
                                   clamp_to_limits, split_duration, validate_joint_names)


def test_joint_names_and_limits():
    assert JOINT_NAMES == ['joint1', 'joint2', 'joint3', 'joint4']
    for lo, hi in JOINT_LIMITS.values():
        assert lo < 0 < hi


def test_presets_inside_limits():
    for pose in PRESETS.values():
        assert len(pose) == 4
        assert clamp_to_limits(pose) == pytest.approx(pose)


def test_clamp_partial_names():
    assert clamp_to_limits([9.0, -9.0], ['joint1', 'joint2']) == [JOINT_LIMITS['joint1'][1],
                                                                 JOINT_LIMITS['joint2'][0]]


def test_split_duration():
    assert split_duration(2.0) == (2, 0)
    assert split_duration(1.5) == (1, 500_000_000)
    assert split_duration(0.0) == (0, 50_000_000)        # minimum 0.05 s
    sec, ns = split_duration(1.9999999999)
    assert 0 <= ns < 1_000_000_000 and math.isclose(sec + ns * 1e-9, 2.0)


def test_validate_joint_names():
    validate_joint_names(['joint1', 'joint2'])
    for bad in ([], ['joint5'], ['joint1', 'joint1']):
        with pytest.raises(ValueError):
            validate_joint_names(bad)


def test_make_trajectory_message():
    pytest.importorskip('trajectory_msgs.msg')
    from arm_controller.common import make_trajectory
    msg = make_trajectory([1.0, 0.5], 2.0, ['joint1', 'joint2'])
    assert msg.joint_names == ['joint1', 'joint2']
    assert list(msg.points[0].positions) == [1.0, 0.5]
    assert msg.points[0].time_from_start.sec == 2 and msg.points[0].time_from_start.nanosec == 0
    assert len(msg.points[0].velocities) == 0
    assert msg.header.stamp.sec == 0 and msg.header.stamp.nanosec == 0
