import math

import pytest

from bnav.box_map import find_held_box_indices


def box(x, y):
    return {"x": x, "y": y, "yaw": 0.0, "hl": 0.16, "hw": 0.055}


def test_held_box_is_selected():
    boxes = [box(0.215, 0.0), box(0.5, 0.2)]
    assert find_held_box_indices(boxes, 0.0, 0.0, 0.0) == [0]


def test_nearby_but_lateral_box_is_not_selected():
    boxes = [box(0.3, 0.3)]
    assert find_held_box_indices(boxes, 0.0, 0.0, 0.0) == []


def test_box_behind_robot_is_not_selected():
    boxes = [box(-0.2, 0.0)]
    assert find_held_box_indices(boxes, 0.0, 0.0, 0.0) == []


def test_box_beyond_reach_is_not_selected():
    boxes = [box(0.8, 0.0)]
    assert find_held_box_indices(boxes, 0.0, 0.0, 0.0) == []


def test_robot_heading_is_respected():
    # Facing +y, the held box is +0.215 in y.
    boxes = [box(0.0, 0.215)]
    assert find_held_box_indices(boxes, 0.0, 0.0, math.pi / 2.0) == [0]


def test_only_one_of_two_candidates_is_selected():
    boxes = [box(0.215, 0.02), box(0.25, -0.02)]
    assert find_held_box_indices(boxes, 0.0, 0.0, 0.0) == [0]


def test_stack_is_removed_as_a_group():
    # Three boxes of one stack share x/y and differ only in z, which the
    # box map does not use.
    boxes = [box(0.215, 0.0), box(0.215, 0.0), box(0.215, 0.0),
             box(0.5, 0.3)]
    assert find_held_box_indices(boxes, 0.0, 0.0, 0.0) == [0, 1, 2]
