# Copyright 2026 hiro
#
# Permission is hereby granted, free of charge, to any person obtaining a copy
# of this software and associated documentation files (the "Software"), to deal
# in the Software without restriction, including without limitation the rights
# to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
# copies of the Software, and to permit persons to whom the Software is
# furnished to do so, subject to the following conditions:
#
# The above copyright notice and this permission notice shall be included in all
# copies or substantial portions of the Software.
#
# THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
# IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
# FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
# AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
# LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
# OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN THE
# SOFTWARE.

"""Tests of gripper_calc: 0..1 to rad, the grasp state, the speed (calculations only)."""

import math

import pytest
from so_arm101_ik import gripper_calc as gc

PARAMS = {'closed_rad': 0.0, 'load_threshold': 100.0, 'stop_speed': 0.05,
          'hold_margin': 0.05, 'empty_margin': 0.03}


def test_amount_to_rad_is_linear_between_open_and_closed():
    assert gc.amount_to_rad(0.0, 1.0, 0.0) == pytest.approx(1.0)
    assert gc.amount_to_rad(1.0, 1.0, 0.0) == pytest.approx(0.0)
    assert gc.amount_to_rad(0.25, 1.0, 0.0) == pytest.approx(0.75)
    assert gc.amount_to_rad(0.5, 1.0, 0.2) == pytest.approx(0.6)


def test_amount_is_clamped_to_0_1():
    assert gc.amount_to_rad(-3.0, 1.0, 0.0) == pytest.approx(1.0)
    assert gc.amount_to_rad(7.0, 1.0, 0.0) == pytest.approx(0.0)
    assert gc.clamp_unit(1.5) == 1.0
    assert math.isnan(gc.clamp_unit(math.nan))


def test_classify_moving_wins_over_everything():
    assert gc.classify(500.0, 0.4, 0.2, PARAMS) == gc.STATE_MOVING
    assert gc.classify(0.0, 0.0, 0.2, PARAMS) == gc.STATE_MOVING


def test_classify_holding_needs_load_stopped_and_room_above_closed():
    assert gc.classify(100.0, 0.3, 0.0, PARAMS) == gc.STATE_HOLDING
    assert gc.classify(99.0, 0.3, 0.0, PARAMS) == gc.STATE_IDLE
    # stopped near closed with a large load is not holding: it is empty
    assert gc.classify(500.0, 0.02, 0.0, PARAMS) == gc.STATE_EMPTY
    # between the margins with a large load: neither holding nor empty
    assert gc.classify(500.0, 0.04, 0.0, PARAMS) == gc.STATE_IDLE


def test_classify_empty_and_idle():
    assert gc.classify(0.0, 0.03, 0.0, PARAMS) == gc.STATE_EMPTY
    assert gc.classify(0.0, 0.9, 0.0, PARAMS) == gc.STATE_IDLE


def test_classify_unknown_values_give_idle():
    assert gc.classify(math.nan, 0.3, 0.0, PARAMS) == gc.STATE_IDLE
    assert gc.classify(500.0, math.nan, 0.0, PARAMS) == gc.STATE_IDLE
    assert gc.classify(500.0, 0.3, math.nan, PARAMS) == gc.STATE_IDLE


def test_signed_load_size_and_direction():
    assert gc.signed_load(300.0) == 300.0           # bit10 = 0: closing, +
    assert gc.signed_load(1024.0 + 150.0) == -150.0  # bit10 = 1: opening, -
    assert gc.signed_load(0.0) == 0.0
    assert gc.signed_load(1024.0) == 0.0
    assert gc.signed_load(1523.0) == -499.0
    assert math.isnan(gc.signed_load(math.nan))


def test_classify_holding_needs_closing_direction():
    assert gc.classify(-300.0, 0.3, 0.0, PARAMS) == gc.STATE_IDLE


def test_speed_estimator_uses_the_window():
    est = gc.SpeedEstimator(0.2)
    assert math.isnan(est.speed())
    est.add(0.0, 0.0)
    assert math.isnan(est.speed())
    est.add(0.1, 0.1)
    assert est.speed() == pytest.approx(1.0)
    est.add(0.3, 0.1)  # the sample at 0.0 is older than the window: dropped
    est.add(0.5, 0.1)
    assert est.speed() == pytest.approx(0.0)
