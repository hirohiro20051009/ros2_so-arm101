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

"""
Calculations of the gripper monitor (no ROS): the 0..1 command to rad, the grasp state.

amount: 0 = fully open .. 1 = fully closed (the command of /gripper/command). The joint value of
the open and closed ends (rad) comes from the parameters (the defaults are the group_state open
and close of the SRDF: 1.0 and 0.0).
"""

import math

STATE_HOLDING = 'holding'
STATE_EMPTY = 'empty'
STATE_MOVING = 'moving'
STATE_IDLE = 'idle'


def clamp_unit(value):
    """Clamp a value to 0..1 (NaN gives NaN)."""
    if math.isnan(value):
        return value
    return min(max(value, 0.0), 1.0)


def amount_to_rad(amount, open_rad, closed_rad):
    """Return the joint value (rad) of an amount: 0 gives open_rad, 1 gives closed_rad."""
    a = clamp_unit(float(amount))
    return open_rad + a * (closed_rad - open_rad)


def classify(current_raw, position, speed, params):
    """
    Return the grasp state: moving, holding, empty or idle.

    current_raw: Present_Current as it is in the register (not converted), NaN when not read.
    position: the joint value (rad). speed: |d position / dt| (rad/s), NaN when not known.
    params: dict with closed_rad, current_threshold, stop_speed, hold_margin, empty_margin.
    NaN in any of the three values gives idle (nothing can be said).
    """
    if math.isnan(current_raw) or math.isnan(position) or math.isnan(speed):
        return STATE_IDLE
    if speed > params['stop_speed']:
        return STATE_MOVING
    above_closed = position - params['closed_rad']
    if current_raw >= params['current_threshold'] and above_closed >= params['hold_margin']:
        return STATE_HOLDING
    if above_closed <= params['empty_margin']:
        return STATE_EMPTY
    return STATE_IDLE


class SpeedEstimator:
    """Speed of the position from the samples of the last window seconds."""

    def __init__(self, window_s):
        self.window_s = window_s
        self.samples = []

    def add(self, t, position):
        self.samples.append((t, position))
        while len(self.samples) > 1 and t - self.samples[1][0] >= self.window_s:
            self.samples.pop(0)

    def speed(self):
        """Return |change| / time between the oldest and the newest sample (NaN if < 2 samples)."""
        if len(self.samples) < 2:
            return math.nan
        t0, p0 = self.samples[0]
        t1, p1 = self.samples[-1]
        if t1 - t0 <= 1e-6:
            return math.nan
        return abs(p1 - p0) / (t1 - t0)
