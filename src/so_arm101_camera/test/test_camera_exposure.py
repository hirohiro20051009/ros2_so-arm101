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

"""Tests of the exposure record and the camera noise warning (S5 follow-up 6; no ROS)."""

import types

import pytest
from so_arm101_camera import auto_session as au
from so_arm101_camera import camera_exposure as cx
from test_auto_session import _tool
from test_joint_offsets import ROOT

PARAMS = {'rgb_camera.enable_auto_exposure': True, 'rgb_camera.exposure': 166,
          'rgb_camera.gain': 64, 'depth_module.exposure': 8500, 'depth_module.gain': 16}


def _value(kind, **fields):
    values = dict(bool_value=False, integer_value=0, double_value=0.0)
    values.update(fields)
    return types.SimpleNamespace(type=kind, **values)


def test_the_parameter_values_become_a_dict_and_what_is_not_set_is_left_out():
    values = [_value(1, bool_value=True), _value(2, integer_value=166),
              _value(3, double_value=2.5), _value(0), _value(4)]
    names = ['a', 'b', 'c', 'd', 'e']
    assert cx.values_to_dict(names, values) == {'a': True, 'b': 166, 'c': 2.5}


def test_the_exposure_line_names_exposure_gain_and_auto_exposure_of_both_sensors():
    line = cx.exposure_line(PARAMS)
    assert line == ('camera exposure (read from the camera node): color: auto exposure True, '
                    'exposure 166, gain 64; depth: exposure 8500, gain 16')


def test_the_module_only_reads_parameters():
    text = (ROOT / 'src' / 'so_arm101_camera' / 'so_arm101_camera' / 'camera_exposure.py'
            ).read_text(encoding='utf-8')
    assert 'GetParameters' in text and 'set_parameters' not in text.lower()
    assert 'SetParameters' not in text


class Cam:
    def __init__(self, extra, found, why=''):
        self._extra, self._found, self._why = extra, found, why

    def fetch_camera_extra(self, timeout):
        return self._extra

    def fetch_exposure(self, timeout):
        return self._found, self._why


def test_the_exposure_goes_into_the_extra_for_the_meta_file():
    tool = _tool()
    ctx = types.SimpleNamespace(cam=Cam({'camera_info': {}}, PARAMS))
    extra, line = tool.fetch_extra(ctx)
    assert extra['camera_exposure'] == PARAMS and extra['camera_info'] == {}
    assert line.startswith('camera exposure (read from the camera node): color: ')


@pytest.mark.parametrize('why', ['the service /camera/camera/get_parameters is not there',
                                 'no answer within 3 s'])
def test_parameters_that_cannot_be_read_are_one_line_and_the_session_goes_on(why):
    tool = _tool()
    ctx = types.SimpleNamespace(cam=Cam({'camera_info': {}}, None, why))
    extra, line = tool.fetch_extra(ctx)
    assert extra == {'camera_info': {}}  # not None: the session is not stopped
    assert line == f'camera exposure: not readable ({why}); the session goes on'


def test_without_camera_info_it_is_none_as_before():
    tool = _tool()
    assert tool.fetch_extra(types.SimpleNamespace(cam=Cam(None, PARAMS))) == (None, '')


def test_the_warning_is_over_1_5_times_the_reference_of_s4():
    ref = au.CAM_STD_Z_REF_M
    assert au.CAM_STD_Z_WARN_FACTOR == 1.5 and set(ref) == {'coarse', 'rstill'}
    # S4: C1-C4 0.18 0.14 0.13 0.14 mm; rstill 0.07-0.09 mm: no warning
    assert au.noise_warning('coarse', [0.00018, 0.00014, 0.00013, 0.00014]) is None
    assert au.noise_warning('rstill', [0.00009, 0.00008, 0.00007, 0.00008]) is None
    # S5: C1-C4 0.32 0.24 0.23 0.20 mm; rstill 0.15-0.27 mm: a warning
    coarse = au.noise_warning('coarse', [0.00032, 0.00024, 0.00023, 0.00020])
    rstill = au.noise_warning('rstill', [0.00026, 0.00021, 0.00016, 0.00027, 0.00019])
    assert coarse.startswith('WARNING camera noise: the median cam_std_z of the coarse points is')
    assert '1.7 times the reference 0.14 mm' in coarse and au.CAM_STD_Z_REF_SOURCE in coarse
    assert 'rstill points is 0.21 mm, 2.6 times the reference 0.08 mm' in rstill
    assert 'The session goes on' in coarse
    # just inside / just over the limit, and no value
    edge = ref['coarse'] * au.CAM_STD_Z_WARN_FACTOR
    assert au.noise_warning('coarse', [edge]) is None
    assert au.noise_warning('coarse', [edge * 1.01]) is not None
    assert au.noise_warning('coarse', []) is None


def test_the_reference_is_in_one_place_and_says_where_it_comes_from():
    assert au.CAM_STD_Z_REF_SOURCE == 'S4, daytime, one session, provisional'
    tool = (ROOT / 'tools' / 'camera_auto_run.py').read_text(encoding='utf-8')
    assert '0.00014' not in tool and '0.00008' not in tool  # only the constants of auto_session
    assert tool.count("au.noise_warning('") == 2  # coarse and rstill


def test_a_warning_does_not_stop_anything():
    # the tool only writes the line to events.log: the two places are `if warning:` and one event
    text = (ROOT / 'tools' / 'camera_auto_run.py').read_text(encoding='utf-8')
    assert text.count("    if warning:\n        ctx.event(warning)\n") == 2
