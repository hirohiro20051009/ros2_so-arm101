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

"""Tests of tags.py and config/tags.yaml (no ROS node is started)."""

import hashlib
from pathlib import Path

import pytest
from so_arm101_camera import tags as tg
import yaml

PKG = Path(__file__).resolve().parents[1]
SHIPPED = PKG / 'config' / 'tags.yaml'

MEASURED = {'height_mm': 59.4, 'width_mm': 59.8, 'date': '2026-11-26', 'note': 'a note'}


def _entry(tag_id, frame, scale=0.9933, nominal=0.06):
    return {'id': tag_id, 'frame': frame, 'nominal_size_m': nominal, 'scale': scale,
            'measured': dict(MEASURED)}


def _data(**changes):
    data = {'arm': _entry(0, 'tag36h11_0'), 'ground': _entry(1, 'tag36h11_1')}
    data.update(changes)
    return data


def _write(tmp_path, data):
    path = tmp_path / 'tags.yaml'
    path.write_text(yaml.safe_dump(data))
    return path


def _with(role, **changes):
    entry = _entry(0 if role == 'arm' else 1, f'tag36h11_{role}')
    entry.update(changes)
    return _data(**{role: entry})


def test_the_shipped_file_has_the_measured_values():
    tags = tg.load_tags(SHIPPED)
    for role, tag_id in (('arm', 0), ('ground', 1)):
        tag = tags.role(role)
        assert tag.tag_id == tag_id and tag.frame == f'tag36h11_{tag_id}'
        assert tag.nominal_size_m == 0.06 and tag.scale == 0.9933
        assert tag.size_m == pytest.approx(0.059598, abs=1e-12)
        assert tag.measured == {
            'height_mm': 59.4, 'width_mm': 59.8, 'date': '2026-11-26',
            'note': 'caliper on paper, 0.1 mm reading uncertain'}
    assert tags.sha256 == hashlib.sha256(SHIPPED.read_bytes()).hexdigest()
    assert tg.warnings(tags) == []


def test_the_side_is_the_nominal_times_the_scale():
    tags = tg.load_tags(SHIPPED)
    assert tags.size_of(0) == tags.role('arm').size_m
    assert tags.by_id(1).role == 'ground'
    assert tags.frame_of(1) == 'tag36h11_1'


def test_the_roles_can_have_different_sides(tmp_path):
    path = _write(tmp_path, _data(ground=_entry(1, 'tag36h11_1', scale=1.0, nominal=0.1)))
    tags = tg.load_tags(path)
    assert tags.size_of(0) == pytest.approx(0.059598, abs=1e-12)
    assert tags.size_of(1) == 0.1


def test_the_launch_parameters_are_parallel_lists_in_the_order_of_the_roles():
    params = tg.launch_parameters(tg.load_tags(SHIPPED))
    assert params == {
        'size': 0.059598, 'tag.ids': [0, 1], 'tag.frames': ['tag36h11_0', 'tag36h11_1'],
        'tag.sizes': [0.059598, 0.059598]}


def test_the_summary_says_nominal_scale_and_side():
    assert tg.summary_lines(tg.load_tags(SHIPPED)) == [
        'arm: id 0 frame tag36h11_0 nominal 0.0600 m x scale 0.9933 = 0.059598 m',
        'ground: id 1 frame tag36h11_1 nominal 0.0600 m x scale 0.9933 = 0.059598 m']


def test_a_yaml_date_is_accepted(tmp_path):
    data = _data()
    path = _write(tmp_path, data)
    text = path.read_text().replace("'2026-11-26'", '2026-11-26')
    path.write_text(text)
    assert tg.load_tags(path).role('arm').measured['date'] == '2026-11-26'


def test_a_measured_without_numbers_is_accepted(tmp_path):
    entry = _entry(0, 'tag36h11_0')
    entry['measured'] = dict(MEASURED, height_mm=None, width_mm=None)
    tags = tg.load_tags(_write(tmp_path, _data(arm=entry)))
    assert tags.role('arm').measured['height_mm'] is None
    assert tg.warnings(tags) == []


@pytest.mark.parametrize('data', [
    {'arm': _entry(0, 'a')},
    {'arm': _entry(0, 'a'), 'ground': _entry(1, 'b'), 'extra': 1},
    {'arm': _entry(0, 'a'), 'floor': _entry(1, 'b')},
    [1, 2]])
def test_the_roles_must_be_exactly_arm_and_ground(tmp_path, data):
    with pytest.raises(tg.TagsError):
        tg.load_tags(_write(tmp_path, data))


@pytest.mark.parametrize('key', ['id', 'frame', 'nominal_size_m', 'scale', 'measured'])
def test_a_missing_key_is_refused(tmp_path, key):
    entry = _entry(0, 'tag36h11_0')
    del entry[key]
    with pytest.raises(tg.TagsError, match='keys'):
        tg.load_tags(_write(tmp_path, _data(arm=entry)))


def test_an_extra_key_is_refused(tmp_path):
    with pytest.raises(tg.TagsError, match='keys'):
        tg.load_tags(_write(tmp_path, _with('arm', size=0.06)))


@pytest.mark.parametrize('field, value', [
    ('id', -1), ('id', True), ('id', 0.5), ('id', '0'),
    ('frame', ''), ('frame', 3), ('frame', None),
    ('nominal_size_m', 60), ('nominal_size_m', 0.001), ('nominal_size_m', '0.06'),
    ('nominal_size_m', float('nan')), ('nominal_size_m', True),
    ('scale', 0.89), ('scale', 1.11), ('scale', 0), ('scale', None), ('scale', float('inf'))])
def test_a_bad_value_is_refused(tmp_path, field, value):
    with pytest.raises(tg.TagsError, match=field):
        tg.load_tags(_write(tmp_path, _with('arm', **{field: value})))


@pytest.mark.parametrize('changes', [
    {'height_mm': 0}, {'height_mm': -1.0}, {'width_mm': '59'}, {'date': ''}, {'date': 5},
    {'note': 3}])
def test_a_bad_measured_is_refused(tmp_path, changes):
    with pytest.raises(tg.TagsError, match='measured'):
        tg.load_tags(_write(tmp_path, _with('ground', measured=dict(MEASURED, **changes))))


def test_the_keys_of_measured_must_be_exact(tmp_path):
    measured = dict(MEASURED)
    del measured['note']
    with pytest.raises(tg.TagsError, match='measured'):
        tg.load_tags(_write(tmp_path, _with('arm', measured=measured)))


def test_the_ids_and_the_frames_must_be_distinct(tmp_path):
    with pytest.raises(tg.TagsError, match='ids'):
        tg.load_tags(_write(tmp_path, _data(ground=_entry(0, 'other'))))
    with pytest.raises(tg.TagsError, match='frames'):
        tg.load_tags(_write(tmp_path, _data(ground=_entry(1, 'tag36h11_0'))))


def test_an_unknown_role_or_id_is_refused():
    tags = tg.load_tags(SHIPPED)
    with pytest.raises(tg.TagsError, match='role'):
        tags.role('floor')
    with pytest.raises(tg.TagsError, match='tag_id 7'):
        tags.by_id(7)


def test_a_missing_or_broken_file_is_refused(tmp_path):
    with pytest.raises(tg.TagsError):
        tg.load_tags(tmp_path / 'missing.yaml')
    path = tmp_path / 'bad.yaml'
    path.write_text('arm: [')
    with pytest.raises(tg.TagsError):
        tg.load_tags(path)


def test_a_scale_that_the_measured_does_not_explain_is_a_warning(tmp_path):
    path = _write(tmp_path, _with('ground', scale=1.0))  # the mean 59.6 mm is 0.67 % below 60
    tags = tg.load_tags(path)
    lines = tg.warnings(tags)
    assert len(lines) == 1 and lines[0].startswith('ground:') and '-0.67 %' in lines[0]
    assert tags.role('ground').size_m == 0.06  # a warning does not change the side


def test_a_scale_within_half_a_percent_of_the_measured_is_not_a_warning(tmp_path):
    assert tg.warnings(tg.load_tags(_write(tmp_path, _with('arm', scale=0.9970)))) == []


def test_the_module_reads_no_other_file_and_opens_no_ros():
    source = (PKG / 'so_arm101_camera' / 'tags.py').read_text()
    for word in ('rclpy', 'subprocess', 'socket', 'import os'):
        assert word not in source


def test_the_meta_block_has_the_role_id_frame_nominal_scale_and_the_side_used():
    tag = tg.load_tags(SHIPPED).role('ground')
    assert tag.as_dict() == {'role': 'ground', 'id': 1, 'frame': 'tag36h11_1',
                             'nominal_size_m': 0.06, 'scale': 0.9933, 'size_m': 0.059598}
