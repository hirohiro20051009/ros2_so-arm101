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

"""Tests of camera_config.py, the config files and camera.launch.py (no node is started)."""

import importlib.util
from pathlib import Path

from ament_index_python.packages import (
    get_package_prefix, get_package_share_directory, PackageNotFoundError)
from launch import LaunchContext
from launch.actions import LogInfo, OpaqueFunction
from launch_ros.actions import Node
import pytest
from so_arm101_camera import camera_config as cc
from so_arm101_camera import tags
import yaml

PKG = Path(__file__).resolve().parents[1]
LAUNCH_FILE = PKG / 'launch' / 'camera.launch.py'
REALSENSE_YAML = PKG / 'config' / 'realsense.yaml'
APRILTAG_YAML = PKG / 'config' / 'apriltag.yaml'

GOOD = {'translation_m': [0.1, -0.2, 0.3], 'quaternion_xyzw': [0.0, 0.0, 0.0, 1.0]}
DEFAULT = Path('/nonexistent/config/camera_extrinsics.yaml')


def _write(tmp_path, data, name='extrinsics.yaml'):
    path = tmp_path / name
    path.write_text(yaml.safe_dump(data))
    return path


def _load_launch():
    spec = importlib.util.spec_from_file_location('camera_launch_under_test', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def _declared_message(argv):
    with pytest.raises(RuntimeError) as info:
        cc.check_launch_arguments(argv)
    return str(info.value)


# --- realsense.yaml ---------------------------------------------------------------------------

def test_realsense_arguments_are_exactly_the_three_old_values():
    assert cc.realsense_launch_arguments(REALSENSE_YAML) == {
        'depth_module.depth_profile': '640x480x15',
        'rgb_camera.color_profile': '640x480x15',
        'align_depth.enable': 'true',
    }


def test_realsense_keys_are_arguments_of_rs_launch():
    try:
        prefix = Path(get_package_prefix('realsense2_camera'))
    except PackageNotFoundError:
        pytest.skip('realsense2_camera is not installed')
    rs_launch = prefix / 'share' / 'realsense2_camera' / 'launch' / 'rs_launch.py'
    spec = importlib.util.spec_from_file_location('rs_launch_under_test', rs_launch)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    names = {p['name'] for p in module.configurable_parameters}
    assert set(cc.realsense_launch_arguments(REALSENSE_YAML)) <= names


def test_realsense_bool_becomes_lowercase_string(tmp_path):
    path = _write(tmp_path, {'a.b': True, 'c': False, 'd': 5})
    assert cc.realsense_launch_arguments(path) == {'a.b': 'true', 'c': 'false', 'd': '5'}


def test_realsense_rejects_nested_values_and_empty_files(tmp_path):
    with pytest.raises(ValueError):
        cc.realsense_launch_arguments(_write(tmp_path, {'a': {'b': 1}}))
    with pytest.raises(ValueError):
        cc.realsense_launch_arguments(_write(tmp_path, {}, 'empty.yaml'))


# --- undeclared launch arguments --------------------------------------------------------------

def test_no_arguments_are_accepted():
    cc.check_launch_arguments([])
    cc.check_launch_arguments(['/path/camera.launch.py'])


@pytest.mark.parametrize('name', cc.DECLARED_ARGUMENTS)
def test_every_declared_argument_is_accepted(name):
    cc.check_launch_arguments([f'{name}:=x'])


def test_ros2launch_option_arguments_are_accepted():
    cc.check_launch_arguments(['launch-prefix:=gdb', 'launch-prefix-filter:=x'])


def test_undeclared_argument_is_reported_with_the_declared_list():
    message = _declared_message(['bogus:=1'])
    assert 'bogus' in message
    assert 'extrinsics_file, publish_extrinsics_tf, use_apriltag' in message


def test_typo_gets_a_suggestion():
    assert 'did you mean: use_apriltag' in _declared_message(['use_apritag:=true'])


def test_realsense_argument_is_not_accepted_and_points_to_the_yaml():
    message = _declared_message(['depth_module.depth_profile:=1280x720x30'])
    assert 'depth_module.depth_profile' in message
    assert 'realsense.yaml' in message


# --- extrinsics -------------------------------------------------------------------------------

def test_valid_extrinsics_give_the_tf_arguments(tmp_path):
    args = cc.plan_extrinsics_tf(_write(tmp_path, GOOD), DEFAULT)
    assert args == [
        '--x', '0.1', '--y', '-0.2', '--z', '0.3',
        '--qx', '0.0', '--qy', '0.0', '--qz', '0.0', '--qw', '1.0',
        '--frame-id', 'base_link', '--child-frame-id', 'camera_link',
    ]


def test_missing_extrinsics_file_at_the_default_path_means_no_tf():
    assert cc.plan_extrinsics_tf(DEFAULT, DEFAULT) is None
    assert str(DEFAULT) in cc.no_extrinsics_message(DEFAULT)


def test_missing_extrinsics_file_at_an_explicit_path_is_an_error(tmp_path):
    with pytest.raises(cc.ExtrinsicsError):
        cc.plan_extrinsics_tf(tmp_path / 'typo.yaml', DEFAULT)


def _with(**changes):
    data = dict(GOOD)
    data.update(changes)
    return data


@pytest.mark.parametrize('bad', [
    {'translation_m': [0.1, 0.2, 0.3]},                                  # key missing
    dict(GOOD, extra=1),                                                  # key not allowed
    _with(translation_m=[0.1, 0.2]),                                      # wrong length
    _with(quaternion_xyzw=[0, 0, 1]),                                     # wrong length
    _with(translation_m=[0.1, 0.2, float('nan')]),                        # nan
    _with(translation_m=[0.1, float('inf'), 0.3]),                        # inf
    _with(quaternion_xyzw=[0, 0, 0, float('-inf')]),                      # -inf
    _with(translation_m=[0.1, 'a', 0.3]),                                 # not a number
    _with(translation_m=[0.1, True, 0.3]),                                # bool is not a number
    _with(quaternion_xyzw=[0, 0, 0, 2]),                                  # norm 2
    _with(quaternion_xyzw=[0, 0, 0, 0]),                                  # norm 0
    [1, 2, 3],                                                            # not a mapping
])
def test_invalid_extrinsics_raise(tmp_path, bad):
    with pytest.raises(cc.ExtrinsicsError):
        cc.plan_extrinsics_tf(_write(tmp_path, bad), DEFAULT)


def test_quaternion_norm_tolerance(tmp_path):
    assert cc.QUATERNION_NORM_TOLERANCE == 1e-3
    inside = _with(quaternion_xyzw=[0, 0, 0, 1 + 0.5e-3])
    outside = _with(quaternion_xyzw=[0, 0, 0, 1 + 2e-3])
    assert cc.plan_extrinsics_tf(_write(tmp_path, inside), DEFAULT) is not None
    with pytest.raises(cc.ExtrinsicsError):
        cc.plan_extrinsics_tf(_write(tmp_path, outside, 'out.yaml'), DEFAULT)


def test_unparsable_yaml_raises(tmp_path):
    path = tmp_path / 'broken.yaml'
    path.write_text('translation_m: [1, 2\n')
    with pytest.raises(cc.ExtrinsicsError):
        cc.plan_extrinsics_tf(path, DEFAULT)


# --- camera.launch.py -------------------------------------------------------------------------

def _context(extrinsics_file, use_apriltag='false', publish_extrinsics_tf='true'):
    context = LaunchContext(argv=[])
    context.launch_configurations['use_apriltag'] = use_apriltag
    context.launch_configurations['publish_extrinsics_tf'] = publish_extrinsics_tf
    context.launch_configurations['extrinsics_file'] = str(extrinsics_file)
    return context


def _tf_nodes(actions):
    return [a for a in actions
            if isinstance(a, Node) and a.node_executable == 'static_transform_publisher']


def _words(node):
    return [getattr(s, 'text', '') for part in node.cmd for s in part]


def test_launch_publishes_exactly_one_tf_with_child_camera_link(tmp_path, monkeypatch):
    module = _load_launch()
    ld = module.generate_launch_description()
    start = [e for e in ld.entities if isinstance(e, OpaqueFunction)][0]
    for use_apriltag in ('false', 'true'):
        actions = start.execute(_context(_write(tmp_path, GOOD), use_apriltag))
        nodes = _tf_nodes(actions)
        assert len(nodes) == 1
        words = _words(nodes[0])
        assert words[words.index('--child-frame-id') + 1] == 'camera_link'
        assert words[words.index('--frame-id') + 1] == 'base_link'
    # A file that is not valid, or a missing file at an explicit path: error before any action
    # is returned.
    with pytest.raises(cc.ExtrinsicsError):
        start.execute(_context(_write(tmp_path, {'translation_m': 1}, 'bad.yaml')))
    with pytest.raises(cc.ExtrinsicsError):
        start.execute(_context(tmp_path / 'typo.yaml'))
    # The default argument and the "no file" case, whether the installed file exists or not.
    _check_default_argument_points_at_the_installed_file()
    _check_no_file_at_default_means_no_tf_and_one_log_line(tmp_path, monkeypatch)


def _check_default_argument_points_at_the_installed_file():
    # Whether the installed file exists or not does not matter here: only the path is checked.
    ld = _load_launch().generate_launch_description()
    default = [a for a in ld.get_launch_arguments() if a.name == 'extrinsics_file'][0]
    expected = (Path(get_package_share_directory('so_arm101_camera'))
                / 'config' / 'camera_extrinsics.yaml')
    assert Path(default.default_value[0].text) == expected


def _check_no_file_at_default_means_no_tf_and_one_log_line(tmp_path, monkeypatch):
    # The share directory of this package is replaced by an empty one, so the result does not
    # depend on whether the real install has a camera_extrinsics.yaml.
    module = _load_launch()
    real = module.get_package_share_directory
    empty_share = tmp_path / 'share'
    (empty_share / 'config').mkdir(parents=True)
    # Every other config file of the package is kept; only camera_extrinsics.yaml is absent.
    for name in ('realsense.yaml', 'apriltag.yaml', 'tags.yaml'):
        (empty_share / 'config' / name).write_bytes(
            (Path(real('so_arm101_camera')) / 'config' / name).read_bytes())
    monkeypatch.setattr(
        module, 'get_package_share_directory',
        lambda name: str(empty_share) if name == 'so_arm101_camera' else real(name))
    ld = module.generate_launch_description()
    start = [e for e in ld.entities if isinstance(e, OpaqueFunction)][0]
    default = [a for a in ld.get_launch_arguments() if a.name == 'extrinsics_file'][0]
    default_path = default.default_value[0].text
    assert default_path == str(empty_share / 'config' / 'camera_extrinsics.yaml')
    assert not Path(default_path).exists()
    for use_apriltag in ('false', 'true'):
        actions = start.execute(_context(default_path, use_apriltag))
        assert _tf_nodes(actions) == []
        texts = [a.msg[0].text for a in actions if isinstance(a, LogInfo)]
        # the one line about the missing extrinsics, and with apriltag one about the sides
        assert len(texts) == (2 if use_apriltag == 'true' else 1)
        assert sum('apriltag sides' in t for t in texts) == (1 if use_apriltag == 'true' else 0)


def _apriltag_parameters(actions):
    """Return {name: value} of the dictionary that the launch passes to apriltag_node."""
    nodes = [a for a in actions if isinstance(a, Node) and a.node_package == 'apriltag_ros']
    assert len(nodes) == 1
    merged = {}
    for item in nodes[0]._Node__parameters:
        if isinstance(item, dict):
            merged.update({key[0].text: value for key, value in item.items()})
    return merged


def test_launch_passes_the_ids_frames_and_sides_of_tags_yaml_to_apriltag_node(tmp_path):
    module = _load_launch()
    ld = module.generate_launch_description()
    start = [e for e in ld.entities if isinstance(e, OpaqueFunction)][0]
    default = [a for a in ld.get_launch_arguments() if a.name == 'extrinsics_file'][0]
    context = _context(default.default_value[0].text, 'true')
    params = _apriltag_parameters(start.execute(context))
    assert params['size'] == 0.059598
    assert tuple(params['tag.ids']) == (0, 1)
    assert tuple(params['tag.sizes']) == (0.059598, 0.059598)
    # launch hands a text to the node as a yaml scalar (the node reads 'tag36h11_0')
    frames = [yaml.safe_load(part[0].text) for part in params['tag.frames']]
    assert frames == ['tag36h11_0', 'tag36h11_1']
    assert set(params) == {'size', 'tag.ids', 'tag.frames', 'tag.sizes'}
    assert not [a for a in start.execute(_context(default.default_value[0].text, 'false'))
                if isinstance(a, Node) and a.node_package == 'apriltag_ros']


def test_launch_stops_before_anything_starts_if_tags_yaml_is_not_valid(tmp_path, monkeypatch):
    module = _load_launch()
    real = module.get_package_share_directory
    share = tmp_path / 'share'
    (share / 'config').mkdir(parents=True)
    (share / 'config' / 'tags.yaml').write_text('arm: {id: 0}\n')
    (share / 'config' / 'realsense.yaml').write_bytes(
        (Path(real('so_arm101_camera')) / 'config' / 'realsense.yaml').read_bytes())
    monkeypatch.setattr(
        module, 'get_package_share_directory',
        lambda name: str(share) if name == 'so_arm101_camera' else real(name))
    ld = module.generate_launch_description()
    start = [e for e in ld.entities if isinstance(e, OpaqueFunction)][0]
    default = [a for a in ld.get_launch_arguments() if a.name == 'extrinsics_file'][0]
    with pytest.raises(tags.TagsError):
        start.execute(_context(default.default_value[0].text, 'true'))
    # without apriltag the file is not read
    assert start.execute(_context(default.default_value[0].text, 'false')) is not None


def test_launch_declares_only_the_three_arguments_and_calls_the_check():
    module = _load_launch()
    ld = module.generate_launch_description()
    names = {'use_apriltag', 'extrinsics_file', 'publish_extrinsics_tf'}
    assert {a.name for a in ld.get_launch_arguments()} == names
    assert set(cc.DECLARED_ARGUMENTS) == names
    text = LAUNCH_FILE.read_text()
    assert 'cc.check_launch_arguments(' in text
    assert 'difflib' not in text  # the check is not copied into the launch file


def test_apriltag_yaml_has_the_old_values_and_no_tag_side():
    node = yaml.safe_load(APRILTAG_YAML.read_text())['apriltag']['ros__parameters']
    assert node['family'] == '36h11'
    assert node['max_hamming'] == 0
    assert node['image_transport'] == 'raw'
    assert node['detector'] == {
        'threads': 2, 'decimate': 2.0, 'blur': 0.0, 'refine': True, 'sharpening': 0.25}
    # the side, ids and frames are written in tags.yaml only (a second place would go wrong)
    assert set(node) == {'image_transport', 'family', 'max_hamming', 'detector'}
    assert dict(cc.APRILTAG_REMAPPINGS) == {
        'image_rect': '/camera/camera/color/image_raw',
        'camera_info': '/camera/camera/color/camera_info',
    }


def test_quaternion_is_normalised_before_it_is_passed_on(tmp_path):
    off = _with(quaternion_xyzw=[0, 0, 0, 1 + 0.5e-3])
    args = cc.plan_extrinsics_tf(_write(tmp_path, off), DEFAULT)
    q = [float(args[args.index(flag) + 1]) for flag in ('--qx', '--qy', '--qz', '--qw')]
    assert abs(sum(v * v for v in q) ** 0.5 - 1.0) < 1e-12
    # A tilted quaternion keeps its direction.
    tilted = _with(quaternion_xyzw=[0.0, 0.0, 0.6 * (1 + 0.5e-3), 0.8 * (1 + 0.5e-3)])
    q = cc.load_extrinsics(_write(tmp_path, tilted, 'tilted.yaml'))[1]
    assert q == pytest.approx([0.0, 0.0, 0.6, 0.8], abs=1e-12)


def test_calibration_yaml_the_argument_wins():
    env = {cc.CALIBRATION_ENV: '/no/such/file'}
    assert cc.resolve_calibration_yaml('a.yaml', 'installed.yaml', env) == 'a.yaml'


def test_calibration_yaml_the_environment_is_used_without_an_argument(tmp_path):
    path = tmp_path / 'cal.yaml'
    path.write_text('x: 1\n')
    env = {cc.CALIBRATION_ENV: str(path)}
    assert cc.resolve_calibration_yaml(None, 'installed.yaml', env) == str(path)
    assert cc.resolve_calibration_yaml('', 'installed.yaml', env) == str(path)


@pytest.mark.parametrize('env', [{}, {cc.CALIBRATION_ENV: ''}])
def test_calibration_yaml_falls_back_to_the_installed_one(env):
    assert cc.resolve_calibration_yaml(None, 'installed.yaml', env) == 'installed.yaml'


def test_calibration_yaml_an_environment_that_is_not_a_file_is_refused(tmp_path):
    env = {cc.CALIBRATION_ENV: str(tmp_path / 'missing.yaml')}
    with pytest.raises(ValueError, match='SO_ARM101_CALIBRATION_FILE=.*is not a file'):
        cc.resolve_calibration_yaml(None, 'installed.yaml', env)


def test_calibration_yaml_name_is_the_one_of_the_launch_file():
    launch = (Path(__file__).resolve().parents[2] / 'so_arm101_bringup' / 'launch'
              / 'bringup.launch.py').read_text()
    assert f'CALIBRATION_ENV = "{cc.CALIBRATION_ENV}"' in launch


# ------------------------------------------------------------------------------ launch log

def _line(path, port='/dev/ttyACM0'):
    return ('[ros2_control_node-3] [INFO] [1795600561.214079541] [Sts3215System]: initialized: '
            f'port={port} calibration={path} [ros_calibrated, measure_file=x.json] timeout=50ms\n')


def _yaml(directory, name, text):
    path = directory / name
    path.write_text(text, encoding='utf-8')
    return path


def _log(directory, name, text, mtime=None):
    import os
    path = directory / name
    path.write_text(text, encoding='utf-8')
    if mtime is not None:
        os.utime(path, ns=(mtime, mtime))
    return path


def test_launch_calibration_same_file_is_ok_and_names_the_log(tmp_path):
    mine = _yaml(tmp_path, 'mine.yaml', 'a: 1\n')
    _log(tmp_path, 'a_arm_launch.log', 'noise\n' + _line(mine) + 'more\n')
    status, text = cc.check_launch_calibration(tmp_path, mine)
    assert status == 'ok' and 'a_arm_launch.log' in text and len(text.splitlines()) == 1


def test_launch_calibration_same_content_in_another_path_is_ok(tmp_path):
    launch = _yaml(tmp_path, 'launch.yaml', 'a: 1\n')
    mine = _yaml(tmp_path, 'mine.yaml', 'a: 1\n')
    _log(tmp_path, 'a_arm_launch.log', _line(launch))
    assert cc.check_launch_calibration(tmp_path, mine)[0] == 'ok'


def test_launch_calibration_different_content_stops_with_both_paths_and_sha256(tmp_path):
    launch = _yaml(tmp_path, 'launch.yaml', 'a: 1\n')
    mine = _yaml(tmp_path, 'mine.yaml', 'a: 2\n')
    _log(tmp_path, 'a_arm_launch.log', _line(launch))
    status, text = cc.check_launch_calibration(tmp_path, mine)
    assert status == 'stop' and str(launch) in text and str(mine) in text
    assert cc._sha256(launch) in text and cc._sha256(mine) in text
    assert 'Nothing was moved or written.' in text


def test_launch_calibration_warns_without_a_log_a_line_or_a_readable_file(tmp_path):
    mine = _yaml(tmp_path, 'mine.yaml', 'a: 1\n')
    status, text = cc.check_launch_calibration(tmp_path, mine)
    assert status == 'warn' and 'no a_arm_launch*.log' in text
    _log(tmp_path, 'a_arm_launch.log', 'nothing here\ncalibration=/x [ but not initialized\n')
    status, text = cc.check_launch_calibration(tmp_path, mine)
    assert status == 'warn' and 'no "calibration=" line' in text
    _log(tmp_path, 'a_arm_launch.log', _line(tmp_path / 'gone.yaml'))
    status, text = cc.check_launch_calibration(tmp_path, mine)
    assert status == 'warn' and 'cannot read a calibration yaml' in text
    status, text = cc.check_launch_calibration(tmp_path, tmp_path / 'no_such_mine.yaml')
    assert status == 'warn'


def test_launch_calibration_a_session_directory_that_does_not_exist_only_warns(tmp_path):
    mine = _yaml(tmp_path, 'mine.yaml', 'a: 1\n')
    assert cc.check_launch_calibration(tmp_path / 'new_session', mine)[0] == 'warn'


def test_launch_calibration_uses_the_last_line_and_warns_if_the_paths_differ(tmp_path):
    first = _yaml(tmp_path, 'first.yaml', 'a: 0\n')
    last = _yaml(tmp_path, 'last.yaml', 'a: 1\n')
    mine = _yaml(tmp_path, 'mine.yaml', 'a: 1\n')
    _log(tmp_path, 'a_arm_launch.log', _line(first) + _line(last))
    status, text = cc.check_launch_calibration(tmp_path, mine)
    assert status == 'warn' and '2 different calibration paths' in text and str(last) in text
    other = _yaml(tmp_path, 'other.yaml', 'a: 5\n')
    assert cc.check_launch_calibration(tmp_path, other)[0] == 'stop'  # the stop wins
    _log(tmp_path, 'a_arm_launch.log', _line(last) + _line(last))
    assert cc.check_launch_calibration(tmp_path, mine)[0] == 'ok'  # the same path twice is one


def test_launch_calibration_reads_the_newest_log_and_the_last_name_on_a_tie(tmp_path):
    old = _yaml(tmp_path, 'old.yaml', 'a: 0\n')
    new = _yaml(tmp_path, 'new.yaml', 'a: 1\n')
    mine = _yaml(tmp_path, 'mine.yaml', 'a: 1\n')
    _log(tmp_path, 'a_arm_launch.log', _line(old), mtime=1_000_000_000_000_000_000)
    _log(tmp_path, 'a_arm_launch_2.log', _line(new), mtime=1_500_000_000_000_000_000)
    assert cc.newest_launch_log(tmp_path).name == 'a_arm_launch_2.log'
    status, text = cc.check_launch_calibration(tmp_path, mine)
    assert status == 'ok' and 'a_arm_launch_2.log' in text
    # the same time: the last name (a_arm_launch_3.log > a_arm_launch_2.log > a_arm_launch.log)
    _log(tmp_path, 'a_arm_launch_3.log', _line(old), mtime=1_500_000_000_000_000_000)
    assert cc.newest_launch_log(tmp_path).name == 'a_arm_launch_3.log'
    assert cc.check_launch_calibration(tmp_path, mine)[0] == 'stop'
    # a newer time wins over the name
    _log(tmp_path, 'a_arm_launch.log', _line(new), mtime=1_600_000_000_000_000_000)
    assert cc.newest_launch_log(tmp_path).name == 'a_arm_launch.log'


def test_launch_calibration_ignores_other_files_and_reads_a_plain_path(tmp_path):
    mine = _yaml(tmp_path, 'mine.yaml', 'a: 1\n')
    _log(tmp_path, 'b_camera_launch.log', _line(tmp_path / 'other.yaml'))
    assert cc.newest_launch_log(tmp_path) is None
    assert cc.launch_calibration_paths(_line('/home/x/follower_calibration.yaml')) == [
        '/home/x/follower_calibration.yaml']
    assert cc.check_launch_calibration(tmp_path, mine)[0] == 'warn'


# ------------------------------------------------------------------ publish_extrinsics_tf

def _start_of_launch():
    ld = _load_launch().generate_launch_description()
    return ld, [e for e in ld.entities if isinstance(e, OpaqueFunction)][0]


def test_publish_extrinsics_tf_defaults_to_true():
    ld, _ = _start_of_launch()
    default = [a for a in ld.get_launch_arguments() if a.name == 'publish_extrinsics_tf'][0]
    assert default.default_value[0].text == 'true'


def test_publish_extrinsics_tf_false_makes_no_tf_node_and_one_log_line(tmp_path):
    _, start = _start_of_launch()
    for use_apriltag in ('false', 'true'):
        actions = start.execute(_context(_write(tmp_path, GOOD), use_apriltag, 'false'))
        assert _tf_nodes(actions) == []
        lines = [a for a in actions if isinstance(a, LogInfo)
                 and 'publish_extrinsics_tf:=false' in ''.join(
                     getattr(s, 'text', '') for s in a.msg)]
        assert len(lines) == 1
        text = ''.join(getattr(s, 'text', '') for s in lines[0].msg)
        assert text == cc.extrinsics_tf_off_message() and 'is not read' in text


def test_publish_extrinsics_tf_false_does_not_read_the_file(tmp_path):
    _, start = _start_of_launch()
    # a file that is not valid, and a missing one at an explicit path: no error, no TF
    for path in (_write(tmp_path, {'translation_m': 1}, 'bad.yaml'), tmp_path / 'typo.yaml'):
        assert _tf_nodes(start.execute(_context(path, 'false', 'false'))) == []
    # with true the same two files are still errors (nothing changed for the default)
    with pytest.raises(cc.ExtrinsicsError):
        start.execute(_context(_write(tmp_path, {'translation_m': 1}, 'bad2.yaml')))
    with pytest.raises(cc.ExtrinsicsError):
        start.execute(_context(tmp_path / 'typo2.yaml'))


def test_publish_extrinsics_tf_rejects_a_value_that_is_not_true_or_false(tmp_path):
    _, start = _start_of_launch()
    with pytest.raises(ValueError, match='publish_extrinsics_tf must be true or false'):
        start.execute(_context(_write(tmp_path, GOOD), 'false', 'maybe'))
