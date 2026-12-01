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

"""Tests of the undeclared-launch-argument check of bringup.launch.py (no node is started)."""

import importlib.util
from pathlib import Path

from launch import LaunchContext, LaunchDescription, LaunchDescriptionSource, LaunchService
from launch.actions import (
    DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, SetLaunchConfiguration,
)
import pytest

LAUNCH_FILE = Path(__file__).resolve().parents[1] / 'launch' / 'bringup.launch.py'


def _load():
    spec = importlib.util.spec_from_file_location('bringup_launch_under_test', LAUNCH_FILE)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


MODULE = _load()
LD = MODULE.generate_launch_description()
DECLARED = sorted({a.name for a in LD.get_launch_arguments()})


def _check(argv):
    return MODULE._check_launch_arguments(LaunchContext(argv=argv), DECLARED)


def _message(argv):
    with pytest.raises(RuntimeError) as info:
        _check(argv)
    return str(info.value)


def test_check_is_the_first_action():
    first = LD.entities[0]
    assert isinstance(first, OpaqueFunction)
    assert not first.execute(LaunchContext(argv=['mock:=true']))
    with pytest.raises(RuntimeError, match='foo'):
        first.execute(LaunchContext(argv=['foo:=bar']))


def test_declared_arguments():
    assert len(DECLARED) == 21
    assert 'hardware' not in DECLARED
    for name in ('mock', 'read_only', 'torque_limit', 'use_rviz',
                 'monitor_dynamics', 'rviz_config'):
        assert name in DECLARED


def test_no_arguments():
    assert _check([]) == []


@pytest.mark.parametrize('name', DECLARED)
def test_every_declared_argument_is_accepted(name):
    assert _check([f'{name}:=x']) == []


@pytest.mark.parametrize('name', ['launch-prefix', 'launch-prefix-filter'])
def test_ros2launch_option_arguments_are_accepted(name):
    assert _check([f'{name}:=x']) == []


def test_undeclared_argument_is_reported_with_the_declared_list():
    message = _message(['mock:=true', 'foo:=bar'])
    assert 'foo' in message
    assert 'Declared arguments:' in message
    assert 'mock' in message and 'read_only' in message
    assert 'hardware' not in message


@pytest.mark.parametrize('value', ['feetech', 'lerobot'])
def test_hardware_argument_gets_the_removal_message(value):
    message = _message([f'hardware:={value}'])
    assert "The 'hardware' argument was removed" in message
    assert 'stage2c-done' in message
    assert 'Remove it and run again' in message


@pytest.mark.parametrize('typo, expected', [
    ('read_olny', 'read_only'),
    ('use_rvis', 'use_rviz'),
    ('Mock', 'mock'),
])
def test_typos_get_a_suggestion(typo, expected):
    message = _message([f'{typo}:=true'])
    assert f'{typo} (did you mean: ' in message
    assert expected in message.split('did you mean: ')[1].split('?)')[0]


def _run(argv):
    """Run the check inside a LaunchService, after launch-internal values were set."""
    inner = LaunchDescription([
        DeclareLaunchArgument('inner_arg', default_value='v'),
        OpaqueFunction(
            function=lambda context: [SetLaunchConfiguration('added_by_opaque', '1')]),
    ])
    description = LaunchDescription([
        OpaqueFunction(function=MODULE._check_launch_arguments, args=[DECLARED]),
        SetLaunchConfiguration('internal_x', '1'),
        IncludeLaunchDescription(
            LaunchDescriptionSource(inner), launch_arguments={'forwarded': '1'}.items()),
    ])
    service = LaunchService(argv=argv)
    service.include_launch_description(description)
    return service.run()


def test_launch_internal_values_are_not_reported():
    assert _run([]) == 0
    assert _run(['mock:=true', 'monitor_dynamics:=false']) == 0


def test_undeclared_argument_stops_the_launch_service():
    assert _run(['foo:=bar']) != 0


def _calibration_default(monkeypatch, value):
    from launch.utilities import perform_substitutions
    if value is None:
        monkeypatch.delenv('SO_ARM101_CALIBRATION_FILE', raising=False)
    else:
        monkeypatch.setenv('SO_ARM101_CALIBRATION_FILE', value)
    declared = [a for a in MODULE.generate_launch_description().get_launch_arguments()
                if a.name == 'calibration_file']
    assert len(declared) == 1
    return perform_substitutions(LaunchContext(), declared[0].default_value)


def test_calibration_file_default_is_the_environment(monkeypatch):
    assert _calibration_default(monkeypatch, '/x/my_cal.yaml') == '/x/my_cal.yaml'


def test_calibration_file_default_without_the_environment_is_the_installed_yaml(monkeypatch):
    assert _calibration_default(monkeypatch, None).endswith(
        'so_arm101_hardware/config/follower_calibration.yaml')


ENV_SCRIPT = Path(__file__).resolve().parents[3] / 'scripts' / 'so_arm101_env.sh'


def _source_script(tmp_path, extra_env):
    import os
    import subprocess
    env = {k: v for k, v in os.environ.items() if k != 'SO_ARM101_CALIBRATION_FILE'}
    env['HOME'] = str(tmp_path)
    env.update(extra_env)
    done = subprocess.run(
        ['bash', '-c', f'source {ENV_SCRIPT} >/dev/null 2>&1; '
         'printf "%s|%s" "${SO_ARM101_CALIBRATION_FILE-UNSET}" "$RMW_IMPLEMENTATION"'],
        env=env, capture_output=True, text=True, check=True)
    return done.stdout.split('|')


def test_env_script_keeps_a_value_that_was_set_before(tmp_path):
    value, rmw = _source_script(tmp_path, {'SO_ARM101_CALIBRATION_FILE': '/x/cal.yaml'})
    assert value == '/x/cal.yaml'
    assert rmw == 'rmw_cyclonedds_cpp'


def test_env_script_does_not_choose_the_copy_of_another_arm(tmp_path):
    data = tmp_path / 'ros2_so-arm101' / 'data'
    data.mkdir(parents=True)
    (data / 'follower_calibration_new_arm.yaml').write_text('x: 1\n')
    assert _source_script(tmp_path, {})[0] == 'UNSET'


def test_env_script_leaves_it_unset_without_a_copy(tmp_path):
    assert _source_script(tmp_path, {})[0] == 'UNSET'


def test_env_script_has_no_option_that_would_break_a_terminal():
    lines = [line.strip() for line in ENV_SCRIPT.read_text().splitlines()
             if not line.strip().startswith('#')]
    for forbidden in ('set -e', 'set -u', 'exit'):
        assert not [line for line in lines if line.startswith(forbidden)]
