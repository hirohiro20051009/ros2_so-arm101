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

"""Tests of the judgments in scripts/so_arm101_preflight.py (fake inputs; no robot, no ROS)."""
import ast
import importlib.util
import io
from pathlib import Path

import pytest

SCRIPT = Path(__file__).resolve().parents[3] / 'scripts' / 'so_arm101_preflight.py'
_spec = importlib.util.spec_from_file_location('so_arm101_preflight', SCRIPT)
pf = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(pf)

UBUNTU = 'ID=ubuntu\nVERSION_ID="22.04"\n'


def status(result):
    return result[0]


@pytest.mark.parametrize('os_release, py, conda, want', [
    (UBUNTU, '/usr/bin/python3', None, 'OK'),
    (UBUNTU, '/home/u/miniforge3/bin/python3', None, 'WARN'),
    (UBUNTU, '/usr/bin/python3', '/home/u/miniforge3', 'WARN'),
    (UBUNTU, '/usr/local/bin/python3', None, 'WARN'),
    ('ID=ubuntu\nVERSION_ID="24.04"\n', '/usr/bin/python3', None, 'NG'),
    ('ID=debian\nVERSION_ID="12"\n', '/usr/bin/python3', None, 'NG'),
])
def test_os(os_release, py, conda, want):
    assert status(pf.judge_os(os_release, py, conda)) == want


def test_os_warn_has_fix():
    assert 'conda deactivate' in pf.judge_os(UBUNTU, '/x/conda/bin/python3', None)[2]


def test_ros():
    assert status(pf.judge_ros(True)) == 'OK'
    assert status(pf.judge_ros(False)) == 'NG'


@pytest.mark.parametrize('rc, out, want', [
    (0, 'All system dependencies have been satisfied\n', 'OK'),
    (0, 'ERROR[x]: Cannot locate rosdep definition for [urdf]\nAll system dependencies '
        'have been satisfied\n', 'WARN'),
    (1, 'ERROR: your rosdep installation has not been initialized yet.\n', 'WARN'),
    (1, 'Please run rosdep update\n', 'WARN'),
    (127, 'rosdep: command not found', 'WARN'),
    (1, 'ERROR[so_arm101_ik]: System dependencies have not been satisfied:\napt\txyz\n', 'NG'),
    (2, 'boom', 'NG'),
])
def test_rosdep(rc, out, want):
    assert status(pf.judge_rosdep(rc, out)) == want


def test_rosdep_ng_fix_is_install_command():
    fix = pf.judge_rosdep(1, 'System dependencies have not been satisfied')[2]
    assert 'rosdep install' in fix and 'warehouse_ros_mongo' in fix


def test_build():
    assert status(pf.judge_build(True)) == 'OK'
    assert pf.judge_build(False)[2] == 'colcon build --symlink-install'


def _make_tree(tmp_path, kinds):
    """Build src/install trees; kinds maps a file name to link, copy, missing or wronglink."""
    src = tmp_path / 'src' / 'pkg' / 'config'
    inst = tmp_path / 'install' / 'pkg' / 'share' / 'pkg' / 'config'
    src.mkdir(parents=True)
    inst.mkdir(parents=True)
    other = tmp_path / 'other.yaml'
    other.write_text('x')
    for name, kind in kinds.items():
        (src / name).write_text('a')
        if kind == 'link':
            (inst / name).symlink_to(src / name)
        elif kind == 'copy':
            (inst / name).write_text('a')
        elif kind == 'wronglink':
            (inst / name).symlink_to(other)
    return tmp_path / 'src', tmp_path / 'install'


def test_scan_all_links(tmp_path):
    s, i = _make_tree(tmp_path, {'a.yaml': 'link', 'b.yaml': 'link'})
    entries = pf.scan_config_links(s, i)
    assert entries == [('pkg/config/a.yaml', 'link'), ('pkg/config/b.yaml', 'link')]
    assert status(pf.judge_symlinks(entries)) == 'OK'


def test_scan_copy_missing_wronglink(tmp_path):
    s, i = _make_tree(tmp_path, {'a.yaml': 'copy', 'b.yaml': 'missing', 'c.yaml': 'wronglink',
                                 'd.yaml': 'link'})
    entries = dict(pf.scan_config_links(s, i))
    assert entries == {'pkg/config/a.yaml': 'copy', 'pkg/config/b.yaml': 'missing',
                       'pkg/config/c.yaml': 'copy', 'pkg/config/d.yaml': 'link'}


def test_symlinks_ng_names_the_files_and_fixes():
    res = pf.judge_symlinks([('p/config/a', 'copy'), ('p/config/b', 'missing'),
                             ('p/config/c', 'link')])
    assert status(res) == 'NG'
    assert 'p/config/a' in res[1] and 'p/config/b' in res[1] and 'p/config/c' not in res[1]
    assert 'build し直す' in res[2] and 'colcon build --symlink-install' in res[2]


def test_symlinks_only_missing_fix():
    res = pf.judge_symlinks([('p/config/b', 'missing')])
    assert 'build し直す' not in res[2]


def test_data_dir():
    assert status(pf.judge_data_dir(True)) == 'OK'
    assert status(pf.judge_data_dir(False)) == 'WARN'


@pytest.mark.parametrize('value, exists, want', [
    ('', False, 'OK'), (None, False, 'OK'), ('/a.yaml', True, 'WARN'), ('/a.yaml', False, 'NG'),
])
def test_calibration_env(value, exists, want):
    assert status(pf.judge_calibration_env(value, exists)) == want


def test_calibration_env_warn_shows_path():
    assert '/a.yaml' in pf.judge_calibration_env('/a.yaml', True)[1]


@pytest.mark.parametrize('pkg, env, want', [
    (True, 'rmw_cyclonedds_cpp', 'OK'),
    (True, '', 'WARN'),
    (True, 'rmw_fastrtps_cpp', 'WARN'),
    (False, 'rmw_cyclonedds_cpp', 'NG'),
])
def test_rmw(pkg, env, want):
    assert status(pf.judge_rmw(pkg, env)) == want


def test_realsense_pkg():
    assert status(pf.judge_realsense_pkg(True, '4.59.2')) == 'OK'
    assert status(pf.judge_realsense_pkg(False, None)) == 'NG'


RS = ('8086', 'Intel(R) RealSense(TM) Depth Camera 415', 5000)


@pytest.mark.parametrize('devices, want', [
    ([RS], 'OK'),
    ([('8086', 'Intel(R) RealSense(TM) Depth Camera 415', 10000)], 'OK'),
    ([('8086', 'Intel(R) RealSense(TM) Depth Camera 415', 480)], 'WARN'),
    ([], 'NG'),
    ([('8086', 'Intel Bluetooth', 12)], 'NG'),
    ([('1a86', 'RealSense clone', 5000)], 'NG'),
    ([('8086', 'Intel(R) RealSense(TM) Depth Camera 415', 480), RS], 'OK'),
])
def test_realsense_usb(devices, want):
    assert status(pf.judge_realsense_usb(devices)) == want


def test_udev():
    assert status(pf.judge_udev(True)) == 'OK'
    assert status(pf.judge_udev(False)) == 'NG'


ACM0 = '/dev/ttyACM0'
ACM1 = '/dev/ttyACM1'
USB0 = '/dev/ttyUSB0'
BY_ID = [('usb-1a86_USB_Single_Serial_5AA9017038-if00', ACM0)]


@pytest.mark.parametrize('ports, in_dialout, want', [
    ([ACM0], True, 'OK'),
    ([ACM0], False, 'NG'),
    ([], True, 'WARN'),
    ([], False, 'WARN'),
    ([ACM0, ACM1], True, 'WARN'),
    ([ACM1], True, 'WARN'),
    ([ACM1], False, 'NG'),
    ([USB0], True, 'WARN'),
    ([USB0], False, 'NG'),
])
def test_serial(ports, in_dialout, want):
    assert status(pf.judge_serial(ports, in_dialout)) == want


def test_serial_ok_shows_by_id():
    st, msg, fix = pf.judge_serial([ACM0], True, BY_ID)
    assert st == 'OK' and fix == ''
    assert 'usb-1a86_USB_Single_Serial_5AA9017038-if00->ttyACM0' in msg


def test_serial_default_missing_warn_names_default_ports_and_fix():
    st, msg, fix = pf.judge_serial([ACM1], True, [('usb-x-if00', ACM1)])
    assert st == 'WARN'
    assert pf.LAUNCH_DEFAULT_PORT in msg and ACM1 in msg and 'usb-x-if00->ttyACM1' in msg
    assert 'serial_port:=' in fix


def test_serial_two_ports_warn_has_by_id_and_fix():
    st, msg, fix = pf.judge_serial([ACM0, ACM1], True,
                                   [('usb-a-if00', ACM0), ('usb-b-if00', ACM1)])
    assert st == 'WARN'
    assert 'ポートが 2 つ以上' in msg and 'usb-a-if00->ttyACM0' in msg and 'usb-b-if00->ttyACM1' in msg
    assert 'by-id' in fix and 'serial_port:=' in fix


def test_gather_serial_lists_acm_usb_and_by_id_of_those_ports():
    table = {'/dev/ttyACM*': [ACM0], '/dev/ttyUSB*': [USB0],
             '/dev/serial/by-id/*': ['/dev/serial/by-id/a', '/dev/serial/by-id/other']}
    real = {'/dev/serial/by-id/a': ACM0, '/dev/serial/by-id/other': '/dev/ttyS9'}
    ports, by_id = pf.gather_serial(lambda pat: list(table[pat]), lambda p: real[p])
    assert ports == [ACM0, USB0]
    assert by_id == [('a', ACM0)]


def test_gather_serial_nothing():
    assert pf.gather_serial(lambda pat: [], lambda p: p) == ([], [])


def test_launch_default_port_matches_bringup_launch():
    launch = SCRIPT.parents[1] / 'src' / 'so_arm101_bringup' / 'launch' / 'bringup.launch.py'
    found = []
    for node in ast.walk(ast.parse(launch.read_text())):
        if (isinstance(node, ast.Call) and getattr(node.func, 'id', '') == 'DeclareLaunchArgument'
                and node.args and isinstance(node.args[0], ast.Constant)
                and node.args[0].value == 'serial_port'):
            found += [kw.value.value for kw in node.keywords if kw.arg == 'default_value']
    assert found == [pf.LAUNCH_DEFAULT_PORT]


@pytest.mark.parametrize('in_id, in_getent, want', [
    (True, True, 'OK'), (False, True, 'WARN'), (False, False, 'NG'), (True, False, 'NG'),
])
def test_dialout(in_id, in_getent, want):
    assert status(pf.judge_dialout(in_id, in_getent)) == want


def test_info_items_are_info():
    assert status(pf.judge_env_info('87', '')) == 'INFO'
    assert '87' in pf.judge_env_info('87', '')[1]
    assert status(pf.judge_librealsense_info([])) == 'INFO'
    assert '2.59.2' in pf.judge_librealsense_info(['ros-humble-librealsense2 2.59.2'])[1]


def _run_main(checks):
    out = io.StringIO()
    code = pf.main(checks, out)
    return code, out.getvalue()


def test_main_ok_and_warn_exit_0():
    code, text = _run_main([('a', lambda: ('OK', 'm', '')), ('b', lambda: ('WARN', 'w', 'do')),
                            ('c', lambda: ('INFO', 'i', ''))])
    assert code == 0
    assert text.splitlines()[-1] == 'preflight: OK 1 / WARN 1 / NG 0'
    assert '-> do' in text


def test_main_ng_exit_1():
    code, text = _run_main([('a', lambda: ('NG', 'm', 'fix'))])
    assert code == 1
    assert text.splitlines()[-1] == 'preflight: OK 0 / WARN 0 / NG 1'


def test_exception_in_one_check_does_not_stop_the_rest():
    def boom():
        raise ValueError('bad thing')
    code, text = _run_main([('x', boom), ('y', lambda: ('OK', 'fine', ''))])
    assert code == 1
    assert 'ValueError: bad thing' in text
    assert '[OK  ] y: fine' in text
    assert text.splitlines()[-1] == 'preflight: OK 1 / WARN 0 / NG 1'


def test_summary_is_exactly_one_line():
    _, text = _run_main([('a', lambda: ('OK', 'm', '')), ('b', lambda: ('NG', 'm', 'f'))])
    assert sum(1 for line in text.splitlines() if line.startswith('preflight:')) == 1


def test_all_checks_listed_and_runnable_here():
    assert len(pf.CHECKS) == 15
    for name, func in pf.CHECKS:
        assert pf.run_one(name, func)[0] in ('OK', 'WARN', 'NG', 'INFO')


WRITE_CALLS = {'write_text', 'write_bytes', 'mkdir', 'makedirs', 'touch', 'unlink', 'remove',
               'rmtree', 'rename', 'replace', 'symlink_to', 'copy', 'copyfile', 'copytree',
               'move', 'chmod', 'removedirs', 'rmdir', 'truncate', 'write', 'writelines'}


def test_script_has_no_file_writing_calls():
    tree = ast.parse(SCRIPT.read_text())
    bad = []
    for node in ast.walk(tree):
        if not isinstance(node, ast.Call):
            continue
        func = node.func
        if isinstance(func, ast.Name) and func.id == 'open':
            mode = ''
            if len(node.args) > 1 and isinstance(node.args[1], ast.Constant):
                mode = str(node.args[1].value)
            for kw in node.keywords:
                if kw.arg == 'mode' and isinstance(kw.value, ast.Constant):
                    mode = str(kw.value.value)
            if any(c in mode for c in 'wax+'):
                bad.append(('open', node.lineno))
        elif isinstance(func, ast.Attribute) and func.attr in WRITE_CALLS:
            if func.attr in ('write', 'writelines') and isinstance(func.value, ast.Name) \
                    and func.value.id in ('out', 'sys'):
                continue
            bad.append((func.attr, node.lineno))
    assert bad == []
