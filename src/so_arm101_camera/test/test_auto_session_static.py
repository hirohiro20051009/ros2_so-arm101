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

"""auto_session.py and camera_auto_run.py (by their source): what they may and may not do."""

import ast
from pathlib import Path

PACKAGE = Path(__file__).resolve().parents[1]
ROOT = PACKAGE.parents[1]
LIBRARY = PACKAGE / 'so_arm101_camera' / 'auto_session.py'
TOOL = ROOT / 'tools' / 'camera_auto_run.py'
IK_MOVE = ROOT / 'src' / 'so_arm101_ik' / 'so_arm101_ik' / 'ik_move.py'

# Names that would talk to the arm, the camera or the network, or start a process.
FORBIDDEN_COMMON = {
    'create_publisher', 'create_client', 'create_service', 'ActionClient', 'publish',
    'call_async', 'Serial', 'serial', 'pyrealsense2', 'subprocess', 'Popen', 'popen', 'system',
    'socket', 'urlopen', 'requests', 'ctypes', 'importlib', 'eval', 'exec', 'kill', 'killpg',
    'fork', 'forkpty', 'rmtree', 'unlink', 'remove', 'rename', 'chmod', 'safe_dump', 'yaml',
}
# Nothing is ever cancelled, and the tool does not plan or execute by itself.
FORBIDDEN_TOOL = FORBIDDEN_COMMON | {
    'cancel', 'cancel_goal', 'cancel_goal_async', 'plan', 'execute', 'goal_checks',
    'write_text', 'write_bytes', 'zero_offset_deg', 'extrinsics_text', 'camera_extrinsics',
}


def _tree(path):
    return ast.parse(path.read_text(encoding='utf-8'))


def _names(tree):
    found = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Name):
            found.add(node.id)
        elif isinstance(node, ast.Attribute):
            found.add(node.attr)
        elif isinstance(node, (ast.Import, ast.ImportFrom)):
            found |= {a.name.split('.')[-1] for a in node.names}
    return found


def test_the_library_has_no_ros_and_no_process_or_network():
    tree = _tree(LIBRARY)
    assert not (_names(tree) & (FORBIDDEN_COMMON | {'rclpy'}))
    modules = set()
    for node in ast.walk(tree):
        if isinstance(node, ast.Import):
            modules |= {a.name.split('.')[0] for a in node.names}
        elif isinstance(node, ast.ImportFrom) and node.level == 0:
            modules.add(node.module.split('.')[0])
    assert modules <= {'dataclasses', 'hashlib', 'json', 'math', 'os', 'pathlib', 'numpy'}


def test_the_library_writes_only_the_session_files_in_append_or_replace():
    tree = _tree(LIBRARY)
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and getattr(node.func, 'id', '') == 'open':
            mode = node.args[1].value if len(node.args) > 1 else 'r'
            assert mode == 'a'  # only events.log
    assert 'replace' in _names(tree)  # state.json: a temporary file, then a replace


def test_the_tool_moves_the_arm_only_through_moveloop_and_never_cancels():
    tree = _tree(TOOL)
    names = _names(tree)
    assert 'MoveLoop' in names and 'ConfirmGate' in names and 'begin' in names
    assert not (names & FORBIDDEN_TOOL), names & FORBIDDEN_TOOL
    calls = {n.func.attr for n in ast.walk(tree)
             if isinstance(n, ast.Call) and isinstance(n.func, ast.Attribute)}
    assert not (calls & {'plan', 'execute', 'send_goal_async', 'cancel_goal_async'})


def test_the_tool_never_writes_a_yaml_or_changes_an_offset():
    text = TOOL.read_text(encoding='utf-8')
    for word in ('--write', '--force', 'safe_dump', 'zero_offset_deg ='):
        assert word not in text
    tree = _tree(TOOL)
    tty_calls = []
    for node in ast.walk(tree):
        if isinstance(node, ast.Call) and getattr(node.func, 'id', '') == 'open':
            if getattr(node.args[0], 'value', None) == '/dev/tty':
                assert node.args[1].value == 'w'  # the live line of the guidance (not a file)
                tty_calls.append(node)
                continue
            assert node.args[1].value == 'a'  # moves.csv only
    # the only place that opens the terminal: exactly one call, inside open_tty
    assert len(tty_calls) == 1
    inside = [n for n in ast.walk(_function(tree, 'open_tty')) if n is tty_calls[0]]
    assert inside == tty_calls
    assert text.count('/dev/tty') == 1


def test_every_move_of_the_session_is_asked_through_the_gate():
    text = TOOL.read_text(encoding='utf-8')
    assert text.count('ik_move.MoveLoop(') == 1
    assert 'gate.begin(index, leg.q_deg)' in text and 'MoveLoop(gate, sender' in text


def _function(tree, name):
    return next(n for n in ast.walk(tree) if isinstance(n, ast.FunctionDef) and n.name == name)


def test_rstill_does_not_move_the_arm():
    func = _function(_tree(TOOL), 'cmd_rstill')
    names = _names(func)
    moving = {'MoveLoop', 'move_legs', 'approve', 'MoveItSender', 'ConfirmGate', 'RunNode',
              'mnode', 'gate', 'sender', 'begin', 'run', 'send', 'confirm', 'ik_move',
              'ik_move_run', 'legs', 'make_route'}
    assert not (names & moving), names & moving
    assert not (names & FORBIDDEN_TOOL), names & FORBIDDEN_TOOL
    assert {'measure', 'write', 'require_at'} <= names
    main = _function(_tree(TOOL), 'main')
    text = ast.get_source_segment(TOOL.read_text(encoding='utf-8'), main)
    assert "None if args.command in ('rstill', 'plan', 'rechoose', 'rlast')" in text.replace(
        '\n                 ', ' ')


def test_plan_does_not_move_the_arm_and_writes_nothing():
    func = _function(_tree(TOOL), 'cmd_plan')
    names = _names(func)
    moving = {'MoveLoop', 'move_legs', 'approve', 'MoveItSender', 'ConfirmGate', 'RunNode',
              'mnode', 'gate', 'sender', 'begin', 'run', 'send', 'confirm', 'ik_move',
              'ik_move_run', 'legs', 'make_route', 'measure', 'write', 'save_state'}
    assert not (names & moving), names & moving
    assert not (names & FORBIDDEN_TOOL), names & FORBIDDEN_TOOL


def test_the_checks_of_ik_move_are_still_in_its_loop():
    text = IK_MOVE.read_text(encoding='utf-8')
    for call in ('solve_goal(', 'check_plan(', 'recheck_before_send(', 'self._confirm('):
        assert call in text
    assert text.count('self._confirm(') == 2  # the gate answers exactly two questions


def test_rechoose_does_not_move_the_arm_and_writes_only_the_state_and_the_old_sums():
    func = _function(_tree(TOOL), 'cmd_rechoose')
    names = _names(func)
    moving = {'MoveLoop', 'move_legs', 'approve', 'MoveItSender', 'ConfirmGate', 'RunNode',
              'mnode', 'gate', 'sender', 'begin', 'run', 'send', 'confirm', 'ik_move',
              'ik_move_run', 'legs', 'make_route', 'measure', 'write'}
    assert not (names & moving), names & moving
    assert not (names & FORBIDDEN_TOOL), names & FORBIDDEN_TOOL
    assert {'save_state', 'copyfile', 'r_options'} <= names


def test_rlast_does_not_move_the_arm_and_never_calls_the_gate():
    func = _function(_tree(TOOL), 'cmd_rlast')
    names = _names(func)
    moving = {'MoveLoop', 'move_legs', 'approve', 'MoveItSender', 'ConfirmGate', 'RunNode',
              'mnode', 'gate', 'sender', 'begin', 'run', 'send', 'confirm', 'ik_move',
              'ik_move_run', 'legs', 'make_route'}
    assert not (names & moving), names & moving
    assert not (names & FORBIDDEN_TOOL), names & FORBIDDEN_TOOL
    assert {'measure', 'write', 'save_state', 'drifts_of', 'verdict_lines', 'require_at',
            'row_usable'} <= names


def test_the_sheet_line_is_said_at_the_start_and_before_the_way_back_through_t():
    text = TOOL.read_text(encoding='utf-8')
    assert text.count('ctx.event(au.SHEET_LINE)') == 2
    assert "if leg.label == 'home':" in text and 'last_look_failed_lines(' in text
