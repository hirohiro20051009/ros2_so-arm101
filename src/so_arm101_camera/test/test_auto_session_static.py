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


# ------------------------------------------------------- the codes of the refusals (stage 2)

STEP_RUNNER = IK_MOVE.parent / 'step_runner.py'
CODE_CHARS = set('ABCDEFGHIJKLMNOPQRSTUVWXYZ0123456789_')


def _is_code(value):
    return (isinstance(value, str) and len(value) >= 3 and value[0].isalpha()
            and set(value) <= CODE_CHARS)


def _codes_of(path, names):
    tree = _tree(path)
    found = set()
    for name in names:
        node = _function(tree, name)
        body = node.body
        if body and isinstance(body[0], ast.Expr) and isinstance(body[0].value, ast.Constant):
            body = body[1:]  # the docstring is not a code
        for statement in body:
            for sub in ast.walk(statement):
                if isinstance(sub, ast.Constant) and _is_code(sub.value):
                    found.add(sub.value)
    return found


def _stop_first_arguments(path):
    """Return (the set of constant first arguments, the number of the others) of _Stop(...)."""
    constants, others = set(), 0
    for node in ast.walk(_tree(path)):
        if (isinstance(node, ast.Call) and isinstance(node.func, ast.Name)
                and node.func.id == '_Stop'):
            first = node.args[0]
            if isinstance(first, ast.Constant):
                constants.add(first.value)
            else:
                others += 1
    return constants, others


def test_the_skip_and_stop_lists_match_the_codes_of_the_refusal_paths_in_the_source():
    """
    Every code of the refusal paths of ik_move is named in the skip list or in the stop list.

    The range is the refusal paths only: goal_checks, start_checks, solve_goal, check_path,
    check_plan, recheck_before_send (ik_move.py), check_planned_trajectory (step_runner.py) and
    the first argument of every _Stop(...) of ik_move.py. Only ik_move._Stop is read, because
    tools/camera_auto_run.py uses ik_move.MoveLoop only (step_runner's own _Stop is not on its
    path). A RunResult that is made directly (INTERRUPTED, DRY_RUN, the label of an arrival,
    NOT_IN_LIST of camera_auto_run.py) is out of the range: may_skip_refused stops on a code that
    it does not know. NOT_IN_LIST is in the stop list all the same, so it is not collected here.
    A code that is made by an expression (not a literal) cannot be collected; the number of such
    _Stop(...) is fixed in the next test.
    """
    from so_arm101_camera import auto_session as au
    found = _codes_of(IK_MOVE, ['goal_checks', 'start_checks', 'solve_goal', 'check_path',
                                'check_plan', 'recheck_before_send'])
    found |= _codes_of(STEP_RUNNER, ['check_planned_trajectory'])
    found |= _stop_first_arguments(IK_MOVE)[0]
    named = (au.SKIPPABLE_START_REASONS | au.SKIPPABLE_PLAN_REASONS | au.STOP_GOAL_ONLY_REASONS
             | au.STOP_START_OTHER_REASONS | au.STOP_PLAN_OTHER_REASONS | au.STOP_REASONS
             | set(au.SKIPPABLE_REASONS))
    expected = named - {'NOT_IN_LIST'}
    assert found - expected == set(), 'a code of the source is in neither list'
    assert expected - found == set(), 'a name of the lists is not in the source'
    assert 'NOT_IN_LIST' in au.STOP_REASONS


def test_the_number_of_stop_calls_with_a_code_that_is_not_a_literal_is_fixed():
    # recheck_before_send's first code, raised as _Stop(bad[0], bad[1]); its codes are those of
    # goal_checks / start_checks, which the test above covers. A new one must be looked at.
    assert _stop_first_arguments(IK_MOVE)[1] == 1


def _main_source():
    text = TOOL.read_text(encoding='utf-8')
    body = text[text.index('\ndef main('):]
    return text, body[:body.index('\nif __name__')]


def test_main_checks_the_launch_calibration_before_rclpy_the_directory_and_moves_csv():
    text, main = _main_source()
    order = [main.index(w) for w in ('parse_args(argv)', 'check_launch_calibration(',
                                     "print(f'refused: {text}')", 'rclpy.init()', 'CamNode()',
                                     'Context(args, cam)', "mkdir(parents=True", 'open_moves_csv(',
                                     'au.log_event(ctx.paths, calibration_line')]
    assert order == sorted(order)
    assert 'return EXIT_STOP' in main[main.index("print(f'refused: {text}')"):main.index(
        'rclpy.init()')]


def test_the_calibration_commands_are_the_five_that_write_the_identity():
    text, _ = _main_source()
    tree = ast.parse(text)
    value = next(n.value for n in ast.walk(tree) if isinstance(n, ast.Assign) and any(
        isinstance(t, ast.Name) and t.id == 'CALIBRATION_COMMANDS' for t in n.targets))
    assert set(ast.literal_eval(value)) == {'coarse', 'id1', 'rstill', 'auto', 'rlast'}
    assert 'args.command in CALIBRATION_COMMANDS' in text


def test_main_stops_with_2_and_leaves_nothing_if_the_calibration_yaml_differs(tmp_path, capsys):
    import importlib
    import sys

    import pytest
    pytest.importorskip('rclpy')
    sys.path.insert(0, str(ROOT / 'tools'))
    try:
        tool = importlib.import_module('camera_auto_run')
    finally:
        sys.path.remove(str(ROOT / 'tools'))
    session = tmp_path / 'session'
    session.mkdir()
    launch, mine = tmp_path / 'launch.yaml', tmp_path / 'mine.yaml'
    launch.write_text('a: 1\n', encoding='utf-8')
    mine.write_text('a: 2\n', encoding='utf-8')
    (session / 'a_arm_launch.log').write_text(
        f'[x] initialized: port=/dev/ttyACM0 calibration={launch} [ros_calibrated] t=1\n',
        encoding='utf-8')
    for command in ('coarse', 'rlast'):
        arguments = [command, '--session', str(session), '--calibration-yaml', str(mine)]
        assert tool.main(arguments) == 2
        assert capsys.readouterr().out.startswith('refused: the calibration yaml of the launch')
        assert [p.name for p in session.iterdir()] == ['a_arm_launch.log']
    fresh = tmp_path / 'fresh_session'
    fresh.mkdir()
    (fresh / 'a_arm_launch.log').write_text(
        f'initialized: port=p calibration={launch} [x]\n', encoding='utf-8')
    assert tool.main(['id1', '--spot', '1', '--r-check-only', '--session', str(fresh),
                      '--calibration-yaml', str(mine)]) == 2
    assert [p.name for p in fresh.iterdir()] == ['a_arm_launch.log']
