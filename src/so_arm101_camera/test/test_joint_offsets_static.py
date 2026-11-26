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

"""joint_offsets.py, pose_selection.py and the tool write, send and open nothing (by the AST)."""

import ast
from pathlib import Path

import pytest

PACKAGE = Path(__file__).resolve().parents[1]
ROOT = PACKAGE.parents[1]
SOURCES = {
    'joint_offsets.py': PACKAGE / 'so_arm101_camera' / 'joint_offsets.py',
    'pose_selection.py': PACKAGE / 'so_arm101_camera' / 'pose_selection.py',
    'camera_offsets_fit_run.py': ROOT / 'tools' / 'camera_offsets_fit_run.py',
}

LIBRARY_IMPORTS = {'dataclasses', 'math', 'numpy'}
ALLOWED_IMPORTS = {
    'joint_offsets.py': LIBRARY_IMPORTS,
    # decision Q: the planning calls the checks of ik_move (a pure module, no ROS) and caches them
    'pose_selection.py': LIBRARY_IMPORTS | {'functools', 'itertools', 'so_arm101_ik'},
    'camera_offsets_fit_run.py': {'argparse', 'math', 'pathlib', 're', 'sys', 'numpy',
                                  'so_arm101_camera', 'ament_index_python'},
}

# Names that would send something, open a port, start a process, touch the camera or write a file.
FORBIDDEN_NAMES = {
    'rclpy', 'create_publisher', 'create_client', 'create_service', 'ActionClient', 'publish',
    'call_async', 'Serial', 'serial', 'pyrealsense2', 'subprocess', 'Popen', 'popen', 'system',
    'socket', 'urlopen', 'requests', 'write_text', 'write_bytes', 'truncate', 'unlink', 'remove',
    'rename', 'replace', 'rmtree', 'chmod', 'ctypes', 'importlib', 'eval', 'exec',
    'execl', 'execle', 'execlp', 'execlpe', 'execv', 'execve', 'execvp', 'execvpe', 'spawnl',
    'spawnle', 'spawnlp', 'spawnlpe', 'spawnv', 'spawnve', 'spawnvp', 'spawnvpe', 'kill', 'killpg',
    'fork', 'forkpty', 'open', 'write', 'writelines', 'mkdir', 'touch', 'makedirs',
    'copyfile', 'move', 'dump', 'safe_dump', 'savetxt', 'save',
}


def _tree(name):
    return ast.parse(SOURCES[name].read_text(encoding='utf-8'))


@pytest.mark.parametrize('name', sorted(SOURCES))
def test_only_allowed_modules_are_imported(name):
    imported = set()
    for node in ast.walk(_tree(name)):
        if isinstance(node, ast.Import):
            imported |= {alias.name.split('.')[0] for alias in node.names}
        elif isinstance(node, ast.ImportFrom) and node.level == 0:
            imported.add(node.module.split('.')[0])
    assert imported <= ALLOWED_IMPORTS[name], imported - ALLOWED_IMPORTS[name]


@pytest.mark.parametrize('name', sorted(SOURCES))
def test_nothing_that_writes_sends_or_opens_is_named(name):
    found = set()
    for node in ast.walk(_tree(name)):
        if isinstance(node, ast.Name) and node.id in FORBIDDEN_NAMES:
            found.add(node.id)
        elif isinstance(node, ast.Attribute) and node.attr in FORBIDDEN_NAMES:
            found.add(node.attr)
        elif isinstance(node, (ast.Import, ast.ImportFrom)):
            found |= {a.name.split('.')[-1] for a in node.names} & FORBIDDEN_NAMES
    assert not found, found


def test_the_tool_has_no_option_that_writes():
    strings = {node.value for node in ast.walk(_tree('camera_offsets_fit_run.py'))
               if isinstance(node, ast.Constant) and isinstance(node.value, str)}
    assert not {s for s in strings if s in ('--write', '--force', '--output')}


def test_the_guessed_gates_of_joint_offsets_say_so_in_the_docstring_or_the_plan():
    text = SOURCES['joint_offsets.py'].read_text(encoding='utf-8')
    assert 'guesses' in text and 'docs/design/camera_c4_relative_plan.md' in text
