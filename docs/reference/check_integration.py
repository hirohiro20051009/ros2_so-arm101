"""Check docs/reference/integration.md against the repository (names and paths only; it does not read the numbers of the records or the sha256 of a file).

Run from anywhere: python3 -B docs/reference/check_integration.py
It exits 1 if a name of the document is missing in the code, or if a path of the document does
not exist, or if the document has a line number of a changing file.
It does not run anything and does not read /opt/ros or the frozen logs.
"""
import pathlib
import re
import sys

root = pathlib.Path(__file__).resolve().parents[2]  # the repository root
doc = (root / 'docs/reference/integration.md').read_text()
bad = []
count = 0


def text(path):
    p = root / path
    if not p.is_file():
        bad.append('file not found: %s' % path)
        return ''
    return p.read_text()


def need(path, s, what):
    """The text s must be in the file path; and the document must have the name what."""
    global count
    count += 1
    if s not in text(path):
        bad.append('%s: "%s" is not in %s' % (what, s, path))
    if what not in doc:
        bad.append('the name %s is not in integration.md' % what)


# the packages of chapter 1
for pkg in ('description', 'moveit_config', 'hardware', 'bringup', 'calibration', 'camera', 'ik'):
    count += 1
    if not (root / 'src' / ('so_arm101_' + pkg) / 'package.xml').is_file():
        bad.append('package not found: so_arm101_%s' % pkg)
    if 'so_arm101_' + pkg not in doc:
        bad.append('the package so_arm101_%s is not in integration.md' % pkg)
# launch arguments (DeclareLaunchArgument / DeclareBooleanLaunchArg) and launch files
bringup = 'src/so_arm101_bringup/launch/bringup.launch.py'
for name in ('mock', 'serial_port', 'calibration_file', 'read_only', 'torque_limit', 'use_rviz',
             'acceleration', 'apply_servo_config', 'probe_lock_sram', 'db'):
    need(bringup, '"%s"' % name, '`%s`' % name)
camera = 'src/so_arm101_camera/launch/camera.launch.py'
for name in ('use_apriltag', 'extrinsics_file'):
    need(camera, "'%s'" % name, '`%s`' % name)
need('src/so_arm101_ik/launch/vr_follow.launch.py', "'params_file'", '`params_file`')
for launch in ('move_group', 'spawn_controllers', 'moveit_rviz', 'warehouse_db'):
    need(bringup, '%s.launch.py' % launch, '`%s`' % launch)

# the topics and actions of chapter 4: the constants of the code
vr = 'src/so_arm101_ik/so_arm101_ik/vr_follow_node.py'
mv = 'tools/ik_move_run.py'
need(vr, "JOINT_STATES = '/joint_states'", '`/joint_states`')
need(vr, "CONTROLLER_STATE = '/arm_controller/controller_state'", '`/arm_controller/controller_state`')
need(vr, "TRAJECTORY_TOPIC = '/arm_controller/joint_trajectory'", '`/arm_controller/joint_trajectory`')
need(vr, "GRIPPER_ACTION = '/gripper_controller/gripper_cmd'", '`/gripper_controller/gripper_cmd`')
need(mv, "JTC_ACTION = '/arm_controller/follow_joint_trajectory'", '`/arm_controller/follow_joint_trajectory`')
need(mv, "JOINT_STATES = '/joint_states'", '`JOINT_STATES`')
need(mv, "CONTROLLER_STATE = '/arm_controller/controller_state'", '`CONTROLLER_STATE`')
need(vr, 'TRAJECTORY_TOPIC', '`TRAJECTORY_TOPIC`')
need(vr, 'GRIPPER_ACTION', '`GRIPPER_ACTION`')

# the option of the tool table (chapter 6): auto only
need('tools/camera_auto_run.py', "pa.add_argument('--skip-refused'", '`--skip-refused`')

# the controllers
for name in ('arm_controller', 'gripper_controller', 'joint_state_broadcaster', 'open_loop_control: true'):
    need('src/so_arm101_bringup/config/controllers.yaml', name, name)

# the checks of chapter 7 (in ik_move.py) and the limit of the driver
ik = 'src/so_arm101_ik/so_arm101_ik/ik_move.py'
for name in ('def goal_checks', 'def start_checks', 'def check_plan', 'def check_path',
             'def recheck_before_send', 'class MoveLoop', 'MAX_TIP_MOVE =', 'MAX_JOINT_MOVE =',
             'GOAL_FLOOR =', 'PATH_FLOOR ='):
    key = name.replace('def ', '').replace('class ', '').replace(' =', '')
    need(ik, name, '`%s`' % key)
for name in ('max_joint_speed', 'limit_window_s'):
    need('src/so_arm101_hardware/src/sts3215_system.cpp', name, '`%s`' % name)
need('src/so_arm101_ik/so_arm101_ik/follow_calc.py', 'floor_z', '`floor_z`')
need('src/so_arm101_ik/config/vr_follow.yaml', 'rate_hz', '`rate_hz`')

# the files of chapter 5
for path in ('src/so_arm101_hardware/config/follower_calibration.yaml',
             'src/so_arm101_camera/config/camera_extrinsics.yaml',
             'src/so_arm101_camera/config/camera_extrinsics.yaml.meta.yaml',
             'src/so_arm101_camera/config/tags.yaml', 'src/so_arm101_camera/config/tag_mount.yaml',
             'src/so_arm101_bringup/config/controllers.yaml', 'src/so_arm101_ik/config/vr_follow.yaml',
             'src/so_arm101_moveit_config/config/kinematics.yaml',
             'src/so_arm101_moveit_config/config/joint_limits.yaml',
             'src/so_arm101_moveit_config/config/ros2_controllers.yaml'):
    count += 1
    if not (root / path).is_file():
        bad.append('file not found: %s' % path)
    if pathlib.Path(path).name.replace('camera_extrinsics.yaml.meta.yaml', '.meta.yaml') not in doc:
        bad.append('the file %s is not in integration.md' % pathlib.Path(path).name)
# the keys of the meta file that chapter 5 names
meta = text('src/so_arm101_camera/config/camera_extrinsics.yaml.meta.yaml')
for key in ('extrinsics_sha256', 'created', 'tool', 'input', 'joint_offsets', 'applied_deg', 'result'):
    count += 1
    if not re.search(r'^\s*%s:' % key, meta, re.M):
        bad.append('the key %s is not in the meta file' % key)
    if key not in doc:
        bad.append('the key %s is not in integration.md' % key)
# the tools of chapter 6: each is in tools/ and in the table, and the manuals of the table exist
tools = sorted(p.name for p in (root / 'tools').glob('*.py'))
for name in tools:
    count += 1
    if '`%s`' % name not in doc:
        bad.append('the tool %s is not in the table of integration.md' % name)
for name in re.findall(r'^\| `([a-z_0-9]+\.py)` \|', doc, re.M):
    count += 1
    if name not in tools:
        bad.append('the table has a tool that is not in tools/: %s' % name)

# every path of docs/ in the document exists; the decisions are in the design they name
for path in sorted(set(re.findall(r'`(docs/[A-Za-z0-9_./-]+\.(?:md|py))`', doc))):
    count += 1
    if not (root / path).is_file():
        bad.append('path not found: %s' % path)
for path, word in (('docs/design/large_move_plan.md', '決定 6'),
                   ('docs/design/large_move_plan.md', '決定 17'),
                   ('docs/design/camera_c4_relative_plan.md', '決定 P'),
                   ('docs/design/camera_c4_relative_plan.md', '決定 M'),
                   ('docs/design/f6_plan.md', 'F6'),
                   ('docs/design/p6_plan.md', 'rate_hz')):
    count += 1
    if word not in text(path):
        bad.append('"%s" is not in %s' % (word, path))
    if path.split('/')[-1] not in doc:
        bad.append('%s is not in integration.md' % path)

# no file:line of a changing file (src, tools, docs)
if re.search(r'\.(py|cpp|md|yaml):\d+', doc):
    bad.append('integration.md has a line number of a file (use a section, a constant or a function)')

print('checked: %d names and paths' % count)
for b in bad:
    print('NG:', b)
print('OK' if not bad else '%d problems' % len(bad))
sys.exit(1 if bad else 0)
