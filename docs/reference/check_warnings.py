"""Check docs/reference/warnings.md against the code (only the tools that we wrote).

Run from anywhere: python3 -B docs/reference/check_warnings.py
It exits 1 if a constant, a value or a wording is missing in src/ or tools/, or if a name of
the table is missing in warnings.md, or if the document has a line number of a changing file.
It does not read /opt/ros, and it does not read the frozen logs (they are outside the repository).
"""
import re, sys, pathlib
root = pathlib.Path(__file__).resolve().parents[2]  # the repository root
doc = (root/'docs/reference/warnings.md').read_text()
cam = 'src/so_arm101_camera/so_arm101_camera/'
# (file, constant, value as written in the code)
constants = [
    (cam+'extrinsics.py', 'SCALE_WARN', '0.01'),
    (cam+'extrinsics.py', 'SCALE_FAIL', '0.05'),
    (cam+'extrinsics.py', 'SCALE_APPLY_MAX', '0.005'),
    (cam+'tags.py', 'MEASURED_DISAGREE', '0.005'),
    (cam+'pose_selection.py', 'CAMERA_MIN_DISTANCE_M', '0.63'),
    (cam+'pose_selection.py', 'CAMERA_MAX_DISTANCE_M', '0.82'),
    (cam+'pose_selection.py', 'CAMERA_MIN_HEIGHT_M', '0.45'),
    (cam+'pose_selection.py', 'EXCLUDE_RADIUS_M', '0.09'),
    (cam+'pose_selection.py', 'SPOTS_MIN_DISTANCE_M', '0.15'),
    (cam+'pose_selection.py', 'DEPTH_DIFF_MIN_M', '0.08'),
    (cam+'pose_selection.py', 'SPOT_X_MIN_M', '0.14'),
    (cam+'auto_session.py', 'CAM_STD_Z_WARN_FACTOR', '1.5'),
    (cam+'auto_session.py', 'CAM_STD_Z_REF_M', "{'coarse': 0.00014, 'rstill': 0.00008}"),
]
# (file, text that must be in the file)
wordings = [
    (cam+'extrinsics.py', 'is outside 1 +- {SCALE_WARN} (warning only; it is a failure '),
    (cam+'extrinsics.py', "'WARNING: {w}'"),
    (cam+'auto_session.py', 'WARNING camera noise: the median cam_std_z of the {kind} points is '),
    (cam+'auto_session.py', 'CAMERA_WARNING_LINE'),
    (cam+'auto_session.py', 'The camera warnings above do not stop this tool.'),
    (cam+'auto_session.py', 'REASONS = {'),
    (cam+'auto_session.py', "f'{name}: {REASONS[name]}{body}'"),
    (cam+'pose_selection.py', "'CAMERA_TOO_CLOSE'"),
    (cam+'pose_selection.py', "'CAMERA_TOO_FAR'"),
    (cam+'pose_selection.py', "'CAMERA_TOO_LOW'"),
    (cam+'pose_selection.py', "'NEAR_R'"),
    (cam+'pose_selection.py', "'IN_SHADOW'"),
    (cam+'pose_selection.py', "'SPOTS_CLOSE'"),
    (cam+'pose_selection.py', "'DEPTH_DIFF_SMALL'"),
    (cam+'pose_selection.py', "'TOO_NEAR_BASE'"),
    (cam+'tags.py', 'def warnings(tags):'),
    (cam+'tags.py', 'from nominal x scale'),
    ('src/so_arm101_camera/launch/camera.launch.py', 'LogInfo(msg=\'apriltag sides from config/tags.yaml: \''),
    ('tools/camera_auto_run.py', "f'WARNING {name}: {detail}'"),
    ('tools/camera_auto_run.py', "f'WARNING fov: a half angle is more than {ps.FOV_WARN_MARGIN_DEG} deg over '"),
    (cam+'pose_selection.py', 'FOV_WARN_MARGIN_DEG = 4.0'),
    ('tools/camera_auto_run.py', "f'WARNING calibration: {text}'"),
    (cam+'camera_config.py', "LAUNCH_LOG_GLOB = 'a_arm_launch*.log'"),
    ('tools/camera_auto_run.py', 'Nothing was written. Put the sheet again and run the same command.'),
    ('src/so_arm101_camera/launch/camera.launch.py', 'tg.warnings(tags)'),
    ('src/so_arm101_hardware/src/sts3215_system.cpp', 'WRITE mode: this driver will turn torque ON and move the arm.'),
    ('src/so_arm101_hardware/src/sts3215_system.cpp', 'could NOT confirm Lock=1'),
]
bad = []
def text(path):
    p = root/path
    if not p.exists():
        bad.append('missing file: ' + path)
        return ''
    return p.read_text()
for path, name, value in constants:
    m = re.search(r'^%s\s*=\s*(.+?)\s*(#.*)?$' % name, text(path), re.M)
    if not m:
        bad.append('constant not found: %s in %s' % (name, path))
    elif m.group(1) != value:
        bad.append('%s in %s is %s, not %s' % (name, path, m.group(1), value))
    if name not in doc:
        bad.append('the name %s is not in warnings.md' % name)
for path, s in wordings:
    if s not in text(path):
        bad.append('wording not found in %s: %s' % (path, s))
for name in ('CAMERA_TOO_CLOSE', 'CAMERA_TOO_FAR', 'CAMERA_TOO_LOW', 'NEAR_R', 'IN_SHADOW', 'SPOTS_CLOSE',
             'DEPTH_DIFF_SMALL', 'TOO_NEAR_BASE', 'WRITE mode', 'exit code -11'):
    if name not in doc:
        bad.append('the name %s is not in warnings.md' % name)
# no file:line of a changing file (src, tools, docs); the frozen logs may have lines
if re.search(r'\.(py|cpp|md|yaml):\d+', doc):
    bad.append('warnings.md has a line number of a file (use a section, a constant or a function)')
print('checked: %d constants, %d wordings' % (len(constants), len(wordings)))
for b in bad:
    print('NG:', b)
print('OK' if not bad else '%d problems' % len(bad))
sys.exit(1 if bad else 0)
