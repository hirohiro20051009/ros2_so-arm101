"""Check docs/reference/exit_codes.md against the constants in the code.

Run from anywhere: python3 -B docs/reference/check_exit_codes.py
It exits 1 if a value, a tool file or a line number does not match.
"""
import re, sys, pathlib
root = pathlib.Path(__file__).resolve().parents[2]  # the repository root (this file is docs/reference/check_exit_codes.py)
doc = (root/'docs/reference/exit_codes.md').read_text().split('\n')
S = 'src/'
mods = {'so_arm101_ik/step_runner.py': S+'so_arm101_ik/so_arm101_ik/step_runner.py',
        'so_arm101_ik/ik_move.py': S+'so_arm101_ik/so_arm101_ik/ik_move.py',
        'so_arm101_camera/auto_session.py': S+'so_arm101_camera/so_arm101_camera/auto_session.py',
        'so_arm101_camera/record.py': S+'so_arm101_camera/so_arm101_camera/record.py',
        'so_arm101_camera/extrinsics.py': S+'so_arm101_camera/so_arm101_camera/extrinsics.py',
        'so_arm101_calibration/zero_offset.py': S+'so_arm101_calibration/so_arm101_calibration/zero_offset.py'}
def defs(path):
    d = {}
    for l in (root/path).read_text().split('\n'):
        m = re.match(r'^(EXIT_[A-Z_]+)\s*=\s*(.+?)\s*(#.*)?$', l)
        if m: d[m.group(1)] = m.group(2)
    return d
def value(d, name):
    v = d[name]
    if v.isdigit(): return int(v)
    return value(d, v) if v in d else v   # alias in the same file
ok = bad = 0
cur = None
for l in doc:
    if not l.startswith('|'): continue
    c = [x.strip() for x in l.strip('|').split('|')]
    if len(c) < 4 or not c[1].startswith('`EXIT_'): continue
    f = c[0].strip('`')
    if f == '〃': f = cur
    cur = f
    path = mods.get(f, f)   # tools/... as is
    name = c[1].strip('`'); want = int(c[2])
    d = defs(path)
    try:
        got = value(d, name)
    except KeyError:
        got = None
    # alias to another module (zo.EXIT_REJECTED)
    if got is None or not isinstance(got, int):
        raw = d.get(name, '')
        if raw.startswith('zo.'): got = value(defs(mods['so_arm101_calibration/zero_offset.py']), raw[3:])
    if got == want: ok += 1
    else: bad += 1; print('MISMATCH', f, name, 'doc', want, 'code', got)
# table 3: tools exist and the listed values are defined somewhere; no line numbers in the doc
t3 = 0
for l in doc:
    m = re.match(r'^\| `([a-z_]+\.py)` \| ([0-9・、、]+)', l)
    if m:
        t3 += 1
        if not (root/'tools'/m.group(1)).exists(): bad += 1; print('NO TOOL', m.group(1))
alln = set()
for l in doc:
    m = re.match(r'^\| .* \| `EXIT_[A-Z_]+` \| (\d+) \|', l)
    if m: alln.add(int(m.group(1)))
for l in doc:
    m = re.match(r'^\| `([a-z_]+\.py)` \| ([0-9・]+)', l)
    if m:
        for v in m.group(2).split('・'):
            if v and int(v) not in alln|{0,1,2}: bad += 1; print('UNDEFINED VALUE', m.group(1), v)
ln = [l for l in doc if re.search(r'\.(py|cpp|md|log):\d|`:\d+', l)]
if ln: bad += len(ln); print('LINE NUMBERS', ln)
# camera_auto_run returns the exit code of a stopped move as it is (a SHORT of ik_move is 4):
# the doc must list 4 for it, and cmd_auto and cmd_coarse must both return stopped.exit_code
for l in doc:
    m = re.match(r'^\| `camera_auto_run\.py` \| ([0-9・]+)', l)
    if m:
        if '4' in m.group(1).split('・'): ok += 1
        else: bad += 1; print('camera_auto_run.py row does not list 4', m.group(1))
src = (root/'tools/camera_auto_run.py').read_text()
n = src.count('return stopped.exit_code')
if n == 2: ok += 1
else: bad += 1; print('return stopped.exit_code in camera_auto_run.py: expected 2, found', n)
print('constants checked', ok, 'tool rows', t3, 'problems', bad)
sys.exit(1 if bad else 0)
