#!/usr/bin/python3
"""
B1 preflight: check this PC before a session, read-only.

セッションの前に、この PC の準備を読み取りだけで確かめる。
標準ライブラリだけで動く（ROS を source していなくてよい）。ファイルは書かない。デバイスは開かない。
途中で止めずに全項目を流し、各項目を OK / WARN / NG で 1 行出す。最後に
`preflight: OK n / WARN n / NG n` を出す。終了コードは、NG が 1 つでもあれば 1、無ければ 0。

出力の保存は呼ぶ側で行う:
  python3 scripts/so_arm101_preflight.py 2>&1 | tee ~/preflight_$(date +%Y%m%d-%H%M%S).txt
"""
import glob
import os
from pathlib import Path
import shutil
import subprocess
import sys

OK = 'OK'
WARN = 'WARN'
NG = 'NG'
INFO = 'INFO'

REPO = Path(__file__).resolve().parents[1]
SKIP_KEYS = 'warehouse_ros_mongo'
UDEV_RULES = '/lib/udev/rules.d/60-librealsense2-udev-rules.rules'
RMW_NAME = 'rmw_cyclonedds_cpp'
USB3_SPEED = 5000
# bringup.launch.py の serial_port の default_value と同じ（test_preflight.py が突き合わせる）
LAUNCH_DEFAULT_PORT = '/dev/ttyACM0'


# ---------------------------------------------------------------- 判定（入力は引数。副作用なし）

def judge_os(os_release, python_path, conda_prefix):
    fields = {}
    for line in os_release.splitlines():
        if '=' in line:
            key, _, val = line.partition('=')
            fields[key.strip()] = val.strip().strip('"')
    ident = f"{fields.get('ID', '?')} {fields.get('VERSION_ID', '?')}"
    if fields.get('ID') != 'ubuntu' or fields.get('VERSION_ID') != '22.04':
        return NG, f'{ident}, python3={python_path} (Ubuntu 22.04 が要る)', \
            'Ubuntu 22.04 の PC を使う'
    detail = f'{ident}, python3={python_path}'
    low = (python_path or '').lower()
    if conda_prefix or 'conda' in low or 'miniforge' in low or 'mamba' in low:
        return WARN, f'{detail}, CONDA_PREFIX={conda_prefix or "(なし)"}', \
            'conda deactivate して新しい端末を開く'
    if python_path != '/usr/bin/python3':
        return WARN, f'{detail} (/usr/bin/python3 ではない)', \
            '新しい端末を開いて which python3 が /usr/bin/python3 になるようにする'
    return OK, detail, ''


def judge_ros(exists):
    if exists:
        return OK, '/opt/ros/humble/setup.bash がある', ''
    return NG, '/opt/ros/humble/setup.bash が無い', 'ROS 2 Humble を入れる（manual の「準備」）'


ROSDEP_FIX = ('rosdep update / rosdep install --from-paths src --ignore-src -r -y '
              f'--skip-keys {SKIP_KEYS}')


def judge_rosdep(returncode, output):
    tail = ' / '.join(line.strip() for line in output.strip().splitlines()[-3:])
    if returncode == 127:
        return WARN, 'rosdep が無い', 'ROS 2 Humble を入れる（manual の「準備」）'
    if 'have not been satisfied' in output:
        return NG, f'依存が不足 (rc={returncode}): {tail}', ROSDEP_FIX
    if ('not been initialized' in output or 'rosdep init' in output
            or 'rosdep update' in output):
        return WARN, f'rosdep が未初期化 (rc={returncode})', \
            'sudo rosdep init; rosdep update'
    if returncode == 0:
        if 'Cannot locate rosdep definition' in output:
            return WARN, 'rosdep のキーが引けない（rc=0 でも判定できない）', \
                'rosdep update。ROS 2 Humble の入れ直しも確かめる'
        return OK, '依存はそろっている (rc=0)', ''
    if returncode == 1:
        return WARN, f'rosdep が未初期化の疑い (rc=1): {tail}', \
            'sudo rosdep init; rosdep update'
    return NG, f'rosdep check の終了コード {returncode}: {tail}', ROSDEP_FIX


def judge_build(exists):
    if exists:
        return OK, 'install/setup.bash がある', ''
    return NG, 'install/setup.bash が無い', 'colcon build --symlink-install'


def scan_config_links(src_root, install_root):
    """
    Classify each src config file as seen under install.

    戻り値は [(相対名, 'link' | 'copy' | 'missing')]。link は src の同じファイルを指すもの。
    """
    src_root = Path(src_root)
    install_root = Path(install_root)
    entries = []
    for conf in sorted(src_root.glob('*/config')):
        pkg = conf.parent.name
        for path in sorted(p for p in conf.rglob('*') if p.is_file()):
            rel = path.relative_to(conf)
            inst = install_root / pkg / 'share' / pkg / 'config' / rel
            name = f'{pkg}/config/{rel}'
            if os.path.islink(inst):
                if os.path.realpath(inst) == os.path.realpath(path):
                    entries.append((name, 'link'))
                else:
                    entries.append((name, 'copy'))
            elif inst.exists():
                entries.append((name, 'copy'))
            else:
                entries.append((name, 'missing'))
    return entries


def judge_symlinks(entries):
    bad_copy = [n for n, s in entries if s == 'copy']
    bad_missing = [n for n, s in entries if s == 'missing']
    if not bad_copy and not bad_missing:
        return OK, f'config {len(entries)} ファイルすべて src へのリンク', ''
    parts = []
    if bad_copy:
        parts.append('コピー: ' + ', '.join(bad_copy))
    if bad_missing:
        parts.append('欠け: ' + ', '.join(bad_missing))
    fix = []
    if bad_missing:
        fix.append('欠けなら colcon build --symlink-install')
    if bad_copy:
        fix.append('コピーなら build/・install/ を消して build し直す')
    return NG, ' / '.join(parts), '。'.join(fix)


def judge_data_dir(exists):
    if exists:
        return OK, '~/ros2_so-arm101/data がある', ''
    return WARN, '~/ros2_so-arm101/data が無い', 'mkdir -p ~/ros2_so-arm101/data'


def judge_calibration_env(value, file_exists):
    if not value:
        return OK, 'SO_ARM101_CALIBRATION_FILE は未設定', ''
    if file_exists:
        return WARN, f'SO_ARM101_CALIBRATION_FILE={value} (ファイルはある)', \
            'unset SO_ARM101_CALIBRATION_FILE'
    return NG, f'SO_ARM101_CALIBRATION_FILE={value} (ファイルが無い)', \
        'unset SO_ARM101_CALIBRATION_FILE'


def judge_rmw(pkg_installed, env_value):
    if not pkg_installed:
        return NG, 'ros-humble-rmw-cyclonedds-cpp が入っていない', \
            'sudo apt install ros-humble-rmw-cyclonedds-cpp'
    if env_value != RMW_NAME:
        return WARN, f'RMW_IMPLEMENTATION={env_value or "(未設定)"}', \
            'source scripts/so_arm101_env.sh'
    return OK, f'ros-humble-rmw-cyclonedds-cpp あり, RMW_IMPLEMENTATION={env_value}', ''


def judge_realsense_pkg(installed, version):
    if installed:
        return OK, f'ros-humble-realsense2-camera {version}', ''
    return NG, 'ros-humble-realsense2-camera が入っていない', '準備の手順（manual の「準備」）'


def judge_realsense_usb(devices):
    """Judge RealSense from [(idVendor, product, speed_mbps)]: 8086 and RealSense in product."""
    found = [(v, p, s) for v, p, s in devices
             if v.lower() == '8086' and 'realsense' in p.lower()]
    if not found:
        return NG, 'RealSense が USB に見えない', '青い USB 3 のポートにつなぐ'
    speed = max(s for _, _, s in found)
    names = ', '.join(p for _, p, _ in found)
    if speed >= USB3_SPEED:
        return OK, f'{names} speed={speed}', ''
    return WARN, f'{names} speed={speed} (USB 2)', '青い USB 3 のポートにつなぐ'


def judge_udev(exists):
    if exists:
        return OK, 'librealsense の udev ルールがある', ''
    return NG, f'{UDEV_RULES} が無い', 'ルールを入れて再接続'


def _by_id_text(by_id):
    if not by_id:
        return ''
    items = ', '.join(f'{name}->{os.path.basename(target)}' for name, target in by_id)
    return ' [by-id: ' + items + ']'


def judge_serial(ports, in_dialout, by_id=()):
    """ports: /dev/ttyACM* and /dev/ttyUSB*. by_id: [(name, real path)] of /dev/serial/by-id/."""
    if not ports:
        return WARN, '/dev/ttyACM*・/dev/ttyUSB* が無い', \
            'サーボのボードを USB でつなぐ（つないだ後にもう一度）'
    names = ', '.join(ports)
    ident = _by_id_text(by_id)
    if not in_dialout:
        return NG, f'{names} はあるが dialout に入っていない{ident}', \
            'sudo usermod -aG dialout $USER してログインし直す'
    if LAUNCH_DEFAULT_PORT not in ports:
        return WARN, f'launch の既定 {LAUNCH_DEFAULT_PORT} が無い。見つかった: {names}{ident}', \
            '腕のボードのポートを確かめ（ls -l /dev/serial/by-id/）、launch に serial_port:=<そのポート> を付ける'
    if len(ports) >= 2:
        return WARN, f'{names} (dialout に入っている)。ポートが 2 つ以上ある{ident}', \
            f'どれが腕のボードかを by-id で確かめる。{LAUNCH_DEFAULT_PORT} が腕でなければ、' \
            'launch に serial_port:=<そのポート> を付ける'
    return OK, f'{names} (dialout に入っている){ident}', ''


def judge_dialout(in_id, in_getent):
    if in_id and in_getent:
        return OK, 'dialout に入っている（id・getent とも）', ''
    if in_getent:
        return WARN, 'getent には dialout にいるが、今の端末の id には出ない', \
            'ログインし直す'
    return NG, 'dialout に入っていない', 'sudo usermod -aG dialout $USER してログインし直す'


def judge_env_info(domain_id, localhost_only):
    return INFO, (f'ROS_DOMAIN_ID={domain_id or "(未設定)"}, '
                  f'ROS_LOCALHOST_ONLY={localhost_only or "(未設定)"}'), ''


def judge_librealsense_info(lines):
    if not lines:
        return INFO, 'librealsense は入っていない（ROS 版 2.59.2 が必要。Intel 版は任意）', ''
    return INFO, ' / '.join(lines) + ' (ROS 版 2.59.2 が必要。Intel 版は任意)', ''


# ---------------------------------------------------------------- 読み取り（副作用なし）

def run(cmd, env=None):
    try:
        done = subprocess.run(cmd, capture_output=True, text=True, env=env, timeout=120)
    except FileNotFoundError:
        return 127, f'{cmd[0]}: command not found'
    return done.returncode, (done.stdout or '') + (done.stderr or '')


def dpkg_version(package):
    """Return the installed version string, or None."""
    code, out = run(['dpkg-query', '-W', '-f', '${Status}|${Version}', package])
    if code != 0:
        return None
    status, _, version = out.partition('|')
    return version.strip() if 'install ok installed' in status else None


def usb_devices():
    devices = []
    for d in sorted(glob.glob('/sys/bus/usb/devices/*')):
        try:
            vendor = Path(d, 'idVendor').read_text().strip()
        except OSError:
            continue
        product = _read_text(Path(d, 'product'))
        speed = _read_text(Path(d, 'speed'))
        try:
            speed_val = int(float(speed))
        except ValueError:
            speed_val = 0
        devices.append((vendor, product, speed_val))
    return devices


def _read_text(path):
    try:
        return Path(path).read_text().strip()
    except OSError:
        return ''


def groups_of_user():
    code, out = run(['id', '-nG'])
    return out.split() if code == 0 else []


def getent_dialout_has_user():
    code, out = run(['getent', 'group', 'dialout'])
    if code != 0:
        return False
    members = out.strip().split(':')[-1].split(',')
    user = os.environ.get('USER') or os.environ.get('LOGNAME') or _whoami()
    return user in members


def _whoami():
    code, out = run(['id', '-un'])
    return out.strip() if code == 0 else ''


# ---------------------------------------------------------------- 各項目（読み取り + 判定）

def check_os():
    return judge_os(_read_text('/etc/os-release'), shutil.which('python3'),
                    os.environ.get('CONDA_PREFIX'))


def check_ros():
    return judge_ros(os.path.exists('/opt/ros/humble/setup.bash'))


def check_rosdep():
    env = dict(os.environ)
    # ROS を source していない端末でも、キーが引けるように（無いと rc=0 でも引けない）
    env.setdefault('ROS_DISTRO', 'humble')
    env.setdefault('ROS_VERSION', '2')
    env.setdefault('ROS_PYTHON_VERSION', '3')
    code, out = run(['rosdep', 'check', '--from-paths', str(REPO / 'src'), '--ignore-src',
                     '--skip-keys', SKIP_KEYS], env=env)
    return judge_rosdep(code, out)


def check_build():
    return judge_build((REPO / 'install' / 'setup.bash').exists())


def check_symlinks():
    return judge_symlinks(scan_config_links(REPO / 'src', REPO / 'install'))


def check_data_dir():
    return judge_data_dir((Path.home() / 'ros2_so-arm101' / 'data').is_dir())


def check_calibration_env():
    value = os.environ.get('SO_ARM101_CALIBRATION_FILE', '')
    return judge_calibration_env(value, bool(value) and os.path.isfile(value))


def check_rmw():
    return judge_rmw(dpkg_version('ros-humble-rmw-cyclonedds-cpp') is not None,
                     os.environ.get('RMW_IMPLEMENTATION', ''))


def check_realsense_pkg():
    version = dpkg_version('ros-humble-realsense2-camera')
    return judge_realsense_pkg(version is not None, version)


def check_realsense_usb():
    return judge_realsense_usb(usb_devices())


def check_udev():
    return judge_udev(os.path.exists(UDEV_RULES))


def gather_serial(globber=glob.glob, realpath=os.path.realpath):
    """
    Return (ports, by_id).

    ports: the ttyACM*/ttyUSB* ports. by_id: [(name, real path)] of by-id (read-only).
    """
    ports = sorted(globber('/dev/ttyACM*') + globber('/dev/ttyUSB*'))
    by_id = [(os.path.basename(path), realpath(path))
             for path in sorted(globber('/dev/serial/by-id/*'))]
    return ports, [(n, t) for n, t in by_id if t in ports]


def check_serial():
    ports, by_id = gather_serial()
    return judge_serial(ports, 'dialout' in groups_of_user(), by_id)


def check_dialout():
    return judge_dialout('dialout' in groups_of_user(), getent_dialout_has_user())


def check_env_info():
    return judge_env_info(os.environ.get('ROS_DOMAIN_ID', ''),
                          os.environ.get('ROS_LOCALHOST_ONLY', ''))


def check_librealsense_info():
    lines = []
    for package in ('librealsense2', 'ros-humble-librealsense2'):
        version = dpkg_version(package)
        if version:
            lines.append(f'{package} {version}')
    return judge_librealsense_info(lines)


CHECKS = [
    ('OS・python3', check_os),
    ('ROS Humble', check_ros),
    ('rosdep', check_rosdep),
    ('build 済み', check_build),
    ('symlink-install', check_symlinks),
    ('データの置き場所', check_data_dir),
    ('SO_ARM101_CALIBRATION_FILE', check_calibration_env),
    ('RMW', check_rmw),
    ('RealSense（ROS 版）', check_realsense_pkg),
    ('RealSense（接続）', check_realsense_usb),
    ('udev ルール', check_udev),
    ('サーボのシリアル', check_serial),
    ('dialout', check_dialout),
    ('ROS_DOMAIN_ID・ROS_LOCALHOST_ONLY', check_env_info),
    ('librealsense の版', check_librealsense_info),
]


# ---------------------------------------------------------------- 実行

def run_one(name, func):
    """Run one item; an exception makes that item NG with its type and message."""
    try:
        return func()
    except Exception as exc:  # noqa: B902 - 1 項目の失敗で全体を止めない
        return NG, f'項目の実行で例外 {type(exc).__name__}: {exc}', \
            'このまま出力を渡して報告する'


def format_result(name, status, message, fix):
    lines = [f'[{status:<4}] {name}: {message}']
    if status in (NG, WARN) and fix:
        lines.append(f'         -> {fix}')
    return lines


def main(checks=None, out=None):
    out = out or sys.stdout
    counts = {OK: 0, WARN: 0, NG: 0}
    for name, func in (CHECKS if checks is None else checks):
        status, message, fix = run_one(name, func)
        if status in counts:
            counts[status] += 1
        for line in format_result(name, status, message, fix):
            print(line, file=out)
    print(f'preflight: OK {counts[OK]} / WARN {counts[WARN]} / NG {counts[NG]}', file=out)
    return 1 if counts[NG] else 0


if __name__ == '__main__':
    sys.exit(main())
