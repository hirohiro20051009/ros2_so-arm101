#!/usr/bin/env python3
"""C4 の自動撮影（腕を動かす。実行するのはユーザーだけ）。3 つの段をこの順に 1 回ずつ実行する。

  python3 tools/camera_auto_run.py coarse --session DIR           # 粗い点（T から回り、T へ戻る）
  python3 tools/camera_auto_run.py rstill --session DIR           # R にいる。腕は動かさない。静止のばらつき
  python3 tools/camera_auto_run.py plan --session DIR             # ID 1 を置く点だけを出す（腕は動かさない）
  python3 tools/camera_auto_run.py id1 --session DIR              # R にいる。ID 1 の 1 か所目、続けて 2 か所目
  python3 tools/camera_auto_run.py rechoose --session DIR         # R の候補を選び直す（腕は動かさない）
  python3 tools/camera_auto_run.py rlast --session DIR            # 最後の確認が失敗した後、R3 を ID 0 だけで見る
  python3 tools/camera_auto_run.py auto --session DIR             # 自動撮影（R から R へ）

id1 は state.json の段から続きを選ぶ（coarse まで済み: 1 か所目から。spot1 まで済み: 2 か所目から）。
1 か所目を保存したら、そのまま 2 か所目へ進む（書き込みは各か所の最後だけ。1 か所目の後で止めたら、
同じコマンドで 2 か所目から再開できる）。id1 --r-check-only は、R で ID 0 が見えるかだけを確かめる
（ID 1 を置く前に使う。段が coarse のときだけ）。
腕は so_arm101_ik.ik_move.MoveLoop だけが動かす（goal_checks・check_plan・recheck_before_send・
床の検査はそのまま）。承認は「一覧の全体」に 1 回で、MoveLoop の確認は、一覧の順番どおりの移動
にだけ自動で yes になる（auto_session.ConfirmGate）。どの検査が拒否しても、その場で止まる
（検出できなかった姿勢だけは飛ばす）。Ctrl-C は、次の移動を送らないだけで、実行中のゴールは
止まらない（MoveLoop の仕様）。
書くのは --session の中だけ: state.json、events.log、id0.csv、id1.csv（と meta）、moves.csv、
SHA256SUMS.txt。yaml・zero_offset_deg・外部パラメータは書かない（反映は別の承認）。
終了コード: 0 成功、2 拒否・停止・警告（置き直し）・無効なセッション、3 検出できない・点が足りない、
5 入力なし、130 Ctrl-C。
"""

import argparse
import csv
import datetime
import os
import select
import shutil
import sys
import time

from ament_index_python.packages import get_package_share_directory
from apriltag_msgs.msg import AprilTagDetectionArray
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rclpy.time import Time
from sensor_msgs.msg import CameraInfo, JointState
from so_arm101_camera import auto_session as au
from so_arm101_camera import camera_config as cc
from so_arm101_camera import camera_exposure as cx
from so_arm101_camera import extrinsics as ex
from so_arm101_camera import id1_placement as ip
from so_arm101_camera import joint_offsets as jo
from so_arm101_camera import pose_selection as ps
from so_arm101_camera import record as rec
from so_arm101_camera import tag_mount as tm
from so_arm101_camera import tag_node as tn
from so_arm101_camera import tags as tg
from so_arm101_ik import ik_move
from so_arm101_ik import step_runner as sr
from tf2_msgs.msg import TFMessage
from tf2_ros import Buffer, TransformException, TransformListener

import ik_move_run  # the same directory (the first entry of sys.path when run as a script)

JOINT_STATES = '/joint_states'
DETECTIONS = '/detections'
TF_TOPIC = '/tf'
CAMERA_INFO = '/camera/camera/color/camera_info'
CAMERA_LINK = 'camera_link'
OPTICAL_FRAME = 'camera_color_optical_frame'
EXTRA_TIMEOUT = 5.0
EXPOSURE_TIMEOUT = 3.0  # s, for the parameters of the camera node (not readable: one line, go on)
TAG_NODE_TIMEOUT = 3.0  # s, for the parameters of the apriltag node (not readable: stop)
FLUSH_SECONDS = 0.3
JOINTS_WAIT_SECONDS = 1.0  # read_joints waits at most this long for a fresh /joint_states
TF_DEPTH = 100

EXIT_OK = 0
EXIT_STOP = 2
EXIT_NOT_SEEN = 3
EXIT_NO_INPUT = 5
EXIT_INTERRUPTED = 130


def _stamp_ns(stamp):
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


class CamNode(Node):
    """The io of RecordLoop: /joint_states, one tag (select_tag) from /detections and /tf."""

    def __init__(self):
        super().__init__('camera_auto_run_camera')
        self._tag_id = None
        self._tag_frame = None
        self._q = None
        self._q_at = None
        self._detections = {}
        self._transforms = {}
        self._camera_info = None
        self.create_subscription(JointState, JOINT_STATES, self._on_joint_state, 10)
        self.create_subscription(AprilTagDetectionArray, DETECTIONS, self._on_detections,
                                 qos_profile_sensor_data)
        self.create_subscription(TFMessage, TF_TOPIC, self._on_tf, TF_DEPTH)
        self.create_subscription(CameraInfo, CAMERA_INFO, self._on_camera_info,
                                 qos_profile_sensor_data)

    def select_tag(self, tag_id, frame):
        self._tag_id, self._tag_frame = tag_id, frame
        self._detections, self._transforms = {}, {}

    def _on_joint_state(self, msg):
        self._q = sr.positions_by_name(msg.name, msg.position)
        self._q_at = time.monotonic() if self._q is not None else None

    def _on_detections(self, msg):
        stamp = _stamp_ns(msg.header.stamp)
        for detection in msg.detections:
            if detection.id == self._tag_id:
                self._detections[stamp] = float(detection.decision_margin)

    def _on_tf(self, msg):
        for item in msg.transforms:
            if item.child_frame_id != self._tag_frame or item.header.frame_id != OPTICAL_FRAME:
                continue
            t, q = item.transform.translation, item.transform.rotation
            self._transforms[_stamp_ns(item.header.stamp)] = (
                (t.x, t.y, t.z), (q.x, q.y, q.z, q.w))

    def _on_camera_info(self, msg):
        self._camera_info = msg

    def _spin_for(self, seconds):
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=min(0.05, max(0.0, end - time.monotonic())))

    # --- io of RecordLoop
    def now(self):
        return time.monotonic()

    def wait(self, seconds):
        self._spin_for(seconds)

    def read_joints(self):
        for _ in range(5):
            rclpy.spin_once(self, timeout_sec=0.0)
        # right after the node is made DDS may not be connected yet: wait up to 1 s for a fresh one
        end = time.monotonic() + JOINTS_WAIT_SECONDS
        while (rclpy.ok() and time.monotonic() < end
               and not sr.is_fresh(self._q_at, time.monotonic())):
            rclpy.spin_once(self, timeout_sec=0.05)
        return self._q, self._q_at

    def flush(self):
        self._spin_for(FLUSH_SECONDS)
        self._detections, self._transforms = {}, {}

    def poll(self, seconds):
        self._detections, self._transforms = {}, {}
        self._spin_for(seconds)
        return dict(self._detections), dict(self._transforms)

    def say(self, text):
        print(text, flush=True)

    def confirm(self, text):
        return False  # never asked: this tool writes after its own checks

    def wall_time(self):
        return time.time()

    def date_text(self):
        return datetime.datetime.now(datetime.timezone.utc).strftime('%Y-%m-%dT%H:%M:%SZ')

    def fetch_exposure(self, timeout):
        """Return ({parameter: value}, '') of the camera node, or (None, why)."""
        return cx.read_exposure(self, timeout)

    def fetch_tag_node(self, tags, timeout):
        """Return (reason, found, line) of the apriltag node against tags.yaml (tag_node.check)."""
        return tn.check(self, tags, timeout)

    def fetch_camera_extra(self, timeout):
        """Wait for camera_info and camera_link to the optical frame; None if not found."""
        buffer = Buffer()
        listener = TransformListener(buffer, self)
        end = time.monotonic() + timeout
        extra = None
        while extra is None and rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=0.1)
            if self._camera_info is None:
                continue
            try:
                found = buffer.lookup_transform(CAMERA_LINK, OPTICAL_FRAME, Time())
            except TransformException:
                continue
            info = self._camera_info
            t, q = found.transform.translation, found.transform.rotation
            extra = rec.camera_extra(info.k, info.d, info.width, info.height,
                                     (t.x, t.y, t.z), (q.x, q.y, q.z, q.w))
        del listener
        return extra


def fetch_extra(ctx):
    """
    Return (extra, line): the camera extra for the meta file with the exposure, and one line.

    extra is None if camera_info or the transform is not there (as fetch_camera_extra). The
    exposure, the gain and the auto exposure of the camera node go into extra['camera_exposure'];
    if they cannot be read the line says so and the session goes on (S5 follow-up 6).
    """
    extra = ctx.cam.fetch_camera_extra(EXTRA_TIMEOUT)
    if extra is None:
        return None, ''
    found, why = ctx.cam.fetch_exposure(EXPOSURE_TIMEOUT)
    if found:
        return dict(extra, camera_exposure=found), cx.exposure_line(found)
    return extra, f'camera exposure: not readable ({why}); the session goes on'


def check_fov(ctx):
    """
    Return (code, line) of the field-of-view check against the camera_info.

    code is EXIT_STOP if a limit is over the half angle of the camera_info, else None; line is for
    events.log ('' unless it is a warning).

    The limits are the half angles of the tag centre in pose_selection (FOV_H_DEG, FOV_V_DEG).
    The half angles come from K and the size (principal point used; the distortion is not).
    """
    info = ctx.extra['camera_info']
    status, edges, margin_h, margin_v = ps.fov_check(info['k'], info['width'], info['height'])
    if edges is None:
        print('refused: the camera_info has no usable K or image size, so the field of view '
              'cannot be checked. Nothing was moved or written.')
        return EXIT_STOP, ''
    seen = (f'half angles from K (deg): left {edges["left"]:.2f} right {edges["right"]:.2f} '
            f'up {edges["up"]:.2f} down {edges["down"]:.2f}; limits (pose_selection) '
            f'horizontal {ps.FOV_H_DEG} vertical {ps.FOV_V_DEG}')
    if status == 'stop':
        print(f'refused: a field-of-view limit is over the half angle of this camera. {seen}. '
              'The candidate poses would not be in view. Nothing was moved or written.')
        return EXIT_STOP, ''
    if status == 'warn':
        return None, (f'WARNING fov: a half angle is more than {ps.FOV_WARN_MARGIN_DEG} deg over '
                      f'the limit (horizontal {margin_h:.2f}, vertical {margin_v:.2f} deg); '
                      f'a different camera model? {seen}')
    return None, ''


def check_tag_node(ctx):
    """
    Return (code, line): code is EXIT_STOP if the apriltag node does not have the ids, frames and
    sides of tags.yaml (or cannot be read), else None and the line for events.log.

    A node that was started without the sides uses 1.0 m: every distance would be wrong, so this
    is a stop (nothing was moved or written), not a warning. What the node has goes into
    extra['apriltag_node'] of the meta files.
    """
    reason, found, line = ctx.cam.fetch_tag_node(ctx.tags, TAG_NODE_TIMEOUT)
    if reason:
        print(f'refused: {reason}')
        return EXIT_STOP, ''
    ctx.extra = dict(ctx.extra, apriltag_node=found)
    return None, line


# ------------------------------------------------------------------------------ the context

class Context:
    """Files, chain, identities and the two nodes of one run."""

    def __init__(self, args, cam):
        self.args = args
        self.cam = cam
        self.paths = au.session_paths(args.session)
        self.tags = tg.load_tags(args.tags_yaml)
        self.mount = tm.load_tag_mount(args.tag_mount, self.tags)
        self.id1 = self.tags.role('ground').tag_id
        self.frames = {self.mount.tag_id: self.tags.frame_of(self.mount.tag_id),
                       self.id1: self.tags.frame_of(self.id1)}
        self.chain = rec.load_chain(args.urdf)
        self.identity = {
            tag: rec.identity_from_files(args.tag_mount, args.urdf, args.apriltag_yaml,
                                         args.realsense_yaml, tag, args.calibration_yaml,
                                         args.tags_yaml)
            for tag in (self.mount.tag_id, self.id1)}
        self.extra = None

    def stamp(self):
        return self.cam.date_text()

    def event(self, text):
        au.log_event(self.paths, text, self.stamp())
        print(text, flush=True)

    def joints(self):
        q, at = self.cam.read_joints()
        if q is None or not sr.is_fresh(at, time.monotonic()):
            return None
        return np.asarray(q, dtype=float)

    def measure(self, tag_id, frames):
        """Measure a tag (the arm must be still); return a record.Measurement or None."""
        self.cam.select_tag(tag_id, self.frames[tag_id])
        loop = rec.RecordLoop(self.cam, self.chain, self.mount, None, self.identity[tag_id],
                              frames=frames)
        return loop.measure()

    def seen(self, found, tag_id=None):
        if found is None or found.window is None or not rec.is_seen(found.match):
            return False
        if tag_id == self.id1:
            incidence = rec.incidence_deg(found.window.position, found.window.normal)
            return incidence <= ip.INCIDENCE_MAX_DEG
        return True

    def row_of(self, tag_id, label, found):
        """Return the row (column to text) that write() writes. ID 1 has no fk_tag columns."""
        q, tcp = found.q_mean, tm.fk_tcp(self.chain, found.q_mean)
        tag = tm.fk_tag(self.chain, q, self.mount.offset)
        row = rec.build_row(label, self.cam.wall_time(), q, found.q_span, tcp, tag, found.match,
                            found.window, found.still)
        if tag_id == self.id1:
            for axis in 'xyz':
                row['fk_tag_' + axis] = ''
        return row

    def write(self, csv_key, tag_id, label, found, frames):
        """Write one point (C2 form)."""
        row = self.row_of(tag_id, label, found)
        extra = dict(self.extra, frames_wanted=frames)
        meta = rec.build_meta(self.identity[tag_id], self.mount,
                              tm.offset_in_base_at_zero(self.chain, self.mount.offset),
                              self.stamp(), extra, tag=self.tags.by_id(tag_id))
        rec.write_point(self.paths[csv_key], label, self.identity[tag_id], meta, row)

    def camera_of(self, found):
        return [float(v) for v in found.window.position]


def move_legs(ctx, mnode, legs, handler, skip, skip_refused=False, refused=None):
    """
    Run the approved legs in order. Return None, or the RunResult of the move that stopped.

    skip(leg) is asked for the optional legs only. handler(leg) is called after each leg that
    was reached. Everything that moves the arm is MoveLoop; it never cancels anything.

    skip_refused (auto only): a pick or extra leg that ik_move refused before anything was sent
    (au.may_skip_refused) is not moved to; {label, reason, codes, detail} is appended to `refused`
    and the next leg goes on. Any other refusal stops, as without the flag. ctx.stop_index is
    the place in `legs` of the leg that stopped the run (None if nothing stopped it).
    """
    ctx.stop_index = None
    gate = au.ConfirmGate(mnode, legs)
    sender = ik_move_run.MoveItSender(mnode)
    for index, leg in enumerate(legs):
        if leg.optional and skip(leg):
            ctx.event(f'skip {leg.label} (not needed)')
            continue
        # decision N: the gate gets the place of this leg in the list, it does not look for angles
        if gate.begin(index, leg.q_deg) is None:
            ctx.event(f'REFUSED {leg.label}: not the next move of the approved list')
            ctx.stop_index = index
            return sr.RunResult(sr.EXIT_STOPPED, 'NOT_IN_LIST', None, 0)
        ctx.event(f'move to {leg.label} ({leg.kind})')
        result = ik_move.MoveLoop(gate, sender, joints_deg=list(leg.q_deg)).run()
        if result.exit_code != sr.EXIT_OK:
            # decision M: SHORT with every joint near the goal is an arrival (the angles are
            # those of the arrival that ik_move measured after the arm stopped)
            largest = au.accepted_short(result)
            if largest is None:
                if skip_refused and au.may_skip_refused(leg.kind, result) and gate.skip(index):
                    codes = list(result.reasons)
                    if refused is not None:
                        refused.append({'label': leg.label, 'reason': result.reason,
                                        'codes': codes, 'detail': result.detail})
                    ctx.event(f'{leg.label}: REFUSED (skipped): {result.reason} '
                              f'{",".join(codes)}; detail {result.detail}; nothing was sent')
                    continue
                ctx.event(f'STOP at {leg.label}: {result.reason} {result.detail}')
                ctx.stop_index = index
                return result
            ctx.event(f'{leg.label}: SHORT {result.outcome.error_mm:.1f} mm accepted (every '
                      f'joint within {au.AT_POSE_TOL_RAD} rad of the goal, largest '
                      f'{largest:.4f} rad)')
        handler(leg)
    return None


def approve(ctx, mnode, legs, extra_lines=()):
    """Show the whole list and ask once. Return True if the answer is yes."""
    for line in au.list_lines(ctx.chain, legs):
        print(line)
    for line in extra_lines:
        print(line)
    answer = mnode.confirm('Approve this whole list? Every move of it is then done with the '
                           'checks of ik_move, in this order. [y/N]')
    ctx.event(f'approval: {answer}')
    return answer == 'yes'


def open_moves_csv(paths):
    new = not paths['moves'].exists()
    f = open(paths['moves'], 'a', newline='', encoding='utf-8')
    writer = csv.DictWriter(f, fieldnames=list(ik_move.MOVE_CSV_FIELDS))
    if new:
        writer.writeheader()
    return f, writer


def rough_of(state):
    return (np.asarray(state['rough']['rotation'], dtype=float),
            np.asarray(state['rough']['translation'], dtype=float))


def r_of(state):
    return state['r_candidates'][state['r_index']]


def r_lines(state):
    cand = r_of(state)
    n = state['r_index'] + 1
    return [f'R candidate {n}/{len(state["r_candidates"])}: {cand["q_deg"]} deg, '
            f'margin {cand["margin_deg"]:.1f} deg, incidence {cand["incidence_deg"]:.1f} deg',
            'dry-run (look at it first):  ' + au.r_command(cand['q_deg'], True),
            'run (a separate command):    ' + au.r_command(cand['q_deg'], False),
            'then: python3 tools/camera_auto_run.py id1 --r-check-only --session '
            + str(state['dir'])]


def require_at(ctx, q_deg, name):
    q = ctx.joints()
    if q is None:
        ctx.event('no fresh joint angles')
        return EXIT_NO_INPUT
    if not au.at_pose(q, q_deg):
        diff = float(np.max(np.abs(q - np.radians(q_deg))))
        ctx.event(f'REFUSED: the arm is not at {name} (largest joint difference {diff:.4f} rad, '
                  f'over {au.AT_POSE_TOL_RAD}). Nothing was done.')
        return EXIT_STOP
    return None


# ------------------------------------------------------------------------------ coarse

def cmd_coarse(ctx, mnode):
    paths = ctx.paths
    if paths['state'].exists():
        print('refused: state.json exists in this session (use a new --session directory)')
        return EXIT_STOP
    code = require_at(ctx, au.T_Q_DEG, 'T')
    if code is not None:
        return code
    q = ps.coarse_poses()
    targets = [(np.degrees(row), f'C{n + 1}', 'coarse' if n < au.COARSE_NORMAL_N else 'spare',
                n >= au.COARSE_NORMAL_N) for n, row in enumerate(q)]
    left_out = []
    try:
        # decision Q: a coarse point that no via can make passable counts as "not seen"
        legs = au.make_route(ctx.chain, au.T_Q_DEG, targets, dropped=left_out,
                             drop_required=True)
    except au.RouteError as exc:
        print(f'refused: {exc}')
        return EXIT_STOP
    low = au.floor_violations(ctx.chain, legs)
    if low:
        print('refused: below the floor limit of the candidates (TCP z >= '
              f'{au.FLOOR_TCP_Z_M} m): ' + ', '.join(f'{n} {z * 1000:.1f} mm' for n, z in low))
        return EXIT_STOP
    ctx.extra, exposure_line = fetch_extra(ctx)
    if ctx.extra is None:
        print('no camera_info or no camera_link TF: nothing was done')
        return EXIT_NO_INPUT
    code, fov_line = check_fov(ctx)
    if code is not None:
        return code
    code, tags_line = check_tag_node(ctx)
    if code is not None:
        return code
    paths['dir'].mkdir(parents=True, exist_ok=True)
    ctx.event(exposure_line)
    ctx.event(tags_line)
    if fov_line:
        ctx.event(fov_line)
    for label, why in left_out:
        ctx.event(f'{label}: not used, counted as not seen ({why})')
    if not approve(ctx, mnode, legs, ['The spare points (marked) are used only if fewer than '
                                      f'{au.COARSE_NEED} of the first four are seen.']):
        return EXIT_STOP
    state = au.new_state(ctx.stamp())
    state.update(dir=str(paths['dir']), coarse=[])
    seen, noise = [], []

    def handler(leg):
        if leg.kind not in ('coarse', 'spare'):
            return
        found = ctx.measure(ctx.mount.tag_id, au.FRAMES_POINT)
        if not ctx.seen(found):
            ctx.event(f'{leg.label}: the tag is not seen (skipped)')
            return
        ctx.write('id0', ctx.mount.tag_id, leg.label, found, au.FRAMES_POINT)
        seen.append((found.q_mean, ctx.camera_of(found)))
        noise.append(float(found.window.std[2]))
        state['coarse'].append({'label': leg.label, 'q': [float(v) for v in found.q_mean]})
        ctx.event(f'{leg.label}: recorded ({len(seen)} seen)')

    def skip(leg):
        return len(seen) >= au.COARSE_NEED

    stopped = move_legs(ctx, mnode, legs, handler, skip)
    if stopped is not None:
        state.update(stage='aborted', reason=f'{stopped.reason} {stopped.detail}')
        au.save_state(paths, state)
        print('stopped: nothing more is done. Use a new --session to start again.')
        return stopped.exit_code
    warning = au.noise_warning('coarse', noise)
    if warning:
        ctx.event(warning)
    if len(seen) < au.COARSE_NEED:
        state.update(stage='aborted', reason='fewer than 3 coarse points were seen')
        au.save_state(paths, state)
        ctx.event(f'only {len(seen)} coarse points were seen (3 are needed): stop')
        return EXIT_NOT_SEEN
    try:
        rotation, translation = au.rough_from_points(ctx.chain, ctx.mount.offset, seen)
    except ValueError as exc:
        state.update(stage='aborted', reason=str(exc))
        au.save_state(paths, state)
        ctx.event(f'rough extrinsics failed: {exc}')
        return EXIT_NOT_SEEN
    warnings = ps.camera_warnings(translation)
    for name, detail in warnings:
        ctx.event(f'WARNING {name}: {detail}')
    options = au.r_options(ctx.chain, ctx.mount.offset, translation, rotation)[:au.R_TRY_MAX]
    if not options:
        state.update(stage='aborted', reason='no candidate for R')
        au.save_state(paths, state)
        ctx.event(au.NO_R_MESSAGE)
        return EXIT_NOT_SEEN
    state.update(stage='coarse', rough={'rotation': rotation, 'translation': translation},
                 camera_warnings=warnings, r_candidates=options, r_index=0, spots=[], r_obs=[],
                 picks=[])
    au.save_state(paths, state)
    print(f'rough camera position (base_link): {[round(float(v), 3) for v in translation]}')
    if warnings:
        print(au.CAMERA_WARNING_LINE)
    for line in r_lines(state):
        print(line)
    return EXIT_OK


# ------------------------------------------------------------------------------ id1

def place_plan(ctx, state, n=2):
    """Return (plan, camera): the places of ID 1 from the rough camera pose, R and camera_info."""
    rotation, translation = rough_of(state)
    cand = r_of(state)
    camera = ip.camera_from(rotation, translation, ctx.extra['camera_info'])
    polyline = ps.arm_polyline(ctx.chain, np.radians(cand['q_deg']), cand['tag'])

    def shadow(points):
        return ps.in_shadow(points, translation, polyline)

    return ip.plan_spots(camera, cand['tip'], cand['tag'], shadow, n), camera


def open_tty():
    """Return the terminal for the live line (never the log), or None if there is none."""
    try:
        return open('/dev/tty', 'w', encoding='utf-8')
    except OSError:
        return None


class EnterReader:
    """Enter from stdin without waiting: True (a line came), False, or None (the input ended)."""

    def __init__(self):
        self.buffer = ''

    def __call__(self):
        if not select.select([sys.stdin], [], [], 0)[0]:
            return False
        chunk = os.read(sys.stdin.fileno(), 4096).decode(errors='replace')
        if chunk == '':
            return None
        self.buffer += chunk
        if '\n' in self.buffer:
            self.buffer = ''
            return True
        return False


def cmd_plan(ctx, mnode):
    """Show the places of ID 1 without moving the arm (before the sheet is put down)."""
    try:
        state = au.load_state(ctx.paths)
    except au.SessionFileError as exc:
        print(f'refused: {exc}')
        return EXIT_STOP
    if 'rough' not in state or not state.get('r_candidates') or 'r_index' not in state:
        print('refused: choose R first (run coarse: this session has no rough camera pose or no '
              'candidate of R)')
        return EXIT_STOP
    ctx.extra = ctx.cam.fetch_camera_extra(EXTRA_TIMEOUT)
    if ctx.extra is None:
        print('no camera_info or no camera_link TF: nothing was done')
        return EXIT_NO_INPUT
    placed, _ = place_plan(ctx, state, ctx.args.spots)
    if not placed.points:
        ctx.event(placed.reason or 'no place for ID 1')
        return EXIT_STOP
    for k, (x, y) in enumerate(placed.points, 1):
        ctx.event(f'place ID 1 at x {x:.3f} y {y:.3f} ({k}/{len(placed.points)}), anywhere within '
                  f'{ip.CIRCLE_RADIUS_M * 100:.0f} cm (the nominal R {state["r_index"] + 1} of '
                  f'{len(state["r_candidates"])}; the arm is not moved)')
    return EXIT_OK


def id1_spot(paths, r_check_only):
    """Return the spot to do: 2 if the stage is spot1, else 1 (load_state refuses the others)."""
    if r_check_only:
        return 1
    return 2 if au.load_state(paths).get('stage') == 'spot1' else 1


def cmd_id1(ctx, mnode):
    paths = ctx.paths
    try:
        spot = id1_spot(paths, ctx.args.r_check_only)
        state = au.load_state(paths, 'coarse' if spot == 1 else 'spot1')
    except au.SessionFileError as exc:
        print(f'refused: {exc}')
        return EXIT_STOP
    ctx.id1_spot = spot
    rotation, translation = rough_of(state)
    cand = r_of(state)
    code = require_at(ctx, cand['q_deg'], 'R')
    if code is not None:
        return code
    if spot == 1:
        found = ctx.measure(ctx.mount.tag_id, au.FRAMES_R_CHECK)
        if not ctx.seen(found):
            ctx.event(f'R candidate {state["r_index"] + 1} does not show the ID 0')
            state['r_index'] += 1
            if state['r_index'] >= len(state['r_candidates']):
                state['r_index'] = len(state['r_candidates']) - 1
                au.save_state(paths, state)
                ctx.event('no candidate of R shows the ID 0: stop, report and wait')
                return EXIT_NOT_SEEN
            au.save_state(paths, state)
            for line in r_lines(state):
                print(line)
            return EXIT_NOT_SEEN
        ctx.event('R: the ID 0 is seen')
        if ctx.args.r_check_only:
            print('R is fine. Put ID 1 and run the same command without --r-check-only.')
            return EXIT_OK
    ctx.extra, exposure_line = fetch_extra(ctx)
    if ctx.extra is None:
        print('no camera_info or no camera_link TF: nothing was done')
        return EXIT_NO_INPUT
    code, fov_line = check_fov(ctx)
    if code is not None:
        return code
    code, tags_line = check_tag_node(ctx)
    if code is not None:
        return code
    ctx.event(tags_line)
    if fov_line:
        ctx.event(fov_line)
    placed, _ = place_plan(ctx, state)
    if not placed.points:
        ctx.event(placed.reason or 'no place for ID 1')
        print('Nothing was moved or written. The arm stays at R.')
        return EXIT_STOP
    target = placed.points[spot - 1]
    ctx.event(f'place ID 1 at x {target[0]:.3f} y {target[1]:.3f} ({spot}/{len(placed.points)}), '
              f'anywhere within {ip.CIRCLE_RADIUS_M * 100:.0f} cm; the line below follows the '
              'sheet, press Enter when it says OK')
    tty = open_tty()
    live = ip.LiveLine(tty)

    def sample():
        ctx.cam.select_tag(ctx.id1, ctx.frames[ctx.id1])
        window = rec.average_matches(rec.match_frames(*ctx.cam.poll(1.0 / ip.POLL_HZ)))
        if window is None or rec.incidence_deg(window.position,
                                               window.normal) > ip.INCIDENCE_MAX_DEG:
            return None
        p = rotation @ np.asarray(window.position, dtype=float) + translation
        return float(p[0]), float(p[1])

    try:
        status, now = ip.guide(target, sample, EnterReader(), live, ctx.event)
    finally:
        live.end()
        if tty is not None:
            tty.close()
    if status == 'eof':
        ctx.event('the input ended before Enter: nothing was written')
        return EXIT_STOP
    if status == 'not_seen':
        ctx.event('ID 1 is not seen at Enter: nothing was written')
        return EXIT_NOT_SEEN
    ctx.event(f'Enter at x {now[0]:.3f} y {now[1]:.3f} (to reach the place: '
              f'{ip.direction_text(target, now)})')
    id1 = ctx.measure(ctx.id1, au.FRAMES_ID1)
    if not ctx.seen(id1, ctx.id1):
        ctx.event('ID 1 is not seen (or the incidence is over 50 deg): nothing was written')
        return EXIT_NOT_SEEN
    camera = ctx.camera_of(id1)
    p = rotation @ np.asarray(camera) + translation
    spots = [(s['x'], s['y']) for s in state['spots']] + [(float(p[0]), float(p[1]))]
    k = len(spots) - 1
    q_r = np.radians(cand['q_deg'])
    polyline = ps.arm_polyline(ctx.chain, q_r, cand['tag'])

    def shadow(xy):
        return bool(ps.in_shadow([[xy[0], xy[1], jo.Z_FACE_M]], translation, polyline)[0])

    advices, summary = au.placement_advice(k, spots, cand['tip'], cand['tag'], shadow)
    ctx.event(f'ID 1 spot {spot}: x {p[0]:.3f} y {p[1]:.3f} z {p[2]:.4f} (base_link, rough)')
    away = ip.distance_m(target, p) * 100
    ctx.event(f'ID 1 recorded value (the mean of the frames after Enter): {away:.1f} cm from the '
              f'place (to reach the place: {ip.direction_text(target, p)}); the live line at Enter said '
              f'x {now[0]:.3f} y {now[1]:.3f}, {ip.distance_m(now, p) * 100:.1f} cm from the '
              'recorded value. Recorded in any case')
    if advices:
        for a in advices:
            ctx.event(a.text)
        if summary:
            ctx.event(summary)
        ctx.event('Nothing was written. Put the sheet again and run the same command.')
        return EXIT_STOP
    r_found = ctx.measure(ctx.mount.tag_id, au.FRAMES_R)
    if not ctx.seen(r_found):
        ctx.event('R: the ID 0 is not seen: nothing was written')
        return EXIT_NOT_SEEN
    label = f'R{spot}'
    r_cam, r_q = ctx.camera_of(r_found), [float(v) for v in r_found.q_mean]
    reasons = []
    if spot == 2:
        first = state['r_obs'][0]
        d = jo.r_drift(ctx.chain, ctx.mount.offset, first['camera'], first['q'], r_cam, r_q,
                       rotation)
        ctx.event(au.drift_lines(label, first['label'], d))
        reasons = jo.session_verdict([d], True)
    ctx.write('id1', ctx.id1, f'S{spot}', id1, au.FRAMES_ID1)
    ctx.write('id0', ctx.mount.tag_id, label, r_found, au.FRAMES_R)
    state['spots'].append({'label': f'S{spot}', 'x': float(p[0]), 'y': float(p[1]),
                           'z': float(p[2]), 'camera': camera})
    state['r_obs'].append({'label': label, 'q': r_q, 'camera': r_cam})
    state['stage'] = f'spot{spot}'
    if reasons:
        state['invalid'] = reasons
        ctx.event('session INVALID: ' + ', '.join(reasons))
    au.save_state(paths, state)
    if reasons:
        return EXIT_STOP
    print(f'recorded S{spot} and {label}. '
          + ('Move the sheet to the second place (do not touch the arm).'
             if spot == 1 else 'Next: auto (hold the arm, a hand near the 12 V).'))
    return EXIT_OK


def cmd_id1_both(ctx, mnode):
    """id1: the spot from the stage; after spot 1 is saved, go on to spot 2 in the same run."""
    code = cmd_id1(ctx, mnode)
    if code != EXIT_OK or ctx.id1_spot != 1 or ctx.args.r_check_only:
        return code
    return cmd_id1(ctx, mnode)


# ------------------------------------------------------------------------------ auto

def keep_sums(paths, name):
    """Keep the SHA256SUMS.txt of before the first change of the last look (once)."""
    before = paths['dir'] / name
    if paths['sums'].exists() and not before.exists():
        shutil.copyfile(paths['sums'], before)


def drifts_of(ctx, state, rotation, r3_cam, r3_q):
    """Return [(label, first label, DriftResult)] of R2 and R3 against R1 (the raw values)."""
    first = state['r_obs'][0]
    return [('R2', 'R1', jo.r_drift(ctx.chain, ctx.mount.offset, first['camera'], first['q'],
                                    state['r_obs'][1]['camera'], state['r_obs'][1]['q'],
                                    rotation)),
            ('R3', 'R1', jo.r_drift(ctx.chain, ctx.mount.offset, first['camera'], first['q'],
                                    r3_cam, r3_q, rotation))]


def over_limit(result):
    """Return True if the R comparison was made and is over the limit (2 mm)."""
    return result.comparable and not result.ok


def auto_last_look(ctx, state, rotation, translation, picked):
    """The end of auto: the second look at ID 1 spot 2 and the third R (ID 0), then the verdict."""
    paths = ctx.paths
    cand = r_of(state)
    # back at R
    if not au.at_pose(ctx.joints(), cand['q_deg']):
        # display only: "not checked" is decided by jo.r_drift (measured R1 against measured R3)
        ctx.event(f'the arm is not at R (over {au.AT_POSE_TOL_RAD} rad from the nominal R): '
                  'the R comparison will probably say "not checked"')
    s2b = ctx.measure(ctx.id1, au.FRAMES_ID1)
    r3 = ctx.measure(ctx.mount.tag_id, au.FRAMES_R)
    id1_seen, r3_seen = ctx.seen(s2b, ctx.id1), ctx.seen(r3)
    unusable, drifts, r3_cam, r3_q = None, None, None, None
    if r3_seen:
        r3_cam, r3_q = ctx.camera_of(r3), [float(v) for v in r3.q_mean]
        drifts = drifts_of(ctx, state, rotation, r3_cam, r3_q)
        usable, why = au.row_usable(ctx.row_of(ctx.mount.tag_id, 'R3', r3))
        unusable = None if usable else why
    if not id1_seen or not r3_seen or unusable is not None:
        state.update(stage='aborted', reason=au.LAST_LOOK_REASON)
        keep_sums(paths, 'SHA256SUMS_before_rlast.txt')
        drift_text = (au.drift_lines('R3', 'R1', drifts[1][2]) if r3_seen else 'R3 not seen')
        round_line = au.last_look_round(state, 'auto', drift_text,
                                        None if not r3_seen else unusable is None, unusable,
                                        False)
        if r3_seen and over_limit(drifts[1][2]):
            state['last_look_blocked'] = (f'round {len(state["last_looks"])}: r_drift R3 / R1 '
                                          'is over 2 mm')
        ctx.event(round_line)
        ctx.event('the last look at ID 1 / R failed: stop')
        for line in au.last_look_failed_lines(
                (id1_seen, matched_of(s2b), au.FRAMES_ID1),
                (r3_seen, matched_of(r3), au.FRAMES_R), rec.MATCH_MIN, unusable):
            ctx.event(line)
        au.save_state(paths, state)
        return EXIT_NOT_SEEN
    z2 = au.height_of(rotation, translation, state['spots'][1]['camera'])
    z2b = au.height_of(rotation, translation, ctx.camera_of(s2b))
    reasons, lines = au.verdict_lines(drifts, jo.height_drift(z2, z2b))
    for line in lines:
        ctx.event(line)
    ctx.event(au.last_look_round(state, 'auto', au.drift_lines('R3', 'R1', drifts[1][2]), True,
                                 '', True))
    ctx.write('id1', ctx.id1, 'S2b', s2b, au.FRAMES_ID1)
    ctx.write('id0', ctx.mount.tag_id, 'R3', r3, au.FRAMES_R)
    state['r_obs'].append({'label': 'R3', 'q': r3_q, 'camera': r3_cam})
    state['stage'] = 'auto'
    if reasons:
        state['invalid'] = reasons
    au.save_state(paths, state)
    if reasons:
        return EXIT_STOP
    if len(picked) < au.PICK_MIN_N or len(picked) + len(state['coarse']) < au.TOTAL_MIN_N:
        ctx.event(f'not enough points ({len(picked)} picked, {len(state["coarse"])} coarse): '
                  'the fit is not made')
        return EXIT_NOT_SEEN
    print(f'done: {len(picked)} points picked. Next: tools/camera_offsets_fit_run.py --csv '
          f'{paths["id0"]} --id1-csv {paths["id1"]}')
    return EXIT_OK


def auto_summary(legs, picked, before, skipped, refused, stopped, stop_index, skip):
    """
    Return the summary line of the moves of auto (written whether the run stopped or not).

    Only the building of the line is guarded: if it raises, the line says so and the run goes on
    (the points of the run are in state.json whatever this line does). Writing it is not guarded.
    """
    try:
        if stopped is None:
            stop, not_tried = None, 0
        else:
            stop = (stopped.reason, legs[stop_index].label)
            # the legs of pick and extra after the one that stopped; an optional leg that is not
            # needed now (enough points are recorded) is not counted
            not_tried = sum(1 for leg in legs[stop_index + 1:]
                            if leg.kind in ('pick', 'extra') and not (leg.optional and skip(leg)))
        return au.summary_line(len(picked), len(picked) - before, skipped,
                               [(r['label'], r['codes']) for r in refused], not_tried, stop)
    except Exception as exc:  # noqa: B902 (a line of the report must not stop the run)
        return f'summary: unavailable ({type(exc).__name__}: {exc})'


def cmd_auto(ctx, mnode):
    paths = ctx.paths
    try:
        state = au.load_state(paths)
        resumed = au.auto_start_kind(state) == 'resume'
    except au.SessionFileError as exc:
        print(f'refused: {exc}')
        return EXIT_STOP
    # the points of the stopped run stay as they are (the same label is never written twice)
    recorded = list(state.get('picks', [])) if resumed else []
    if resumed:
        ctx.event(f'auto goes on after a stop ({state.get("reason")}); already recorded: '
                  f'{recorded}')
    rotation, translation = rough_of(state)
    cand = r_of(state)
    code = require_at(ctx, cand['q_deg'], 'R')
    if code is not None:
        return code
    spots = [(s['x'], s['y']) for s in state['spots']]
    used = [c['q'] for c in state['coarse']]
    picks = au.select_picks(ctx.chain, ctx.mount.offset, translation, rotation, cand['q_deg'],
                            used, spots, spots[1])
    if len(picks) < au.PICK_MIN_N:
        ctx.event(f'only {len(picks)} poses can be chosen: stop and report')
        return EXIT_NOT_SEEN
    targets = [(q, f'P{n + 1}', 'pick' if n < au.PICK_MAIN_N else 'extra', n >= au.PICK_MAIN_N)
               for n, q in enumerate(picks)]
    if resumed:
        # decision N: the recorded points are not visited again (the arm does not move to them)
        try:
            rows = {r['label']: [float(r['q_' + n]) for n in sr.JOINT_NAMES]
                    for r in ex.read_csv_rows(paths['id0'])}
            targets = au.resume_targets(targets, recorded, rows)
        except (au.SessionFileError, ex.InputError, ValueError) as exc:
            print(f'refused: {exc}')
            return EXIT_STOP
    try:
        # the end is R -> T -> R, so that R3 is approached from T like R1 (decision L')
        left_out = []
        legs = au.make_route(ctx.chain, cand['q_deg'], targets, return_via_deg=au.T_Q_DEG,
                             dropped=left_out)
    except au.RouteError as exc:
        print(f'refused: {exc}')
        return EXIT_STOP
    low = au.floor_violations(ctx.chain, legs)
    if low:
        print('refused: below the floor limit (TCP z >= '
              f'{au.FLOOR_TCP_Z_M} m): ' + ', '.join(f'{n} {z * 1000:.1f} mm' for n, z in low))
        return EXIT_STOP
    ctx.extra, exposure_line = fetch_extra(ctx)
    if ctx.extra is None:
        print('no camera_info or no camera_link TF: nothing was done')
        return EXIT_NO_INPUT
    code, fov_line = check_fov(ctx)
    if code is not None:
        return code
    code, tags_line = check_tag_node(ctx)
    if code is not None:
        return code
    ctx.event(exposure_line)
    ctx.event(tags_line)
    if fov_line:
        ctx.event(fov_line)
    for label, why in left_out:
        ctx.event(f'{label}: left out of the list ({why})')
    note = (f'The marked poses are used only if fewer than {au.PICK_MAIN_N} are seen. '
            'The last moves are R -> T -> R (R is approached from T, as the first time).')
    skip_refused = bool(getattr(ctx.args, 'skip_refused', False))
    flag_line = ('--skip-refused: on (a pick or extra point that ik_move refuses is skipped '
                 'without moving the arm; via, mid, home and other refusals stop)'
                 if skip_refused else
                 '--skip-refused: off (any refusal stops)')
    if not approve(ctx, mnode, legs, [note, flag_line]):
        return EXIT_STOP
    ctx.event(f'--skip-refused: {"on" if skip_refused else "off"}')
    ctx.event(au.SHEET_LINE)
    picked = list(recorded)  # the points of the stopped run count as seen
    skipped = []
    refused = []

    def handler(leg):
        if leg.label == 'home':  # the points are done: R -> T -> R and the last look follow
            ctx.event(au.SHEET_LINE)
        if leg.kind not in ('pick', 'extra'):
            return
        found = ctx.measure(ctx.mount.tag_id, au.FRAMES_POINT)
        if not ctx.seen(found):
            ctx.event(f'{leg.label}: the tag is not seen (skipped)')
            skipped.append(leg.label)
            return
        ctx.write('id0', ctx.mount.tag_id, leg.label, found, au.FRAMES_POINT)
        picked.append(leg.label)
        ctx.event(f'{leg.label}: recorded ({len(picked)} seen)')

    def skip(leg):
        return len(picked) >= au.PICK_MAIN_N

    stopped = move_legs(ctx, mnode, legs, handler, skip, skip_refused, refused)
    state.update(picks=picked, skipped=skipped, refused=refused)
    ctx.event(auto_summary(legs, picked, len(recorded), skipped, refused, stopped,
                           ctx.stop_index, skip))
    if stopped is not None:
        state['stage'] = 'aborted'
        state['reason'] = f'{stopped.reason} {stopped.detail}'
        au.save_state(paths, state)
        return stopped.exit_code
    return auto_last_look(ctx, state, rotation, translation, picked)


# ------------------------------------------------------------------------------ rstill

def matched_of(found):
    """Return the number of frames of a measurement that matched (0 if there is none)."""
    return 0 if found is None else len(found.match.matched)


def cmd_rlast(ctx, mnode):
    """Look at R3 with ID 0 only, after the last look of auto failed (decision S). No arm."""
    paths = ctx.paths
    try:
        state = au.load_state(paths)
        au.last_look_state_check(state)
    except au.SessionFileError as exc:
        print(f'refused: {exc}')
        return EXIT_STOP
    rotation, _translation = rough_of(state)
    cand = r_of(state)
    code = require_at(ctx, cand['q_deg'], 'R')
    if code is not None:
        return code
    ctx.extra, exposure_line = fetch_extra(ctx)
    if ctx.extra is None:
        print('no camera_info or no camera_link TF: nothing was done')
        return EXIT_NO_INPUT
    code, fov_line = check_fov(ctx)
    if code is not None:
        return code
    code, tags_line = check_tag_node(ctx)
    if code is not None:
        return code
    ctx.event(exposure_line)
    ctx.event(tags_line)
    if fov_line:
        ctx.event(fov_line)
    print('Measuring R3 (about 10 seconds): do not touch the arm or the desk.', flush=True)
    r3 = ctx.measure(ctx.mount.tag_id, au.FRAMES_R)
    state['rlast_runs'] = state.get('rlast_runs', 0) + 1
    left = au.RLAST_MAX_RUNS - state['rlast_runs']
    keep_sums(paths, 'SHA256SUMS_before_rlast.txt')
    if not ctx.seen(r3):
        ctx.event(au.last_look_round(state, 'rlast', 'R3 not seen', None, '', False))
        ctx.event(f'R3 is not seen (ID 0 only: matched {matched_of(r3)} of {au.FRAMES_R} frames; '
                  f'{rec.MATCH_MIN} are needed). Nothing was written. rlast may be run '
                  f'{left} more times.')
        au.save_state(paths, state)
        return EXIT_NOT_SEEN
    r3_cam, r3_q = ctx.camera_of(r3), [float(v) for v in r3.q_mean]
    drifts = drifts_of(ctx, state, rotation, r3_cam, r3_q)
    usable, why = au.row_usable(ctx.row_of(ctx.mount.tag_id, 'R3', r3))
    drift_text = au.drift_lines('R3', 'R1', drifts[1][2])
    if not usable:
        ctx.event(au.last_look_round(state, 'rlast', drift_text, False, why, False))
        ctx.event(f'R3 is not usable by the fit ({why}): nothing was written')
        if over_limit(drifts[1][2]):
            state['last_look_blocked'] = (f'round {len(state["last_looks"])}: r_drift R3 / R1 '
                                          'is over 2 mm')
            ctx.event('r_drift R3 / R1 is over 2 mm: no more looks at R3. Report and wait '
                      '(the session is not marked invalid; that is for a person to decide)')
            au.save_state(paths, state)
            return EXIT_STOP
        ctx.event(f'rlast may be run {left} more times.' if left > 0 else
                  f'rlast was run {au.RLAST_MAX_RUNS} times: report and wait')
        au.save_state(paths, state)
        return EXIT_NOT_SEEN
    reasons, lines = au.verdict_lines(drifts, None)  # the height of ID 1: not checked
    for line in lines:
        ctx.event(line)
    ctx.event(au.last_look_round(state, 'rlast', drift_text, True, '', True))
    ctx.write('id0', ctx.mount.tag_id, 'R3', r3, au.FRAMES_R)
    state['r_obs'].append({'label': 'R3', 'q': r3_q, 'camera': r3_cam})
    state['stage'] = 'auto'
    state['id1_height'] = 'not_checked: the sheet was taken away before the last look'
    if reasons:
        state['invalid'] = reasons
    au.save_state(paths, state)
    if reasons:
        return EXIT_STOP
    picked = state.get('picks', [])
    if len(picked) < au.PICK_MIN_N or len(picked) + len(state['coarse']) < au.TOTAL_MIN_N:
        ctx.event(f'not enough points ({len(picked)} picked, {len(state["coarse"])} coarse): '
                  'the fit is not made')
        return EXIT_NOT_SEEN
    print(f'done: R3 recorded, {len(picked)} points picked. Next: tools/camera_offsets_fit_run.py '
          f'--csv {paths["id0"]} --id1-csv {paths["id1"]} (it says FAILED: there is no second '
          'look at ID 1; the reference lines are still shown)')
    return EXIT_OK


def cmd_rechoose(ctx, mnode):
    """Choose the candidates of R again from the rough camera pose (decision Q). No arm."""
    paths = ctx.paths
    try:
        state = au.load_state(paths, 'coarse')
    except au.SessionFileError as exc:
        print(f'refused: {exc}')
        return EXIT_STOP
    if (state.get('spots') or state.get('r_obs') or state.get('rstill') or paths['id1'].exists()
            or paths['rstill'].exists()):
        print('refused: ID 1, R or the stillness of R was already recorded in this session '
              '(the candidates of R are not chosen again). Nothing was changed.')
        return EXIT_STOP
    if 'rough' not in state or not state.get('r_candidates') or 'r_index' not in state:
        print('refused: choose R first (run coarse). Nothing was changed.')
        return EXIT_STOP
    rotation, translation = rough_of(state)
    options = au.r_options(ctx.chain, ctx.mount.offset, translation, rotation)[:au.R_TRY_MAX]
    if not options:
        ctx.event('R candidates are not chosen again: no candidate passes the checks of ik_move '
                  'at the shifted start. Nothing was changed.')
        return EXIT_NOT_SEEN

    def short(cands):
        return '[' + '; '.join('(' + ' '.join(f'{v:.1f}' for v in c['q_deg'][:4]) +
                               f') {c["margin_deg"]:.2f} deg' for c in cands) + ']'

    old, old_index = state['r_candidates'], state['r_index']
    # the sums of the files as they are now are kept; save_state writes the new ones
    before = paths['dir'] / 'SHA256SUMS_before_rechoose.txt'
    if paths['sums'].exists() and not before.exists():
        shutil.copyfile(paths['sums'], before)
    state.update(r_candidates=options, r_index=0)
    ctx.event('R candidates chosen again (decision Q: the planning uses the checks of ik_move at '
              f'the shifted start): old {short(old)} (index {old_index}) -> new {short(options)} '
              '(index 0)')
    au.save_state(paths, state)
    for line in r_lines(state):
        print(line)
    return EXIT_OK


def cmd_rstill(ctx, mnode):
    """Measure the ID 0 at R several times without moving the arm (mnode is not used)."""
    paths = ctx.paths
    count, interval = ctx.args.count, ctx.args.interval
    try:
        state = au.load_state(paths, 'coarse')
    except au.SessionFileError as exc:
        print(f'refused: {exc}')
        return EXIT_STOP
    if paths['rstill'].exists():
        print(f'refused: {paths["rstill"]} exists (rstill was done in this session)')
        return EXIT_STOP
    cand = r_of(state)
    code = require_at(ctx, cand['q_deg'], 'R')
    if code is not None:
        return code
    ctx.extra, exposure_line = fetch_extra(ctx)
    if ctx.extra is None:
        print('no camera_info or no camera_link TF: nothing was done')
        return EXIT_NO_INPUT
    code, fov_line = check_fov(ctx)
    if code is not None:
        return code
    code, tags_line = check_tag_node(ctx)
    if code is not None:
        return code
    ctx.event(exposure_line)
    ctx.event(tags_line)
    if fov_line:
        ctx.event(fov_line)
    positions, joint_diffs, joint_takes, noise = [], [], [], []
    for n in range(1, count + 1):
        q = ctx.joints()
        if q is None:
            ctx.event(f'take {n}: no fresh joint angles (skipped)')
        else:
            joint_diffs.append(au.joint_diff_max(q, cand['q_deg']))
            joint_takes.append(q)
            found = ctx.measure(ctx.mount.tag_id, au.FRAMES_R)
            if ctx.seen(found):
                ctx.write('rstill', ctx.mount.tag_id, f'S{n}', found, au.FRAMES_R)
                positions.append(ctx.camera_of(found))
                noise.append(float(found.window.std[2]))
                ctx.event(f'take {n}/{count}: recorded S{n} (joint difference from the '
                          f'nominal R {joint_diffs[-1]:.4f} rad)')
            else:
                ctx.event(f'take {n}/{count}: the ID 0 is not seen (skipped)')
        if n < count:
            ctx.cam.wait(interval)
    if len(positions) < au.RSTILL_MIN_SEEN:
        ctx.event(f'only {len(positions)} takes were seen: no statistics')
        return EXIT_NOT_SEEN
    for line in au.still_lines(au.still_stats(positions), au.joint_spread(joint_takes),
                               max(joint_diffs)):
        ctx.event(line)
    warning = au.noise_warning('rstill', noise)
    if warning:
        ctx.event(warning)
    state['rstill'] = {'count': count, 'interval_s': interval, 'seen': len(positions)}
    au.save_state(paths, state)
    print(f'rstill done. Next: id1 (the same {count} takes are in {paths["rstill"].name}, '
          'not in id0.csv: they are not used by the fit).')
    return EXIT_OK


# ------------------------------------------------------------------------------ main

def parse_args(argv):
    config = os.path.join(get_package_share_directory('so_arm101_camera'), 'config')
    urdf = os.path.join(get_package_share_directory('so_arm101_description'), 'urdf',
                        'so101_new_calib.urdf')
    common = argparse.ArgumentParser(add_help=False)
    common.add_argument('--session', required=True, metavar='DIR',
                        help='このセッションのファイルを書くディレクトリ')
    common.add_argument('--tag-mount', default=os.path.join(config, 'tag_mount.yaml'))
    common.add_argument('--apriltag-yaml', default=os.path.join(config, 'apriltag.yaml'))
    common.add_argument('--tags-yaml', default=os.path.join(config, 'tags.yaml'))
    common.add_argument('--realsense-yaml', default=os.path.join(config, 'realsense.yaml'))
    common.add_argument('--urdf', default=urdf)
    common.add_argument('--calibration-yaml', default=None,
                        help='ドライバが読むキャリブ yaml。省略すると環境変数 '
                             'SO_ARM101_CALIBRATION_FILE、無ければ install 側')
    ap = argparse.ArgumentParser(description='C4 の自動撮影（腕を動かす）')
    sub = ap.add_subparsers(dest='command', required=True)
    sub.add_parser('coarse', parents=[common], help='粗い点（T から回り、T へ戻る）')
    p1 = sub.add_parser('id1', parents=[common], help='ID 1 の撮影（R にいるとき）')
    p1.add_argument('--r-check-only', action='store_true',
                    help='R で ID 0 が見えるかだけを確かめる（段が coarse のときだけ）')
    p2 = sub.add_parser('rstill', parents=[common],
                        help='R の静止のばらつき（腕は動かさない。coarse の後、id1 の前）')
    p2.add_argument('--count', type=int, default=au.RSTILL_COUNT, help='撮る回数（既定 10）')
    p2.add_argument('--interval', type=float, default=au.RSTILL_INTERVAL_S,
                    help='回と回の間の秒数（既定 5.0）')
    pp = sub.add_parser('plan', parents=[common],
                        help='ID 1 を置く点だけを出す（腕は動かさない。coarse の後）')
    pp.add_argument('--spots', type=int, default=2, help='か所の数（既定 2）')
    sub.add_parser('rechoose', parents=[common],
                   help='R の候補を選び直す（腕は動かさない。coarse の後、ID 1 の前だけ）')
    sub.add_parser('rlast', parents=[common],
                   help='最後の確認が失敗したあと、R3 を ID 0 だけで見る（腕は動かさない）')
    pa = sub.add_parser('auto', parents=[common], help='自動撮影（R から R へ）')
    pa.add_argument('--skip-refused', action='store_true',
                    help='pick・extra の点が ik_move に拒否されたとき、腕を動かさずにその点を飛ばして'
                         '次へ進む（START_REFUSED の BRANCH_SWITCH, MOVE_TIP_TOO_FAR, '
                         'MOVE_JOINT_TOO_FAR、PLAN_REFUSED の PATH_RANGE, PATH_FLOOR, DURATION '
                         'だけ）。via・mid・home の拒否と、ほかの拒否は今までどおり止まる。'
                         '既定は止まる')
    args = ap.parse_args(argv)
    try:
        args.calibration_yaml = cc.resolve_calibration_yaml(
            args.calibration_yaml, os.path.join(
                get_package_share_directory('so_arm101_hardware'), 'config',
                'follower_calibration.yaml'))
    except ValueError as exc:
        ap.error(str(exc))
    if args.command == 'plan' and args.spots < 1:
        ap.error('--spots must be 1 or more')
    if args.command == 'rstill' and (args.count < au.RSTILL_MIN_SEEN or args.interval < 0.0):
        ap.error(f'--count must be {au.RSTILL_MIN_SEEN} or more and --interval 0 or more')
    return args


COMMANDS = {'coarse': cmd_coarse, 'id1': cmd_id1_both, 'rstill': cmd_rstill, 'plan': cmd_plan,
            'rechoose': cmd_rechoose, 'rlast': cmd_rlast, 'auto': cmd_auto}


# The commands that write the identity of the follower calibration yaml (sha256, zero_offset_deg)
# into a record or read the arm. plan and rechoose write no record and do not touch the arm.
CALIBRATION_COMMANDS = ('coarse', 'id1', 'rstill', 'auto', 'rlast')


def main(argv):
    args = parse_args(argv)
    calibration_line = ''
    if args.command in CALIBRATION_COMMANDS:
        # before rclpy, the session directory and moves.csv: a stop leaves nothing behind
        status, text = cc.check_launch_calibration(args.session, args.calibration_yaml)
        if status == 'stop':
            print(f'refused: {text}')
            return EXIT_STOP
        calibration_line = f'WARNING calibration: {text}' if status == 'warn' else text
        print(calibration_line, flush=True)
    rclpy.init()
    cam = CamNode()
    csv_file = None
    code = EXIT_STOP
    try:
        ctx = Context(args, cam)
        ctx.paths['dir'].mkdir(parents=True, exist_ok=True)
        csv_file, writer = open_moves_csv(ctx.paths)
        if calibration_line:
            au.log_event(ctx.paths, calibration_line, ctx.stamp())
        # rstill, plan, rechoose and rlast never move the arm: no node that talks to MoveIt
        mnode = (None if args.command in ('rstill', 'plan', 'rechoose', 'rlast')
                 else ik_move_run.RunNode(writer, csv_file))
        try:
            code = COMMANDS[args.command](ctx, mnode)
        finally:
            if mnode is not None:
                mnode.destroy_node()
    except (tm.TagMountError, rec.SessionError, OSError, ValueError) as error:
        print(f'refused: {error}', file=sys.stderr)
        code = EXIT_STOP
    except KeyboardInterrupt:
        print('interrupted: nothing more is sent. A goal that was already sent is not cancelled '
              'and goes on to its end.')
        code = EXIT_INTERRUPTED
    finally:
        cam.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if csv_file is not None:
            csv_file.close()
    return code


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
