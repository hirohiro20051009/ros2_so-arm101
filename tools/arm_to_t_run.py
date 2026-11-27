#!/usr/bin/env python3
"""腕を T の姿勢（pan 0, lift -22, elbow +30, wrist_flex +83, roll 0 度）へ置く。折りたたみ姿勢から使える。

  # 何も送らない（計画と検査を表示するだけ。/joint_states は読む）
  python3 -u tools/arm_to_t_run.py --dry-run
  # 実機: 計画を表示 → y/N → ゆっくり送る → 止まるのを待って到着を確かめる
  python3 -u tools/arm_to_t_run.py

前提: `source scripts/so_arm101_env.sh` の後、リポジトリの直下で打つ（ik_move_run.py・camera_auto_run.py と同じ）。
引数は --dry-run だけ。速さは固定（1 関節の最高速度 0.1 rad/s 以下）。gripper は触らない。

【実機を動かす。ユーザーだけが実行する（Claude Code は実機に対して実行しない）】
- ik_move_run.py は折りたたみ姿勢から拒否する（START_FLOOR_MEASURED・MOVE_JOINT_TOO_FAR）ので、これを使う。
  MoveIt を通さず、/arm_controller/follow_joint_trajectory に直接送る。**MoveIt の自己衝突の検査は無い**。
- 二段: 1 段目は elbow だけを T の値へ（先端が上がる）、2 段目で残りの関節。lift を先に動かさない。
  二段が検査を通らない出発点（高く上げた腕で elbow だけが沈むなど）は拒否する（終了コード 3。別の経路は無い。RViz へ）。
  どの段も、関節空間の直線を 0.01 rad ごとに、範囲（URDF と校正 yaml の狭いほう）と先端の床（z 0.045 m）で検査する。
  出発点だけは、範囲の外 1.0 度（0.0175 rad）まで許す。床より低い出発点は、それより下がらない。
- 校正 yaml は、環境変数 SO_ARM101_CALIBRATION_FILE、無ければ install 側（camera_auto_run.py と同じ順。引数は無い）。
- すでに T（全関節が T から 0.06 rad 以内）なら、何も送らずに 0 で終わる。
- Ctrl-C: 送信の前は何も送らない。送信の後は、実行中の目標を cancel する（JTC はその場の位置を保持する）。
  どちらも、そのときの関節角を表示して 130 で終わる。
- 終了コード: 0 T に着いた（または、すでに T。--dry-run の成功）、2 拒否・不承認・T に着かなかった・
  使えない校正 yaml・アクションサーバが 5 秒で見つからない（launch が無い・別のコントローラ名。待ち続けない）・
  ほかの目標が実行中、3 計画の検査が通らない（開始の拒否）、5 新しい /joint_states が無い、130 Ctrl-C。
"""
import argparse
import os
import sys
import time

from action_msgs.msg import GoalStatusArray
from ament_index_python.packages import get_package_share_directory
from builtin_interfaces.msg import Duration
from control_msgs.action import FollowJointTrajectory
import numpy as np
import rclpy
from rclpy.action import ActionClient
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from so_arm101_camera import camera_config as cc
from so_arm101_camera import t_move as tmv
from so_arm101_ik import step_runner as sr
from trajectory_msgs.msg import JointTrajectoryPoint

JOINT_STATES = '/joint_states'
JTC_ACTION = '/arm_controller/follow_joint_trajectory'
JTC_STATUS = JTC_ACTION + '/_action/status'
JOINTS_WAIT_SECONDS = 5.0  # s, wait for a fresh /joint_states
CANCEL_WAIT_SECONDS = 3.0  # s, wait for the answer of a cancel
RESULT_MARGIN_SECONDS = 5.0  # s, the wait for the result is the plan time plus this

EXIT_OK = 0
EXIT_STOP = 2  # the same value as step_runner.EXIT_STOPPED
EXIT_START_REFUSED = 3  # the same value as step_runner.EXIT_START_REFUSED
EXIT_NO_INPUT = 5
EXIT_INTERRUPTED = 130  # the same value as step_runner.EXIT_INTERRUPTED


class ToNode(Node):
    """Reads /joint_states and the status of the arm action; sends the goal; cancels it."""

    def __init__(self):
        super().__init__('arm_to_t_run')
        self._q = None
        self._at = None
        self._status = None
        self.create_subscription(JointState, JOINT_STATES, self._on_joint_state, 10)
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.create_subscription(GoalStatusArray, JTC_STATUS, self._on_status, qos)
        self.client = ActionClient(self, FollowJointTrajectory, JTC_ACTION)

    def _on_joint_state(self, msg):
        self._q = sr.positions_by_name(msg.name, msg.position)
        self._at = time.monotonic() if self._q is not None else None

    def _on_status(self, msg):
        self._status = msg

    def spin_for(self, seconds):
        end = time.monotonic() + seconds
        while rclpy.ok() and time.monotonic() < end:
            rclpy.spin_once(self, timeout_sec=min(0.05, max(0.0, end - time.monotonic())))

    def read_joints(self, wait=JOINTS_WAIT_SECONDS):
        """Return a fresh q [rad] (5 joints) or None."""
        end = time.monotonic() + wait
        while True:
            rclpy.spin_once(self, timeout_sec=0.05)
            if self._q is not None and sr.is_fresh(self._at, time.monotonic()):
                return np.asarray(self._q, dtype=float)
            if time.monotonic() >= end:
                return None

    def active_goals(self):
        for _ in range(5):
            rclpy.spin_once(self, timeout_sec=0.0)
        if self._status is None:
            return 0
        return sum(1 for s in self._status.status_list if s.status in sr.ACTIVE_STATUSES)

    def settle(self):
        """Wait until the arm stops (command A) and return the angles, or None."""
        self.spin_for(sr.SETTLE_MIN)
        started = time.monotonic()
        while time.monotonic() - started < sr.SETTLE_TIMEOUT:
            first = self.read_joints(1.0)
            self.spin_for(sr.STOP_INTERVAL)
            second = self.read_joints(1.0)
            if first is not None and second is not None and sr.is_stopped(first, second):
                return second
        return self.read_joints(1.0)


def build_goal(plan):
    goal = FollowJointTrajectory.Goal()
    goal.trajectory.joint_names = list(tmv.JOINT_NAMES)
    for seconds, q in tmv.trajectory(plan):
        point = JointTrajectoryPoint()
        point.positions = [float(v) for v in q]
        point.time_from_start = Duration(sec=int(seconds),
                                         nanosec=int(round((seconds - int(seconds)) * 1e9)))
        goal.trajectory.points.append(point)
    return goal


def state_lines(q, title):
    """The state of the arm after a stop: angles, the difference from T, the tip z."""
    if q is None:
        return [title + ': no fresh /joint_states, the state is not known']
    diff = float(np.max(np.abs(q - tmv.T_Q_RAD)))
    return [title + ' (deg): ' + tmv.degrees_text(q),
            '  largest joint difference from T: %.4f rad (at T if %.2f or less); tip z %.4f m'
            % (diff, tmv.AT_T_TOL_RAD, tmv.tip_z(q))]


def say(lines):
    for line in lines:
        print(line, flush=True)


def ask_yes():
    """Return True only for an answer y / yes. Enter alone, EOF and anything else are no."""
    try:
        answer = input('Send this move to the arm? Support the arm, keep a hand near the 12 V. '
                       '[y/N] ')
    except EOFError:
        return False
    return answer.strip().lower() in ('y', 'yes')


def cancel_and_report(node, handle):
    """Cancel the goal (JTC holds the position it is at), wait for the answer, show the state."""
    print('INTERRUPTED: cancelling the goal; the arm is held where it is', flush=True)
    try:
        future = handle.cancel_goal_async()
        rclpy.spin_until_future_complete(node, future, timeout_sec=CANCEL_WAIT_SECONDS)
        print('cancel answered' if future.done() else 'cancel was NOT answered in time; '
              'support the arm and cut the 12 V if it keeps moving', flush=True)
        say(state_lines(node.settle(), 'the arm after the cancel'))
    except KeyboardInterrupt:
        print('interrupted again: stopped waiting', flush=True)
    return EXIT_INTERRUPTED


def run(args):
    installed = os.path.join(get_package_share_directory('so_arm101_hardware'), 'config',
                             'follower_calibration.yaml')
    try:
        path = cc.resolve_calibration_yaml(None, installed)
        lower, upper = tmv.load_range(path)
    except ValueError as exc:
        print('refused: %s. Nothing was done.' % exc, file=sys.stderr)
        return EXIT_STOP
    print('calibration yaml: %s' % path, flush=True)
    rclpy.init(signal_handler_options=rclpy.SignalHandlerOptions.NO)
    node = ToNode()
    handle = None
    done = False
    try:
        q = node.read_joints()
        if q is None:
            print('no fresh joint angles. Nothing was done.')
            return EXIT_NO_INPUT
        if tmv.is_at_t(q):
            say(state_lines(q, 'the arm'))
            print('already at T (every joint within %.2f rad). Nothing was sent.'
                  % tmv.AT_T_TOL_RAD)
            return EXIT_OK
        plan = tmv.make_plan(q, lower, upper)
        say(tmv.plan_lines(plan, lower, upper))
        if not plan.ok:
            print('START_REFUSED (%s). Nothing was sent. Use RViz: docs/records/'
                  'zero_offset_apply_real_check.md, "T へ（RViz）".' % ','.join(plan.reasons))
            return EXIT_START_REFUSED
        if args.dry_run:
            print('DRY-RUN: the plan passes every check. Nothing was sent.')
            return EXIT_OK
        if not node.client.wait_for_server(timeout_sec=5.0):
            print('refused: no action server %s. Nothing was sent.' % JTC_ACTION)
            return EXIT_STOP
        if node.active_goals():
            print('refused: another goal of %s is running. Nothing was sent.' % JTC_ACTION)
            return EXIT_STOP
        if not ask_yes():
            print('not approved. Nothing was sent.')
            return EXIT_STOP
        again = node.read_joints()
        if again is None or float(np.max(np.abs(again - q))) > sr.STOP_TOL:
            print('ARM_MOVED: the angles changed since the plan. Nothing was sent.')
            return EXIT_STOP
        goal = build_goal(plan)
        print('sending %d points, %.1f s' % (len(goal.trajectory.points), plan.seconds),
              flush=True)
        future = node.client.send_goal_async(goal)
        rclpy.spin_until_future_complete(node, future, timeout_sec=sr.ACCEPT_TIMEOUT)
        handle = future.result() if future.done() else None
        if handle is None or not handle.accepted:
            print('the goal was not accepted. Nothing moved.')
            return EXIT_STOP
        result_future = handle.get_result_async()
        rclpy.spin_until_future_complete(node, result_future,
                                         timeout_sec=plan.seconds + RESULT_MARGIN_SECONDS)
        if not result_future.done():
            print('no result in time: the goal is cancelled.')
            cancel_and_report(node, handle)
            return EXIT_STOP
        done = True
        wrapped = result_future.result()
        ok, text = sr.classify_goal_result('direct', wrapped.status, wrapped.result.error_code)
        print('the goal: %s' % text)
        after = node.settle()
        say(state_lines(after, 'the arm after the move'))
        if ok and after is not None and tmv.is_at_t(after):
            print('arrived at T.')
            return EXIT_OK
        print('NOT at T. Stop and report; do not go on.')
        return EXIT_STOP
    except KeyboardInterrupt:
        if handle is None or done:
            print('INTERRUPTED: ' + ('the goal had ended' if done else
                                     'nothing was sent (or the goal was not accepted)'))
            say(state_lines(node.read_joints(1.0), 'the arm'))
            return EXIT_INTERRUPTED
        return cancel_and_report(node, handle)
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


def main(argv):
    ap = argparse.ArgumentParser(description='Put the arm at T (folded pose allowed).')
    ap.add_argument('--dry-run', action='store_true',
                    help='show the plan and the checks; send nothing')
    return run(ap.parse_args(argv))


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
