#!/usr/bin/env python3
"""C4: ID 0 と ID 1 の記録から、カメラの外部パラメータと zero_offset_deg の増分を同時に出す（表示だけ）。

  python3 tools/camera_offsets_fit_run.py --csv id0.csv --id1-csv id1.csv

何も書かない（yaml・CSV・meta・サーボのどれも）。合格したときだけ、承認のあとで手で貼る行
（zero_offset_deg の新しい値と、camera_extrinsics.yaml の中身）を表示する。ROS は使わない。
計算は so_arm101_camera.joint_offsets（docs/design/camera_c4_relative_plan.md）。

--csv: ID 0 の記録（C2 の CSV の形式。label は、粗い点が C で始まり、R の観測が R で始まり
（R1 が当てはめに入り、R2 以降はセッションの検査だけに使う）、それ以外が選んだ点）。
--id1-csv: ID 1 の記録（同じ列。meta の tag_id は 1。label は、置いた場所が S1・S2、2 か所目の
撮り直しが S2b）。使うのは cam_tag_x・y・z と品質の列だけで、fk_tag の列は空でよい。
記録の meta の zero_offset_deg は、記録のときにドライバが補正済みの値。ここで出す値は、その
増分（記録の値に足して、新しい値にする）。meta に記録が無いもの、2 つの meta が食い違うもの（零点・キャリブの yaml、tags.yaml の
一辺）は拒否。
終了コード: 0 合格（貼る行を表示）、2 不合格・無効なセッション・拒否（貼る行は出さない）、
1 引数・読み込みの誤り。
"""

import argparse
import math
from pathlib import Path
import re
import sys

import numpy as np
from so_arm101_camera import extrinsics as ex
from so_arm101_camera import id1_placement as ip
from so_arm101_camera import joint_offsets as jo
from so_arm101_camera import record as rec
from so_arm101_camera import tag_mount as tm
from so_arm101_camera import tags as tg

EXIT_OK = 0
EXIT_ERROR = 1
EXIT_FAIL = 2
R_LABEL = re.compile(r'^R\d+')
LOW_TAG_Z_M = 0.19  # the reference fit uses the ID 0 points whose tag is at most this high
LOW_MIN_POINTS = 8  # fewer low points than this: the reference is one line ("too few")


class Parser(argparse.ArgumentParser):
    """An argument parser whose usage error is exit code 1 (2 is the rejection of the data)."""

    def error(self, message):
        self.print_usage(sys.stderr)
        print(f'{self.prog}: error: {message}', file=sys.stderr)
        sys.exit(EXIT_ERROR)


def default_tags_path():
    """Return config/tags.yaml of the camera package (the role ground says the id of ID 1)."""
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('so_arm101_camera')) / 'config' / 'tags.yaml'


def default_urdf_path():
    """Return the URDF of the description package (the install copy that record used)."""
    from ament_index_python.packages import get_package_share_directory
    return Path(get_package_share_directory('so_arm101_description')) / 'urdf' / (
        'so101_new_calib.urdf')


def build_parser():
    """Return the argument parser."""
    ap = Parser(description=__doc__.splitlines()[0])
    ap.add_argument('--csv', required=True, help='ID 0 の記録（C2 の CSV の形式）')
    ap.add_argument('--meta', help='その meta（既定は CSV の名前に .meta.yaml を足したもの）')
    ap.add_argument('--id1-csv', required=True, help='ID 1 の記録（S1・S2・S2b）')
    ap.add_argument('--id1-meta', help='その meta（既定は CSV の名前に .meta.yaml を足したもの）')
    ap.add_argument('--exclude', action='append', default=[], metavar='LABEL',
                    help='使わない点の label（ID 0 の CSV。複数可）')
    ap.add_argument('--urdf', help='fk_tag の計算に使う URDF（meta の urdf_sha256 と同じもの）')
    ap.add_argument('--tags-yaml', help='ground の id を読む tags.yaml（既定はインストール済みのもの）')
    return ap


def _number(value):
    try:
        return float(value)
    except (TypeError, ValueError):
        return math.nan


def q_of(row):
    """Return the five joint angles of a CSV row."""
    return tuple(_number(row['q_' + name]) for name in ex.ANGLE_JOINTS)


def camera_of(row):
    """Return the tag centre seen by the camera (optical frame) of a CSV row."""
    return tuple(_number(row['cam_tag_' + a]) for a in 'xyz')


def read_id0(rows, exclude):
    """
    Return (observations, r_rows, rejected) of the ID 0 CSV.

    observations: Id0Obs of the used rows (coarse, the first R, picks). r_rows: [(label, q, camera)]
    of every usable R row (the first one included), for the session check.
    """
    points, rejected = ex.select_rows(rows, tuple(exclude))
    by_label = {r['label']: r for r in rows}
    observations, r_rows = [], []
    for p in points:
        row = by_label[p.label]
        q = q_of(row)
        if R_LABEL.match(p.label):
            r_rows.append((p.label, q, p.camera))
            if len(r_rows) > 1:
                continue
            kind = 'R'
        elif p.label.startswith('C'):
            kind = 'coarse'
        else:
            kind = 'pick'
        observations.append(jo.Id0Obs(p.label, q, p.camera, kind))
    return observations, r_rows, rejected


def read_id1(rows):
    """
    Return (spots, reshots, rejected) of the ID 1 CSV.

    spots: HeightObs of the labels without a trailing b (S1, S2); reshots: {spot label: HeightObs}
    of the labels with a trailing b (S2b is the second look at S2).
    """
    spots, reshots, rejected = [], {}, []
    for row in rows:
        reasons = []
        if row['tag_seen'] != '1':
            reasons.append('tag_seen is not 1')
        if not _number(row['cam_n']) >= ex.CAM_N_MIN:
            reasons.append(f'cam_n {row["cam_n"]} is under {ex.CAM_N_MIN}')
        if not _number(row['incidence_deg']) <= ip.INCIDENCE_MAX_DEG:
            reasons.append(f'incidence {row["incidence_deg"]} deg is over {ip.INCIDENCE_MAX_DEG}')
        for axis in 'xyz':
            if not _number(row['cam_std_' + axis]) <= ex.CAM_STD_MAX_M:
                reasons.append(f'cam_std_{axis} is over {ex.CAM_STD_MAX_M}')
        camera = camera_of(row)
        if not all(math.isfinite(v) for v in camera):
            reasons.append('the tag position is not finite')
        if reasons:
            rejected.append((row['label'], '; '.join(reasons)))
            continue
        label = row['label']
        if label.endswith('b'):
            reshots[label[:-1]] = jo.HeightObs(label, camera)
        else:
            spots.append(jo.HeightObs(label, camera))
    return spots, reshots, rejected


INPUT_KEYS = ('follower_calibration_sha256', 'urdf_sha256', 'tags_yaml_sha256')


def _recorded_text(meta, key):
    """Return identity[key] of a meta file as text (zero_offset_deg: one value per joint)."""
    identity = meta.get('identity') if isinstance(meta, dict) else None
    value = identity.get(key) if isinstance(identity, dict) else None
    if key == 'zero_offset_deg' and isinstance(value, dict):
        return ', '.join(f'{n} {value[n]:.2f}' for n in value if _is_number(value[n])) or 'none'
    return str(value) if value not in (None, '') else 'none'


def _is_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def _file_sha(path):
    try:
        return tm.sha256_file(path)
    except OSError:
        return 'unreadable'


def input_lines(meta, meta1, files):
    """
    Return the lines that say which inputs this fit used (display only, nothing is checked here).

    The values are the ones recorded in the identity of the meta files (none: not recorded). One
    line if the ID 0 and the ID 1 meta files have the same value, else one line for each. files:
    [(name, path)], shown with the file name and the sha256 of the file.
    """
    lines = ['--- inputs of this fit (display only; the values recorded in the meta files)']
    for key in INPUT_KEYS[:1] + ('zero_offset_deg',) + INPUT_KEYS[1:]:
        first, second = _recorded_text(meta, key), _recorded_text(meta1, key)
        if first == second:
            lines.append(f'{key}: {first}')
        else:
            lines += [f'{key} ID 0: {first}', f'{key} ID 1: {second}']
    for name, path in files:
        lines.append(f'{name}: {Path(path).name} sha256 {_file_sha(path)}')
    return lines


def paste_lines(recorded, increments, new_values, undetermined, text):
    """Return the lines to paste after an approval (nothing is written here)."""
    lines = ['--- to paste after the approval (this tool writes nothing)',
             'follower_calibration.yaml, zero_offset_deg (recorded + increment):']
    for name in jo.FIT_JOINTS:
        if name in new_values:
            lines.append(f'  {name}: zero_offset_deg: {new_values[name]:.2f}'
                         f'   (recorded {recorded[name]:.2f}, increment {increments[name]:+.2f})')
        else:
            lines.append(f'  {name}: NOT DETERMINED (standard deviation over '
                         f'{jo.SD_TARGET_DEG[name]} deg): leave it as it is')
    lines.append('camera_extrinsics.yaml (use together with the offsets above):')
    lines += ['  ' + line for line in text.rstrip('\n').split('\n')]
    return lines


def report_lines(result, observations, spots, failures, undetermined, warnings, recorded):
    """Return the lines of the report."""
    lines = [f'ID 0 points {result.n_id0}, ID 1 spots {result.n_id1}, '
             f'converged {result.converged}, sigma factor {result.sigma_factor:.2f}',
             f'rms {result.rms_m * 1000:.2f} mm (rigid fit without the offsets: '
             f'{result.fallback_rms_m * 1000:.2f} mm), leave-out max {result.loo_max_m * 1000:.2f} '
             f'mm, singular value ratio {result.sv_ratio:.1f}, scale {result.scale:.4f}']
    condition = ex.scale_condition_line(result.scale)
    if condition:
        lines.append(condition)
    lines.append('increments of the zero offsets [deg] (standard deviation; target):')
    for name in jo.FIT_JOINTS:
        mark = 'NOT DETERMINED' if name in undetermined else 'ok'
        lines.append(f'  {name}: {result.delta_deg[name]:+.3f} (sd {result.delta_sd_deg[name]:.3f}; '
                     f'target {jo.SD_TARGET_DEG[name]})  recorded {recorded[name]:+.2f}  {mark}')
    lines.append('residual of each ID 0 point [mm] (leave-out in brackets):')
    for o, r, loo in zip(observations, result.residual_m, result.loo_m):
        lines.append(f'  {o.label:<8s} {o.kind:<6s} {r * 1000:6.2f} ({loo * 1000:6.2f})')
    if result.height_residual_m is not None:
        for s, h in zip(spots, result.height_residual_m):
            lines.append(f'  ID 1 {s.label}: height residual {h * 1000:+.2f} mm')
    lines += [f'WARNING: {w}' for w in warnings]
    lines += [f'FAILED: {f}' for f in failures]
    return lines


def reference_lines(chain, offset, observations, spots, result):
    """
    Return the lines of the reference (S5): the fit again with the low ID 0 points only.

    Nothing here changes the result of the tool. Low = the tag centre (forward kinematics of the
    recorded angles) is at most LOW_TAG_Z_M high. Too few low points: one line. A fit that fails:
    one line (the reasons are not an error of the tool).
    """
    heights = [float(tm.fk_tag(chain, np.asarray(o.q, dtype=float), offset)[2])
               for o in observations]
    low = [o for o, z in zip(observations, heights) if z <= LOW_TAG_Z_M]
    if len(low) < LOW_MIN_POINTS:
        return [f'low points only: too few ({len(low)})']
    lines = [f'reference (not used for the result): ID 0 points with the tag at most '
             f'{LOW_TAG_Z_M} m high, {len(low)} of {len(observations)}']
    try:
        part = jo.fit(chain, offset, low, spots)
        lines.append('  low points only, increments [deg] (sd): ' + ', '.join(
            f'{n} {part.delta_deg[n]:+.2f} ({part.delta_sd_deg[n]:.2f})' for n in jo.FIT_JOINTS)
            + f'; 3D rms of its own residual {part.rms_m * 1000:.2f} mm (ID 0 points only), '
            f'sigma factor {part.sigma_factor:.2f}')
    except (jo.FitError, ValueError, np.linalg.LinAlgError) as exc:
        lines.append(f'  low points only: not computed ({exc})')
    residual = np.asarray(result.residual_m, dtype=float)
    below = [r for r, z in zip(residual, heights) if z <= LOW_TAG_Z_M]
    above = [r for r, z in zip(residual, heights) if z > LOW_TAG_Z_M]
    lines.append('  3D rms of the residual of the main fit (all ID 0 points fitted together; '
                 'length of the x y z vector; ID 1 not included) [mm]: low '
                 + f'{ex.rms(np.array(below)) * 1000:.2f} ({len(below)} points), high '
                 + (f'{ex.rms(np.array(above)) * 1000:.2f} ({len(above)} points)' if above
                    else 'none'))
    return lines


def main(argv=None):
    """Run the tool and return the exit code."""
    args = build_parser().parse_args(argv)
    meta_path = args.meta or rec.meta_path_for(args.csv)
    id1_meta_path = args.id1_meta or rec.meta_path_for(args.id1_csv)
    try:
        rows = ex.read_csv_rows(args.csv)
        rows1 = ex.read_csv_rows(args.id1_csv)
        meta, optical = ex.read_meta(meta_path)
        meta1, _ = ex.read_meta(id1_meta_path)
        urdf = Path(args.urdf) if args.urdf else default_urdf_path()
        sha = tm.sha256_file(urdf)
    except (ex.InputError, OSError, ValueError) as exc:
        print(f'cannot read: {exc}', file=sys.stderr)
        return EXIT_ERROR
    try:
        jo.check_same_session([meta, meta1])
        jo.check_same_tags_yaml(meta, meta1)
        recorded = jo.recorded_zero_offsets(meta)
        offset = jo.tag_offset_of_meta(meta)
        identity = meta.get('identity') or {}
        if identity.get('urdf_sha256') != sha:
            raise ex.InputError('the URDF is not the one of the meta file (urdf_sha256 differs)')
        id1_identity = meta1.get('identity') or {}
        try:
            ground_id = tg.load_tags(args.tags_yaml or default_tags_path()).role('ground').tag_id
        except tg.TagsError as exc:
            raise ex.InputError(str(exc)) from exc
        if id1_identity.get('tag_id') != ground_id:
            raise ex.InputError(f'the ID 1 meta file does not say tag_id {ground_id} (the role '
                                'ground of tags.yaml)')
        observations, r_rows, rejected = read_id0(rows, args.exclude)
        spots, reshots, rejected1 = read_id1(rows1)
    except ex.InputError as exc:
        print(f'refused: {exc}')
        return EXIT_FAIL
    for role, name, data in (('arm', 'ID 0', meta), ('ground', 'ID 1', meta1)):
        side, how = jo.tag_side_of_meta(data, role)
        print(f'tag side {name}: {side:.4f} m ({how})')
    for label, reason in rejected + rejected1:
        print(f'not used: {label}: {reason}')
    chain = rec.load_chain(urdf)
    try:
        result = jo.fit(chain, offset, observations, spots)
    except jo.FitError as exc:
        print(f'refused: {exc}')
        return EXIT_FAIL
    failures, undetermined, warnings = jo.judge_fit(result, observations, spots)

    def show_reference():
        """Print the reference below the result (it never changes the result or the exit code)."""
        try:
            for line in reference_lines(chain, offset, observations, spots, result):
                print(line)
        except Exception as exc:  # pylint: disable=broad-except
            print(f'low points only: not computed ({exc})')
    # --- the session checks: R seen again and again (the camera), the same spot seen twice (ID 1)
    drifts = []
    if len(r_rows) > 1:
        first = r_rows[0]
        for label, q, camera in r_rows[1:]:
            d = jo.r_drift(chain, offset, first[2], first[1], camera, q, result.rotation)
            drifts.append(d)
            if not d.comparable:  # S3: say it plainly; it does not invalidate the session
                print(f'r_drift {label} / {first[0]}: 未検査(R に着いていない、q の差 {d.note})')
                continue
            print(f'R check {label} against {first[0]}: drift {d.drift_m * 1000:.2f} mm '
                  f'({"ok" if d.ok else "OVER"}); {jo.drift_detail(d, "fitted rotation")}')
    else:
        failures.append('no second observation of R: the camera cannot be checked')
    height_ok = True
    for spot in spots:
        if spot.label in reshots:
            z1 = float((result.rotation @ np.asarray(spot.camera) + result.translation)[2])
            z2 = float((result.rotation @ np.asarray(reshots[spot.label].camera)
                        + result.translation)[2])
            drift, height_ok = jo.height_drift(z1, z2)
            print(f'ID 1 {spot.label} seen again: height changed by {drift * 1000:.2f} mm '
                  f'({"ok" if height_ok else "OVER"})')
    if not reshots:
        failures.append('no second look at an ID 1 spot: the sheet cannot be checked')
    reasons = jo.session_verdict(drifts, height_ok)
    for line in report_lines(result, observations, spots, failures, undetermined, warnings,
                             recorded):
        print(line)
    if reasons:
        print('session INVALID: ' + ', '.join(reasons))
        print('no result is shown')
        show_reference()
        return EXIT_FAIL
    if failures:
        print('result: FAILED (nothing to paste)')
        show_reference()
        return EXIT_FAIL
    new_values = jo.new_zero_offsets(recorded, result, undetermined)
    r_link, t_link = ex.camera_link_pose(
        result.rotation, result.translation, ex.quaternion_to_matrix(optical.quaternion),
        np.asarray(optical.translation))
    text = ex.extrinsics_text(t_link, ex.matrix_to_quaternion(r_link))
    files = (('ID 0 csv', args.csv), ('ID 0 meta', meta_path),
             ('ID 1 csv', args.id1_csv), ('ID 1 meta', id1_meta_path))
    for line in input_lines(meta, meta1, files):
        print(line)
    for line in paste_lines(recorded, result.delta_deg, new_values, undetermined, text):
        print(line)
    print('result: accepted' + (f' (with {len(warnings)} warning)' if warnings else ''))
    show_reference()
    return EXIT_OK


if __name__ == '__main__':
    sys.exit(main(sys.argv[1:]))
