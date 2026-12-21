# -*- coding: utf-8 -*-
"""Records of the plate calibration (D-31 .. D-33).

    <ws>/log/apriltag_nav/plate_calib/<session>/tag<id>_raw.csv   every reading, appended as it is taken
    <ws>/log/apriltag_nav/plate_calib/<session>/tag<id>.yaml      progress + the solved result of that tag
    <pkg>/config/plate_calib_plate<N>.yaml                        the APPLIED values, one entry per tag
    <ws>/docs/plate<N>_calib_arm_base_poses.csv                   the table for the path planner

One file pair per tag, so a failed or interrupted tag never touches another
tag's records.  Raw files are never overwritten: a tag that is started over
in the same session keeps its earlier files as tag<id>_raw_attempt<n>.csv and
tag<id>_attempt<n>.yaml.
Applying a tag replaces ONLY that tag's entry in the applied file and keeps
what it replaced in the entry's `history`.
"""
import collections
import csv
import datetime
import os

import yaml

DONE_PHASE = '__done__'
START_PHASE = '__start__'
RAW_COLUMNS = ['attempt', 'step', 'phase', 'seq', 'tau', 'px', 'py', 'tx', 'ty', 'tz',
               'j1', 'j2', 'j3', 'j4', 'j5', 'j6', 'raw', 'side', 'stamp', 'note']
#   step   s00.. (surface points), x_ns_lo / x_ns_hi / x_ew / x_edge (crossings), recheck
#   phase  descent | settle | surface | skipped | coarse | fine | recheck | __start__ / __done__ (a step begins / is complete)
#   tau    mm along a crossing            px py  nominal plate target (mm)
#   tx ty tz  commanded tip position in the arm base frame (mm)
#   j1..j6 joint angles (deg) at the reading   raw  sensor value (mm, blank = out of range)   side ok | far | near
POSE_KEYS = ('x_mm', 'y_mm', 'z_mm', 'yaw_deg', 'roll_deg', 'pitch_deg')
DQ_COLUMNS = ['dq_j%d_deg' % k for k in range(1, 7)]
PLANNER_POSE_COLUMNS = collections.OrderedDict((k, 'arm_base_' + k) for k in POSE_KEYS)
PLANNER_COLUMNS = ['plate', 'tag_id', 'zone'] + list(PLANNER_POSE_COLUMNS.values()) + [
                   'lift_mm', 'arm_model'] + DQ_COLUMNS + [
                   'fit_rms_mm', 'groove_width_err_mm', 'y_source', 'measured_at', 'session']
#   The planner table (and ONLY it) names the pose arm_base_x_mm .. arm_base_pitch_deg: those are the names in
#   the document sent to the planner side on 2026-12-17 (docs/discussions/07_planner_handoff_kr.md, D-41), where
#   the path files are asked to carry the same columns.  Results and the applied file keep POSE_KEYS.
#   arm_model + dq_j1..j6: the arm model the pose was solved with (sensor.SensorModel.describe()).  The
#   pose is only right for joint paths built with the SAME model: joint row = IK_urdf(target) - dq.
URDF_MODEL = dict(name='urdf', joint_offsets_deg=[0.0] * 6)


def same_arm_model(a, b, tol=1e-4):
    """Two describe() dicts name the same arm model (None = a result from before
    results carried one = the planner URDF with nominal zeros)."""
    da = (a or URDF_MODEL).get('joint_offsets_deg') or [0.0] * 6
    db = (b or URDF_MODEL).get('joint_offsets_deg') or [0.0] * 6
    return len(da) == len(db) and all(abs(float(x) - float(y)) <= tol for x, y in zip(da, db))


def now_stamp():
    return datetime.datetime.now().strftime('%Y-%m-%d %H:%M:%S')


def new_session_name():
    return datetime.datetime.now().strftime('%Y%m%d_%H%M%S')


def default_root():
    from apriltag_nav import paths
    return paths.PLATE_CALIB_DIR


def applied_path(plate):
    from apriltag_nav import paths
    return paths.plate_calib_applied_path(plate)


def planner_csv_path(plate):
    from apriltag_nav import paths
    return paths.plate_calib_planner_csv_path(plate)


def _write_yaml(path, data):
    d = os.path.dirname(path)
    if d and not os.path.isdir(d):
        os.makedirs(d)
    tmp = path + '.tmp'
    with open(tmp, 'w') as f:
        yaml.safe_dump(data, f, default_flow_style=None, sort_keys=False, allow_unicode=True, width=120)
        f.flush()
        os.fsync(f.fileno())
    os.replace(tmp, path)


def _read_yaml(path):
    if not os.path.isfile(path):
        return None
    with open(path) as f:
        return yaml.safe_load(f)


def _num(s):
    return None if s in ('', None) else float(s)


class TagStore(object):
    """The two files of one tag in one session."""

    def __init__(self, session_dir, tag):
        self.session_dir = session_dir
        self.session = os.path.basename(os.path.normpath(session_dir))
        self.tag = int(tag)
        self.raw_path = os.path.join(session_dir, 'tag%d_raw.csv' % self.tag)
        self.yaml_path = os.path.join(session_dir, 'tag%d.yaml' % self.tag)
        self._seq = None

    # ---- raw rows
    def append(self, attempt, step, phase, joints=None, raw=None, side='', tau=None, plate_xy=None,
               target=None, note=''):
        """Append one row and flush it to disk.  Returns the row as load_rows() gives it."""
        if not os.path.isdir(self.session_dir):
            os.makedirs(self.session_dir)
        if self._seq is None:
            self._seq = self._last_seq()
        self._seq += 1
        fmt = lambda v, p: '' if v is None else ('%.' + str(p) + 'f') % float(v)
        j = list(joints) if joints is not None else [None] * 6
        row = [attempt, step, phase, self._seq, fmt(tau, 3),
               fmt(plate_xy[0] if plate_xy else None, 2), fmt(plate_xy[1] if plate_xy else None, 2),
               fmt(target[0] if target is not None else None, 3), fmt(target[1] if target is not None else None, 3),
               fmt(target[2] if target is not None else None, 3)]
        row += [fmt(v, 5) for v in j] + [fmt(raw, 4), side, now_stamp(), note]
        new = not os.path.isfile(self.raw_path)
        with open(self.raw_path, 'a', newline='') as f:
            w = csv.writer(f)
            if new:
                w.writerow(RAW_COLUMNS)
            w.writerow(row)
            f.flush()
            os.fsync(f.fileno())
        return self._parse(dict(zip(RAW_COLUMNS, [str(v) for v in row])))

    def mark_start(self, attempt, step):
        self.append(attempt, step, START_PHASE)

    def mark_done(self, attempt, step):
        self.append(attempt, step, DONE_PHASE)

    def _last_seq(self):
        if not os.path.isfile(self.raw_path):
            return 0
        with open(self.raw_path, newline='') as f:
            seqs = [int(r['seq']) for r in csv.DictReader(f) if r.get('seq')]
        return max(seqs) if seqs else 0

    @staticmethod
    def _parse(r):
        joints = [_num(r['j%d' % k]) for k in range(1, 7)]
        return dict(attempt=int(r['attempt']), step=r['step'], phase=r['phase'], seq=int(r['seq']),
                    tau=_num(r['tau']), px=_num(r['px']), py=_num(r['py']),
                    target=None if r['tx'] == '' else [_num(r['tx']), _num(r['ty']), _num(r['tz'])],
                    joints=None if joints[0] is None else joints,
                    raw=_num(r['raw']), side=r['side'], stamp=r['stamp'], note=r.get('note', ''))

    def _all_rows(self, path=None):
        path = path or self.raw_path
        if not os.path.isfile(path):
            return []
        with open(path, newline='') as f:
            return [self._parse(r) for r in csv.DictReader(f)]

    def done_steps(self, attempt=None):
        rows = self._all_rows()
        if attempt is None:
            attempt = max([r['attempt'] for r in rows]) if rows else 0
        return [r['step'] for r in rows if r['phase'] == DONE_PHASE and r['attempt'] == attempt]

    def load_rows(self, attempt=None, only_done=True):
        """Reading rows of one attempt (default: the newest).  only_done keeps
        the rows of COMPLETED steps, and of a step measured twice only the
        rows after its previous completion - so a step that was interrupted
        and redone contributes one clean set."""
        rows = self._all_rows()
        if not rows:
            return []
        if attempt is None:
            attempt = max(r['attempt'] for r in rows)
        rows = [r for r in rows if r['attempt'] == attempt]
        if not only_done:
            return [r for r in rows if r['phase'] not in (DONE_PHASE, START_PHASE)]
        out, pending = [], {}
        for r in rows:
            if r['phase'] == START_PHASE:
                pending[r['step']] = []          # an interrupted earlier try of this step is dropped
            elif r['phase'] == DONE_PHASE:
                out = [x for x in out if x['step'] != r['step']] + pending.pop(r['step'], [])
            else:
                pending.setdefault(r['step'], []).append(r)
        return sorted(out, key=lambda x: x['seq'])

    def archive(self, attempt):
        """Set the tag's current files aside (the tag is started over or measured
        again): tag<id>_raw_attempt<n>.csv and tag<id>_attempt<n>.yaml.  Nothing
        is deleted.  Returns the raw file's new name, or None when there was none."""
        n = int(attempt)
        while os.path.exists(os.path.join(self.session_dir, 'tag%d_raw_attempt%d.csv' % (self.tag, n))) or \
                os.path.exists(os.path.join(self.session_dir, 'tag%d_attempt%d.yaml' % (self.tag, n))):
            n += 1
        dst = None
        if os.path.isfile(self.yaml_path):
            os.rename(self.yaml_path, os.path.join(self.session_dir, 'tag%d_attempt%d.yaml' % (self.tag, n)))
        if os.path.isfile(self.raw_path):
            dst = os.path.join(self.session_dir, 'tag%d_raw_attempt%d.csv' % (self.tag, n))
            os.rename(self.raw_path, dst)
        self._seq = None
        return dst

    # ---- progress + result (one yaml)
    def read(self):
        return _read_yaml(self.yaml_path)

    def write(self, data):
        _write_yaml(self.yaml_path, data)

    def update(self, **kw):
        data = self.read() or dict(tag=self.tag, session=self.session)
        data.update(kw)
        data['updated_at'] = now_stamp()
        self.write(data)
        return data


def list_session_tags(session_dir):
    out = []
    if os.path.isdir(session_dir):
        for name in os.listdir(session_dir):
            if name.startswith('tag') and name.endswith('.yaml') and name[3:-5].isdigit():
                out.append(int(name[3:-5]))
    return sorted(out)


# ------------------------------------------------------------- applied file
def load_applied(plate, path=None):
    data = _read_yaml(path or applied_path(plate))
    if not data:
        data = dict(plate=int(plate), frame='arm base in the plate frame (origin = plate top centre, +x east, '
                    '+y north, +z up); mm, deg; R = Rz(yaw) Ry(pitch) Rx(roll)', tags={})
    data.setdefault('tags', {})
    return data


def _entry_from_result(result, session):
    q = result.get('quality', {})
    e = {k: result['pose'][k] for k in POSE_KEYS}
    e.update(zone=result.get('zone'), lift_mm=result.get('lift_mm', 0.0),
             fit_rms_mm=q.get('plane_rms_mm'), groove_width_err_mm=q.get('groove_width_err_mm'),
             y_source=result.get('y_source'), measured_at=result.get('measured_at'), session=session,
             arm_model=dict(result.get('arm_model') or URDF_MODEL))
    return e


def diff_applied(plate, result, path=None):
    """What applying `result` would change: {key: (old, new, new - old)} or None when the tag is new."""
    cur = load_applied(plate, path)['tags'].get(int(result['tag']))
    if cur is None:
        return None
    out = {}
    for k in POSE_KEYS:
        d = result['pose'][k] - cur[k]
        if k == 'yaw_deg':
            d = (d + 180.0) % 360.0 - 180.0
        out[k] = (cur[k], result['pose'][k], round(d, 4))
    return out


def apply_result(plate, result, session, path=None):
    """Put one tag's result into the applied file (D-33): only that tag's
    entry changes, and what it replaces goes into the entry's history."""
    path = path or applied_path(plate)
    data = load_applied(plate, path)
    tag = int(result['tag'])
    if int(result.get('plate', plate)) != int(plate):
        raise ValueError('tag %d was measured on plate %s, not plate %s' % (tag, result.get('plate'), plate))
    others = {t: e.get('arm_model') for t, e in data['tags'].items() if t != tag}
    mixed = sorted(t for t, m in others.items() if not same_arm_model(m, result.get('arm_model')))
    if mixed:
        # one applied file = one arm model: the planner builds every path of the plate with one model
        raise ValueError('tag %d was solved with another arm model than tags %s already in %s - solve them again '
                         'with the current model first' % (tag, mixed, os.path.basename(path)))
    new = _entry_from_result(result, session)
    new['applied_at'] = now_stamp()
    old = data['tags'].get(tag)
    history = []
    if old is not None:
        history = list(old.get('history') or [])
        prev = {k: v for k, v in old.items() if k != 'history'}
        prev['replaced_at'] = new['applied_at']
        history.insert(0, prev)
    new['history'] = history
    data['tags'][tag] = new
    data['tags'] = {k: data['tags'][k] for k in sorted(data['tags'])}
    data['updated_at'] = new['applied_at']
    _write_yaml(path, data)
    return new


def export_planner_csv(plate, applied=None, out=None):
    """The table for the path planner (D-29), from the applied file. One row per tag."""
    data = load_applied(plate, applied)
    out = out or planner_csv_path(plate)
    d = os.path.dirname(out)
    if d and not os.path.isdir(d):
        os.makedirs(d)
    with open(out, 'w', newline='') as f:
        w = csv.DictWriter(f, fieldnames=PLANNER_COLUMNS)
        w.writeheader()
        for tag in sorted(data['tags']):
            e = data['tags'][tag]
            row = dict(plate=int(plate), tag_id=tag)
            row.update({k: e.get(k) for k in PLANNER_COLUMNS if k not in ('plate', 'tag_id')})
            row.update({col: e.get(key) for key, col in PLANNER_POSE_COLUMNS.items()})
            am = e.get('arm_model') or URDF_MODEL
            row['arm_model'] = am.get('name')
            row.update(dict(zip(DQ_COLUMNS, am.get('joint_offsets_deg') or [0.0] * 6)))
            w.writerow(row)
    return out, len(data['tags'])
