#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Plate manual calibration: the offline side (no ROS, no robot).

    plate_calib_tool.py plan TAG                     what would be measured at a tag
    plate_calib_tool.py simulate TAG [--session S]   run the procedure in the simulator (a dry run of the pipeline)
    plate_calib_tool.py show SESSION                 status, pose and quality of every tag of a session
    plate_calib_tool.py solve SESSION [TAG ...]      solve again from the raw files
    plate_calib_tool.py armmodel SESSION [TAG ...]   URDF vs joint zero offsets on the same raw files (writes nothing)
    plate_calib_tool.py modelcheck SESSION [TAG ...] a probe with EXTRA crossings: where the extra grooves read, URDF vs offsets
    plate_calib_tool.py diff SESSION TAG             what applying the tag would change
    plate_calib_tool.py apply SESSION TAG [--yes]    put the tag's result into the applied file (only that tag)
    plate_calib_tool.py export PLATE                 write the planner table from the applied file

SESSION is a folder name under <ws>/log/apriltag_nav/plate_calib, or a path.
Design record: docs/discussions/plate_manual_calibration/.
"""
import argparse
import os
import sys

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, '..', 'src'))

from apriltag_nav import paths                                   # noqa: E402
from apriltag_nav.plate_calib import plan as pl                  # noqa: E402
from apriltag_nav.plate_calib import procedure as pr             # noqa: E402
from apriltag_nav.plate_calib import sensor, sim                 # noqa: E402
from apriltag_nav.plate_calib import solve as sv                 # noqa: E402
from apriltag_nav.plate_calib import store as st                 # noqa: E402


def map_tags():
    with open(paths.MAP_PATH) as f:
        return yaml.safe_load(f)['tags']


def session_dir(name):
    return name if os.path.isdir(name) or os.sep in name else os.path.join(paths.PLATE_CALIB_DIR, name)


def fmt_pose(p):
    return ('x %+9.2f  y %+9.2f  z %7.2f mm   yaw %+8.3f  roll %+6.3f  pitch %+6.3f deg'
            % (p['x_mm'], p['y_mm'], p['z_mm'], p['yaw_deg'], p['roll_deg'], p['pitch_deg']))


def cmd_plan(a):
    p = pl.plan_for_tag(a.tag, map_tags())
    s = p.stop
    print('tag %d: zone %s, plate %d, stop y %+.0f mm, arm base %.0f mm from the plate centre' %
          (s.tag, s.zone, s.plate, s.stop_y, s.arm_dist))
    print('surface points (plate mm; the first one is found by the stepped descent):')
    for i, (x, y) in enumerate(p.surface):
        arm = s.to_arm([x, y, 0.0])
        print('  %s  (%+7.0f, %+7.0f)   flange reach %4.0f' % (p.surface_step(i), x, y, pl.flange_reach(arm[0], arm[1])))
    print('crossings:')
    for c in p.crossings:
        what = {'ns': 'N-S groove x = %+.0f', 'ew': 'E-W groove y = %+.0f', 'edge': 'short edge y = %+.0f'}[c.kind] % c.feature
        print('  %-8s %-24s from (%+.0f, %+.0f) to (%+.0f, %+.0f)' % (c.step, what, c.a[0], c.a[1], c.b[0], c.b[1]))


def cmd_simulate(a):
    p = pl.plan_for_tag(a.tag, map_tags())
    nom = p.stop.T_plate_arm()
    yaw = np.degrees(np.arctan2(nom[1, 0], nom[0, 0]))
    T = sim.pose_T(nom[0, 3] + 7.0, nom[1, 3] - 12.0, nom[2, 3] - 15.0, yaw + 0.6, 0.3, -0.4)
    model = sensor.SensorModel.from_config()
    # the simulated arm physically has the joint zeros the model says; commands stay in the controller frame
    rig = sim.SimRig(T, model, chain_err=sim.pose_T(12.0, -9.0, 6.0, 0.4), noise_mm=0.01, dq_deg=model.dq_deg)
    d = session_dir(a.session or ('sim_' + st.new_session_name()))
    e2g, _ = pr.neighbour_edge_distance(d, p, map_tags())
    out = pr.run_tag(rig, d, p, model, edge_to_groove_mm=e2g)
    print('SIMULATED (not a measurement).  session folder: %s' % d)
    print('status %s  %s' % (out['status'], out.get('reason', '')))
    if out['status'] == pr.STATUS_DONE:
        print('given  ' + fmt_pose(dict(x_mm=T[0, 3], y_mm=T[1, 3], z_mm=T[2, 3], yaw_deg=yaw + 0.6, roll_deg=0.3, pitch_deg=-0.4)))
        print('solved ' + fmt_pose(out['result']['pose']))
        print('readings %d, moves %d' % (rig.n_reads, rig.n_moves))


def cmd_show(a):
    d = session_dir(a.session)
    tags = st.list_session_tags(d)
    if not tags:
        print('no tag records in %s' % d)
        return 1
    for tag in tags:
        data = st.TagStore(d, tag).read() or {}
        print('tag %d  %-9s attempt %s  %s' % (tag, data.get('status'), data.get('attempt'), data.get('reason') or data.get('note') or ''))
        r = data.get('result')
        if r:
            q = r['quality']
            print('   ' + fmt_pose(r['pose']))
            print('   plane rms %.3f mm (%d points)   groove widths %s (should read %s)   recheck %s mm' % (
                q['plane_rms_mm'], r['plane']['n_points'], q['groove_widths_mm'],
                q.get('groove_widths_expected_mm', 'CAD 30.0'), q['recheck_dz_mm']))
            print('   x from %s; y from %s' % (r.get('x_source', 'the groove centre'), r['y_source']))
            am = r.get('arm_model') or st.URDF_MODEL
            print('   arm model: %s %s%s' % (am.get('name'), [round(float(v), 3) for v in am.get('joint_offsets_deg') or []],
                                         '' if st.same_arm_model(am, sensor.SensorModel.from_config().describe())
                                         else '   ! NOT the current model - run "solve" on this session'))
            b = r.get('beam_check') or {}
            if 'from_height_steps_deg' in b or 'from_wall_ramp_deg' in b:
                print('   beam angle: model %.1f deg; this tag reads %s (height steps) / %s (wall ramp) deg' % (
                    b['model_deg'], b.get('from_height_steps_deg', '-'), b.get('from_wall_ramp_deg', '-')))
            if data.get('front_cam_moved'):
                print('   front_cam moved during the measurement: %s' % data['front_cam_moved'])
            if pr.gate_line(data):
                print('   ' + pr.gate_line(data))
            if pr.drift_line(data):
                print('   ' + pr.drift_line(data))
            for prob in q.get('problems') or []:
                print('   ! ' + prob)


def cmd_solve(a):
    d = session_dir(a.session)
    tags_map = map_tags()
    model = sensor.SensorModel.from_config(dq_deg=None) if a.urdf else sensor.SensorModel.from_config()
    print('arm model: %s' % model.label())
    todo = a.tags or st.list_session_tags(d)
    # stops that measure a groove first, so that the end stops can use their edge-to-groove distance
    plans = sorted([pl.plan_for_tag(t, tags_map) for t in todo], key=lambda p: pl.end_stop_neighbour(p.stop) is not None)
    for p in plans:
        e2g, src = pr.neighbour_edge_distance(d, p, tags_map)
        try:
            out = pr.resolve_tag(d, p, model, edge_to_groove_mm=e2g)
        except sv.SolveError as e:
            print('tag %d: NOT solved: %s' % (p.stop.tag, e))
            continue
        print('tag %d: %s%s' % (p.stop.tag, fmt_pose(out['result']['pose']),
                                '   (edge-to-groove %.2f mm from tag %d)' % (e2g, src) if src else ''))


ARM_BASE_ABOVE_FLOOR_MM = 652.0     # arm base origin above the floor at lift 0 (tf_chain design tz)


def _parse_dq(text):
    """'config' = config/tf/arm_joint_offsets.yaml (also when disabled there),
    or six comma-separated degrees."""
    if text == 'config':
        from apriltag_nav import tf_chain
        return np.asarray(tf_chain.load_joint_offsets(require_enabled=False), dtype=float)
    v = [float(x) for x in text.split(',')]
    if len(v) != 6:
        raise SystemExit('--dq takes "config" or six comma-separated degrees (J1..J6)')
    return np.asarray(v, dtype=float)


def cmd_armmodel(a):
    """The same raw files solved with the planner URDF and with joint zero
    offsets, IN MEMORY (the session files are not touched).  What to read:
    the plane rms (a flat plate must read flat) and the distance between
    consecutive stops of a lane, which the drive record knows independently
    (odom 'traveled', map.yaml spacing).  The 'floor' column takes the lean of
    the 652 mm column between the floor and the arm base out, so that it can
    be compared with a distance driven on the floor.  O-22."""
    d = session_dir(a.session)
    tags_map = map_tags()
    todo = sorted(a.tags or st.list_session_tags(d))
    base = sensor.SensorModel.from_config()
    models = [('URDF', None)] + [('dq %s' % t, _parse_dq(t)) for t in (a.dq or ['config'])]
    plans = {t: pl.plan_for_tag(t, tags_map) for t in todo}
    rows = {t: st.TagStore(d, t).load_rows() for t in todo}
    for label, dq in models:
        model = sensor.SensorModel(beam_angle_deg=base.beam_angle_deg, tip_mm=base.tip_mm, dq_deg=dq)
        print('%s%s' % (label, '' if dq is None else '   J1..J6 %s deg' % np.round(dq, 3).tolist()))
        res = {}
        for t in todo:
            try:
                res[t] = sv.solve_tag(rows[t], plans[t], model, None, sv.LAND_TOL)
            except sv.SolveError as e:
                print('   tag %d: NOT solved: %s' % (t, e))
                continue
            r = res[t]
            w = r['quality']['groove_widths_mm']
            print('   tag %d  %s   plane rms %.2f mm   widths %s' % (
                t, fmt_pose(r['pose']), r['plane']['rms_mm'], ' '.join('%s %.2f' % (k, v) for k, v in w.items())))
        done = [t for t in todo if t in res]
        for t0, t1 in zip(done[:-1], done[1:]):
            s0, s1 = plans[t0].stop, plans[t1].stop
            if s0.zone != s1.zone:
                continue
            p0, p1 = res[t0]['pose'], res[t1]['pose']
            dist = float(np.hypot(p1['x_mm'] - p0['x_mm'], p1['y_mm'] - p0['y_mm']))
            # y of the point on the floor under the arm base: the column leans with the pitch
            # (arm z in the plate frame has the y component sin(yaw) sin(pitch) for R = Rz Ry Rx)
            f0, f1 = [q['y_mm'] - ARM_BASE_ABOVE_FLOOR_MM * np.sin(np.radians(q['yaw_deg'])) * np.sin(np.radians(q['pitch_deg']))
                      for q in (p0, p1)]
            m0, m1 = tags_map[t0], tags_map[t1]
            print('   %d -> %d   arm base %.1f mm   along the lane at floor level %.1f mm   map.yaml tag spacing %.1f mm' % (
                t0, t1, dist, abs(f1 - f0), float(np.hypot(m1['x'] - m0['x'], m1['y'] - m0['y'])) * 1000.0))


def cmd_modelcheck(a):
    """A groove probe that carried EXTRA crossings (plugin EXTRA = [...]): where
    each extra groove reads in the plate frame, through the pose solved from
    the probe's own standard crossings - with the planner URDF and with joint
    zero offsets.  A right arm model reads every extra groove where the plate
    has it.  In memory; the session files are not touched.  O-22."""
    from apriltag_nav.plate_calib import probe as pb
    d = session_dir(a.session)
    todo = sorted(a.tags or st.list_session_tags(d))
    base = sensor.SensorModel.from_config()
    models = [('URDF', None)] + [('dq %s' % t, _parse_dq(t)) for t in (a.dq or ['config'])]
    tags_map = map_tags()
    for t in todo:
        store = st.TagStore(d, t)
        extra = ((store.read() or {}).get('probe_settings') or {}).get('extra') or []
        if not extra:
            print('tag %d: this probe carried no extra crossings' % t)
            continue
        plan = pl.plan_for_tag(t, tags_map)
        plan.crossings += [pl.Crossing(e['step'], e['kind'], e['feature_mm'], e['a'], e['b']) for e in extra]
        rows = store.load_rows()
        print('tag %d' % t)
        for label, dq in models:
            model = sensor.SensorModel(beam_angle_deg=base.beam_angle_deg, tip_mm=base.tip_mm, dq_deg=dq)
            try:
                mc = pb.model_check(rows, plan, model)
            except sv.SolveError as e:
                mc = dict(error=str(e))
            for line in pb.model_check_lines(mc, ' [%s%s]' % (label, '' if dq is None else ' ' + str(np.round(dq, 3).tolist()))):
                print('   ' + line)


def _result(a):
    data = st.TagStore(session_dir(a.session), a.tag).read() or {}
    if data.get('status') != pr.STATUS_DONE or not data.get('result'):
        raise SystemExit('tag %d in %s has no finished result (status %s)' % (a.tag, a.session, data.get('status')))
    return data['result']


def cmd_diff(a):
    r = _result(a)
    diff = st.diff_applied(r['plate'], r)
    print('new   ' + fmt_pose(r['pose']))
    if diff is None:
        print('tag %d is not in the applied file of plate %d yet' % (a.tag, r['plate']))
        return
    for k in st.POSE_KEYS:
        print('   %-9s %12.4f -> %12.4f   (%+.4f)' % (k, diff[k][0], diff[k][1], diff[k][2]))


def cmd_apply(a):
    r = _result(a)
    cur = sensor.SensorModel.from_config().describe()
    if not st.same_arm_model(r.get('arm_model'), cur):
        raise SystemExit('tag %d was solved with arm model %s, the current one is %s - run "solve %s %d" first'
                         % (a.tag, r.get('arm_model') or st.URDF_MODEL, cur, a.session, a.tag))
    cmd_diff(a)
    if not a.yes:
        if input('apply tag %d to plate %d? [y/N] ' % (a.tag, r['plate'])).strip().lower() != 'y':
            print('not applied')
            return 1
    name = os.path.basename(os.path.normpath(session_dir(a.session)))
    try:
        st.apply_result(r['plate'], r, name)
    except ValueError as e:
        raise SystemExit(str(e))
    out, n = st.export_planner_csv(r['plate'])
    print('applied -> %s\nplanner table (%d tags) -> %s' % (st.applied_path(r['plate']), n, out))
    print('the joint paths of this tag must be regenerated by the planner from the new table')
    print('arm model of the table: %s - the planner must build the joint rows with the same joint zero offsets '
          '(row = IK_urdf(target) - dq)' % sensor.SensorModel.from_config().label())


def cmd_export(a):
    out, n = st.export_planner_csv(a.plate)
    print('%d tags -> %s' % (n, out))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd')
    s = sub.add_parser('plan'); s.add_argument('tag', type=int); s.set_defaults(fn=cmd_plan)
    s = sub.add_parser('simulate'); s.add_argument('tag', type=int); s.add_argument('--session'); s.set_defaults(fn=cmd_simulate)
    s = sub.add_parser('show'); s.add_argument('session'); s.set_defaults(fn=cmd_show)
    s = sub.add_parser('solve'); s.add_argument('session'); s.add_argument('tags', nargs='*', type=int)
    s.add_argument('--urdf', action='store_true', help='solve with the planner URDF alone (no joint zero offsets); analysis only')
    s.set_defaults(fn=cmd_solve)
    s = sub.add_parser('armmodel'); s.add_argument('session'); s.add_argument('tags', nargs='*', type=int)
    s.add_argument('--dq', action='append', help='"config" (default) or six comma-separated degrees; repeatable')
    s.set_defaults(fn=cmd_armmodel)
    s = sub.add_parser('modelcheck'); s.add_argument('session'); s.add_argument('tags', nargs='*', type=int)
    s.add_argument('--dq', action='append', help='"config" (default) or six comma-separated degrees; repeatable')
    s.set_defaults(fn=cmd_modelcheck)
    s = sub.add_parser('diff'); s.add_argument('session'); s.add_argument('tag', type=int); s.set_defaults(fn=cmd_diff)
    s = sub.add_parser('apply'); s.add_argument('session'); s.add_argument('tag', type=int)
    s.add_argument('--yes', action='store_true'); s.set_defaults(fn=cmd_apply)
    s = sub.add_parser('export'); s.add_argument('plate', type=int); s.set_defaults(fn=cmd_export)
    a = ap.parse_args()
    if not a.cmd:
        ap.print_help()
        return 2
    return a.fn(a) or 0


if __name__ == '__main__':
    sys.exit(main())
