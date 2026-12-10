#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Plate manual calibration: the offline side (no ROS, no robot).

    plate_calib_tool.py plan TAG                     what would be measured at a tag
    plate_calib_tool.py simulate TAG [--session S]   run the procedure in the simulator (a dry run of the pipeline)
    plate_calib_tool.py show SESSION                 status, pose and quality of every tag of a session
    plate_calib_tool.py solve SESSION [TAG ...]      solve again from the raw files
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
    rig = sim.SimRig(T, model, chain_err=sim.pose_T(12.0, -9.0, 6.0, 0.4), noise_mm=0.01)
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
            b = r.get('beam_check') or {}
            if 'from_height_steps_deg' in b or 'from_wall_ramp_deg' in b:
                print('   beam angle: model %.1f deg; this tag reads %s (height steps) / %s (wall ramp) deg' % (
                    b['model_deg'], b.get('from_height_steps_deg', '-'), b.get('from_wall_ramp_deg', '-')))
            if data.get('front_cam_moved'):
                print('   front_cam moved during the measurement: %s' % data['front_cam_moved'])
            for prob in q.get('problems') or []:
                print('   ! ' + prob)


def cmd_solve(a):
    d = session_dir(a.session)
    tags_map = map_tags()
    model = sensor.SensorModel.from_config()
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
    cmd_diff(a)
    if not a.yes:
        if input('apply tag %d to plate %d? [y/N] ' % (a.tag, r['plate'])).strip().lower() != 'y':
            print('not applied')
            return 1
    name = os.path.basename(os.path.normpath(session_dir(a.session)))
    st.apply_result(r['plate'], r, name)
    out, n = st.export_planner_csv(r['plate'])
    print('applied -> %s\nplanner table (%d tags) -> %s' % (st.applied_path(r['plate']), n, out))
    print('the joint paths of this tag must be regenerated by the planner from the new table')


def cmd_export(a):
    out, n = st.export_planner_csv(a.plate)
    print('%d tags -> %s' % (n, out))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    sub = ap.add_subparsers(dest='cmd')
    s = sub.add_parser('plan'); s.add_argument('tag', type=int); s.set_defaults(fn=cmd_plan)
    s = sub.add_parser('simulate'); s.add_argument('tag', type=int); s.add_argument('--session'); s.set_defaults(fn=cmd_simulate)
    s = sub.add_parser('show'); s.add_argument('session'); s.set_defaults(fn=cmd_show)
    s = sub.add_parser('solve'); s.add_argument('session'); s.add_argument('tags', nargs='*', type=int); s.set_defaults(fn=cmd_solve)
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
