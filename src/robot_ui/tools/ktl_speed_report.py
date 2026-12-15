#!/usr/bin/env python3
"""KTL item 3 (top speed): a run's drive log in, the speed graph + a report
page out.

    source devel/setup.bash
    python3 src/robot_ui/tools/ktl_speed_report.py                    # the newest run
    python3 src/robot_ui/tools/ktl_speed_report.py 20261210_203929    # that run (id / file name / path)
    python3 src/robot_ui/tools/ktl_speed_report.py --all              # every run of speed_runs.csv

Reads the run's time series (log/apriltag_nav/ktl_test/speed/<ts>_v<speed>.csv,
written by mobile_node every 20 ms: command, MEASURED speed = odometry
distance / time, distance) and its row of speed_runs.csv. Prints the drive
log (every 0.5 s, `*` = measured speed at or above the goal) and writes
results/ktl_test/<ts>_v<speed>_speed/report.html: measured peak against the
1 m/s goal, the speed-over-time graph with the interval at or above the goal
shaded, the run summary, the drive log, plus a copy of the full time series
(drive_log.csv). In a browser on the LAN: http://<robot>:8080/ktl/. The test
script writes the same report when a run ends. Owns no device and needs no
running stack.
"""

import argparse
import os
import sys

from robot_ui import ktl_report as R


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('run', nargs='?', default=None, help='run id, time-series file name or path (default: newest)')
    ap.add_argument('--goal', type=float, default=1.0, help='the speed to reach, m/s (1.0)')
    ap.add_argument('--runs-csv', default=None, help='speed_runs.csv (default: the test record)')
    ap.add_argument('--all', action='store_true', help='one report per run of speed_runs.csv')
    ap.add_argument('--quiet', action='store_true', help='do not print the drive log')
    a = ap.parse_args()
    say = (lambda *_: None) if a.quiet else print
    try:
        if a.all:
            for r in R.read_speed_runs(a.runs_csv):
                if r.get('log') and os.path.isfile(r['log']):
                    res = R.speed_report(r['log'], a.runs_csv, a.goal, log=lambda *_: None)
                    st = res['stats']
                    print(f"{res['session']}: peak {st['v_peak']:.3f} m/s -> "
                          f"{'reached' if st['reached'] else 'not reached'}  {res['out']}")
        else:
            res = R.speed_report(a.run, a.runs_csv, a.goal, log=say)
            if a.quiet:
                print(res['out'])
    except R.ReportError as e:
        print(f'no report: {e}')
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
