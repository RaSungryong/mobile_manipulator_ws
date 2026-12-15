#!/usr/bin/env python3
"""KTL item 1 (TCP repeatability after transfer): photos in, deviation + a
report page out.

    source devel/setup.bash
    python3 src/robot_ui/tools/ktl_tcp_report.py                 # newest item 1 run under results/ktl_test
    python3 src/robot_ui/tools/ktl_tcp_report.py <folder>        # that run's photos
    python3 src/robot_ui/tools/ktl_tcp_report.py a.png b.png ... # any hand_cam photos

Every photo is measured again from its pixels (robot_ui.ktl_report — it does
not read the numbers the test wrote) and `report.html` + `report_values.csv`
are written beside the photos; results/ktl_test/index.html lists every
report. In a browser on the LAN: http://<robot>:8080/ktl/ (robot_ui_web_node
serves that folder). The test itself writes the same report when it ends.

Which photo belongs to which point / stop is read from the file name the
test gives (`v03_tag106_P1.png`); other names are grouped by the tag id seen.
Owns no device and needs no running stack.
"""

import argparse
import sys

from robot_ui import ktl_report as R


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('inputs', nargs='*', help='a run folder or photo files (default: the newest run)')
    ap.add_argument('--tag-size', type=float, default=0.060, help='side of the fixed tags, m (0.060)')
    ap.add_argument('--limit', type=float, default=10.0, help='pass limit, mm (10)')
    ap.add_argument('--markers', default=None, help='point:tag id pairs, e.g. P1:25,P2:26')
    ap.add_argument('--camera', default='hand_cam')
    ap.add_argument('--k', default=None, help='fx,fy,cx,cy instead of the robot.yaml calibration')
    ap.add_argument('--out', default=None, help='report path (default: report.html beside the photos)')
    a = ap.parse_args()
    markers = None
    if a.markers:
        markers = {k: int(v) for k, v in (x.split(':') for x in a.markers.split(','))}
    try:
        R.tcp_report(a.inputs, a.tag_size, a.limit, markers, a.camera, a.k, a.out)
    except R.ReportError as e:
        print(f'no report: {e}')
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
