#!/usr/bin/env python3
"""KTL item 2 (localization): front_cam photos in, the mean distance + a
report page out.

    source devel/setup.bash
    python3 src/robot_ui/tools/ktl_loc_report.py              # newest item 2 run under results/ktl_test
    python3 src/robot_ui/tools/ktl_loc_report.py <folder>     # that run's photos

Every photo (`t03_tag105.png`: third stop, commanded tag 105) is measured
again from its pixels the way robot_camera_node measures a frame — detect
the floor tags, undo the lens distortion and the camera's calibrated tilt,
take the tag nearest the lens nadir: its id is where the robot recognises
itself to be, its centre's floor offset from the nadir is the value. The
camera's intrinsics are read from `camera.yaml` beside the photos (the test
writes it; `--camera-yaml` for another file). Result = mean distance over
the tags; pass = <= 10 mm AND every recognised id = the commanded one.

`report.html` + `report_values.csv` are written beside the photos;
results/ktl_test/index.html lists every report. In a browser on the LAN:
http://<robot>:8080/ktl/. The test itself writes the same report when it
ends. Owns no device and needs no running stack.
"""

import argparse
import sys

from robot_ui import ktl_report as R


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('inputs', nargs='*', help='a run folder or photo files (default: the newest run)')
    ap.add_argument('--limit', type=float, default=10.0, help='pass limit, mm (10)')
    ap.add_argument('--camera-yaml', default=None, help='camera model file (default: camera.yaml beside the photos)')
    ap.add_argument('--out', default=None, help='report path (default: report.html beside the photos)')
    a = ap.parse_args()
    try:
        R.loc_report(a.inputs, a.limit, a.camera_yaml, a.out)
    except R.ReportError as e:
        print(f'no report: {e}')
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
