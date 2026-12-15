"""KTL test reports: photos in, the item's value and one self-contained
report page out (robot_ui.ktl_report).

Two reports, one per item that is measured with a camera:

  tcp_report()  item 1, TCP repeatability after transfer — hand_cam photos of
                the fixed tag under each taught point.
  loc_report()  item 2, localization — front_cam photos of the floor tag the
                base stopped on.

Neither reads the numbers the test wrote. Every saved frame (the driver's RAW
image) is measured again from its pixels with the detector the stack runs
(dt_apriltags, tag36h11) and the same camera model: hand_cam = undistorted
with robot.yaml intrinsics_override, tag centre from the tag's side length;
front_cam = the ground-plane correction of robot_camera_node
(apriltag_nav.ground_plane: distortion, calibrated tilt, lens height), so
the value is the tag centre's floor offset from the lens nadir — the
crosshair of the overlay. front_cam's intrinsics come from its CameraInfo,
which is not on disk, so the test stores them beside the photos
(camera.yaml, front_cam_model()).

Output beside the photos: report.html (verdict, table, scatter against the
limit, every photo with the detected tag drawn on it; inline SVG + base64
JPEG, no network needed) and report_values.csv; results/ktl_test/index.html
lists every report, and robot_ui_web_node serves that folder as /ktl/.

  speed_report() item 3, top speed — no photo: the run's time series (odometry
                distance / time per 20 ms) as a speed graph against the 1 m/s
                goal, the summary and the drive log.
When the run's own record exists (log/apriltag_nav/ktl_test/<same name>/)
each photo's logged value is shown beside the re-measured one — the test
took the median of 15 live frames, a report one saved frame.

Owns no device, needs no running stack (front_cam_model() apart).
"""

import base64
import csv
import glob
import html
import math
import os
import re
import time

import cv2
import numpy as np
import yaml

from apriltag_nav import camera_intrinsics as CI
from apriltag_nav import paths

IMAGE_ROOT = os.path.join(paths.RESULTS_DIR, 'ktl_test')
RECORD_ROOT = paths.KTL_TEST_DIR
DEFAULT_MARKERS = {'P1': 25, 'P2': 26}
NAME_RE = re.compile(r'v(\d+)_tag(\d+)_([A-Za-z]\w*?)\.(png|jpg|jpeg)$', re.IGNORECASE)
LOC_NAME_RE = re.compile(r't(\d+)_tag(\d+)\.(png|jpg|jpeg)$', re.IGNORECASE)
TCP_SUFFIX = '_tcp_repeatability'
LOC_SUFFIX = '_localization'


# ---------------------------------------------------------------- measure

def newest_run(suffix='', root=None):
    """Newest folder with photos under results/ktl_test whose name ends in
    `suffix` (TCP_SUFFIX / LOC_SUFFIX; '' = any)."""
    root = root or IMAGE_ROOT
    dirs = [d for d in glob.glob(os.path.join(root, '*' + suffix)) if os.path.isdir(d)
            and glob.glob(os.path.join(d, '*.png'))]
    return max(dirs, key=os.path.getmtime) if dirs else None


def collect_files(args):
    files = []
    for a in args:
        if os.path.isdir(a):
            for ext in ('png', 'jpg', 'jpeg'):
                files += glob.glob(os.path.join(a, '*.' + ext))
        else:
            files.append(a)
    return sorted(f for f in files if not os.path.basename(f).startswith('report'))


class ReportError(Exception):
    """The report cannot be made; the message says what is missing."""


def camera_model(camera, k_arg, shape):
    """(K 3x3, rectifier | None, text). The override of robot.yaml when the
    frame has its size, else --k fx,fy,cx,cy."""
    if k_arg:
        fx, fy, cx, cy = [float(v) for v in k_arg.split(',')]
        return np.array([[fx, 0, cx], [0, fy, cy], [0, 0, 1.0]]), None, '--k (no undistortion)'
    o = CI.intrinsics_override(camera)
    if o is None:
        raise ReportError(f'robot.yaml has no intrinsics_override for {camera}: give --k fx,fy,cx,cy')
    size = tuple(int(v) for v in o.image_size)
    if (shape[1], shape[0]) != size:
        raise ReportError(f'the photos are {shape[1]}x{shape[0]}, the {camera} calibration is for '
                         f'{size[0]}x{size[1]}: give --k fx,fy,cx,cy')
    rect = CI.Rectifier(o.K, o.D, size) if o.has_distortion else None
    return np.asarray(o.K, dtype=float).reshape(3, 3), rect, f'robot.yaml intrinsics_override.{camera}'


def measure(files, tag_size_m, markers, camera='hand_cam', k_arg=None):
    """One dict per photo: file, visit, stop, point, tag_id, x_mm, y_mm,
    range_mm, corners (rectified px), image (rectified BGR), note."""
    from dt_apriltags import Detector
    det = Detector(families='tag36h11', quad_decimate=1.0)
    rows = []
    K = rect = src = None
    for f in files:
        img = cv2.imread(f)
        m = NAME_RE.search(os.path.basename(f))
        row = {'file': f, 'name': os.path.basename(f),
               'visit': int(m.group(1)) if m else None,
               'stop': int(m.group(2)) if m else None,
               'point': m.group(3) if m else None,
               'tag_id': None, 'x_mm': None, 'y_mm': None, 'range_mm': None,
               'corners': None, 'image': None, 'note': ''}
        rows.append(row)
        if img is None:
            row['note'] = '파일을 읽지 못함'
            continue
        if K is None:
            K, rect, src = camera_model(camera, k_arg, img.shape)
        if rect is not None:
            try:
                img = rect.rectify(img)
            except ValueError as e:
                row['note'] = str(e)
                continue
        row['image'] = img
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        dets = det.detect(gray, estimate_tag_pose=True,
                          camera_params=(K[0, 0], K[1, 1], K[0, 2], K[1, 2]), tag_size=tag_size_m)
        if not dets:
            row['note'] = '태그가 검출되지 않음'
            continue
        want = markers.get(row['point']) if row['point'] else None
        if want is not None:
            hit = [d for d in dets if int(d.tag_id) == int(want)]
            if not hit:
                row['note'] = f"{want}번 태그가 없음 (보이는 태그: {sorted(int(d.tag_id) for d in dets)})"
                continue
            d = hit[0]
        else:                       # unknown name: the tag nearest the image centre
            d = min(dets, key=lambda q: math.hypot(q.center[0] - K[0, 2], q.center[1] - K[1, 2]))
        t = np.asarray(d.pose_t, dtype=float).ravel() * 1000.0
        row.update(tag_id=int(d.tag_id), x_mm=float(t[0]), y_mm=float(t[1]), range_mm=float(t[2]),
                   corners=np.asarray(d.corners, dtype=float), center=np.asarray(d.center, dtype=float))
        if row['point'] is None:
            back = {v: k for k, v in markers.items()}
            row['point'] = back.get(int(d.tag_id), f'tag{int(d.tag_id)}')
    return rows, K, src


def stats(rows, limit_mm):
    """Per point: pooled deviation (the pass ingredient), per stop, between
    stops. Adds dx_mm / dy_mm / l_mm (from the point's mean) to each used row."""
    used = [r for r in rows if r['x_mm'] is not None]
    points = []
    for name in sorted({r['point'] for r in used}):
        g = [r for r in used if r['point'] == name]
        xy = np.array([[r['x_mm'], r['y_mm']] for r in g])
        c = xy.mean(axis=0)
        l = np.hypot(*(xy - c).T)
        for r, d, li in zip(g, xy - c, l):
            r['dx_mm'], r['dy_mm'], r['l_mm'] = float(d[0]), float(d[1]), float(li)
        per_stop = []
        for s in sorted({r['stop'] for r in g if r['stop'] is not None}, reverse=True):
            sx = np.array([[r['x_mm'], r['y_mm']] for r in g if r['stop'] == s])
            sc = sx.mean(axis=0)
            per_stop.append({'stop': s, 'n': len(sx), 'mean': sc,
                             'l_bar': float(np.hypot(*(sx - sc).T).mean())})
        between = (float(np.hypot(*(per_stop[0]['mean'] - per_stop[1]['mean'])))
                   if len(per_stop) == 2 else None)
        points.append({'point': name, 'tag_id': g[0]['tag_id'], 'n': len(g), 'mean': c,
                       'l_bar': float(l.mean()), 'l_max': float(l.max()),
                       'range_mm': float(np.mean([r['range_mm'] for r in g])),
                       'per_stop': per_stop, 'between': between})
    value = float(np.mean([p['l_bar'] for p in points])) if points else None
    return {'points': points, 'value': value, 'limit': float(limit_mm),
            'passed': (value is not None and value <= limit_mm),
            'n_used': len(used), 'n_total': len(rows)}


def recorded_values(session):
    """{image name: (x_mm, y_mm)} and the summary value from the test's own
    record, when it exists."""
    d = os.path.join(RECORD_ROOT, session)
    out, summary = {}, None
    try:
        with open(os.path.join(d, 'runs.csv'), newline='') as f:
            for r in csv.DictReader(f):
                if r.get('image') and r.get('x_mm') not in (None, ''):
                    out[r['image']] = (float(r['x_mm']), float(r['y_mm']))
    except (OSError, ValueError):
        pass
    try:
        with open(os.path.join(d, 'summary.yaml')) as f:
            summary = yaml.safe_load(f)
    except (OSError, yaml.YAMLError):
        pass
    return out, summary


# ---------------------------------------------------------------- drawing

# Reference palette of the chart guidance: categorical slots 1 / 2 for the two
# stops (shape differs too, so colour never carries identity alone); status
# colours for the verdict only.
CSS = """
:root{--surface:#ffffff;--panel:#f6f6f6;--text:#191919;--text2:#666666;--grid:#e3e3e3;
--s1:#257de0;--s2:#f47230;--good:#0aac23;--bad:#dc3c3d;--line:#cfcfcf}
@media (prefers-color-scheme: dark){:root{--surface:#191919;--panel:#242424;--text:#efefef;
--text2:#9c9c9c;--grid:#333333;--s1:#338ced;--s2:#e76624;--line:#444444}}
*{box-sizing:border-box}
body{margin:0;background:var(--surface);color:var(--text);
font:15px/1.55 "Noto Sans KR","Malgun Gothic","Apple SD Gothic Neo",sans-serif}
main{max-width:1180px;margin:0 auto;padding:24px 16px 48px}
h1{font-size:22px;margin:0 0 4px}h2{font-size:17px;margin:34px 0 10px}
.sub{color:var(--text2);margin:0 0 18px}
.verdict{display:flex;flex-wrap:wrap;gap:12px;margin:14px 0 6px}
.tile{background:var(--panel);border-radius:10px;padding:14px 18px;min-width:190px}
.tile .k{color:var(--text2);font-size:13px}.tile .v{font-size:30px;font-weight:700;line-height:1.25}
.tile .u{font-size:15px;font-weight:400;color:var(--text2);margin-left:4px}
.badge{display:inline-block;border-radius:6px;padding:1px 10px;color:#fff;font-weight:700}
.badge.ok{background:var(--good)}.badge.no{background:var(--bad)}
table{border-collapse:collapse;width:100%;font-variant-numeric:tabular-nums}
th,td{padding:6px 10px;border-bottom:1px solid var(--line);text-align:right;white-space:nowrap}
th{color:var(--text2);font-weight:500;font-size:13px}
td:first-child,th:first-child{text-align:left}
.scroll{overflow-x:auto}
.legend{display:flex;gap:18px;color:var(--text2);font-size:13px;margin:4px 0 8px;align-items:center}
.legend svg{vertical-align:-3px;margin-right:5px}
.charts{display:grid;grid-template-columns:repeat(2,minmax(0,440px));gap:16px}
@media (max-width:640px){.charts{grid-template-columns:1fr}}
.chart{background:var(--panel);border-radius:10px;padding:12px}
.chart h3{font-size:14px;margin:0 0 2px}.chart p{margin:0 0 6px;color:var(--text2);font-size:13px}
.chart svg{width:100%;height:auto;display:block}
svg text{fill:var(--text2);font-size:11px;font-family:inherit}
a{color:var(--s1)}
.photos{display:grid;grid-template-columns:repeat(auto-fill,minmax(250px,1fr));gap:12px}
.photos figure{margin:0;background:var(--panel);border-radius:10px;overflow:hidden}
.photos img{width:100%;display:block}
.photos figcaption{padding:7px 10px;font-size:13px;color:var(--text2)}
.photos b{color:var(--text)}
.note{color:var(--text2);font-size:13px}
.warn{border-left:4px solid var(--bad);padding:6px 12px;background:var(--panel);margin:10px 0}
#tip{position:fixed;pointer-events:none;background:var(--text);color:var(--surface);
padding:5px 9px;border-radius:6px;font-size:12px;display:none;white-space:pre;z-index:9}
.mark{cursor:default}
@media print{.photos{grid-template-columns:repeat(4,1fr)}h2{break-after:avoid}}
"""

JS = """
const tip=document.getElementById('tip');
document.querySelectorAll('[data-tip]').forEach(e=>{
 e.addEventListener('mousemove',ev=>{tip.textContent=e.dataset.tip;tip.style.display='block';
  tip.style.left=Math.min(ev.clientX+14,innerWidth-tip.offsetWidth-8)+'px';tip.style.top=(ev.clientY+14)+'px';});
 e.addEventListener('mouseleave',()=>{tip.style.display='none';});});
"""


def _mark(shape, x, y, colour, tip=''):
    """A point of the scatter: circle for the first stop, diamond for the
    second, each with a surface ring so overlapping marks stay separate."""
    t = f' data-tip="{html.escape(tip, quote=True)}"' if tip else ''
    if shape == 0:
        return (f'<circle class="mark" cx="{x:.1f}" cy="{y:.1f}" r="5" fill="var({colour})" '
                f'stroke="var(--panel)" stroke-width="2"{t}/>')
    r = 6.2
    pts = f'{x:.1f},{y - r:.1f} {x + r:.1f},{y:.1f} {x:.1f},{y + r:.1f} {x - r:.1f},{y:.1f}'
    return (f'<polygon class="mark" points="{pts}" fill="var({colour})" stroke="var(--panel)" '
            f'stroke-width="2"{t}/>')


def scatter_svg(points, half, rings, xlabel='x [mm] →', ylabel='y [mm] ↓'):
    """Points around an origin (+), mm; image orientation (x right, y down).
    points: [{x, y, series (0 | 1), tip, label (optional)}];
    rings: [(radius mm, label, dashed)]."""
    W, m = 340, 34
    S = (W - 2 * m) / (2.0 * half)
    cx = cy = W / 2.0
    step = next(s for s in (0.5, 1, 2, 5, 10, 20, 50, 100, 200) if half / s <= 4.01)
    out = [f'<svg viewBox="0 0 {W} {W}" role="img">']
    k = -int(half / step)
    while k * step <= half + 1e-9:
        v = k * step
        p = cx + v * S
        out.append(f'<line x1="{p:.1f}" y1="{m}" x2="{p:.1f}" y2="{W - m}" stroke="var(--grid)"/>')
        out.append(f'<line x1="{m}" y1="{p:.1f}" x2="{W - m}" y2="{p:.1f}" stroke="var(--grid)"/>')
        out.append(f'<text x="{p:.1f}" y="{W - m + 14}" text-anchor="middle">{v:g}</text>')
        out.append(f'<text x="{m - 6}" y="{p + 4:.1f}" text-anchor="end">{v:g}</text>')
        k += 1
    out.append(f'<text x="{W - m}" y="{W - 4}" text-anchor="end">{html.escape(xlabel)}</text>')
    out.append(f'<text x="4" y="{m - 12}">{html.escape(ylabel)}</text>')
    for radius, label, dashed in rings:
        if radius * S > (W - 2 * m) / 2.0 + 1:
            continue
        dash = ' stroke-dasharray="5 4"' if dashed else ''
        out.append(f'<circle cx="{cx}" cy="{cy}" r="{radius * S:.1f}" fill="none" '
                   f'stroke="var(--text2)" stroke-width="1.2"{dash}/>')
        out.append(f'<text x="{cx + radius * S * 0.7071 + 4:.1f}" y="{cy - radius * S * 0.7071 - 4:.1f}">'
                   f'{html.escape(label)}</text>')
    out.append(f'<path d="M{cx - 6} {cy}H{cx + 6}M{cx} {cy - 6}V{cy + 6}" stroke="var(--text)" stroke-width="1.2"/>')
    lim = (W - 2 * m) / 2.0
    for q in points:
        # a point beyond the plotted range is drawn on the frame, not dropped
        px = cx + max(-lim, min(lim, q['x'] * S))
        py = cy + max(-lim, min(lim, q['y'] * S))
        i = int(q.get('series', 0)) % 2
        out.append(_mark(i, px, py, '--s1' if i == 0 else '--s2', q.get('tip', '')))
        if q.get('label'):
            out.append(f'<text x="{px + 8:.1f}" y="{py - 6:.1f}">{html.escape(str(q["label"]))}</text>')
    out.append('</svg>')
    return ''.join(out)


def annotate(r, K):
    """The rectified photo with the detected tag, its centre and the camera
    centre drawn on it -> JPEG data URI."""
    img = r['image'].copy()
    cxy = (int(round(K[0, 2])), int(round(K[1, 2])))
    cv2.drawMarker(img, cxy, (255, 255, 255), cv2.MARKER_CROSS, 26, 3, cv2.LINE_AA)
    cv2.drawMarker(img, cxy, (40, 40, 40), cv2.MARKER_CROSS, 26, 1, cv2.LINE_AA)
    if r['corners'] is not None:
        pts = r['corners'].round().astype(np.int32).reshape(-1, 1, 2)
        cv2.polylines(img, [pts], True, (0, 0, 0), 5, cv2.LINE_AA)
        cv2.polylines(img, [pts], True, (60, 220, 60), 2, cv2.LINE_AA)
        c = tuple(int(round(v)) for v in r['center'])
        cv2.circle(img, c, 7, (0, 0, 0), -1, cv2.LINE_AA)
        cv2.circle(img, c, 4, (60, 220, 60), -1, cv2.LINE_AA)
        cv2.line(img, cxy, c, (60, 220, 60), 1, cv2.LINE_AA)
    ok, buf = cv2.imencode('.jpg', img, [cv2.IMWRITE_JPEG_QUALITY, 82])
    return 'data:image/jpeg;base64,' + base64.b64encode(buf.tobytes()).decode() if ok else ''


def render_tcp(rows, st, K, src, tag_size_m, session, rec, rec_summary):
    e = html.escape
    used = [r for r in rows if r['x_mm'] is not None]
    bad = [r for r in rows if r['x_mm'] is None]
    stops = sorted({r['stop'] for r in used if r['stop'] is not None}, reverse=True)
    H = _page_head('TCP 반복위치 오차')
    H.append('<h1>항목 1 — 이송 후 TCP 반복위치 오차</h1>')
    H.append(f'<p class="sub">시험 기록 {e(session)} · 사진 {st["n_total"]}장 · '
             f'이 문서 작성 {time.strftime("%Y-%m-%d %H:%M")}</p>')
    if st['value'] is None:
        H.append('<div class="warn">측정할 수 있는 사진이 없습니다.</div>')
    else:
        badge = ('<span class="badge ok">✓ 합격</span>' if st['passed']
                 else '<span class="badge no">✗ 불합격</span>')
        H.append('<div class="verdict">'
                 f'<div class="tile"><div class="k">결과 (지점별 편차의 평균)</div>'
                 f'<div class="v">{st["value"]:.2f}<span class="u">mm</span></div></div>'
                 f'<div class="tile"><div class="k">기준</div>'
                 f'<div class="v">{st["limit"]:g}<span class="u">mm 이하</span></div></div>'
                 f'<div class="tile"><div class="k">판정</div><div class="v">{badge}</div></div>'
                 f'<div class="tile"><div class="k">측정에 쓴 사진</div>'
                 f'<div class="v">{st["n_used"]}<span class="u">/ {st["n_total"]} 장</span></div></div></div>')
    if bad:
        H.append('<div class="warn">측정에서 빠진 사진: ' + ', '.join(
            f'{e(r["name"])} ({e(r["note"])})' for r in bad) + '</div>')
    logged = ((rec_summary or {}).get('result') or {}).get('value_mm')
    if logged is not None and st['value'] is not None:
        H.append(f'<p class="note">시험 중 로봇이 기록한 결과는 {float(logged):.2f} mm '
                 f'입니다. 이 문서의 값은 저장된 사진에서 다시 계산한 것입니다.</p>')

    H.append('<h2>지점별 편차</h2><div class="scroll"><table><tr><th>지점</th><th>태그</th><th>사진 수</th>'
             '<th>편차 (평균)</th><th>최대</th>'
             + ''.join(f'<th>{s}번 정지에서만</th>' for s in stops)
             + ('<th>두 정지 위치의 평균 사이</th>' if len(stops) == 2 else '')
             + '<th>카메라–태그 거리</th></tr>')
    for p in st['points']:
        per = {q['stop']: q for q in p['per_stop']}
        H.append(f'<tr><td>{e(p["point"])}</td><td>{p["tag_id"]}</td><td>{p["n"]}</td>'
                 f'<td><b>{p["l_bar"]:.2f} mm</b></td><td>{p["l_max"]:.2f} mm</td>'
                 + ''.join(f'<td>{per[s]["l_bar"]:.2f} mm ({per[s]["n"]}장)</td>' if s in per else '<td>—</td>'
                           for s in stops)
                 + (f'<td>{p["between"]:.2f} mm</td>' if len(stops) == 2 and p['between'] is not None
                    else ('<td>—</td>' if len(stops) == 2 else ''))
                 + f'<td>{p["range_mm"]:.0f} mm</td></tr>')
    H.append('</table></div>')

    H.append('<h2>태그 중심의 분포</h2>')
    H.append('<p class="note">각 점은 사진 한 장에서 읽은 태그 중심입니다. 그 지점의 평균 위치(+)를 원점으로 '
             '놓았고, 방향은 사진과 같습니다 (x 오른쪽, y 아래). 점 위에 마우스를 올리면 값이 보입니다.</p>')
    if stops:
        H.append('<div class="legend"><span>정지 위치</span>' + ''.join(
            f'<span><svg width="14" height="14" viewBox="0 0 14 14">{_mark(i % 2, 7, 7, "--s1" if i % 2 == 0 else "--s2")}'
            f'</svg>{s}번 태그</span>' for i, s in enumerate(stops)) + '</div>')
    H.append('<div class="charts">')
    for p in st['points']:
        g = [{'x': r['dx_mm'], 'y': r['dy_mm'],
              'series': stops.index(r['stop']) if r['stop'] in stops else 0,
              'tip': (f"{r['name']}\n평균에서 ({r['dx_mm']:+.2f}, {r['dy_mm']:+.2f}) mm, "
                      f"거리 {r['l_mm']:.2f} mm")}
             for r in used if r['point'] == p['point']]
        zoom = max(1.0, math.ceil(p['l_max'] * 1.25))
        wide = max(st['limit'] * 1.2, zoom)
        H.append(f'<div class="chart"><h3>{e(p["point"])} — 기준과 비교</h3>'
                 f'<p>바깥 원이 기준 {st["limit"]:g} mm</p>'
                 + scatter_svg(g, wide, [(st['limit'], f'기준 {st["limit"]:g} mm', False)]) + '</div>')
        H.append(f'<div class="chart"><h3>{e(p["point"])} — 확대</h3>'
                 f'<p>점선 원이 편차의 평균 {p["l_bar"]:.2f} mm</p>'
                 + scatter_svg(g, zoom, [(p['l_bar'], f'{p["l_bar"]:.2f} mm', True)]) + '</div>')
    H.append('</div>')

    H.append('<h2>사진</h2><p class="note">초록 테두리와 점이 검출한 태그와 그 중심, 흰 십자가 카메라 중심입니다. '
             '렌즈 왜곡을 편 사진입니다.</p><div class="photos">')
    for r in rows:
        if r['image'] is None:
            continue
        cap = f'<b>{e(r["point"] or "")}</b>'
        if r['stop'] is not None:
            cap += f' · {r["stop"]}번 정지 · {r["visit"]}번째 방문'
        if r['x_mm'] is not None:
            cap += f'<br>중심 ({r["x_mm"]:+.2f}, {r["y_mm"]:+.2f}) mm · 평균에서 {r["l_mm"]:.2f} mm'
        else:
            cap += f'<br>{e(r["note"])}'
        H.append(f'<figure><img alt="{e(r["name"])}" src="{annotate(r, K)}">'
                 f'<figcaption>{cap}</figcaption></figure>')
    H.append('</div>')

    H.append('<h2>사진별 값</h2><div class="scroll"><table><tr><th>사진</th><th>지점</th><th>정지 위치</th>'
             '<th>태그 중심 x</th><th>y</th><th>평균에서 x</th><th>y</th><th>거리</th>'
             + ('<th>시험 중 기록 (x, y)</th><th>차이</th>' if rec else '') + '</tr>')
    worst = 0.0
    for r in used:
        extra = ''
        if rec:
            v = rec.get(r['name'])
            if v:
                d = math.hypot(r['x_mm'] - v[0], r['y_mm'] - v[1])
                worst = max(worst, d)
                extra = f'<td>({v[0]:+.2f}, {v[1]:+.2f})</td><td>{d:.2f} mm</td>'
            else:
                extra = '<td>—</td><td>—</td>'
        H.append(f'<tr><td>{e(r["name"])}</td><td>{e(r["point"])}</td>'
                 f'<td>{r["stop"] if r["stop"] is not None else "—"}</td>'
                 f'<td>{r["x_mm"]:+.2f}</td><td>{r["y_mm"]:+.2f}</td><td>{r["dx_mm"]:+.2f}</td>'
                 f'<td>{r["dy_mm"]:+.2f}</td><td>{r["l_mm"]:.2f}</td>{extra}</tr>')
    H.append('</table></div>')
    if rec:
        H.append(f'<p class="note">단위 mm. "시험 중 기록"은 로봇이 그 자리에서 15프레임의 중앙값으로 적은 값이고, '
                 f'이 문서의 값은 저장된 사진 한 장에서 읽은 값입니다. 가장 큰 차이 {worst:.2f} mm.</p>')

    H.append('<h2>계산 방법</h2><p class="note">'
             f'1) 사진마다 한 변 {tag_size_m * 1000:g} mm 인 고정 태그를 검출해, 카메라에서 본 태그 중심의 위치를 '
             'mm 로 구합니다. 2) 지점마다 모든 사진의 중심을 평균해 평균 위치를 구합니다. 3) 각 사진의 중심이 '
             '평균 위치에서 떨어진 거리를 구하고, 그 거리들의 평균이 그 지점의 편차입니다. 4) 지점별 편차의 '
             f'평균이 결과이고, {st["limit"]:g} mm 이하이면 합격입니다.<br>'
             f'카메라 hand_cam, 초점거리 fx {K[0, 0]:.1f} / fy {K[1, 1]:.1f} px, 중심 ({K[0, 2]:.1f}, {K[1, 2]:.1f}) px '
             f'({e(src)}). 태그 tag36h11.</p>')
    H.append(f'<div id="tip"></div><script>{JS}</script></main></body></html>')
    return '\n'.join(H)


TCP_VALUE_COLS = ['name', 'point', 'stop', 'visit', 'tag_id', 'x_mm', 'y_mm', 'range_mm',
                  'dx_mm', 'dy_mm', 'l_mm', 'note']


def write_values(path, rows, cols=TCP_VALUE_COLS):
    with open(path, 'w', newline='') as f:
        w = csv.writer(f)
        w.writerow(cols)
        for r in rows:
            w.writerow([('' if r.get(c) is None else (round(r[c], 4) if isinstance(r[c], float) else r[c]))
                        for c in cols])




def _page_head(title):
    return ['<!doctype html><html lang="ko"><head><meta charset="utf-8">',
            '<meta name="viewport" content="width=device-width,initial-scale=1">',
            f'<title>{html.escape(title)}</title>', f'<style>{CSS}</style></head><body><main>',
            '<p class="note"><a href="../index.html">← 시험 결과 목록</a></p>']


def tcp_report(inputs=None, tag_size_m=0.060, limit_mm=10.0, markers=None, camera='hand_cam',
               k=None, out=None, log=print):
    """Item 1 report from a run folder / photo files (None = the newest
    *_tcp_repeatability run). Returns {'out', 'stats', 'session'}."""
    inputs = list(inputs) if inputs else [newest_run(TCP_SUFFIX)]
    if not inputs[0]:
        raise ReportError(f'no item 1 run with photos under {IMAGE_ROOT}')
    files = collect_files(inputs)
    if not files:
        raise ReportError('no photos found in ' + ', '.join(inputs))
    folder = os.path.dirname(os.path.abspath(files[0]))
    session = os.path.basename(folder)
    rec, rec_summary = recorded_values(session)
    mk = dict(DEFAULT_MARKERS)
    if rec_summary and isinstance((rec_summary.get('settings') or {}).get('markers'), dict):
        mk = {str(a): int(b) for a, b in rec_summary['settings']['markers'].items()}
    if markers:
        mk = dict(markers)
    rows, K, src = measure(files, tag_size_m, mk, camera, k)
    if K is None:
        raise ReportError('none of the files could be read as an image')
    st = stats(rows, limit_mm)
    out = out or os.path.join(folder, 'report.html')
    with open(out, 'w', encoding='utf-8') as f:
        f.write(render_tcp(rows, st, K, src, tag_size_m, session, rec, rec_summary))
    write_values(os.path.join(os.path.dirname(out), 'report_values.csv'), rows)
    write_index(os.path.dirname(os.path.dirname(os.path.abspath(out))))

    log(f'{len(files)} photos, {st["n_used"]} measured  ({src})')
    for p in st['points']:
        per = ', '.join(f'stop {q["stop"]} {q["l_bar"]:.3f}' for q in p['per_stop'])
        log(f'  {p["point"]} (tag {p["tag_id"]}): n {p["n"]}, deviation {p["l_bar"]:.3f} mm '
            f'(max {p["l_max"]:.3f})' + (f'; {per}' if per else '')
            + (f'; between stops {p["between"]:.3f}' if p['between'] is not None else ''))
    if st['value'] is not None:
        log(f'  result {st["value"]:.3f} mm, limit {st["limit"]:g} mm -> '
            + ('PASS' if st['passed'] else 'FAIL'))
    if rec:
        d = [math.hypot(r['x_mm'] - rec[r['name']][0], r['y_mm'] - rec[r['name']][1])
             for r in rows if r['x_mm'] is not None and r['name'] in rec]
        if d:
            log(f'  vs the values the test logged: mean {np.mean(d):.3f} mm, max {max(d):.3f} mm '
                f'over {len(d)} photos')
    for r in rows:
        if r['x_mm'] is None:
            log(f'  NOT measured: {r["name"]} — {r["note"]}')
    log(f'report: {out}')
    return {'out': out, 'stats': st, 'session': session}


# ================================================================ item 2
CAMERA_FILE = 'camera.yaml'
LOC_VALUE_COLS = ['name', 'order', 'commanded_tag', 'tag_id', 'match', 'x_mm', 'y_mm', 'd_mm', 'note']


def front_cam_model(K, D, image_size, source=''):
    """What a localization report needs to measure a front_cam photo the way
    robot_camera_node does, as a plain dict (the test writes it beside the
    photos as camera.yaml). K / D: the driver's CameraInfo."""
    cam = paths.load_yaml_block('robot_camera') or {}
    robot = paths.load_yaml_block('robot') or {}
    name = 'front_cam'
    K = [float(v) for v in np.asarray(K, dtype=float).ravel()[:9]]
    D = [float(v) for v in np.asarray(D if D is not None else [], dtype=float).ravel()]
    model = {'camera': name, 'image_size': [int(image_size[0]), int(image_size[1])],
             'K': K, 'D': D, 'rectify': None,
             'ground_plane': dict((cam.get('ground_plane') or {}).get(name) or {}),
             'tag_size_m': float((cam.get('tag_size') or {}).get(name)
                                 or robot.get('tag_size') or 0.09),
             'quad_decimate': float((cam.get('quad_decimate') or {}).get(name, 1.0)),
             'tag_family': str(cam.get('tag_family') or robot.get('tag_family') or 'tag36h11'),
             'source': source, 'stored': time.strftime('%Y-%m-%d %H:%M:%S')}
    o = CI.intrinsics_override(name)
    if o is not None:                    # the node then detects on the remapped frame
        model['rectify'] = {'K': [float(v) for v in np.asarray(o.K).ravel()],
                            'D': [float(v) for v in np.asarray(o.D).ravel()]}
        model['K'], model['D'] = model['rectify']['K'], []
    return model


def _loc_pipeline(model):
    """(detector, rectifier | None, GroundPlane | None, K 3x3) from camera.yaml."""
    from dt_apriltags import Detector
    from apriltag_nav.ground_plane import GroundPlane
    K = np.asarray(model['K'], dtype=float).reshape(3, 3)
    size = tuple(int(v) for v in model['image_size'])
    rect = None
    if model.get('rectify'):
        rect = CI.Rectifier(np.asarray(model['rectify']['K'], dtype=float).reshape(3, 3),
                            np.asarray(model['rectify']['D'], dtype=float), size)
    g = model.get('ground_plane') or {}
    ground = None
    if g.get('enabled'):
        ground = GroundPlane(K[0, 0], K[1, 1], K[0, 2], K[1, 2], model.get('D') or [],
                             math.radians(float(g.get('roll_deg', 0.0))),
                             math.radians(float(g.get('pitch_deg', 0.0))),
                             float(g.get('height_m', 0.30)),
                             yaw=math.radians(float(g.get('yaw_deg', 0.0))))
    det = Detector(families=model.get('tag_family') or 'tag36h11',
                   quad_decimate=float(model.get('quad_decimate', 1.0)))
    return det, rect, ground, K


def measure_loc(files, model):
    """One dict per photo: name, order, commanded_tag, tag_id (the tag nearest
    the lens nadir = the one the robot takes itself to be on), x_mm / y_mm
    (its centre's floor offset from the nadir: x forward, y to the robot's
    right — the overlay's `offset`), d_mm, ids, corners / center (pixels of
    the level view), image (that view), note."""
    det, rect, ground, K = _loc_pipeline(model)
    size = tuple(int(v) for v in model['image_size'])
    rows = []
    for f in files:
        m = LOC_NAME_RE.search(os.path.basename(f))
        row = {'file': f, 'name': os.path.basename(f),
               'order': int(m.group(1)) if m else None,
               'commanded_tag': int(m.group(2)) if m else None,
               'tag_id': None, 'match': None, 'x_mm': None, 'y_mm': None, 'd_mm': None,
               'ids': [], 'corners': None, 'center': None, 'image': None, 'note': ''}
        rows.append(row)
        img = cv2.imread(f)
        if img is None:
            row['note'] = '파일을 읽지 못함'
            continue
        if (img.shape[1], img.shape[0]) != size:
            row['note'] = f'사진 크기 {img.shape[1]}x{img.shape[0]} 가 camera.yaml 의 {size[0]}x{size[1]} 와 다름'
            continue
        if rect is not None:
            img = rect.rectify(img)
        gray = cv2.cvtColor(img, cv2.COLOR_BGR2GRAY)
        dets = det.detect(gray, estimate_tag_pose=True,
                          camera_params=(K[0, 0], K[1, 1], K[0, 2], K[1, 2]),
                          tag_size=float(model.get('tag_size_m', 0.09)))
        row['image'] = ground.rectify(img) if ground is not None else img
        if not dets:
            row['note'] = '태그가 검출되지 않음'
            continue
        cand = []
        for d in dets:
            if ground is not None:
                vc, vcen, g = ground.correct(d.corners, d.center)
                x, y = 1000.0 * float(g[0]), 1000.0 * float(g[1])
            else:
                vc, vcen = np.asarray(d.corners, dtype=float), np.asarray(d.center, dtype=float)
                t = np.asarray(d.pose_t, dtype=float).ravel() * 1000.0
                x, y = float(t[0]), float(t[1])
            cand.append((math.hypot(x, y), int(d.tag_id), x, y, np.asarray(vc, dtype=float),
                         np.asarray(vcen, dtype=float)))
        cand.sort(key=lambda c: c[0])
        d_mm, tid, x, y, vc, vcen = cand[0]
        row.update(tag_id=tid, x_mm=x, y_mm=y, d_mm=d_mm, corners=vc, center=vcen,
                   ids=sorted(c[1] for c in cand),
                   match=(None if row['commanded_tag'] is None else int(tid == row['commanded_tag'])))
    return rows, K, ground


def stats_loc(rows, limit_mm, expected=None):
    used = [r for r in rows if r['d_mm'] is not None]
    n = len(used)
    d_bar = float(np.mean([r['d_mm'] for r in used])) if used else None
    known = [r for r in used if r['match'] is not None]
    matches = sum(1 for r in known if r['match'])
    complete = (n == len(rows)) and (expected is None or n == expected)
    return {'n': n, 'n_total': len(rows), 'expected': expected, 'd_bar': d_bar,
            'd_max': (max(r['d_mm'] for r in used) if used else None),
            'matches': matches, 'n_known': len(known), 'limit': float(limit_mm),
            'complete': complete,
            'passed': bool(used and complete and d_bar <= limit_mm and matches == len(known))}


def recorded_loc(session):
    """{image name: (x_mm, y_mm, recognised)} and the summary from the test's
    own record."""
    d = os.path.join(RECORD_ROOT, session)
    out, summary = {}, None
    try:
        with open(os.path.join(d, 'runs.csv'), newline='') as f:
            for r in csv.DictReader(f):
                if r.get('image') and r.get('x_mm') not in (None, ''):
                    out[r['image']] = (float(r['x_mm']), float(r['y_mm']),
                                       int(float(r['recognised_tag'])) if r.get('recognised_tag') else None)
    except (OSError, ValueError):
        pass
    try:
        with open(os.path.join(d, 'summary.yaml')) as f:
            summary = yaml.safe_load(f)
    except (OSError, yaml.YAMLError):
        pass
    return out, summary


def annotate_loc(r, K, ground, limit_mm):
    """The level view around the lens nadir: crosshair, the limit circle on
    the floor, the detected tag and its centre -> JPEG data URI."""
    img = r['image'].copy()
    cx, cy = float(K[0, 2]), float(K[1, 2])
    c0 = (int(round(cx)), int(round(cy)))
    if ground is not None:               # floor mm -> pixels of the level view
        rad = int(round(limit_mm / 1000.0 * K[0, 0] / ground.h))
        cv2.circle(img, c0, rad, (0, 0, 0), 4, cv2.LINE_AA)
        cv2.circle(img, c0, rad, (255, 255, 255), 2, cv2.LINE_AA)
    cv2.drawMarker(img, c0, (0, 0, 0), cv2.MARKER_CROSS, 44, 4, cv2.LINE_AA)
    cv2.drawMarker(img, c0, (255, 255, 255), cv2.MARKER_CROSS, 44, 2, cv2.LINE_AA)
    hw, hh = 380, 285
    if r['corners'] is not None:
        pts = r['corners'].round().astype(np.int32).reshape(-1, 1, 2)
        cv2.polylines(img, [pts], True, (0, 0, 0), 5, cv2.LINE_AA)
        cv2.polylines(img, [pts], True, (60, 220, 60), 2, cv2.LINE_AA)
        c = tuple(int(round(v)) for v in r['center'])
        cv2.circle(img, c, 8, (0, 0, 0), -1, cv2.LINE_AA)
        cv2.circle(img, c, 5, (60, 220, 60), -1, cv2.LINE_AA)
        far = np.abs(r['corners'] - np.array([cx, cy])).max(axis=0)
        hw, hh = max(hw, int(far[0]) + 30), max(hh, int(far[1]) + 30)
    h, w = img.shape[:2]
    x0, x1 = max(0, int(cx - hw)), min(w, int(cx + hw))
    y0, y1 = max(0, int(cy - hh)), min(h, int(cy + hh))
    ok, buf = cv2.imencode('.jpg', img[y0:y1, x0:x1], [cv2.IMWRITE_JPEG_QUALITY, 82])
    return 'data:image/jpeg;base64,' + base64.b64encode(buf.tobytes()).decode() if ok else ''


def bars_svg(items, limit, unit='mm'):
    """Horizontal bars, one per item {label, value, tip}, with the limit line."""
    W, left, right, rh = 720, 92, 64, 26
    top = 22
    full = max(limit * 1.15, max([i['value'] for i in items] + [0.0]) * 1.1)
    S = (W - left - right) / full
    H = top + rh * len(items) + 24
    out = [f'<svg viewBox="0 0 {W} {H}" role="img">']
    step = next(s for s in (1, 2, 5, 10, 20, 50, 100) if full / s <= 8)
    v = 0.0
    while v <= full + 1e-9:
        x = left + v * S
        out.append(f'<line x1="{x:.1f}" y1="{top}" x2="{x:.1f}" y2="{H - 22}" stroke="var(--grid)"/>')
        out.append(f'<text x="{x:.1f}" y="{H - 8}" text-anchor="middle">{v:g}</text>')
        v += step
    for i, it in enumerate(items):
        y = top + i * rh + 4
        bw = max(1.0, it['value'] * S)
        t = f' data-tip="{html.escape(it.get("tip", ""), quote=True)}"'
        out.append(f'<text x="{left - 8}" y="{y + 13}" text-anchor="end">{html.escape(str(it["label"]))}</text>')
        out.append(f'<rect class="mark" x="{left}" y="{y}" width="{bw:.1f}" height="{rh - 9}" rx="4" '
                   f'fill="var(--s1)"{t}/>')
        out.append(f'<text x="{left + bw + 6:.1f}" y="{y + 13}" style="fill:var(--text)">'
                   f'{it["value"]:.2f}</text>')
    xl = left + limit * S
    out.append(f'<line x1="{xl:.1f}" y1="{top - 6}" x2="{xl:.1f}" y2="{H - 22}" stroke="var(--text)" '
               f'stroke-width="1.4" stroke-dasharray="5 4"/>')
    out.append(f'<text x="{xl + 5:.1f}" y="{top - 8}">기준 {limit:g} {unit}</text>')
    out.append('</svg>')
    return ''.join(out)


def render_loc(rows, st, K, ground, model, session, rec, rec_summary):
    e = html.escape
    used = [r for r in rows if r['d_mm'] is not None]
    bad = [r for r in rows if r['d_mm'] is None]
    H = _page_head('위치추정 오차')
    H.append('<h1>항목 2 — 위치추정 오차</h1>')
    H.append(f'<p class="sub">시험 기록 {e(session)} · 사진 {st["n_total"]}장 · '
             f'이 문서 작성 {time.strftime("%Y-%m-%d %H:%M")}</p>')
    if st['d_bar'] is None:
        H.append('<div class="warn">측정할 수 있는 사진이 없습니다.</div>')
    else:
        badge = ('<span class="badge ok">✓ 합격</span>' if st['passed']
                 else '<span class="badge no">✗ 불합격</span>')
        H.append('<div class="verdict">'
                 f'<div class="tile"><div class="k">결과 (태그 중심까지 거리의 평균)</div>'
                 f'<div class="v">{st["d_bar"]:.2f}<span class="u">mm</span></div></div>'
                 f'<div class="tile"><div class="k">기준</div>'
                 f'<div class="v">{st["limit"]:g}<span class="u">mm 이하</span></div></div>'
                 f'<div class="tile"><div class="k">인식한 태그 = 명령한 태그</div>'
                 f'<div class="v">{st["matches"]}<span class="u">/ {st["n_known"]} 개</span></div></div>'
                 f'<div class="tile"><div class="k">판정</div><div class="v">{badge}</div></div></div>')
        if not st['complete']:
            want = f'{st["expected"]}개' if st['expected'] else '전부'
            H.append(f'<div class="warn">측정된 태그가 {st["n"]}개입니다 (필요: {want}). '
                     '빠진 태그가 있으면 합격으로 보지 않습니다.</div>')
    if bad:
        H.append('<div class="warn">측정에서 빠진 사진: ' + ', '.join(
            f'{e(r["name"])} ({e(r["note"])})' for r in bad) + '</div>')
    logged = ((rec_summary or {}).get('result') or {}).get('d_bar_mm')
    if logged is not None and st['d_bar'] is not None:
        H.append(f'<p class="note">시험 중 로봇이 기록한 결과는 {float(logged):.2f} mm 입니다. '
                 '이 문서의 값은 저장된 사진에서 다시 계산한 것입니다.</p>')

    if used:
        H.append('<h2>태그별 거리</h2><p class="note">각 태그에 도착해 정지했을 때, 카메라 시야 중심(십자)에서 '
                 '태그 중심까지의 거리입니다.</p><div class="chart" style="max-width:760px">'
                 + bars_svg([{'label': f'태그 {r["commanded_tag"] if r["commanded_tag"] is not None else r["tag_id"]}',
                              'value': r['d_mm'],
                              'tip': f'{r["name"]}\n({r["x_mm"]:+.2f}, {r["y_mm"]:+.2f}) mm, 거리 {r["d_mm"]:.2f} mm'}
                             for r in used], st['limit']) + '</div>')

        H.append('<h2>태그 중심의 위치</h2><p class="note">시야 중심(+)을 원점으로 놓고 각 태그의 중심을 찍었습니다. '
                 '방향은 사진과 같습니다 (x 오른쪽 = 로봇의 전진 방향, y 아래 = 로봇의 오른쪽). 점 옆의 숫자는 태그 번호이고, '
                 '점 위에 마우스를 올리면 값이 보입니다.</p><div class="charts">')
        pts = [{'x': r['x_mm'], 'y': r['y_mm'], 'series': 0,
                'tip': f'태그 {r["tag_id"]}\n({r["x_mm"]:+.2f}, {r["y_mm"]:+.2f}) mm, 거리 {r["d_mm"]:.2f} mm'}
               for r in used]
        zoom = max(1.0, math.ceil(st['d_max'] * 1.25))
        wide = max(st['limit'] * 1.2, zoom)
        H.append(f'<div class="chart"><h3>기준과 비교</h3><p>바깥 원이 기준 {st["limit"]:g} mm</p>'
                 + scatter_svg(pts, wide, [(st['limit'], f'기준 {st["limit"]:g} mm', False)],
                               'x [mm] → 전진', 'y [mm] ↓ 오른쪽') + '</div>')
        H.append(f'<div class="chart"><h3>확대</h3><p>점선 원이 거리의 평균 {st["d_bar"]:.2f} mm</p>'
                 + scatter_svg([dict(q, label=r['tag_id']) for q, r in zip(pts, used)], zoom,
                               [(st['d_bar'], f'{st["d_bar"]:.2f} mm', True)],
                               'x [mm] → 전진', 'y [mm] ↓ 오른쪽') + '</div></div>')

    H.append('<h2>사진</h2><p class="note">흰 십자가 카메라 시야 중심, 흰 원이 그 둘레의 기준 '
             f'{st["limit"]:g} mm, 초록 테두리와 점이 검출한 태그와 그 중심입니다. 카메라의 기울기와 렌즈 왜곡을 편 '
             '사진이고 시야 중심 둘레만 잘라 보여 줍니다.</p><div class="photos">')
    for r in rows:
        if r['image'] is None:
            continue
        cap = (f'<b>명령 {r["commanded_tag"]}</b>' if r['commanded_tag'] is not None
               else f'<b>{e(r["name"])}</b>')
        if r['d_mm'] is not None:
            ok = '' if r['match'] in (None, 1) else ' · <b>불일치</b>'
            cap += (f' · 인식 {r["tag_id"]}{ok}<br>중심 ({r["x_mm"]:+.2f}, {r["y_mm"]:+.2f}) mm · '
                    f'거리 {r["d_mm"]:.2f} mm')
        else:
            cap += f'<br>{e(r["note"])}'
        H.append(f'<figure><img alt="{e(r["name"])}" src="{annotate_loc(r, K, ground, st["limit"])}">'
                 f'<figcaption>{cap}</figcaption></figure>')
    H.append('</div>')

    H.append('<h2>태그별 값</h2><div class="scroll"><table><tr><th>사진</th><th>명령한 태그</th><th>인식한 태그</th>'
             '<th>일치</th><th>x</th><th>y</th><th>거리</th>'
             + ('<th>시험 중 기록 (x, y)</th><th>차이</th>' if rec else '') + '</tr>')
    worst = 0.0
    for r in used:
        extra = ''
        if rec:
            v = rec.get(r['name'])
            if v:
                d = math.hypot(r['x_mm'] - v[0], r['y_mm'] - v[1])
                worst = max(worst, d)
                extra = f'<td>({v[0]:+.2f}, {v[1]:+.2f})</td><td>{d:.2f} mm</td>'
            else:
                extra = '<td>—</td><td>—</td>'
        mt = '—' if r['match'] is None else ('✓ 일치' if r['match'] else '✗ 불일치')
        H.append(f'<tr><td>{e(r["name"])}</td>'
                 f'<td>{r["commanded_tag"] if r["commanded_tag"] is not None else "—"}</td>'
                 f'<td>{r["tag_id"]}</td><td>{mt}</td><td>{r["x_mm"]:+.2f}</td><td>{r["y_mm"]:+.2f}</td>'
                 f'<td><b>{r["d_mm"]:.2f}</b></td>{extra}</tr>')
    H.append('</table></div>')
    if rec:
        H.append(f'<p class="note">단위 mm. "시험 중 기록"은 로봇이 그 자리에서 15프레임의 중앙값으로 적은 값이고, '
                 f'이 문서의 값은 저장된 사진 한 장에서 읽은 값입니다. 가장 큰 차이 {worst:.2f} mm.</p>')

    g = model.get('ground_plane') or {}
    H.append('<h2>계산 방법</h2><p class="note">'
             '1) 로봇이 명령받은 태그에 도착해 정지한 뒤 바닥을 내려다보는 front_cam 의 사진을 저장합니다. '
             '2) 사진에서 바닥 태그를 검출합니다. 시야 중심에 가장 가까운 태그의 번호가 로봇이 인식한 위치입니다. '
             '3) 그 태그의 중심이 시야 중심(렌즈 바로 아래의 바닥 지점)에서 떨어진 거리를 바닥 위의 mm 로 구합니다. '
             f'4) 모든 태그의 거리 평균이 결과이고, {st["limit"]:g} mm 이하이면서 인식한 태그가 명령한 태그와 모두 '
             '같으면 합격입니다.<br>'
             f'카메라 front_cam {model["image_size"][0]}x{model["image_size"][1]}, 초점거리 fx {K[0, 0]:.1f} / '
             f'fy {K[1, 1]:.1f} px, 중심 ({K[0, 2]:.1f}, {K[1, 2]:.1f}) px, 렌즈 왜곡 보정 포함. '
             + (f'카메라 기울기 보정 roll {float(g.get("roll_deg", 0)):+.3f}° / pitch {float(g.get("pitch_deg", 0)):+.3f}° / '
                f'yaw {float(g.get("yaw_deg", 0)):+.2f}°, 렌즈 높이 {float(g.get("height_m", 0)) * 1000:.0f} mm '
                '(태그 윗면 기준). ' if g.get('enabled') else f'태그 한 변 {float(model.get("tag_size_m", 0.09)) * 1000:g} mm. ')
             + f'태그 {e(model.get("tag_family", "tag36h11"))}.</p>')
    H.append(f'<div id="tip"></div><script>{JS}</script></main></body></html>')
    return '\n'.join(H)


def loc_report(inputs=None, limit_mm=10.0, camera_yaml=None, out=None, log=print):
    """Item 2 report from a run folder / photo files (None = the newest
    *_localization run). Returns {'out', 'stats', 'session'}."""
    inputs = list(inputs) if inputs else [newest_run(LOC_SUFFIX)]
    if not inputs[0]:
        raise ReportError(f'no item 2 run with photos under {IMAGE_ROOT}')
    files = collect_files(inputs)
    if not files:
        raise ReportError('no photos found in ' + ', '.join(inputs))
    folder = os.path.dirname(os.path.abspath(files[0]))
    session = os.path.basename(folder)
    cam_path = camera_yaml or os.path.join(folder, CAMERA_FILE)
    if not os.path.exists(cam_path):
        raise ReportError(f'{cam_path} is missing: front_cam photos cannot be measured without the '
                          "camera's intrinsics (the test writes that file beside the photos)")
    with open(cam_path) as f:
        model = yaml.safe_load(f)
    rec, rec_summary = recorded_loc(session)
    expected = None
    tags = ((rec_summary or {}).get('settings') or {}).get('tags')
    if isinstance(tags, (list, tuple)):
        expected = len(tags)
    rows, K, ground = measure_loc(files, model)
    st = stats_loc(rows, limit_mm, expected)
    out = out or os.path.join(folder, 'report.html')
    with open(out, 'w', encoding='utf-8') as f:
        f.write(render_loc(rows, st, K, ground, model, session, rec, rec_summary))
    write_values(os.path.join(os.path.dirname(out), 'report_values.csv'), rows, LOC_VALUE_COLS)
    write_index(os.path.dirname(os.path.dirname(os.path.abspath(out))))

    log(f'{len(files)} photos, {st["n"]} measured  ({cam_path})')
    for r in rows:
        if r['d_mm'] is None:
            log(f'  NOT measured: {r["name"]} — {r["note"]}')
            continue
        mt = '' if r['match'] in (None, 1) else '  MISMATCH'
        line = (f'  tag {r["commanded_tag"]}: recognised {r["tag_id"]}{mt}, offset '
                f'({r["x_mm"]:+.2f}, {r["y_mm"]:+.2f}) mm, d {r["d_mm"]:.2f} mm')
        v = rec.get(r['name']) if rec else None
        if v:
            line += f'  [logged ({v[0]:+.2f}, {v[1]:+.2f}), diff {math.hypot(r["x_mm"] - v[0], r["y_mm"] - v[1]):.2f}]'
        log(line)
    if st['d_bar'] is not None:
        log(f'  result: mean distance {st["d_bar"]:.3f} mm (max {st["d_max"]:.3f}), recognised = commanded '
            f'on {st["matches"]}/{st["n_known"]}, limit {st["limit"]:g} mm -> '
            + ('PASS' if st['passed'] else ('FAIL' if st['complete'] else 'INCOMPLETE')))
    log(f'report: {out}')
    return {'out': out, 'stats': st, 'session': session}


# ================================================================ item 3
SPEED_SUFFIX = '_speed'
SPEED_DIR = os.path.join(RECORD_ROOT, 'speed')
END_KR = {'reached': '목표 속도에 닿은 뒤 감속해 정지', 'not_reached': '목표 속도에 닿지 못함',
          'distance_limit': '허용 거리 안에 목표 속도에 닿지 못함', 'stop_requested': '정지 요청으로 중단'}
PHASE_KR = {'accel': '가속', 'hold': '유지', 'decel': '감속', 'settle': '정지'}

JS_LINE = """
document.querySelectorAll('svg.line').forEach(svg=>{
 const d=JSON.parse(document.getElementById(svg.dataset.src).textContent),g=d.g;
 const cur=svg.querySelector('.cur'),dm=svg.querySelector('.dm'),dc=svg.querySelector('.dc');
 const X=t=>g.x0+t*g.sx,Y=v=>g.y0-v*g.sy;
 function move(ev){const r=svg.getBoundingClientRect();
  const t=((ev.clientX-r.left)*g.W/r.width-g.x0)/g.sx;
  let i=0,b=1e9;for(let k=0;k<d.t.length;k++){const e=Math.abs(d.t[k]-t);if(e<b){b=e;i=k;}}
  cur.setAttribute('x1',X(d.t[i]));cur.setAttribute('x2',X(d.t[i]));cur.style.display='';
  dm.setAttribute('cx',X(d.t[i]));dm.setAttribute('cy',Y(d.m[i]));dm.style.display='';
  dc.setAttribute('cx',X(d.t[i]));dc.setAttribute('cy',Y(d.c[i]));dc.style.display='';
  tip.textContent='시각 '+d.t[i].toFixed(2)+' s ('+d.p[i]+')\\n측정 속도 '+d.m[i].toFixed(3)+' m/s\\n명령 속도 '
   +d.c[i].toFixed(3)+' m/s\\n이동 거리 '+d.s[i].toFixed(3)+' m';
  tip.style.display='block';
  tip.style.left=Math.min(ev.clientX+14,innerWidth-tip.offsetWidth-8)+'px';tip.style.top=(ev.clientY+14)+'px';}
 svg.addEventListener('mousemove',move);
 svg.addEventListener('mouseleave',()=>{tip.style.display='none';
  [cur,dm,dc].forEach(e=>e.style.display='none');});});
"""


def read_speed_log(path):
    """A run's time series (apriltag_nav.speed_test CSV) as a list of dicts
    with float fields: t, cmd, v (measured: odometry distance / time), vt
    (the driver's own twist), s (distance), lat, phase."""
    rows = []
    with open(path, newline='') as f:
        for r in csv.DictReader(f):
            try:
                rows.append({'t': float(r['t_s']), 'phase': r.get('phase', ''),
                             'cmd': float(r['cmd_v']), 'v': float(r['v_meas']),
                             'vt': float(r['v_twist']) if r.get('v_twist') not in (None, '', 'nan') else None,
                             's': float(r['s_m']), 'lat': float(r.get('lateral_m') or 0.0)})
            except (KeyError, ValueError):
                continue
    return rows


def speed_stats(rows, goal):
    """Peak measured speed, and the longest unbroken interval the measured
    speed was at or above `goal` (start, end, duration)."""
    peak = max(rows, key=lambda r: r['v'])
    best, start, cur = (None, None, 0.0), None, None
    for r in rows:
        if r['v'] >= goal - 1e-9:
            start = r['t'] if start is None else start
            cur = r['t']
            if cur - start >= best[2]:
                best = (start, cur, cur - start)
        else:
            start = None
    total = sum(1 for r in rows if r['v'] >= goal - 1e-9)
    return {'v_peak': peak['v'], 't_peak': peak['t'], 'cmd_peak': max(r['cmd'] for r in rows),
            'above': best if best[0] is not None else None, 'n_above': total,
            'distance': rows[-1]['s'], 'duration': rows[-1]['t'],
            'lat_max': max(abs(r['lat']) for r in rows), 'reached': peak['v'] >= goal - 1e-9}


def line_svg(rows, st, goal, src_id):
    """Measured and commanded speed over time, one axis (m/s), with the goal
    line, the interval at or above it, the phases and the peak."""
    W, H, L, R, T, B = 900, 400, 56, 28, 34, 44
    t_max = max(rows[-1]['t'], 1e-6)
    v_top = max(goal, st['v_peak'], st['cmd_peak']) * 1.12
    stepv = next(x for x in (0.05, 0.1, 0.2, 0.5, 1.0) if v_top / x <= 7.5)
    v_top = math.ceil(v_top / stepv) * stepv
    sx, sy = (W - L - R) / t_max, (H - T - B) / v_top
    X = lambda t: L + t * sx
    Y = lambda v: H - B - v * sy
    o = [f'<svg class="line" data-src="{src_id}" viewBox="0 0 {W} {H}" role="img">']
    v = 0.0
    while v <= v_top + 1e-9:
        o.append(f'<line x1="{L}" y1="{Y(v):.1f}" x2="{W - R}" y2="{Y(v):.1f}" stroke="var(--grid)"/>')
        o.append(f'<text x="{L - 8}" y="{Y(v) + 4:.1f}" text-anchor="end">{v:.2f}'.rstrip('0').rstrip('.') + '</text>')
        v += stepv
    stept = next(x for x in (0.5, 1, 2, 5, 10) if t_max / x <= 12)
    t = 0.0
    while t <= t_max + 1e-9:
        o.append(f'<line x1="{X(t):.1f}" y1="{H - B}" x2="{X(t):.1f}" y2="{H - B + 5}" stroke="var(--text2)"/>')
        o.append(f'<text x="{X(t):.1f}" y="{H - B + 19}" text-anchor="middle">{t:g}</text>')
        t += stept
    o.append(f'<text x="{W - R}" y="{H - 6}" text-anchor="end">시각 [s]</text>')
    o.append('<text x="8" y="14">속도 [m/s]</text>')
    if st['above']:
        a, b, dur = st['above']
        o.append(f'<rect x="{X(a):.1f}" y="{T}" width="{max(1.0, X(b) - X(a)):.1f}" height="{H - T - B}" '
                 f'fill="var(--s1)" opacity="0.13"/>')
        o.append(f'<text x="{(X(a) + X(b)) / 2:.1f}" y="{H - B - 8}" text-anchor="middle" '
                 f'style="fill:var(--text)">기준 이상 {dur:.2f} s</text>')
    # phase boundaries
    prev = None
    for r in rows:
        if r['phase'] != prev:
            if prev is not None:
                o.append(f'<line x1="{X(r["t"]):.1f}" y1="{T}" x2="{X(r["t"]):.1f}" y2="{H - B}" '
                         f'stroke="var(--line)" stroke-dasharray="2 4"/>')
            o.append(f'<text x="{X(r["t"]) + 5:.1f}" y="{T - 6}">{html.escape(PHASE_KR.get(r["phase"], r["phase"]))}</text>')
            prev = r['phase']
    o.append(f'<line x1="{L}" y1="{Y(goal):.1f}" x2="{W - R}" y2="{Y(goal):.1f}" stroke="var(--text)" '
             f'stroke-width="1.4" stroke-dasharray="6 4"/>')
    o.append(f'<text x="{L + 6}" y="{Y(goal) - 6:.1f}" style="fill:var(--text)">기준 {goal:g} m/s</text>')
    for key, col in (('cmd', '--s2'), ('v', '--s1')):
        pts = ' '.join(f'{X(r["t"]):.1f},{Y(r[key]):.1f}' for r in rows)
        o.append(f'<polyline points="{pts}" fill="none" stroke="var({col})" stroke-width="2" '
                 f'stroke-linejoin="round"/>')
    o.append(f'<circle cx="{X(st["t_peak"]):.1f}" cy="{Y(st["v_peak"]):.1f}" r="5" fill="var(--s1)" '
             f'stroke="var(--panel)" stroke-width="2"/>')
    o.append(f'<text x="{X(st["t_peak"]) + 9:.1f}" y="{Y(st["v_peak"]) - 9:.1f}" style="fill:var(--text)">'
             f'최고 {st["v_peak"]:.3f} m/s</text>')
    o.append(f'<line class="cur" y1="{T}" y2="{H - B}" stroke="var(--text2)" style="display:none"/>')
    o.append('<circle class="dc" r="4.5" fill="var(--s2)" stroke="var(--panel)" stroke-width="2" style="display:none"/>')
    o.append('<circle class="dm" r="4.5" fill="var(--s1)" stroke="var(--panel)" stroke-width="2" style="display:none"/>')
    o.append('</svg>')
    data = {'t': [round(r['t'], 3) for r in rows], 'm': [round(r['v'], 4) for r in rows],
            'c': [round(r['cmd'], 4) for r in rows], 's': [round(r['s'], 4) for r in rows],
            'p': [PHASE_KR.get(r['phase'], r['phase']) for r in rows],
            'g': {'x0': L, 'y0': H - B, 'sx': sx, 'sy': sy, 'W': W}}
    import json
    o.append(f'<script type="application/json" id="{src_id}">{json.dumps(data, ensure_ascii=False)}</script>')
    return ''.join(o)


def drive_log_lines(rows, every_s=0.5, mark=None):
    """The time series as text lines (every `every_s`), a `*` on the rows
    whose measured speed is at or above `mark` — for the script's log."""
    out = ['   t [s]  phase   command [m/s]  measured [m/s]  distance [m]']
    nxt = 0.0
    for i, r in enumerate(rows):
        if r['t'] + 1e-9 >= nxt or i == len(rows) - 1:
            star = ' *' if (mark is not None and r['v'] >= mark - 1e-9) else ''
            out.append(f"  {r['t']:6.2f}  {r['phase']:<6}  {r['cmd']:13.3f}  {r['v']:14.3f}  {r['s']:12.3f}{star}")
            nxt = r['t'] + every_s
    return out


def read_speed_runs(runs_csv=None):
    try:
        with open(runs_csv or os.path.join(SPEED_DIR, 'speed_runs.csv'), newline='') as f:
            return list(csv.DictReader(f))
    except OSError:
        return []


def render_speed(rows, st, goal, run, session, csv_name):
    e = html.escape
    H = _page_head('최고속도')
    H.append('<h1>항목 3 — 최고속도</h1>')
    H.append(f'<p class="sub">주행 기록 {e(session)}'
             + (f' · 주행 {e(run.get("time", ""))}' if run.get('time') else '')
             + f' · 이 문서 작성 {time.strftime("%Y-%m-%d %H:%M")}</p>')
    badge = ('<span class="badge ok">✓ 달성</span>' if st['reached']
             else '<span class="badge no">✗ 미달</span>')
    above = st['above'][2] if st['above'] else 0.0
    H.append('<div class="verdict">'
             f'<div class="tile"><div class="k">측정 최고속도</div>'
             f'<div class="v">{st["v_peak"]:.3f}<span class="u">m/s</span></div></div>'
             f'<div class="tile"><div class="k">기준</div>'
             f'<div class="v">{goal:g}<span class="u">m/s 이상</span></div></div>'
             f'<div class="tile"><div class="k">기준 이상으로 달린 시간 (끊김 없이)</div>'
             f'<div class="v">{above:.2f}<span class="u">s</span></div></div>'
             f'<div class="tile"><div class="k">판정</div><div class="v">{badge}</div></div></div>')
    tgt = run.get('target_mps')
    if tgt not in (None, '') and float(tgt) < goal - 1e-9:
        H.append(f'<p class="note">이 주행의 목표 속도는 {float(tgt):g} m/s 였습니다 (속도를 단계적으로 올리는 '
                 '과정의 주행).</p>')

    H.append('<h2>속도 그래프</h2><p class="note">파란 선이 측정 속도, 주황 선이 로봇에 준 명령 속도입니다. 점선이 기준 '
             f'{goal:g} m/s 이고, 옅게 칠한 구간이 측정 속도가 기준 이상이었던 시간입니다. 그래프 위에 마우스를 올리면 그 '
             '순간의 값이 보입니다.</p>')
    H.append('<div class="legend">'
             '<span><svg width="22" height="10"><line x1="0" y1="5" x2="22" y2="5" stroke="var(--s1)" stroke-width="2"/></svg>측정 속도</span>'
             '<span><svg width="22" height="10"><line x1="0" y1="5" x2="22" y2="5" stroke="var(--s2)" stroke-width="2"/></svg>명령 속도</span>'
             '</div>')
    H.append('<div class="chart" style="max-width:960px">' + line_svg(rows, st, goal, 'speed-data') + '</div>')

    def cell(key, fmt='{}', unit=''):
        v = run.get(key)
        if v in (None, ''):
            return '—'
        try:
            return fmt.format(float(v)) + unit
        except ValueError:
            return e(str(v))
    H.append('<h2>주행 요약</h2><div class="scroll" style="max-width:680px"><table>'
             '<tr><th>항목</th><th>값</th></tr>')
    items = [('측정 최고속도', f'{st["v_peak"]:.3f} m/s (주행 시작 후 {st["t_peak"]:.2f} s)'),
             (f'기준 {goal:g} m/s 이상으로 달린 시간',
              (f'{above:.2f} s ({st["above"][0]:.2f} s ~ {st["above"][1]:.2f} s)' if st['above'] else '없음')),
             ('이 주행의 목표 속도', cell('target_mps', '{:g}', ' m/s')),
             ('명령 속도의 최고값', f'{st["cmd_peak"]:.3f} m/s'),
             ('가속도 / 감속도 설정', f'{cell("accel_mps2", "{:g}")} / {cell("decel_mps2", "{:g}", " m/s²")}'),
             ('목표 속도 유지 설정', cell('hold_s', '{:g}', ' s')),
             ('이동 거리 (주행 기록계)', f'{st["distance"]:.3f} m'),
             ('이동 거리 (줄자)', cell('tape_distance_m', '{:.3f}', ' m')),
             ('직선에서 옆으로 벗어난 최대', f'{st["lat_max"] * 1000:.1f} mm'),
             ('감속 시작부터 정지까지', cell('stop_distance_m', '{:.3f}', ' m')),
             ('주행 시간', f'{st["duration"]:.2f} s'),
             ('종료', e(END_KR.get(str(run.get('end_reason', '')), str(run.get('end_reason', '') or '—')))),
             ('배터리', cell('battery_pct', '{:.1f}', ' %'))]
    for k, v in items:
        H.append(f'<tr><td>{e(k)}</td><td>{v}</td></tr>')
    H.append('</table></div>')

    H.append('<h2>주행 로그</h2><p class="note">0.1 초 간격으로 줄인 것입니다 (기록은 0.02 초 간격). '
             f'전체 기록: <a href="{e(csv_name)}">{e(csv_name)}</a></p>'
             '<div class="scroll" style="max-height:460px;overflow-y:auto"><table><tr><th>시각 [s]</th><th>구간</th>'
             '<th>명령 속도 [m/s]</th><th>측정 속도 [m/s]</th><th>이동 거리 [m]</th>'
             f'<th>기준 {goal:g} m/s 이상</th></tr>')
    nxt = 0.0
    for i, r in enumerate(rows):
        if r['t'] + 1e-9 >= nxt or i == len(rows) - 1:
            ok = r['v'] >= goal - 1e-9
            H.append(f'<tr><td>{r["t"]:.2f}</td><td>{e(PHASE_KR.get(r["phase"], r["phase"]))}</td>'
                     f'<td>{r["cmd"]:.3f}</td><td>{"<b>" if ok else ""}{r["v"]:.3f}{"</b>" if ok else ""}</td>'
                     f'<td>{r["s"]:.3f}</td><td>{"✓" if ok else ""}</td></tr>')
            nxt = r['t'] + 0.1
    H.append('</table></div>')

    H.append('<h2>측정 방법</h2><p class="note">'
             '1) 로봇을 정지 상태에서 직선으로 가속합니다. 측정 속도가 목표에 닿으면 (설정한 시간만큼 유지한 뒤) '
             '감속해 멈춥니다. 2) 측정 속도는 로봇의 주행 기록계(바퀴 회전으로 잰 위치)가 0.2 초 동안 나아간 거리를 그 '
             f'시간으로 나눈 값입니다. 로봇에 준 명령 속도가 아닙니다. 3) 측정 속도의 최고값이 {goal:g} m/s 이상이면 '
             '달성입니다.</p>')
    H.append(f'<div id="tip"></div><script>{JS}{JS_LINE}</script></main></body></html>')
    return '\n'.join(H)


def speed_report(log_csv=None, runs_csv=None, goal=1.0, out=None, log=print):
    """Item 3 report for ONE run from its time series (None = the newest run
    of speed_runs.csv). Returns {'out', 'stats', 'session', 'lines'}."""
    import shutil
    runs = read_speed_runs(runs_csv)
    if log_csv is None:
        cand = [r for r in runs if r.get('log') and os.path.isfile(r['log'])]
        if not cand:
            raise ReportError(f'no speed run with a time series in {runs_csv or SPEED_DIR}')
        log_csv = cand[-1]['log']
    if not os.path.isfile(log_csv):
        # a run id / file name instead of a path
        guess = glob.glob(os.path.join(SPEED_DIR, f'*{os.path.basename(str(log_csv)).replace(".csv", "")}*.csv'))
        guess = [g for g in guess if os.path.basename(g) != 'speed_runs.csv']
        if not guess:
            raise ReportError(f'{log_csv}: no such time series')
        log_csv = sorted(guess)[-1]
    rows = read_speed_log(log_csv)
    if len(rows) < 5:
        raise ReportError(f'{log_csv}: no usable samples')
    base = os.path.basename(log_csv)
    run = next((r for r in runs if os.path.basename(r.get('log') or '') == base), {})
    st = speed_stats(rows, goal)
    session = base[:-4] + SPEED_SUFFIX
    folder = os.path.dirname(os.path.abspath(out)) if out else os.path.join(IMAGE_ROOT, session)
    os.makedirs(folder, exist_ok=True)
    out = out or os.path.join(folder, 'report.html')
    shutil.copyfile(log_csv, os.path.join(folder, 'drive_log.csv'))
    with open(out, 'w', encoding='utf-8') as f:
        f.write(render_speed(rows, st, goal, run, session, 'drive_log.csv'))
    write_index(os.path.dirname(folder))
    lines = drive_log_lines(rows, 0.5, goal)
    for ln in lines:
        log(ln)
    above = st['above'][2] if st['above'] else 0.0
    log(f'  measured peak {st["v_peak"]:.3f} m/s at {st["t_peak"]:.2f} s; at or above {goal:g} m/s for '
        f'{above:.2f} s without a break; travelled {st["distance"]:.3f} m -> '
        + (f'{goal:g} m/s REACHED' if st['reached'] else f'{goal:g} m/s NOT reached'))
    log(f'report: {out}')
    return {'out': out, 'stats': st, 'session': session, 'lines': lines}


# ================================================================ index
def write_index(root=None):
    """results/ktl_test/index.html: every run folder that has a report,
    newest first. Rewritten whenever a report is written."""
    root = root or IMAGE_ROOT
    items = []
    for d in sorted(glob.glob(os.path.join(root, '*')), reverse=True):
        if not os.path.isfile(os.path.join(d, 'report.html')):
            continue
        name = os.path.basename(d)
        kind = ('항목 1 — 이송 후 TCP 반복위치 오차' if name.endswith(TCP_SUFFIX)
                else '항목 2 — 위치추정 오차' if name.endswith(LOC_SUFFIX)
                else '항목 3 — 최고속도' if name.endswith(SPEED_SUFFIX) else '')
        m = re.match(r'(\d{4})(\d{2})(\d{2})_(\d{2})(\d{2})(\d{2})', name)
        when = '{}-{}-{} {}:{}:{}'.format(*m.groups()) if m else ''
        made = time.strftime('%Y-%m-%d %H:%M', time.localtime(os.path.getmtime(os.path.join(d, 'report.html'))))
        items.append((name, kind, when, made))
    e = html.escape
    H = ['<!doctype html><html lang="ko"><head><meta charset="utf-8">',
         '<meta name="viewport" content="width=device-width,initial-scale=1">',
         f'<title>KTL 시험 결과</title><style>{CSS}</style></head><body><main>',
         '<h1>KTL 시험 결과</h1>',
         '<p class="sub">저장된 사진에서 다시 계산한 결과 문서입니다.</p>']
    if not items:
        H.append('<p class="note">아직 만든 문서가 없습니다.</p>')
    else:
        H.append('<div class="scroll"><table><tr><th>시험 시작</th><th>항목</th><th>문서</th>'
                 '<th>문서 작성</th></tr>')
        for name, kind, when, made in items:
            H.append(f'<tr><td>{e(when)}</td><td style="text-align:left">{e(kind)}</td>'
                     f'<td style="text-align:left"><a href="{e(name)}/report.html">{e(name)}</a></td>'
                     f'<td>{e(made)}</td></tr>')
        H.append('</table></div>')
    H.append('</main></body></html>')
    os.makedirs(root, exist_ok=True)
    out = os.path.join(root, 'index.html')
    with open(out, 'w', encoding='utf-8') as f:
        f.write('\n'.join(H))
    return out
