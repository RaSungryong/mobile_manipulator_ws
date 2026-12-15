#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""Drive-area design drawing (TIME Hi TECH, 2025-12-10, THI-20251210-001..003) re-made from the
entities read out of the original DWG.

  python3 make_drawing.py --from-dwg PATH.dwg     read the DWG (own reader), store entities, write outputs
  python3 make_drawing.py                         re-make the outputs from drive_area_entities.json.gz

Outputs, next to this file:
  drive_area_entities.json.gz        every entity read from the DWG (the source of the other files)
  drive_area_design_20251210.dxf     DXF R12 (AC1009), text in cp949 (ANSI_949)
  drive_area_design_20251210.pdf     vector PDF, one sheet per page
  drive_area_design_20251210_sheet{1,2,3}.png   (made from the PDF with pdftoppm, when available)

What is and is not carried over is listed in README_kr.md.
"""
import argparse, gzip, json, math, os, re, subprocess, sys

HERE = os.path.dirname(os.path.abspath(__file__))
NAME = 'drive_area_design_20251210'
ENT_JSON = os.path.join(HERE, 'drive_area_entities.json.gz')
READER_DIR = os.path.join(HERE, '..', 'discussions', 'tag_layout_revision')

SHEET_TITLE = ('THI-20251210-001', 'THI-20251210-002', 'THI-20251210-003')
SPLINE_TOL = 0.02                              # mm, polyline approximation of a spline
CENTER2 = (19.05, -3.175, 3.175, -3.175)       # acadiso.lin CENTER2, x LT_SCALE below
LT_SCALE = 30.0 * 0.3                          # assumed LTSCALE 30 (not read) x the entities' own 0.3
LAYER_ASCII = {'가상선': 'PHANTOM_KR', '중심선': 'CENTER_KR'}     # R12 layer names must be ASCII

ACI_RGB = {1: (255, 0, 0), 2: (255, 255, 0), 3: (0, 255, 0), 4: (0, 255, 255), 5: (0, 0, 255),
           6: (255, 0, 255), 7: (255, 255, 255), 8: (128, 128, 128), 9: (192, 192, 192),
           31: (255, 191, 127), 103: (38, 76, 57), 255: (255, 255, 255)}
ON_WHITE = {1: (200, 30, 30), 2: (150, 120, 0), 3: (0, 130, 40), 4: (0, 120, 150), 5: (30, 60, 200),
            6: (160, 0, 160), 7: (20, 20, 20), 8: (110, 110, 110), 9: (140, 140, 140),
            31: (170, 110, 40), 103: (38, 76, 57), 255: (20, 20, 20)}


# ---------------------------------------------------------------------------------------------
def read_dwg(path):
    sys.path.insert(0, READER_DIR)
    from dwg_read_objects import parse
    out, stats, errs = parse(path)
    if errs:
        raise SystemExit('reader errors: %r' % dict(errs))
    with gzip.open(ENT_JSON, 'wt', encoding='utf-8') as f:
        json.dump({'source': os.path.basename(path), 'object_types': {str(k): v for k, v in sorted(stats.items())},
                   'entities': out}, f, ensure_ascii=False)
    return out


def load():
    with gzip.open(ENT_JSON, 'rt', encoding='utf-8') as f:
        return json.load(f)['entities']


class Drawing(object):
    def __init__(self, E):
        self.layers = {e['h']: e for e in E if e['t'] == 'LAYER'}
        self.ltypes = {e['h']: e['name'] for e in E if e['t'] == 'LTYPE'}
        for l in self.layers.values():
            l['lt'] = next((self.ltypes[h] for h in l.get('handles', []) if h in self.ltypes), 'Continuous')
        self.block_name = {}                         # block header handle -> real name
        self.block_ents = {}
        for e in E:
            if e['t'] == 'BLOCK' and 'owner' in e:
                self.block_name[e['owner']] = e['name']
        for e in E:
            if e.get('owner') in self.block_name and e['t'] not in ('BLOCK', 'ENDBLK'):
                self.block_ents.setdefault(e['owner'], []).append(e)
        self.model = [e for e in E if e.get('mode') == 2 and e['t'] not in ('BLOCK', 'ENDBLK')]

    def layer(self, e):
        return self.layers[e['layer']]

    def aci(self, e, inherit=7):
        c = e.get('color', 256)
        if c == 256:
            return self.layer(e).get('aci', 7)
        if c == 0:
            return inherit                            # ByBlock
        return c

    def ltype(self, e):
        if 'ltype' in e:
            return self.ltypes.get(e['ltype'], 'Continuous')
        if e.get('ltflag') == 2:
            return 'Continuous'
        return self.layer(e)['lt']


def spline_points(e, tol=SPLINE_TOL):
    """Polyline through a non-rational B-spline (de Boor), simplified to `tol`."""
    k, t, c = e['deg'], e['knots'], e['ctrl']
    if e.get('fit') and not c:
        return [tuple(p) for p in e['fit']]
    n = len(c)

    def at(u):
        s = k
        while s < n - 1 and t[s + 1] <= u:
            s += 1
        d = [list(c[j + s - k]) for j in range(k + 1)]
        for r in range(1, k + 1):
            for j in range(k, r - 1, -1):
                den = t[j + 1 + s - r] - t[j + s - k]
                a = 0.0 if den == 0 else (u - t[j + s - k]) / den
                d[j] = [(1 - a) * d[j - 1][0] + a * d[j][0], (1 - a) * d[j - 1][1] + a * d[j][1]]
        return tuple(d[k])

    us = []
    for s in range(k, n):
        if t[s + 1] > t[s]:
            us += [t[s] + (t[s + 1] - t[s]) * i / 8.0 for i in range(8)]
    us.append(t[n])
    pts = [at(min(u, t[n] - 1e-12)) if u >= t[n] else at(u) for u in us]
    pts[-1] = tuple(c[-1]) if t[n] == t[-1] else pts[-1]

    def simplify(a, b):
        if b <= a + 1:
            return []
        (x0, y0), (x1, y1) = pts[a], pts[b]
        L = math.hypot(x1 - x0, y1 - y0) or 1e-12
        dmax, im = 0.0, None
        for i in range(a + 1, b):
            d = abs((x1 - x0) * (pts[i][1] - y0) - (y1 - y0) * (pts[i][0] - x0)) / L
            if d > dmax:
                dmax, im = d, i
        if dmax <= tol:
            return []
        return simplify(a, im) + [im] + simplify(im, b)
    keep = [0] + simplify(0, len(pts) - 1) + [len(pts) - 1]
    return [pts[i] for i in keep]


def mtext_lines(s):
    """MTEXT content -> (plain lines, centred paragraph?)."""
    centred = bool(re.search(r'\\pxqc', s))
    s = re.sub(r'\\[fFACHQTWp][^;]*;', '', s)
    s = s.replace('{', '').replace('}', '')
    return [ln.strip() for ln in s.split('\\P')], centred


def texts_of(e):
    """A TEXT / MTEXT as a list of (x, y, height, rotation_deg, string, anchor) with anchor
    'l' = left baseline, 'm' = middle centre."""
    if e['t'] == 'TEXT':
        return [(e['ins'][0], e['ins'][1], e['hgt'], math.degrees(e.get('rot', 0.0)), e['text'], 'l')]
    lines, centred = mtext_lines(e['text'])
    rot = math.atan2(e['xdir'][1], e['xdir'][0])
    h, (x, y) = e['hgt'], e['ins']
    step = h * 5.0 / 3.0
    ux, uy = math.cos(rot), math.sin(rot)
    out = []
    n = len(lines)
    for i, ln in enumerate(lines):
        if not ln:
            continue
        if e.get('att') == 5:                           # middle centre
            off = ((n - 1) / 2.0 - i) * step
            out.append((x - uy * off, y + ux * off, h, math.degrees(rot), ln, 'm'))
        else:                                           # top left (optionally a centred paragraph)
            down = h * 0.5 + i * step
            cx = e.get('rw', 0.0) / 2.0 if centred and e.get('rw', 0.0) > 0 else None
            if cx is None:
                out.append((x + uy * (down + h * 0.5), y - ux * (down + h * 0.5), h, math.degrees(rot), ln, 'l'))
            else:
                out.append((x + ux * cx + uy * down, y + uy * cx - ux * down, h, math.degrees(rot), ln, 'm'))
    return out


# ---------------------------------------------------------------------------------------------
class Dxf(object):
    def __init__(self):
        self.L = []

    def g(self, code, value):
        if isinstance(value, float):
            value = ('%.6f' % value).rstrip('0').rstrip('.')
            if value in ('-0', ''):
                value = '0'
        self.L.append('%3d' % code); self.L.append(str(value))

    def pt(self, x, y, base=10):
        self.g(base, float(x)); self.g(base + 10, float(y)); self.g(base + 20, 0.0)


def lname(name):
    name = LAYER_ASCII.get(name, name)
    return re.sub(r'[^A-Z0-9_$-]', '_', name.upper())


def write_dxf(D, path):
    d = Dxf()
    xs = [p[0] for e in D.model if e['t'] == 'LINE' for p in e['p']]
    ys = [p[1] for e in D.model if e['t'] == 'LINE' for p in e['p']]
    d.g(0, 'SECTION'); d.g(2, 'HEADER')
    d.g(9, '$ACADVER'); d.g(1, 'AC1009')
    d.g(9, '$DWGCODEPAGE'); d.g(3, 'ANSI_949')
    d.g(9, '$INSBASE'); d.pt(0, 0)
    d.g(9, '$EXTMIN'); d.pt(min(xs), min(ys))
    d.g(9, '$EXTMAX'); d.pt(max(xs), max(ys))
    d.g(9, '$LTSCALE'); d.g(40, 1.0)
    d.g(0, 'ENDSEC')
    d.g(0, 'SECTION'); d.g(2, 'TABLES')
    d.g(0, 'TABLE'); d.g(2, 'LTYPE'); d.g(70, 2)
    d.g(0, 'LTYPE'); d.g(2, 'CONTINUOUS'); d.g(70, 0); d.g(3, 'Solid line'); d.g(72, 65); d.g(73, 0); d.g(40, 0.0)
    pat = [v * LT_SCALE for v in CENTER2]
    d.g(0, 'LTYPE'); d.g(2, 'CENTER2'); d.g(70, 0); d.g(3, 'Center (.5x) ____ _ ____ _'); d.g(72, 65)
    d.g(73, len(pat)); d.g(40, sum(abs(v) for v in pat))
    for v in pat:
        d.g(49, v)
    d.g(0, 'ENDTAB')
    used = sorted({D.layer(e)['name'] for e in D.model} | {D.layer(e)['name'] for b in D.used_blocks for e in D.block_ents[b]})
    d.g(0, 'TABLE'); d.g(2, 'LAYER'); d.g(70, len(used))
    for n in used:
        l = next(v for v in D.layers.values() if v['name'] == n)
        d.g(0, 'LAYER'); d.g(2, lname(n)); d.g(70, 0); d.g(62, l.get('aci', 7))
        d.g(6, 'CENTER2' if l['lt'].upper().startswith('CENTER') else 'CONTINUOUS')
    d.g(0, 'ENDTAB')
    d.g(0, 'TABLE'); d.g(2, 'STYLE'); d.g(70, 2)
    for n, font, big in (('STANDARD', 'txt', ''), ('KOR', 'simplex.shx', 'whgtxt.shx')):
        d.g(0, 'STYLE'); d.g(2, n); d.g(70, 0); d.g(40, 0.0); d.g(41, 1.0); d.g(50, 0.0); d.g(71, 0)
        d.g(42, 2.5); d.g(3, font); d.g(4, big)
    d.g(0, 'ENDTAB')
    d.g(0, 'ENDSEC')

    def common(e, kind, inherit=None):
        d.g(0, kind); d.g(8, lname(D.layer(e)['name']))
        c = e.get('color', 256)
        if c != 256:
            d.g(62, c)                                # 0 = ByBlock
        if D.ltype(e).upper().startswith('CENTER') and not D.layer(e)['lt'].upper().startswith('CENTER'):
            d.g(6, 'CENTER2')

    def poly(e, pts, closed):
        common(e, 'POLYLINE'); d.g(66, 1); d.pt(0, 0); d.g(70, 1 if closed else 0)
        for x, y in pts:
            d.g(0, 'VERTEX'); d.g(8, lname(D.layer(e)['name'])); d.pt(x, y)
        d.g(0, 'SEQEND'); d.g(8, lname(D.layer(e)['name']))

    def text(e):
        for x, y, h, rot, s, anchor in texts_of(e):
            common(e, 'TEXT'); d.pt(x, y); d.g(40, float(h)); d.g(1, s)
            if rot:
                d.g(50, float(rot))
            d.g(7, 'KOR' if any(ord(ch) > 127 for ch in s) else 'STANDARD')
            if anchor == 'm':
                d.g(72, 4); d.pt(x, y, 11)

    def entity(e):
        t = e['t']
        if t == 'LINE':
            common(e, 'LINE'); d.pt(*e['p'][0]); d.pt(*e['p'][1], base=11)
        elif t == 'ARC':
            common(e, 'ARC'); d.pt(*e['c']); d.g(40, float(e['r']))
            d.g(50, math.degrees(e['a'][0]) % 360.0); d.g(51, math.degrees(e['a'][1]) % 360.0)
        elif t == 'CIRCLE':
            common(e, 'CIRCLE'); d.pt(*e['c']); d.g(40, float(e['r']))
        elif t == 'POINT':
            common(e, 'POINT'); d.pt(*e['pt'])
        elif t == 'LWPOLYLINE':
            poly(e, e['p'], e.get('closed', False))
        elif t == 'SPLINE':
            poly(e, spline_points(e), False)
        elif t in ('TEXT', 'MTEXT'):
            text(e)
        elif t == 'INSERT':
            common(e, 'INSERT'); d.g(2, D.dxf_block[e['block']]); d.pt(*e['ins'])
            d.g(41, float(e['sx'])); d.g(42, float(e['sy'])); d.g(50, math.degrees(e['rot']))
        elif t == 'LINEAR':
            common(e, 'DIMENSION'); d.g(2, D.dxf_block[e['block']]); d.pt(*e['p10']); d.pt(*e['mid'], base=11)
            d.g(70, 0); d.g(1, e.get('utext') or '')
            d.pt(*e['p13'], base=13); d.pt(*e['p14'], base=14); d.g(50, math.degrees(e.get('dimrot', 0.0)))
        else:
            raise ValueError('unhandled entity %s' % t)

    d.g(0, 'SECTION'); d.g(2, 'BLOCKS')
    for b in D.used_blocks:
        n = D.dxf_block[b]
        d.g(0, 'BLOCK'); d.g(8, '0'); d.g(2, n); d.g(70, 1 if n.startswith('*') else 0); d.pt(0, 0); d.g(3, n)
        for e in D.block_ents[b]:
            entity(e)
        d.g(0, 'ENDBLK'); d.g(8, '0')
    d.g(0, 'ENDSEC')
    d.g(0, 'SECTION'); d.g(2, 'ENTITIES')
    for e in D.model:
        entity(e)
    d.g(0, 'ENDSEC'); d.g(0, 'EOF')
    with open(path, 'w', encoding='cp949', newline='\r\n') as f:
        f.write('\n'.join(d.L) + '\n')


def resolve_blocks(D):
    """Blocks the model space actually uses (dimension blocks and what they insert), with DXF names."""
    used = []

    def visit(b):
        if b in used:
            return
        for e in D.block_ents.get(b, []):
            if e['t'] == 'INSERT':
                visit(e['block'])
        used.append(b)
    for e in D.model:
        if e['t'] in ('INSERT', 'LINEAR') and 'block' in e:
            visit(e['block'])
    D.used_blocks = used
    D.dxf_block, n = {}, 0
    for b in used:
        name = D.block_name[b]
        if name.startswith('*D'):
            n += 1
            D.dxf_block[b] = '*D%d' % n
        else:
            D.dxf_block[b] = re.sub(r'[^A-Z0-9_$-]', '_', name.upper())


# ---------------------------------------------------------------------------------------------
def flat_entities(D):
    """Model space with dimensions and inserts expanded: (entity, transform, inherited colour)."""
    out = []

    def tr(m, x, y):
        return m[0] * x + m[1] * y + m[2], m[3] * x + m[4] * y + m[5]

    def walk(ents, m, colour):
        for e in ents:
            if e['t'] == 'LINEAR':
                walk(D.block_ents[e['block']], m, D.aci(e, colour))
            elif e['t'] == 'INSERT':
                c, s = math.cos(e['rot']), math.sin(e['rot'])
                l = (c * e['sx'], -s * e['sy'], e['ins'][0], s * e['sx'], c * e['sy'], e['ins'][1])
                mm = (m[0] * l[0] + m[1] * l[3], m[0] * l[1] + m[1] * l[4], m[0] * l[2] + m[1] * l[5] + m[2],
                      m[3] * l[0] + m[4] * l[3], m[3] * l[1] + m[4] * l[4], m[3] * l[2] + m[4] * l[5] + m[5])
                walk(D.block_ents[e['block']], mm, D.aci(e, colour))
            elif e['t'] != 'POINT':
                out.append((e, m, D.aci(e, colour)))
    walk(D.model, (1, 0, 0, 0, 1, 0), 7)
    return out, tr


def write_pdf(D, path):
    from reportlab.pdfgen import canvas
    from reportlab.pdfbase import pdfmetrics
    from reportlab.pdfbase.cidfonts import UnicodeCIDFont
    pdfmetrics.registerFont(UnicodeCIDFont('HYGothic-Medium'))
    flat, tr = flat_entities(D)

    def bbox(e, m):
        if e['t'] == 'LINE':
            ps = e['p']
        elif e['t'] in ('ARC', 'CIRCLE'):
            ps = [(e['c'][0] - e['r'], e['c'][1] - e['r']), (e['c'][0] + e['r'], e['c'][1] + e['r'])]
        elif e['t'] == 'LWPOLYLINE':
            ps = e['p']
        elif e['t'] == 'SPLINE':
            ps = e['ctrl'] or e['fit']
        else:
            ps = [e['ins']]
        ps = [tr(m, *p) for p in ps]
        return min(p[0] for p in ps), min(p[1] for p in ps), max(p[0] for p in ps), max(p[1] for p in ps)

    # the three sheet borders are the three LWPOLYLINEs of the model space
    frames = sorted(bbox(e, (1, 0, 0, 0, 1, 0)) for e in D.model if e['t'] == 'LWPOLYLINE')
    assert len(frames) == 3, 'expected three sheet borders'
    sheets = [[], [], []]
    for item in flat:
        b = bbox(item[0], item[1])
        cx = (b[0] + b[2]) / 2.0
        k = min(range(3), key=lambda i: 0.0 if frames[i][0] <= cx <= frames[i][2]
                else min(abs(cx - frames[i][0]), abs(cx - frames[i][2])))
        sheets[k].append(item)
    PW, PH, MARGIN = 1190.55, 841.89, 28.0                  # A3 landscape, points
    cv = canvas.Canvas(path, pagesize=(PW, PH))
    cv.setTitle('Drive area design 2025-12-10 (re-made from the DWG)')
    for k, items in enumerate(sheets):
        bb = [bbox(e, m) for e, m, _ in items]
        x0, y0 = min(b[0] for b in bb), min(b[1] for b in bb)
        x1, y1 = max(b[2] for b in bb), max(b[3] for b in bb)
        s = min((PW - 2 * MARGIN) / (x1 - x0), (PH - 2 * MARGIN) / (y1 - y0))
        ox = MARGIN + ((PW - 2 * MARGIN) - (x1 - x0) * s) / 2 - x0 * s
        oy = MARGIN + ((PH - 2 * MARGIN) - (y1 - y0) * s) / 2 - y0 * s

        def P(m, x, y):
            x, y = tr(m, x, y)
            return ox + x * s, oy + y * s
        cv.setLineCap(1); cv.setLineJoin(1)
        for e, m, aci in items:
            r, g, b = ON_WHITE.get(aci, (20, 20, 20))
            cv.setStrokeColorRGB(r / 255.0, g / 255.0, b / 255.0); cv.setFillColorRGB(r / 255.0, g / 255.0, b / 255.0)
            cv.setLineWidth(0.35)
            if D.ltype(e).upper().startswith('CENTER'):
                cv.setDash([abs(v) * LT_SCALE * s for v in CENTER2])
            else:
                cv.setDash()
            t = e['t']
            if t == 'LINE':
                (xa, ya), (xb, yb) = P(m, *e['p'][0]), P(m, *e['p'][1])
                cv.line(xa, ya, xb, yb)
            elif t in ('ARC', 'CIRCLE', 'SPLINE', 'LWPOLYLINE'):
                if t == 'CIRCLE':
                    pts = [(e['c'][0] + e['r'] * math.cos(a * math.pi / 36), e['c'][1] + e['r'] * math.sin(a * math.pi / 36)) for a in range(73)]
                elif t == 'ARC':
                    a0, a1 = e['a']
                    if a1 <= a0:
                        a1 += 2 * math.pi
                    n = max(2, int((a1 - a0) / (math.pi / 36)) + 1)
                    pts = [(e['c'][0] + e['r'] * math.cos(a0 + (a1 - a0) * i / n), e['c'][1] + e['r'] * math.sin(a0 + (a1 - a0) * i / n)) for i in range(n + 1)]
                elif t == 'SPLINE':
                    pts = spline_points(e)
                else:
                    pts = list(e['p']) + ([e['p'][0]] if e.get('closed') else [])
                pa = cv.beginPath()
                q = [P(m, *p) for p in pts]
                pa.moveTo(*q[0])
                for xy in q[1:]:
                    pa.lineTo(*xy)
                cv.drawPath(pa, stroke=1, fill=0)
            elif t in ('TEXT', 'MTEXT'):
                for x, y, h, rot, txt, anchor in texts_of(e):
                    px, py = P(m, x, y)
                    size = h * s / 0.72
                    font = 'HYGothic-Medium' if any(ord(ch) > 127 for ch in txt) else 'Helvetica'
                    cv.saveState(); cv.translate(px, py); cv.rotate(rot); cv.setFont(font, size)
                    if anchor == 'm':
                        cv.drawCentredString(0, -0.36 * size, txt)
                    else:
                        cv.drawString(0, 0, txt)
                    cv.restoreState()
        cv.setDash(); cv.setFillColorRGB(0.4, 0.4, 0.4); cv.setFont('Helvetica', 7)
        cv.drawString(MARGIN, 12, '%s  |  re-made from "2025.12.10 drive area design draft" DWG entities (make_drawing.py)  |  sheet %d / 3'
                      % (SHEET_TITLE[k], k + 1))
        cv.showPage()
    cv.save()


def main():
    ap = argparse.ArgumentParser(description=__doc__.split('\n')[0])
    ap.add_argument('--from-dwg')
    a = ap.parse_args()
    E = read_dwg(a.from_dwg) if a.from_dwg else load()
    D = Drawing(E)
    resolve_blocks(D)
    dxf, pdf = os.path.join(HERE, NAME + '.dxf'), os.path.join(HERE, NAME + '.pdf')
    write_dxf(D, dxf)
    write_pdf(D, pdf)
    try:
        subprocess.check_call(['pdftoppm', '-r', '200', '-png', pdf, os.path.join(HERE, NAME + '_sheet')])
        for k in (1, 2, 3):
            os.replace(os.path.join(HERE, '%s_sheet-%d.png' % (NAME, k)), os.path.join(HERE, '%s_sheet%d.png' % (NAME, k)))
    except Exception as exc:
        print('PNG sheets not made (%s)' % exc)
    import collections
    print('model space:', dict(collections.Counter(e['t'] for e in D.model)))
    print('blocks written:', len(D.used_blocks), sorted(set(D.dxf_block.values()))[:4], '...')
    print('dimension values:', sorted({round(e['meas'], 1) for e in D.model if e['t'] == 'LINEAR'}))


if __name__ == '__main__':
    main()
