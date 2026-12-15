#!/usr/bin/env python3
"""Minimal AC1032 object reader (own code): LINE, LWPOLYLINE, CIRCLE, ARC, TEXT, MTEXT,
INSERT, DIMENSION, POLYLINE/VERTEX, SPLINE, POINT, BLOCK_HEADER, LAYER. Read-only; output JSON."""
import struct, sys, json, math, collections
from dwg_read_sections import read_sections

class Bits:
    def __init__(s, data, bitpos=0): s.d = data; s.p = bitpos
    def B(s):
        v = (s.d[s.p >> 3] >> (7 - (s.p & 7))) & 1; s.p += 1; return v
    def bits(s, n):
        v = 0
        for _ in range(n): v = (v << 1) | s.B()
        return v
    def BB(s): return s.bits(2)
    def RC(s):
        if s.p & 7 == 0:
            v = s.d[s.p >> 3]; s.p += 8; return v
        return s.bits(8)
    def raw(s, n): return bytes(s.RC() for _ in range(n))
    def RS(s): return struct.unpack('<H', s.raw(2))[0]
    def RL(s): return struct.unpack('<I', s.raw(4))[0]
    def RD(s): return struct.unpack('<d', s.raw(8))[0]
    def BS(s):
        c = s.BB()
        return s.RS() if c == 0 else s.RC() if c == 1 else 0 if c == 2 else 256
    def BL(s):
        c = s.BB()
        return s.RL() if c == 0 else s.RC() if c == 1 else 0 if c == 2 else None
    def BLL(s):
        n = s.bits(3); v = 0
        for i in range(n): v |= s.RC() << (8 * i)
        return v
    def BD(s):
        c = s.BB()
        return s.RD() if c == 0 else 1.0 if c == 1 else 0.0 if c == 2 else float('nan')
    def DD(s, default):
        c = s.BB()
        if c == 0: return default
        if c == 3: return s.RD()
        b = bytearray(struct.pack('<d', default))
        if c == 1:
            b[0:4] = s.raw(4)
        else:
            b[4:6] = s.raw(2); b[0:4] = s.raw(4)
        return struct.unpack('<d', bytes(b))[0]
    def BD3(s): return (s.BD(), s.BD(), s.BD())
    def RD2(s): return (s.RD(), s.RD())
    def BT(s): return 0.0 if s.B() else s.BD()
    def BE(s): return (0.0, 0.0, 1.0) if s.B() else s.BD3()
    def H(s):
        code = s.bits(4); cnt = s.bits(4); v = 0
        for _ in range(cnt): v = (v << 8) | s.RC()
        return code, v
    def TU(s):
        n = s.BS()
        return s.raw(2 * n).decode('utf-16-le', 'replace').rstrip('\0')

def mod_short(d, p):
    v = 0; sh = 0
    while True:
        w = d[p] | (d[p+1] << 8); p += 2
        v |= (w & 0x7FFF) << sh; sh += 15
        if not (w & 0x8000): break
    return v, p
def mod_char(d, p, signed=False):
    v = 0; sh = 0
    while True:
        b = d[p]; p += 1
        if b & 0x80:
            v |= (b & 0x7F) << sh; sh += 7
        else:
            if signed:
                v |= (b & 0x3F) << sh
                if b & 0x40: v = -v
            else:
                v |= b << sh
            break
    return v, p

def handle_map(hs):
    m = {}; p = 0
    while p < len(hs):
        size = (hs[p] << 8) | hs[p+1]
        if size <= 2: break
        end = p + size; q = p + 2; h = 0; loc = 0
        while q < end:
            dh, q = mod_char(hs, q); dl, q = mod_char(hs, q, True)
            h += dh; loc += dl; m[h] = loc
        p = end + 2
    return m

def absref(code, val, own):
    if code <= 5: return val
    if code == 6: return own + 1
    if code == 8: return own - 1
    if code == 0xA: return own + val
    if code == 0xC: return own - val
    return val

DIM = {20: 'ORDINATE', 21: 'LINEAR', 22: 'ALIGNED', 23: 'ANG3PT', 24: 'ANG2LN', 25: 'RADIUS', 26: 'DIAMETER'}
ENT = {1: 'TEXT', 7: 'INSERT', 10: 'VERTEX_2D', 15: 'POLYLINE_2D', 17: 'ARC', 18: 'CIRCLE', 19: 'LINE',
       44: 'MTEXT', 77: 'LWPOLYLINE', 78: 'HATCH', 35: 'ELLIPSE', 36: 'SPLINE', 27: 'POINT', 31: 'SOLID',
       4: 'BLOCK', 5: 'ENDBLK', 6: 'SEQEND', 2: 'ATTRIB', 3: 'ATTDEF', 45: 'LEADER', 34: 'VIEWPORT'}
ENT.update(DIM)

def parse(path):
    d, secs = read_sections(path)
    obj = secs['AcDb:AcDbObjects']; hm = handle_map(secs['AcDb:Handles'])
    out = []; stats = collections.Counter(); errs = collections.Counter()
    for handle, loc in sorted(hm.items()):
        try:
            size, p = mod_short(obj, loc)
            hsz, p = mod_char(obj, p)
            base = p * 8; bitsize = size * 8 - hsz
            b = Bits(obj, base)
            c = b.BB()
            typ = b.RC() if c == 0 else b.RC() + 0x1F0 if c == 1 else b.RS()
            stats[typ] += 1
            if typ not in ENT and typ not in (49, 51, 57): continue
            # string stream
            sb = None
            sp = base + bitsize - 1
            if Bits(obj, sp).B():
                sp -= 16; ds = Bits(obj, sp).RS()
                if ds & 0x8000:
                    sp -= 16; hi = Bits(obj, sp).RS(); ds = (ds & 0x7FFF) | (hi << 15)
                sb = Bits(obj, sp - ds)
            hb = Bits(obj, base + bitsize)
            _, h = b.H()
            while True:      # EED
                n = b.BS()
                if n == 0: break
                b.H(); b.raw(n)
            rec = {'h': h, 't': ENT.get(typ, typ)}
            if typ in (49, 51, 57):
                nreact = b.BL(); xmiss = b.B(); b.B()
                rec['name'] = sb.TU() if sb else ''
                rec['t'] = {49: 'BLOCK_HEADER', 51: 'LAYER', 57: 'LTYPE'}[typ]
                if typ == 51:
                    try:                      # xref index, flags, CMC colour
                        b.BS(); rec['flags'] = b.BS()        # R2007+: xref index only, then flags
                        b.BS(); rgb = b.BL(); b.RC()
                        kind = (rgb >> 24) & 0xFF
                        if kind == 0xC3: rec['aci'] = rgb & 0xFF
                        elif kind == 0xC2: rec['rgb'] = rgb & 0xFFFFFF
                    except Exception:
                        errs['layer colour'] += 1
                    hs = []                   # trailing handles; the linetype is among them
                    try:
                        for _ in range(8 + (nreact or 0)): hs.append(absref(*hb.H(), h))
                    except Exception:
                        pass
                    rec['handles'] = hs
                out.append(rec); continue
            if b.B():
                n = b.BLL(); b.raw(n)
            entmode = b.BB(); nreact = b.BL(); xmiss = b.B(); b.B()
            cr = b.BS(); cflag = cr >> 8; rec['color'] = cr & 0x1FF
            if cflag & 0x80: rec['rgb'] = b.BL() & 0xFFFFFF
            if cflag & 0x20: b.BL()
            rec['lts'] = b.BD(); ltf = b.BB(); psf = b.BB(); mf = b.BB(); b.RC()
            vs = (b.B(), b.B(), b.B()); rec['invis'] = b.BS(); b.RC()
            rec['mode'] = entmode
            # handles
            try:
                if entmode == 0: rec['owner'] = absref(*hb.H(), h)
                for _ in range(nreact or 0): hb.H()
                if not xmiss: hb.H()
                if cflag & 0x40: hb.H()
                rec['layer'] = absref(*hb.H(), h)
                if ltf == 3: rec['ltype'] = absref(*hb.H(), h)
                elif ltf: rec['ltflag'] = ltf            # 1 = ByBlock, 2 = Continuous
                if mf == 3: hb.H()
                if psf == 3: hb.H()
                for v in vs:
                    if v: hb.H()
            except Exception as e:
                errs['handles'] += 1
            if typ == 19:
                z0 = b.B(); x1 = b.RD(); x2 = b.DD(x1); y1 = b.RD(); y2 = b.DD(y1)
                rec['p'] = [(x1, y1), (x2, y2)]
            elif typ == 77:
                fl = b.BS()
                if fl & 4: b.BD()
                if fl & 8: b.BD()
                if fl & 2: b.BD()
                if fl & 1: b.BD3()
                n = b.BL(); nb = b.BL() if fl & 16 else 0
                nid = b.BL() if fl & 1024 else 0
                nw = b.BL() if fl & 32 else 0
                pts = [b.RD2()]
                for _ in range(n - 1):
                    x = b.DD(pts[-1][0]); y = b.DD(pts[-1][1]); pts.append((x, y))
                bul = [b.BD() for _ in range(nb)]
                rec['p'] = pts; rec['closed'] = bool(fl & 512)
                if any(abs(v) > 1e-9 for v in bul): rec['bulge'] = bul
            elif typ == 18:
                rec['c'] = b.BD3()[:2]; rec['r'] = b.BD()
            elif typ == 17:
                rec['c'] = b.BD3()[:2]; rec['r'] = b.BD(); b.BT(); b.BE(); rec['a'] = (b.BD(), b.BD())
            elif typ == 1:
                df = b.RC()
                if not df & 1: b.RD()
                ins = b.RD2()
                if not df & 2: rec['al'] = (b.DD(ins[0]), b.DD(ins[1]))
                b.BE(); b.BT()
                if not df & 4: b.RD()
                rot = 0.0 if df & 8 else b.RD()
                hgt = b.RD()
                wf = 1.0 if df & 0x10 else b.RD()
                rec['ins'] = ins; rec['rot'] = rot; rec['hgt'] = hgt; rec['text'] = sb.TU() if sb else ''
                rec['wf'] = wf
                if not df & 0x20: b.BS()
                rec['ha'] = 0 if df & 0x40 else b.BS()
                rec['va'] = 0 if df & 0x80 else b.BS()
            elif typ == 44:
                ins = b.BD3(); b.BD3(); xd = b.BD3(); rw = b.BD(); b.BD(); hgt = b.BD()
                rec['ins'] = ins[:2]; rec['hgt'] = hgt; rec['xdir'] = xd[:2]; rec['text'] = sb.TU() if sb else ''
                rec['att'] = b.BS(); b.BS(); rec['ext'] = (b.BD(), b.BD()); rec['rw'] = rw
            elif typ == 7:
                ins = b.BD3(); df = b.BB()
                if df == 0:
                    sx = b.RD(); sy = b.DD(sx); sz = b.DD(sx)
                elif df == 1:
                    sx = 1.0; sy = b.DD(1.0); sz = b.DD(1.0)
                elif df == 2:
                    sx = b.RD(); sy = sz = sx
                else: sx = sy = sz = 1.0
                rot = b.BD(); ext = b.BD3(); hasatt = b.B()
                if hasatt: b.BL()
                rec.update(ins=ins[:2], sx=sx, sy=sy, rot=rot, ext=ext)
                try: rec['block'] = absref(*hb.H(), h)
                except Exception: errs['inshandle'] += 1
            elif typ in DIM:
                b.RC(); b.BD3(); mid = b.RD2(); b.BD(); b.RC()
                ut = sb.TU() if sb else ''
                b.BD(); b.BD(); b.BD3(); b.BD(); b.BS(); b.BS(); b.BD(); meas = b.BD()
                b.B(); b.B(); b.B(); b.RD2()
                rec.update(mid=mid, meas=meas, utext=ut)
                if typ in (21, 22):
                    p13 = b.BD3(); p14 = b.BD3(); p10 = b.BD3(); b.BD()
                    rec.update(p13=p13[:2], p14=p14[:2], p10=p10[:2])
                    if typ == 21: rec['dimrot'] = b.BD()
                try:
                    hb.H(); rec['block'] = absref(*hb.H(), h)       # dimstyle, anonymous block
                except Exception:
                    errs['dim block'] += 1
            elif typ == 10:
                fl = b.RC(); pt = b.BD3(); sw = b.BD()
                if sw >= 0: b.BD()
                rec['pt'] = pt[:2]; rec['bulge'] = b.BD()
            elif typ == 15:
                rec['flag'] = b.BS()
            elif typ == 27:
                rec['pt'] = b.BD3()[:2]
            elif typ == 36:
                scen = b.BL(); sfl = b.BL(); kp = b.BL()        # R2013+: scenario, splineflags, knotparam
                if sfl & 1: scen = 2
                if kp == 15: scen = 1
                rec['deg'] = b.BL()
                nk = nc = nf = 0; wt = 0
                if scen & 1:
                    rec['rational'] = b.B(); rec['closed'] = b.B(); rec['periodic'] = b.B()
                    b.BD(); b.BD(); nk = b.BL(); nc = b.BL(); wt = b.B()
                else:
                    b.BD(); b.BD3(); b.BD3(); nf = b.BL()
                if max(nk, nc, nf) > 5000: raise ValueError('spline counts')
                rec['knots'] = [b.BD() for _ in range(nk)]
                ctrl = []; w = []
                for _ in range(nc):
                    ctrl.append(b.BD3()[:2])
                    if wt: w.append(b.BD())
                rec['ctrl'] = ctrl
                if w: rec['w'] = w
                rec['fit'] = [b.BD3()[:2] for _ in range(nf)]
            elif typ == 4:
                rec['name'] = sb.TU() if sb else ''
            out.append(rec)
        except Exception as e:
            errs[repr(e)[:60]] += 1
    return out, stats, errs

if __name__ == '__main__':
    out, stats, errs = parse(sys.argv[1])
    json.dump(out, open(sys.argv[2], 'w'), ensure_ascii=False)
    print('objects', sum(stats.values()), 'kept', len(out))
    print('types', sorted(stats.items(), key=lambda kv: -kv[1])[:40])
    print('errs', dict(errs))
    c = collections.Counter(r['t'] for r in out); print(c)
