#!/usr/bin/env python3
"""Minimal AC1032 (R2018) DWG container reader: decrypt header, page map, section map,
decompress sections. Own code, read-only."""
import struct, sys

def decrypt_header(b):
    seed = 1; out = bytearray()
    for i in range(0x6C):
        seed = (seed * 0x343fd + 0x269ec3) & 0xFFFFFFFF
        out.append(b[i] ^ ((seed >> 16) & 0xFF))
    return bytes(out)

def decompress(src, out_size):
    dst = bytearray(); p = 0
    def rd():
        nonlocal p
        v = src[p]; p += 1; return v
    def lit_count(code):
        low = code & 0xF
        if low == 0:
            while True:
                b = rd()
                if b: break
                low += 0xFF
            low += 0xF + b
        return low + 3
    def copy_lit(n):
        nonlocal p
        dst.extend(src[p:p+n]); p += n
        return rd()
    def comp_bytes(op, bits):
        c = op & bits
        if c == 0:
            while True:
                b = rd()
                if b: break
                c += 0xFF
            c += b + bits
        return c + 2
    op = rd()
    if (op & 0xF0) == 0:
        op = copy_lit(lit_count(op))
    while op != 0x11:
        off = 0
        if op < 0x10 or op >= 0x40:
            cb = (op >> 4) - 1
            op2 = rd()
            off = (((op >> 2) & 3) | (op2 << 2)) + 1
        elif op < 0x20:
            cb = comp_bytes(op, 0b0111)
            off = (op & 8) << 11
            fb = rd(); off |= fb >> 2; off |= rd() << 6; off += 0x4000; op = fb
        else:
            cb = comp_bytes(op, 0b00011111)
            fb = rd(); off |= fb >> 2; off |= rd() << 6; off += 1; op = fb
        pos = len(dst)
        for i in range(cb):
            dst.append(dst[pos - off + i])
        lc = op & 3
        if lc == 0:
            op = rd()
            if (op & 0xF0) == 0:
                lc = lit_count(op)
        if lc > 0:
            op = copy_lit(lc)
        if len(dst) >= out_size and p >= len(src): break
    return bytes(dst)

def read_sections(path):
    d = open(path, 'rb').read()
    assert d[:6] == b'AC1032', d[:6]
    h = decrypt_header(d[0x80:0x80+0x6C])
    assert h[:11] == b'AcFssFcAJMB', h[:12]
    pm_id, pm_addr, sm_id, npages, ngaps = struct.unpack_from('<IQIII', h, 0x50)
    pm_addr += 0x100
    typ, dsize, csize, ctype, chk = struct.unpack_from('<5I', d, pm_addr)
    assert typ == 0x41630e3b, hex(typ)
    pm = decompress(d[pm_addr+0x14:pm_addr+0x14+csize], dsize)
    pages = {}; addr = 0x100; i = 0
    while i < len(pm):
        num, size = struct.unpack_from('<ii', pm, i); i += 8
        if num < 0: i += 16
        else: pages[num] = (addr, size)
        addr += size
    a, _ = pages[sm_id]
    typ, dsize, csize, ctype, chk = struct.unpack_from('<5I', d, a)
    assert typ == 0x4163003b, hex(typ)
    sm = decompress(d[a+0x14:a+0x14+csize], dsize)
    nd = struct.unpack_from('<I', sm, 0)[0]
    i = 0x14; secs = {}
    for _ in range(nd):
        size, pc, maxsz, unk, comp, sid, enc = struct.unpack_from('<QIIIIII', sm, i)
        name = sm[i+0x20:i+0x60].split(b'\0')[0].decode('ascii', 'replace'); i += 0x60
        buf = bytearray(pc * maxsz) if pc else bytearray()
        for _p in range(pc):
            pn, dsz, start = struct.unpack_from('<IIQ', sm, i); i += 16
            pa, psz = pages[pn]
            mask = 0x4164536b ^ pa
            hdr = bytearray(d[pa:pa+32])
            for k in range(0, 32, 4):
                v = struct.unpack_from('<I', hdr, k)[0] ^ mask
                struct.pack_into('<I', hdr, k, v)
            t, secn, cdsz, pgsz, soff, hchk, dchk = struct.unpack_from('<IIIIQII', hdr, 0)
            assert t == 0x4163043b, hex(t)
            raw = d[pa+32:pa+32+cdsz]
            data = decompress(raw, maxsz) if comp == 2 else raw
            buf[start:start+len(data)] = data
        secs[name] = bytes(buf[:size]) if size else bytes(buf)
    return d, secs

if __name__ == '__main__':
    d, secs = read_sections(sys.argv[1])
    for n, b in secs.items(): print(n, len(b))
    # thumbnail
    pa = struct.unpack_from('<I', d, 0x0D)[0]
    print('preview addr', hex(pa))
