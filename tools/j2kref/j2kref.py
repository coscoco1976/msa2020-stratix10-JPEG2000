#!/usr/bin/env python3
"""Bit-exact software reference for the RTL Tier-1 / coefficient / IDWT path.

Scope is the project's constrained profile: one tile at origin 0, image offset 0,
one quality layer, 32x32 code-blocks, code-block style 0, no ROI, SOP/EPH markers
as the COD Scod bits allow them (T.800 A.8; an SOP's Nsop that is not the packet
index is noted, not rejected; a marker the Scod bits do not allow, or any
FF90..FFFF inside a packet, is an error). Precincts may be
given per resolution (the DCI 2K/4K profiles use 128x128 at resolution 0 and
256x256 above) as long as a precinct covers at least one 32x32 code-block in
every subband; all five progression orders; a main-header POC whose entries
cover every (resolution, component) pair exactly once (DCI 4K); MCT 1 (ICT for
9/7, RCT for 5/3) with three components. Anything outside that profile raises
an error instead of guessing.

Numerical conventions (these define what the RTL must match bit for bit):

* Tier-1 values are kept in OpenJPEG's "half units": decoding starts at
  bit-plane numbps-1 with numbps = Mb + 1 - zero_bitplanes, so a coefficient
  that becomes significant at plane p holds 2^p + 2^(p-1) and refinement adds
  +-2^(p-1). The integer quantization index is mag >> 1 (5/3 reversible), and
  the reconstruction value for 9/7 is sign * mag * delta_b / 2.
* 5/3: integer lifting from ITU-T T.800 Annex F, horizontal then vertical per
  level, whole-sample symmetric extension.
* 9/7: fixed point. Coefficients are signed integers with FRAC fractional bits;
  lifting constants are Q2.CFRAC integers; each product is rounded with
  (p + 2^(CFRAC-1)) >> CFRAC (arithmetic shift). Same order as 5/3.

The model is validated against OpenJPEG's decoded output (exact for 5/3, a
small documented tolerance for 9/7 because OpenJPEG uses float lifting).
"""
from __future__ import annotations

import argparse
import json
import struct
import sys
from pathlib import Path

# --------------------------------------------------------------------------
# Fixed-point parameters shared with rtl/idwt97.sv (keep in sync)
# --------------------------------------------------------------------------
FRAC = 8          # fractional bits of IDWT data
CFRAC = 20        # fractional bits of lifting constants
ALPHA = -1.586134342059924
BETA = -0.052980118572961
GAMMA = 0.882911075530934
DELTA = 0.443506852043971
KAPPA = 1.230174104914001


def qconst(v: float) -> int:
    return int(round(v * (1 << CFRAC)))


C_ALPHA, C_BETA, C_GAMMA, C_DELTA = (qconst(ALPHA), qconst(BETA), qconst(GAMMA),
                                     qconst(DELTA))
C_K, C_INVK = qconst(KAPPA), qconst(1.0 / KAPPA)
# inverse ICT (T.800 G.3, same constants as OpenJPEG opj_mct_decode_real)
C_ICT_RV, C_ICT_GU, C_ICT_GV, C_ICT_BU = (qconst(1.402), qconst(0.34413),
                                          qconst(0.71414), qconst(1.772))


def fxmul(a: int, c: int) -> int:
    return (a * c + (1 << (CFRAC - 1))) >> CFRAC


class J2KError(Exception):
    pass


# --------------------------------------------------------------------------
# Codestream main/tile header
# --------------------------------------------------------------------------
class Codestream:
    def __init__(self, data: bytes):
        self.data = data
        self.parse()

    def parse(self) -> None:
        d = self.data
        if d[0:2] != b"\xff\x4f":
            raise J2KError("missing SOC")
        pos = 2
        self.tile_parts = []
        self.poc = None
        while pos < len(d):
            if d[pos] != 0xFF:
                raise J2KError(f"expected marker at {pos}")
            m = d[pos + 1]
            if m == 0xD9:  # EOC
                break
            seglen = struct.unpack(">H", d[pos + 2:pos + 4])[0]
            seg = d[pos + 4:pos + 2 + seglen]
            if m == 0x51:
                self.parse_siz(seg)
            elif m == 0x52:
                self.parse_cod(seg)
            elif m == 0x5C:
                self.parse_qcd(seg)
            elif m == 0x5F:
                self.parse_poc(seg)
            elif m in (0x53, 0x5D, 0x5E, 0x60, 0x61):
                raise J2KError(f"unsupported marker FF{m:02X} (COC/QCC/RGN/PPM/PPT)")
            elif m == 0x90:  # SOT
                isot, psot, tpsot, tnsot = struct.unpack(">HIBB", seg[:8])
                if isot != 0:
                    raise J2KError("only one tile supported")
                p = pos + 2 + seglen
                while d[p:p + 2] != b"\xff\x93":  # skip tile-part markers to SOD
                    mm = d[p + 1]
                    ln = struct.unpack(">H", d[p + 2:p + 4])[0]
                    if mm == 0x5F and self.poc is None:
                        self.parse_poc(d[p + 4:p + 2 + ln])   # first tile-part only
                    elif mm in (0x52, 0x5C, 0x53, 0x5D, 0x5E, 0x5F, 0x58):
                        raise J2KError(f"tile-part header marker FF{mm:02X} not supported")
                    p += 2 + ln
                body_start = p + 2
                end = pos + psot if psot else len(d) - 2
                self.tile_parts.append(d[body_start:end])
                pos = end
                continue
            pos += 2 + seglen
        if not self.tile_parts:
            raise J2KError("no tile data")
        self.tile_data = b"".join(self.tile_parts)
        if self.mct and self.ncomp != 3:
            raise J2KError("MCT needs three components")
        if self.poc is not None:
            # entries must cover every (resolution, component) pair exactly once
            seen = set()
            for rs, cs_, lye, re, ce, _pr in self.poc:
                if lye == 0:
                    continue
                for r in range(rs, min(re, self.nl + 1)):
                    for c in range(cs_, min(ce, self.ncomp)):
                        if (r, c) in seen:
                            raise J2KError("overlapping POC entries not supported")
                        seen.add((r, c))
            if len(seen) != (self.nl + 1) * self.ncomp:
                raise J2KError("POC entries do not cover every resolution and component")

    def parse_siz(self, s: bytes) -> None:
        (_rsiz, xsiz, ysiz, xo, yo, xt, yt, xto, yto, csiz) = struct.unpack(">HIIIIIIIIH", s[:36])
        if xo or yo or xto or yto:
            raise J2KError("image/tile offsets must be 0")
        if xt < xsiz or yt < ysiz:
            raise J2KError("only a single full-image tile is supported")
        self.width, self.height, self.ncomp = xsiz, ysiz, csiz
        self.prec, self.signed = [], []
        for c in range(csiz):
            ss, xr, yr = s[36 + 3 * c:39 + 3 * c]
            if xr != 1 or yr != 1:
                raise J2KError("component subsampling not supported")
            self.prec.append((ss & 0x7F) + 1)
            self.signed.append(bool(ss & 0x80))

    def parse_cod(self, s: bytes) -> None:
        scod = s[0]
        self.progression, self.layers, self.mct = s[1], struct.unpack(">H", s[2:4])[0], s[4]
        self.nl, xcb, ycb, self.cblksty, self.transform = s[5], s[6], s[7], s[8], s[9]
        self.xcb, self.ycb = xcb + 2, ycb + 2
        if scod & 0xF8:
            raise J2KError(f"reserved Scod bits set (0x{scod:02x})")
        self.sop = bool(scod & 0x02)   # packets may start with SOP (FF91)
        self.eph = bool(scod & 0x04)   # packet headers end with EPH (FF92)
        self.nl = s[5]
        if self.nl > 6:
            raise J2KError("more than 6 decomposition levels not supported")
        # precinct exponents (PPx, PPy) per resolution, default 15
        self.pp = [(15, 15)] * (self.nl + 1)
        if scod & 0x01:
            pp = s[10:10 + self.nl + 1]
            if len(pp) != self.nl + 1:
                raise J2KError("COD precinct list too short")
            self.pp = [(b & 0x0F, b >> 4) for b in pp]
            for r, (ppx, ppy) in enumerate(self.pp):
                # a precinct must hold whole 32x32 code-blocks in its subbands
                lim = 5 if r == 0 else 6
                if ppx < lim or ppy < lim:
                    raise J2KError("precinct smaller than a 32x32 code-block not supported")
        if self.progression > 4:
            raise J2KError("bad progression order")
        if self.nl > 6:
            raise J2KError("more than 6 decomposition levels not supported")
        if self.layers != 1:
            raise J2KError("only one quality layer supported")
        if self.mct > 1:
            raise J2KError("bad MCT value")
        if self.cblksty:
            raise J2KError(f"code-block style 0x{self.cblksty:02x} not supported")
        if (self.xcb, self.ycb) != (5, 5):
            raise J2KError("only 32x32 code-blocks supported")

    def parse_poc(self, s: bytes) -> None:
        if self.tile_parts or self.poc is not None:
            raise J2KError("POC after the first tile-part or more than one POC")
        cw = 2 if self.ncomp > 256 else 1
        n = 5 + 2 * cw
        if len(s) == 0 or len(s) % n:
            raise J2KError("bad POC length")
        ents = []
        for i in range(0, len(s), n):
            e = s[i:i + n]
            rs = e[0]
            cs_ = e[1] if cw == 1 else struct.unpack(">H", e[1:3])[0]
            lye = struct.unpack(">H", e[1 + cw:3 + cw])[0]
            re = e[3 + cw]
            ce = e[4 + cw] if cw == 1 else struct.unpack(">H", e[4 + cw:6 + cw])[0]
            if ce == 0:
                ce = 256
            pr = e[4 + 2 * cw]
            if pr > 4:
                raise J2KError("bad POC progression")
            ents.append((rs, cs_, lye, re, ce, pr))
        self.poc = ents

    def parse_qcd(self, s: bytes) -> None:
        sq = s[0]
        self.guard = sq >> 5
        style = sq & 0x1F
        self.qstyle = style
        vals = []
        if style == 0:
            vals = [(b >> 3, 0) for b in s[1:]]
        elif style in (1, 2):
            for i in range(1, len(s), 2):
                v = struct.unpack(">H", s[i:i + 2])[0]
                vals.append((v >> 11, v & 0x7FF))
        else:
            raise J2KError("bad quantization style")
        self.qvals = vals

    def band_quant(self, band_index: int, nb: int) -> tuple[int, int]:
        """(expn, mant) for subband index in QCD order (0=LL, then HL,LH,HH per level)."""
        if self.qstyle == 1:
            e0, m0 = self.qvals[0]
            return e0 - self.nl + nb, m0
        return self.qvals[band_index]


# --------------------------------------------------------------------------
# Geometry
# --------------------------------------------------------------------------
def ceildiv(a: int, b: int) -> int:
    return -((-a) // b)


class Band:
    def __init__(self, orient: int, nb: int, w: int, h: int, qidx: int):
        self.orient = orient      # 0 LL, 1 HL, 2 LH, 3 HH
        self.nb = nb              # decomposition level (NL for LL)
        self.w, self.h = w, h
        self.qidx = qidx
        self.ncbx = ceildiv(w, 32) if w else 0
        self.ncby = ceildiv(h, 32) if h else 0


def band_dims(W: int, H: int, nb: int, orient: int) -> tuple[int, int]:
    xo, yo = (orient & 1), (orient >> 1)  # HL: xo=1, LH: yo=1, HH: both
    if orient == 0:
        return ceildiv(W, 1 << nb), ceildiv(H, 1 << nb)
    w = ceildiv(W - (1 << (nb - 1)) * xo, 1 << nb)
    h = ceildiv(H - (1 << (nb - 1)) * yo, 1 << nb)
    return max(w, 0), max(h, 0)


def resolutions(W: int, H: int, nl: int) -> list[list[Band]]:
    res = [[Band(0, nl, *band_dims(W, H, nl, 0), 0)]]
    q = 1
    for r in range(1, nl + 1):
        nb = nl - r + 1
        bands = []
        for orient in (1, 2, 3):
            bands.append(Band(orient, nb, *band_dims(W, H, nb, orient), q))
            q += 1
        res.append(bands)
    return res


# --------------------------------------------------------------------------
# Tier-2
# --------------------------------------------------------------------------
class BitReader:
    def __init__(self, data: bytes, pos: int):
        self.d, self.pos, self.buf, self.ct = data, pos, 0, 0

    def bit(self) -> int:
        if self.ct == 0:
            prev_ff = self.buf == 0xFF
            if self.pos >= len(self.d):
                raise J2KError("packet header ran past end of tile data")
            self.buf = self.d[self.pos]
            if prev_ff and self.buf & 0x80:
                # a stuffed byte has its top bit clear: FF9x is a marker
                raise J2KError(f"marker FF{self.buf:02X} inside a packet header at {self.pos - 1}")
            self.pos += 1
            self.ct = 7 if prev_ff else 8
        self.ct -= 1
        return (self.buf >> self.ct) & 1

    def bits(self, n: int) -> int:
        v = 0
        for _ in range(n):
            v = (v << 1) | self.bit()
        return v

    def align(self) -> int:
        if self.buf == 0xFF:
            # a header ending in 0xFF is followed by one stuffed byte (opj_bio_inalign)
            self.pos += 1
        self.ct = 0
        return self.pos


class TagTree:
    """Tag tree decoder, same algorithm as OpenJPEG opj_tgt_decode (rtl mirrors it)."""
    UNKNOWN = 63

    def __init__(self, w: int, h: int):
        self.levels = []
        while True:
            self.levels.append((w, h))
            if w == 1 and h == 1:
                break
            w, h = ceildiv(w, 2), ceildiv(h, 2)
        self.value = [[self.UNKNOWN] * (lw * lh) for lw, lh in self.levels]
        self.low = [[0] * (lw * lh) for lw, lh in self.levels]

    def decode(self, br: "BitReader", x: int, y: int, threshold: int) -> int:
        """Return the leaf value if it is < threshold, else threshold."""
        low = 0
        for lvl in range(len(self.levels) - 1, -1, -1):
            lw = self.levels[lvl][0]
            idx = (y >> lvl) * lw + (x >> lvl)
            if low > self.low[lvl][idx]:
                self.low[lvl][idx] = low
            else:
                low = self.low[lvl][idx]
            while low < threshold and low < self.value[lvl][idx]:
                if br.bit():
                    self.value[lvl][idx] = low
                else:
                    low += 1
            self.low[lvl][idx] = low
        v = self.value[0][y * self.levels[0][0] + x]
        return v if v < threshold else threshold


def read_numpasses(br: BitReader) -> int:
    if not br.bit():
        return 1
    if not br.bit():
        return 2
    n = br.bits(2)
    if n != 3:
        return 3 + n
    n = br.bits(5)
    if n != 31:
        return 6 + n
    return 37 + br.bits(7)


class CodeBlock:
    def __init__(self, comp: int, res: int, band: Band, cbx: int, cby: int):
        self.comp, self.res, self.band, self.cbx, self.cby = comp, res, band, cbx, cby
        self.w = min(32, band.w - 32 * cbx)
        self.h = min(32, band.h - 32 * cby)
        self.zbp = 0
        self.npasses = 0
        self.data = b""
        self.included = False
        self.lblock = 3


def res_precincts(cs: Codestream, r: int) -> tuple[int, int, int, int]:
    """(PPx, PPy, pw, ph) of resolution r (tile and image at the origin)."""
    lvl = cs.nl - r
    rw, rh = ceildiv(cs.width, 1 << lvl), ceildiv(cs.height, 1 << lvl)
    ppx, ppy = cs.pp[r]
    return ppx, ppy, ceildiv(rw, 1 << ppx), ceildiv(rh, 1 << ppy)


def packet_order(cs: Codestream) -> list[tuple[int, int, int]]:
    """(res, comp, precinct) packet order for one quality layer.

    Same order as OpenJPEG's pi.c for a single tile at the origin without
    subsampling: position-driven orders visit precinct origins on the
    reference grid in raster order (y, then x). With a POC the entries are
    taken one after the other with their resolution/component ranges.
    """
    entries = cs.poc or [(0, 0, 1, cs.nl + 1, cs.ncomp, cs.progression)]
    order = []
    for rs, cs_, lye, re, ce, prog in entries:
        if lye == 0:
            continue
        rr = range(rs, min(re, cs.nl + 1))
        cc = range(cs_, min(ce, cs.ncomp))
        pos = []   # (y, x, r, precno) of every precinct origin of the range
        for r in rr:
            ppx, ppy, pw, ph = res_precincts(cs, r)
            lvl = cs.nl - r
            for j in range(ph):
                for i in range(pw):
                    pos.append((j << (ppy + lvl), i << (ppx + lvl), r, j * pw + i))
        if prog in (0, 1):      # LRCP, RLCP
            order += [(r, c, p) for r in rr for c in cc
                      for p in range(res_precincts(cs, r)[2] * res_precincts(cs, r)[3])]
        elif prog == 2:         # RPCL
            order += [(r, c, p) for (y, x, r, p) in sorted(pos, key=lambda t: (t[2], t[0], t[1]))
                      for c in cc]
        elif prog == 3:         # PCRL
            order += [(r, c, p) for (y, x, r, p), c in
                      sorted(((t, c) for t in pos for c in cc),
                             key=lambda u: (u[0][0], u[0][1], u[1], u[0][2]))]
        else:                   # CPRL
            order += [(r, c, p) for (y, x, r, p), c in
                      sorted(((t, c) for t in pos for c in cc),
                             key=lambda u: (u[1], u[0][0], u[0][1], u[0][2]))]
    return order


def precinct_blocks(cs: Codestream, r: int, band: Band, p: int) -> tuple[int, int, int, int]:
    """Code-block range (x0, y0, x1, y1) of precinct p of band (grid units)."""
    ppx, ppy, pw, _ph = res_precincts(cs, r)
    if r > 0:
        ppx, ppy = ppx - 1, ppy - 1
    i, j = p % pw, p // pw
    sx, sy = 1 << (ppx - 5), 1 << (ppy - 5)     # code-blocks per precinct side
    x0, y0 = min(i * sx, band.ncbx), min(j * sy, band.ncby)
    return x0, y0, min(x0 + sx, band.ncbx), min(y0 + sy, band.ncby)


def tier2(cs: Codestream) -> list[list[list[list[CodeBlock]]]]:
    """Returns blocks[comp][res][bandindex] -> list of code-blocks (raster)."""
    d = cs.tile_data
    res_all = [resolutions(cs.width, cs.height, cs.nl) for _ in range(cs.ncomp)]
    blocks = []
    for c in range(cs.ncomp):
        bc = []
        for r, bands in enumerate(res_all[c]):
            bc.append([[CodeBlock(c, r, band, x, y) for y in range(band.ncby)
                        for x in range(band.ncbx)] for band in bands])
        blocks.append(bc)
    pos = 0
    layer = 0
    cs.emit_order = []
    cs.packets = []
    cs.pkt_pos = []      # byte offset of each packet in tile_data (DCI tile-part check)
    cs.nsop_warn = False  # an SOP's Nsop was not the packet index (decoded anyway)
    sop, eph = getattr(cs, "sop", False), getattr(cs, "eph", False)
    for r, c, p in packet_order(cs):
        bands = res_all[c][r]
        if all(b.w == 0 or b.h == 0 for b in bands):
            continue  # empty resolution: no packet
        pkt_no = len(cs.packets)
        cs.packets.append((r, c, p))
        cs.pkt_pos.append(pos)
        # SOP marker segment (T.800 A.8.1): optional per packet when Scod bit 1
        if d[pos:pos + 2] == b"\xff\x91":
            if not sop:
                raise J2KError(f"SOP marker at {pos} but the COD SOP bit is off")
            if d[pos + 2:pos + 4] != b"\x00\x04":
                raise J2KError(f"bad Lsop at {pos}")
            if len(d) < pos + 6:
                raise J2KError("SOP marker segment past end of tile")
            if struct.unpack(">H", d[pos + 4:pos + 6])[0] != pkt_no & 0xFFFF:
                cs.nsop_warn = True
            pos += 6
        # code-blocks of this precinct, per band, raster inside the precinct
        pblk = []
        for bi, band in enumerate(bands):
            x0, y0, x1, y1 = precinct_blocks(cs, r, band, p)
            pblk.append([(blocks[c][r][bi][y * band.ncbx + x], x - x0, y - y0)
                         for y in range(y0, y1) for x in range(x0, x1)])
        br = BitReader(d, pos)
        present = br.bit()
        contrib = []
        if present:
            for bi, band in enumerate(bands):
                if not pblk[bi]:
                    continue
                x0, y0, x1, y1 = precinct_blocks(cs, r, band, p)
                inc_t, zbp_t = TagTree(x1 - x0, y1 - y0), TagTree(x1 - x0, y1 - y0)
                for cb, tx, ty in pblk[bi]:
                    if not cb.included:
                        v = inc_t.decode(br, tx, ty, layer + 1)
                        inc = v <= layer
                    else:
                        inc = br.bit()
                    if not inc:
                        continue
                    if not cb.included:
                        cb.zbp = zbp_t.decode(br, tx, ty, TagTree.UNKNOWN)
                        if cb.zbp >= TagTree.UNKNOWN:
                            raise J2KError("zero bit-plane tag tree overflow")
                        cb.included = True
                    n = read_numpasses(br)
                    while br.bit():
                        cb.lblock += 1
                    nbits = cb.lblock + (n.bit_length() - 1)
                    length = br.bits(nbits)
                    cb.npasses += n
                    contrib.append((cb, length))
        pos = br.align()
        if eph:  # EPH (T.800 A.8.2): required after every header when Scod bit 2
            if d[pos:pos + 2] != b"\xff\x92":
                raise J2KError(f"EPH missing after the packet header at {pos}")
            pos += 2
        body = pos
        # every code-block of the packet is emitted (a non-included block
        # decodes to zeros and must still overwrite the coefficient store)
        for lst in pblk:
            cs.emit_order.extend(cb for cb, _x, _y in lst)
        for cb, length in contrib:
            cb.data += d[pos:pos + length]
            pos += length
        if pos > len(d):
            raise J2KError("packet body past end of tile")
        # no marker code (FF90..FFFF) inside packet data (T.800 A.1.3)
        k = d.find(b"\xff", body, pos)
        while k >= 0 and k + 1 < pos:
            if d[k + 1] >= 0x90:
                raise J2KError(f"marker FF{d[k + 1]:02X} inside the code-block data at {k}")
            k = d.find(b"\xff", k + 1, pos)
    return blocks


# --------------------------------------------------------------------------
# MQ decoder and Tier-1 (T.800 Annex C / D, OpenJPEG semantics)
# --------------------------------------------------------------------------
QE = [  # (Qe, NMPS, NLPS, SWITCH)
    (0x5601, 1, 1, 1), (0x3401, 2, 6, 0), (0x1801, 3, 9, 0), (0x0AC1, 4, 12, 0),
    (0x0521, 5, 29, 0), (0x0221, 38, 33, 0), (0x5601, 7, 6, 1), (0x5401, 8, 14, 0),
    (0x4801, 9, 14, 0), (0x3801, 10, 14, 0), (0x3001, 11, 17, 0), (0x2401, 12, 18, 0),
    (0x1C01, 13, 20, 0), (0x1601, 29, 21, 0), (0x5601, 15, 14, 1), (0x5401, 16, 14, 0),
    (0x5101, 17, 15, 0), (0x4801, 18, 16, 0), (0x3801, 19, 17, 0), (0x3401, 20, 18, 0),
    (0x3001, 21, 19, 0), (0x2801, 22, 19, 0), (0x2401, 23, 20, 0), (0x2201, 24, 21, 0),
    (0x1C01, 25, 22, 0), (0x1801, 26, 23, 0), (0x1601, 27, 24, 0), (0x1401, 28, 25, 0),
    (0x1201, 29, 26, 0), (0x1101, 30, 27, 0), (0x0AC1, 31, 28, 0), (0x09C1, 32, 29, 0),
    (0x08A1, 33, 30, 0), (0x0521, 34, 31, 0), (0x0441, 35, 32, 0), (0x02A1, 36, 33, 0),
    (0x0221, 37, 34, 0), (0x0141, 38, 35, 0), (0x0111, 39, 36, 0), (0x0085, 40, 37, 0),
    (0x0049, 41, 38, 0), (0x0025, 42, 39, 0), (0x0015, 43, 40, 0), (0x0009, 44, 41, 0),
    (0x0005, 45, 42, 0), (0x0001, 45, 43, 0), (0x5601, 46, 46, 0),
]
CTX_RL, CTX_UNI = 17, 18


class MQDecoder:
    def __init__(self, data: bytes):
        self.d = data
        self.bp = 0
        self.ctx = [0] * 19
        self.mps = [0] * 19
        self.ctx[0], self.ctx[CTX_RL], self.ctx[CTX_UNI] = 4, 3, 46
        self.B = self.byte(0)
        self.C = self.B << 16
        self.ct = 0
        self.bytein()
        self.C = (self.C << 7) & 0xFFFFFFFF
        self.ct -= 7
        self.A = 0x8000

    def byte(self, i: int) -> int:
        return self.d[i] if i < len(self.d) else 0xFF

    def bytein(self) -> None:
        if self.byte(self.bp) == 0xFF:
            b1 = self.byte(self.bp + 1)
            if b1 > 0x8F:
                self.C += 0xFF00
                self.ct = 8
            else:
                self.bp += 1
                self.C += b1 << 9
                self.ct = 7
        else:
            self.bp += 1
            self.C += self.byte(self.bp) << 8
            self.ct = 8
        self.C &= 0xFFFFFFFF

    def renorm(self) -> None:
        while True:
            if self.ct == 0:
                self.bytein()
            self.A = (self.A << 1) & 0xFFFF
            self.C = (self.C << 1) & 0xFFFFFFFF
            self.ct -= 1
            if self.A & 0x8000:
                break

    def decode(self, cx: int) -> int:
        i = self.ctx[cx]
        qe, nmps, nlps, sw = QE[i]
        mps = self.mps[cx]
        self.A -= qe
        if (self.C >> 16) < qe:
            if self.A < qe:
                d = mps
                self.ctx[cx] = nmps
            else:
                d = 1 - mps
                if sw:
                    self.mps[cx] = 1 - mps
                self.ctx[cx] = nlps
            self.A = qe
            self.renorm()
        else:
            self.C = (self.C - (qe << 16)) & 0xFFFFFFFF
            if not (self.A & 0x8000):
                if self.A < qe:
                    d = 1 - mps
                    if sw:
                        self.mps[cx] = 1 - mps
                    self.ctx[cx] = nlps
                else:
                    d = mps
                    self.ctx[cx] = nmps
                self.renorm()
            else:
                d = mps
        return d


def zc_ctx(orient: int, h: int, v: int, dg: int) -> int:
    if orient == 1:  # HL: swap
        h, v = v, h
    if orient == 3:
        hv = h + v
        if dg >= 3:
            return 8
        if dg == 2:
            return 7 if hv >= 1 else 6
        if dg == 1:
            return 5 if hv >= 2 else (4 if hv == 1 else 3)
        return 2 if hv >= 2 else (1 if hv == 1 else 0)
    if h == 2:
        return 8
    if h == 1:
        return 7 if v >= 1 else (6 if dg >= 1 else 5)
    if v == 2:
        return 4
    if v == 1:
        return 3
    return 2 if dg >= 2 else (1 if dg == 1 else 0)


SC_TABLE = {  # (hc, vc) -> (ctx, xorbit)
    (1, 1): (13, 0), (1, 0): (12, 0), (1, -1): (11, 0), (0, 1): (10, 0), (0, 0): (9, 0),
    (0, -1): (10, 1), (-1, 1): (11, 1), (-1, 0): (12, 1), (-1, -1): (13, 1),
}


def t1_decode(data: bytes, w: int, h: int, orient: int, numbps: int, npasses: int,
              trace: list | None = None) -> tuple[list[int], list[int]]:
    """Returns (mag, neg) arrays in raster order; mag in half units."""
    n = w * h
    sig = [0] * n
    neg = [0] * n
    vis = [0] * n
    ref = [0] * n
    mag = [0] * n
    if npasses == 0 or numbps <= 0:
        return mag, neg
    mq = MQDecoder(data)

    def s(x: int, y: int) -> int:
        return sig[y * w + x] if 0 <= x < w and 0 <= y < h else 0

    def contrib(x: int, y: int) -> int:
        if 0 <= x < w and 0 <= y < h and sig[y * w + x]:
            return -1 if neg[y * w + x] else 1
        return 0

    def nbrs(x: int, y: int) -> tuple[int, int, int]:
        hh = s(x - 1, y) + s(x + 1, y)
        vv = s(x, y - 1) + s(x, y + 1)
        dd = s(x - 1, y - 1) + s(x + 1, y - 1) + s(x - 1, y + 1) + s(x + 1, y + 1)
        return hh, vv, dd

    def dec(cx: int) -> int:
        b = mq.decode(cx)
        if trace is not None:
            trace.append((cx, b))
        return b

    def sign_decode(x: int, y: int) -> int:
        hc = max(-1, min(1, contrib(x - 1, y) + contrib(x + 1, y)))
        vc = max(-1, min(1, contrib(x, y - 1) + contrib(x, y + 1)))
        cx, xb = SC_TABLE[(hc, vc)]
        return dec(cx) ^ xb

    def make_sig(i: int, x: int, y: int, bp: int) -> None:
        sgn = sign_decode(x, y)
        neg[i] = sgn
        sig[i] = 1
        mag[i] = (1 << bp) | ((1 << bp) >> 1)

    bp = numbps - 1
    ptype = 2
    for _ in range(npasses):
        for y0 in range(0, h, 4):
            for x in range(w):
                y = y0
                if ptype == 2:
                    # run-length check
                    if y0 + 3 < h:
                        ok = True
                        for k in range(4):
                            i = (y0 + k) * w + x
                            hh, vv, dd = nbrs(x, y0 + k)
                            if sig[i] or vis[i] or hh or vv or dd:
                                ok = False
                                break
                        if ok:
                            if not dec(CTX_RL):
                                continue
                            r = (dec(CTX_UNI) << 1) | dec(CTX_UNI)
                            yy = y0 + r
                            make_sig(yy * w + x, x, yy, bp)
                            y = yy + 1
                while y < min(y0 + 4, h):
                    i = y * w + x
                    if ptype == 0:
                        if not sig[i]:
                            hh, vv, dd = nbrs(x, y)
                            if hh or vv or dd:
                                if dec(zc_ctx(orient, hh, vv, dd)):
                                    make_sig(i, x, y, bp)
                                vis[i] = 1
                    elif ptype == 1:
                        if sig[i] and not vis[i]:
                            if ref[i]:
                                cx = 16
                            else:
                                hh, vv, dd = nbrs(x, y)
                                cx = 15 if (hh or vv or dd) else 14
                            b = dec(cx)
                            half = (1 << bp) >> 1
                            mag[i] += half if b else -half
                            ref[i] = 1
                    else:
                        if not sig[i] and not vis[i]:
                            hh, vv, dd = nbrs(x, y)
                            if dec(zc_ctx(orient, hh, vv, dd)):
                                make_sig(i, x, y, bp)
                    y += 1
        if ptype == 2:
            vis = [0] * n
            ptype = 0
            bp -= 1
        else:
            ptype += 1
    return mag, neg


# --------------------------------------------------------------------------
# Full decode
# --------------------------------------------------------------------------
def decode_blocks(cs: Codestream, blocks) -> list[list[list[list[int]]]]:
    """Return per comp, per (res,band) a 2-D list of signed half-unit values."""
    out = []
    for c in range(cs.ncomp):
        comp = []
        for r, rb in enumerate(blocks[c]):
            for bi, cbs in enumerate(rb):
                band = cbs[0].band if cbs else None
                if band is None:
                    comp.append(None)
                    continue
                arr = [[0] * band.w for _ in range(band.h)]
                expn, _ = cs.band_quant(band.qidx, band.nb)
                mb = cs.guard + expn - 1
                for cb in cbs:
                    numbps = mb + 1 - cb.zbp
                    cb.err_range = numbps <= 0
                    if cb.err_range:   # ERR_RANGE: zero bit-planes >= Mb (review 4.2)
                        numbps = 1
                    cb.numbps = numbps
                    npasses = min(cb.npasses, 3 * numbps - 2)
                    mag, neg = t1_decode(cb.data, cb.w, cb.h, band.orient, numbps, npasses)
                    cb.mag, cb.neg = mag, neg
                    for y in range(cb.h):
                        for x in range(cb.w):
                            i = y * cb.w + x
                            arr[32 * cb.cby + y][32 * cb.cbx + x] = -mag[i] if neg[i] else mag[i]
                comp.append(arr)
        out.append(comp)
    return out


def mallat(cs: Codestream, comp_bands, res_bands, dequant) -> list[list[int]]:
    """Place subbands into the Mallat layout (W x H) using dequant(value, band)."""
    W, H = cs.width, cs.height
    m = [[0] * W for _ in range(H)]
    k = 0
    for r, bands in enumerate(res_bands):
        for band in bands:
            arr = comp_bands[k]
            k += 1
            if arr is None:
                continue
            if band.orient == 0:
                x0, y0 = 0, 0
            else:
                lw, lh = band_dims(W, H, band.nb, 0)[0], band_dims(W, H, band.nb, 0)[1]
                # low-pass extent at this level = ceil(size / 2^nb)
                lw = ceildiv(W, 1 << band.nb)
                lh = ceildiv(H, 1 << band.nb)
                x0 = lw if band.orient & 1 else 0
                y0 = lh if band.orient & 2 else 0
            for y in range(band.h):
                for x in range(band.w):
                    m[y0 + y][x0 + x] = dequant(arr[y][x], band)
    return m


def mirror(i: int, n: int) -> int:
    if n == 1:
        return 0
    p = 2 * (n - 1)
    i = i % p if i >= 0 else (-i) % p
    return p - i if i >= n else i


def idwt53_1d(x: list[int]) -> list[int]:
    n = len(x)
    if n == 1:
        return x[:]
    nl = (n + 1) // 2
    y = [0] * n
    y[0::2] = x[:nl]
    y[1::2] = x[nl:]
    for i in range(0, n, 2):
        y[i] -= (y[mirror(i - 1, n)] + y[mirror(i + 1, n)] + 2) >> 2
    for i in range(1, n, 2):
        y[i] += (y[mirror(i - 1, n)] + y[mirror(i + 1, n)]) >> 1
    return y


def idwt97_1d(x: list[int]) -> list[int]:
    n = len(x)
    if n == 1:
        return x[:]
    nl = (n + 1) // 2
    y = [0] * n
    y[0::2] = [fxmul(v, C_K) for v in x[:nl]]
    y[1::2] = [fxmul(v, C_INVK) for v in x[nl:]]
    for i in range(0, n, 2):
        y[i] -= fxmul(y[mirror(i - 1, n)] + y[mirror(i + 1, n)], C_DELTA)
    for i in range(1, n, 2):
        y[i] -= fxmul(y[mirror(i - 1, n)] + y[mirror(i + 1, n)], C_GAMMA)
    for i in range(0, n, 2):
        y[i] -= fxmul(y[mirror(i - 1, n)] + y[mirror(i + 1, n)], C_BETA)
    for i in range(1, n, 2):
        y[i] -= fxmul(y[mirror(i - 1, n)] + y[mirror(i + 1, n)], C_ALPHA)
    return y


def idwt2d(m: list[list[int]], W: int, H: int, nl: int, rev: bool) -> None:
    f = idwt53_1d if rev else idwt97_1d
    for lev in range(nl, 0, -1):
        w = ceildiv(W, 1 << (lev - 1))
        h = ceildiv(H, 1 << (lev - 1))
        for y in range(h):
            m[y][:w] = f(m[y][:w])
        for x in range(w):
            col = f([m[y][x] for y in range(h)])
            for y in range(h):
                m[y][x] = col[y]


def dequant_fixed(cs: Codestream):
    """9/7: returns value*delta in FRAC fixed point (RTL dequant contract)."""
    def dq(v: int, band: Band) -> int:
        expn, mant = cs.band_quant(band.qidx, band.nb)
        gain = {0: 0, 1: 1, 2: 1, 3: 2}[band.orient]
        rb = cs.prec_c + gain
        # value is in half units: v/2 * (1 + mant/2^11) * 2^(rb-expn) * 2^FRAC
        # = v * (2048 + mant) * 2^(rb - expn + FRAC - 12)
        num = v * (2048 + mant)
        sh = rb - expn + FRAC - 12
        if sh >= 0:
            return num << sh
        sh = -sh
        r = (abs(num) + (1 << (sh - 1))) >> sh
        return -r if num < 0 else r
    return dq


def decode_image(cs: Codestream, blocks=None):
    if blocks is None:
        blocks = tier2(cs)
    planes = decode_blocks(cs, blocks)
    rev = cs.transform == 1
    outs, mallats_in = [], []
    for c in range(cs.ncomp):
        cs.prec_c = cs.prec[c]
        res_bands = resolutions(cs.width, cs.height, cs.nl)
        if rev:
            dq = lambda v, band: (abs(v) >> 1) * (-1 if v < 0 else 1)
        else:
            dq = dequant_fixed(cs)
        m = mallat(cs, planes[c], res_bands, dq)
        mallats_in.append([row[:] for row in m])
        idwt2d(m, cs.width, cs.height, cs.nl, rev)
        outs.append([None, m])
    for c, img in enumerate(pixel_out(cs, [o[1] for o in outs])):
        outs[c][0] = img
    return planes, mallats_in, outs, blocks


def pixel_px(cs: Codestream, vals: list[int]) -> list[int]:
    """One pixel: inverse MCT (if any), rounding, DC level shift, clamp.

    Bit-exact contract of rtl/pixel_out.sv. 9/7 values carry FRAC fraction
    bits; ICT products use the IDWT's fxmul (CFRAC-bit constants).
    """
    rev = cs.transform == 1
    v = list(vals)
    if cs.mct:
        y, u, w = v
        if rev:   # RCT
            g = y - ((u + w) >> 2)
            v = [w + g, g, u + g]
        else:     # ICT
            v = [y + fxmul(w, C_ICT_RV),
                 y - fxmul(u, C_ICT_GU) - fxmul(w, C_ICT_GV),
                 y + fxmul(u, C_ICT_BU)]
    out = []
    for c, x in enumerate(v):
        if not rev:
            x = (x + (1 << (FRAC - 1))) >> FRAC
        prec = cs.prec[c]
        x += 0 if cs.signed[c] else (1 << (prec - 1))
        lo, hi = ((-(1 << (prec - 1)), (1 << (prec - 1)) - 1) if cs.signed[c]
                  else (0, (1 << prec) - 1))
        out.append(min(max(x, lo), hi))
    return out


def pixel_out(cs: Codestream, ms: list[list[list[int]]]) -> list[list[list[int]]]:
    imgs = [[[0] * cs.width for _ in range(cs.height)] for _ in range(cs.ncomp)]
    for y in range(cs.height):
        for x in range(cs.width):
            px = pixel_px(cs, [ms[c][y][x] for c in range(cs.ncomp)])
            for c in range(cs.ncomp):
                imgs[c][y][x] = px[c]
    return imgs


def read_ppm_or_pgm(path: Path) -> tuple[int, int, int, list[list[int]]]:
    raw = path.read_bytes()
    tok, pos = [], 0
    while len(tok) < 4:
        while raw[pos:pos + 1].isspace():
            pos += 1
        if raw[pos:pos + 1] == b"#":
            pos = raw.index(b"\n", pos) + 1
            continue
        e = pos
        while not raw[e:e + 1].isspace():
            e += 1
        tok.append(raw[pos:e])
        pos = e
    pos += 1
    nc = {b"P6": 3, b"P5": 1}[tok[0]]
    w, h, mx = map(int, tok[1:])
    bps = 2 if mx > 255 else 1
    data = raw[pos:]
    vals = (list(struct.unpack(f">{w*h*nc}H", data[:w*h*nc*2])) if bps == 2
            else list(data[:w*h*nc]))
    planes = [[vals[i * nc + c] for i in range(w * h)] for c in range(nc)]
    return w, h, mx, planes


# --------------------------------------------------------------------------
# CLI
# --------------------------------------------------------------------------
def cmd_check(args) -> int:
    cs = Codestream(Path(args.j2k).read_bytes())
    planes, _, outs, _ = decode_image(cs)
    gw, gh, _mx, gold = read_ppm_or_pgm(Path(args.gold))
    if (gw, gh) != (cs.width, cs.height) or len(gold) != cs.ncomp:
        print(f"FAIL {args.j2k}: geometry mismatch")
        return 1
    worst = 0
    nerr = 0
    for c in range(cs.ncomp):
        img = outs[c][0]
        for y in range(cs.height):
            for x in range(cs.width):
                e = abs(img[y][x] - gold[c][y * cs.width + x])
                worst = max(worst, e)
                nerr += e != 0
    tol = args.tol
    ok = worst <= tol
    kind = "5/3" if cs.transform == 1 else "9/7"
    print(f"{'PASS' if ok else 'FAIL'} model-vs-openjpeg {Path(args.j2k).name} ({kind}, "
          f"{cs.width}x{cs.height}x{cs.ncomp}): max_abs={worst} mismatched={nerr} tol={tol}")
    return 0 if ok else 1


def band_index(res: int, orient: int) -> int:
    return 0 if res == 0 else 3 * (res - 1) + orient


def coef_layout(cs: Codestream, coef_w: int = 16, avw: int = 512):
    """Word-address layout used by rtl/coef_writer.sv.

    One AVW-bit word holds AVW/coef_w coefficients of one code-block row; a
    32-wide code-block row takes WPR = 32*coef_w/AVW words. Subband b of component c
    starts at base[c][b], has RWORDS = ncbx*WPR words per row and band.h rows.
    Components and subbands are packed in order (c, bidx).
    """
    wpr = 32 * coef_w // avw
    res_bands = resolutions(cs.width, cs.height, cs.nl)
    base, rwords, addr = [], [], 0
    for _c in range(cs.ncomp):
        bb, rw = [0] * 19, [0] * 19
        for r, bands in enumerate(res_bands):
            for band in bands:
                b = band_index(r, band.orient)
                bb[b], rw[b] = addr, band.ncbx * wpr
                addr += band.h * band.ncbx * wpr
        base.append(bb)
        rwords.append(rw)
    return base, rwords, wpr


def coef_memory(cs: Codestream, blocks, coef_w: int = 16, avw: int = 512):
    base, rwords, wpr = coef_layout(cs, coef_w, avw)
    per = avw // coef_w
    mem: dict[int, int] = {}
    lim = (1 << (coef_w - 1)) - 1
    for cb in cs.emit_order:
        b = band_index(cb.res, cb.band.orient)
        for y in range(cb.h):
            for x in range(cb.w):
                i = y * cb.w + x
                v = cb.mag[i]
                v = min(v, lim)  # ERR_OVF saturates
                v = -v if cb.neg[i] else v
                a = base[cb.comp][b] + (32 * cb.cby + y) * rwords[cb.comp][b] + cb.cbx * wpr + x // per
                lane = x % per
                w_ = mem.get(a, 0)
                w_ &= ~(((1 << coef_w) - 1) << (lane * coef_w))
                w_ |= (v & ((1 << coef_w) - 1)) << (lane * coef_w)
                mem[a] = w_
    return mem, base, rwords


def to_hex(v: int, bits: int) -> str:
    return f"{v & ((1 << bits) - 1):0{(bits + 3) // 4}x}"


def cmd_vectors(args) -> int:
    """Emit RTL vectors for one codestream.

    t1 file (one code-block per record, all hex):
      B comp res band orient w h numbps npasses nbytes cbx cby sbw sbh
      D <byte> ... (16 per line)
      E (end of bytes); expected coefficients follow as lines 'C <neg> <mag>' raster
    coefficient memory file: expected 512-bit words written by coef_writer
    idwt files: input Mallat array and expected output, DW-bit hex, row-major.
    """
    cs = Codestream(Path(args.j2k).read_bytes())
    planes, mallats_in, outs, blocks = decode_image(cs)
    od = Path(args.outdir)
    od.mkdir(parents=True, exist_ok=True)
    stem = Path(args.j2k).stem
    nblk = 0
    with (od / f"{stem}.t1.txt").open("w") as f:
        if True:
            if True:
                if True:
                    for cb in cs.emit_order:
                        b = cb.band
                        f.write(f"B {cb.comp:x} {cb.res:x} {band_index(cb.res, b.orient):x} "
                                f"{b.orient:x} {cb.w:x} {cb.h:x} "
                                f"{cb.numbps:x} {cb.npasses:x} {len(cb.data):x} "
                                f"{cb.cbx:x} {cb.cby:x} {b.w:x} {b.h:x}\n")
                        for i in range(0, len(cb.data), 16):
                            f.write("D " + " ".join(f"{x:02x}" for x in cb.data[i:i + 16]) + "\n")
                        f.write("E\n")
                        for i in range(cb.w * cb.h):
                            f.write(f"C {cb.neg[i]:x} {cb.mag[i]:x}\n")
                        nblk += 1
        f.write("Z\n")
    mem, base, rwords = coef_memory(cs, blocks, args.coef_w, 512)
    with (od / f"{stem}.cmem.txt").open("w") as f:
        for a in sorted(mem):
            f.write(f"{a:x} {mem[a]:0128x}\n")
    with (od / f"{stem}.layout.txt").open("w") as f:
        for c in range(len(base)):
            for b in range(19):
                f.write(f"{c:x} {b:x} {base[c][b]:x} {rwords[c][b]:x}\n")
    rev = cs.transform == 1
    W, H = cs.width, cs.height
    # quantisation parameters as rtl/codestream_parser.sv publishes them
    # (expanded per subband index), input of rtl/dequant.sv
    with (od / f"{stem}.quant.txt").open("w") as f:
        f.write(f"{W} {H} {cs.ncomp} {cs.nl} {int(rev)} {int(bool(cs.mct))}\n")
        for c in range(cs.ncomp):
            f.write(f"{cs.prec[c]} {int(bool(cs.signed[c]))}\n")
        for b in range(3 * cs.nl + 1):
            nb = cs.nl if b == 0 else cs.nl - (b - 1) // 3
            expn, mant = cs.band_quant(b, nb)
            f.write(f"{b} {expn} {mant}\n")
    # a coefficient that does not fit COEF_W saturates in the store (err_ovf),
    # so the dequantised values only match the model when nothing saturated
    lim = (1 << (args.coef_w - 1)) - 1
    ovf = any(m > lim for cb in cs.emit_order for m in cb.mag)
    meta = {"codestream": Path(args.j2k).name, "width": W, "height": H,
            "ncomp": cs.ncomp, "nl": cs.nl, "reversible": rev, "frac": FRAC,
            "cfrac": CFRAC, "blocks": nblk, "prec": cs.prec, "mct": int(bool(cs.mct)),
            "coef_w": args.coef_w, "coef_ovf": int(ovf), "sop": int(cs.sop),
            "eph": int(cs.eph), "packets": len(cs.packets),
            "nsop_warn": int(cs.nsop_warn)}
    for c in range(cs.ncomp):
        with (od / f"{stem}.c{c}.idwt_in.txt").open("w") as f:
            for row in mallats_in[c]:
                f.write("\n".join(to_hex(v, args.dw) for v in row) + "\n")
        with (od / f"{stem}.c{c}.idwt_out.txt").open("w") as f:
            for row in outs[c][1]:
                f.write("\n".join(to_hex(v, args.dw) for v in row) + "\n")
        with (od / f"{stem}.c{c}.pix.txt").open("w") as f:
            for row in outs[c][0]:
                f.write("\n".join(f"{v & 0xffff:04x}" for v in row) + "\n")
    (od / f"{stem}.meta.json").write_text(json.dumps(meta, indent=1) + "\n")
    print(f"{stem}: {nblk} code-blocks, {cs.ncomp} components, NL={cs.nl}, "
          f"{'5/3' if rev else '9/7'}")
    return 0


def cmd_info(args) -> int:
    """Print the coding parameters that matter for the RTL profile."""
    cs = Codestream(Path(args.j2k).read_bytes())
    prog = ["LRCP", "RLCP", "RPCL", "PCRL", "CPRL"]
    print(f"{Path(args.j2k).name}: {cs.width}x{cs.height}x{cs.ncomp} NL={cs.nl} "
          f"{'5/3' if cs.transform == 1 else '9/7'} MCT={int(bool(cs.mct))} "
          f"progression={prog[cs.progression]} SOP={int(cs.sop)} EPH={int(cs.eph)}")
    for r in range(cs.nl + 1):
        ppx, ppy, pw, ph = res_precincts(cs, r)
        print(f"  resolution {r}: precinct {1 << ppx}x{1 << ppy} (PPx={ppx} PPy={ppy}), "
              f"grid {pw}x{ph}")
    if cs.poc:
        for (rs, cs_, ly, re, ce, pr) in cs.poc:
            print(f"  POC: resolutions {rs}..{re - 1}, components {cs_}..{ce - 1}, "
                  f"layers <{ly}, {prog[pr]}")
    else:
        print("  POC: none")
    return 0


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("check", help="decode and compare with an OpenJPEG-decoded PPM/PGM")
    p.add_argument("j2k")
    p.add_argument("gold")
    p.add_argument("--tol", type=int, default=0)
    p.set_defaults(fn=cmd_check)
    p = sub.add_parser("info", help="print precinct sizes, POC and progression")
    p.add_argument("j2k")
    p.set_defaults(fn=cmd_info)
    p = sub.add_parser("vectors", help="emit RTL test vectors")
    p.add_argument("j2k")
    p.add_argument("--outdir", required=True)
    p.add_argument("--dw", type=int, default=27)
    p.add_argument("--coef-w", type=int, default=16)
    p.set_defaults(fn=cmd_vectors)
    sub.add_parser("dci", help="DCI codestream conformance check (see dci_check.py)",
                   add_help=False)
    if len(sys.argv) > 1 and sys.argv[1] == "dci":
        import dci_check   # same directory; takes its own options
        return dci_check.main(sys.argv[2:])
    args = ap.parse_args()
    try:
        return args.fn(args)
    except J2KError as e:
        print(f"ERROR {args.j2k}: {e}", file=sys.stderr)
        return 2


if __name__ == "__main__":
    sys.exit(main())
