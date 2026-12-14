#!/usr/bin/env python3
"""Deliberately non-conforming DCI codestreams for the conformance check.

    python3 tools/rtl/dci_mutants.py --streams DIR

Reads the DCI streams that gen_streams.py wrote (dci2k_256x136.j2k,
dci4k_520x300.j2k), edits them byte by byte and writes <DIR>/dci_<name>.j2k plus
<DIR>/dci.txt with one line per check:

    <name> <lim_frame> <lim_comp> <viol names or -> <warn names or ->

The names are the bits of tools/j2kref/dci_check.py that the frame must raise
("-" means none may be raised). Every edit keeps Psot and the TLM entries in
step with the bytes, so each mutant breaks one rule and not the structure
(unless the rule is about structure). The regression checks the model against
these expectations and then the RTL (rtl/dci_checker.sv) against the model.
"""
from __future__ import annotations

import argparse
import struct
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "j2kref"))
import j2kref  # noqa: E402

LIM_FRAME, LIM_COMP = 1302083, 1041666


class Cs:
    """A codestream split into main-header segments and tile-parts."""

    def __init__(self, d: bytes):
        assert d[:2] == b"\xff\x4f"
        p = 2
        self.main: list[bytearray] = []          # marker segments with marker and length
        while d[p:p + 2] != b"\xff\x90":
            ln = struct.unpack(">H", d[p + 2:p + 4])[0]
            self.main.append(bytearray(d[p:p + 2 + ln]))
            p += 2 + ln
        self.tps: list[list] = []                # [header segments (SOT first), body]
        while d[p:p + 2] == b"\xff\x90":
            psot = struct.unpack(">I", d[p + 6:p + 10])[0]
            end = p + psot
            segs = []
            q = p
            while d[q:q + 2] != b"\xff\x93":
                ln = struct.unpack(">H", d[q + 2:q + 4])[0]
                segs.append(bytearray(d[q:q + 2 + ln]))
                q += 2 + ln
            self.tps.append([segs, bytearray(d[q + 2:end])])
            p = end
        self.tail = d[p:]                        # EOC

    def code(self, seg: bytes) -> int:
        return seg[1]

    def find(self, code: int) -> int:
        return next(i for i, s in enumerate(self.main) if s[1] == code)

    def build(self, fix: bool = True) -> bytes:
        tpbytes = []
        for k, (segs, body) in enumerate(self.tps):
            hdr = b"".join(segs) + b"\xff\x93"
            if fix:
                segs[0][6:10] = struct.pack(">I", len(hdr) + len(body))
                hdr = b"".join(segs) + b"\xff\x93"
            tpbytes.append(hdr + body)
        if fix:
            for i, s in enumerate(self.main):
                if s[1] == 0x55 and s[5] == 0x50:
                    # one TLM, ST=1 SP=1: rewrite every entry from the tile-parts
                    ent = b"".join(bytes([0]) + struct.pack(">I", len(t)) for t in tpbytes)
                    body = bytes([s[4], 0x50]) + ent
                    self.main[i] = bytearray(b"\xff\x55" + struct.pack(">H", 2 + len(body)) + body)
        return b"\xff\x4f" + b"".join(self.main) + b"".join(tpbytes) + self.tail


def seg(code: int, body: bytes) -> bytearray:
    return bytearray(bytes([0xFF, code]) + struct.pack(">H", 2 + len(body)) + body)


def packet_lengths(d: bytes, tp: int) -> list[int]:
    """Lengths of the packets of tile-part tp (j2kref's tier-2 positions)."""
    cs = j2kref.Codestream(d)
    j2kref.tier2(cs)
    pos = cs.pkt_pos + [len(cs.tile_data)]
    c = Cs(d)
    ends, s = [], 0
    for _, body in c.tps:
        s += len(body)
        ends.append(s)
    lo = ends[tp - 1] if tp else 0
    return [pos[i + 1] - pos[i] for i in range(len(pos) - 1) if lo <= pos[i] < ends[tp]]


def plt_body(lens: list[int]) -> bytes:
    out = bytearray([0])                         # Zplt
    for n in lens:
        grp = []
        while True:
            grp.append(n & 0x7F)
            n >>= 7
            if not n:
                break
        grp.reverse()
        out += bytes([g | 0x80 for g in grp[:-1]] + [grp[-1]])
    return bytes(out)


def mutants(d2k: bytes, d4k: bytes) -> list[tuple]:
    """(name, bytes, lim_frame, lim_comp, viol names, warn names)."""
    out = []

    def add(name, data, viol="-", warn="-", lf=LIM_FRAME, lc=LIM_COMP):
        out.append((name, data, lf, lc, viol, warn))

    # Rsiz 0 (no profile)
    c = Cs(d2k); s = c.main[c.find(0x51)]; s[4:6] = b"\x00\x00"
    add("rsiz0", c.build(), "RSIZ")
    # 10-bit samples (Ssiz 9) in component 1
    c = Cs(d2k); s = c.main[c.find(0x51)]; s[40 + 3] = 9
    add("depth10", c.build(), "DEPTH")
    # TLM entry that does not match Psot
    c = Cs(d2k); b = c.build(); c = Cs(b); s = c.main[c.find(0x55)]
    s[7 + 5:7 + 9] = struct.pack(">I", struct.unpack(">I", s[7 + 5:7 + 9])[0] + 1)
    add("tlm_ptlm", c.build(fix=False), "TLM")
    # no TLM
    c = Cs(d2k); del c.main[c.find(0x55)]
    add("no_tlm", c.build(), "NOTLM")
    # TLM with ST=0 (implies one tile-part per tile, here three): warning + mismatch
    c = Cs(d2k); i = c.find(0x55)
    c.main[i] = seg(0x55, bytes([0, 0x40]) + b"".join(struct.pack(">I", 0) for _ in c.tps))
    tmp = c.build(fix=False)
    c = Cs(tmp)
    ent = b"".join(struct.pack(">I", struct.unpack(">I", sg[6:10])[0])
                   for sg in (t[0][0] for t in c.tps))
    c.main[c.find(0x55)] = seg(0x55, bytes([0, 0x40]) + ent)
    add("tlm_st0", c.build(fix=False), "-", "TLMST0")
    # PLT in each tile-part header: allowed (optional in A.46)
    c = Cs(d2k)
    for k, (segs, _) in enumerate(c.tps):
        segs.append(seg(0x58, plt_body(packet_lengths(d2k, k))))
    add("plt_ok", c.build())
    # PLM in the main header: not mentioned by DCI or A.46, allowed
    c = Cs(d2k)
    plm = bytearray([0])
    for k in range(len(c.tps)):
        pb = plt_body(packet_lengths(d2k, k))[1:]
        plm += struct.pack(">I", len(pb)) + pb
    c.main.insert(c.find(0x55), seg(0x57, bytes(plm)))
    add("plm_ok", c.build())
    # PPT in a tile-part header, PPM in the main header
    c = Cs(d2k); c.tps[0][0].append(seg(0x61, b"\x00\x00"))
    add("ppt", c.build(), "PPMPPT")
    c = Cs(d2k); c.main.insert(c.find(0x55), seg(0x60, b"\x00" + struct.pack(">I", 1) + b"\x00"))
    add("ppm", c.build(), "PPMPPT")
    # RGN in the main header
    c = Cs(d2k); c.main.insert(c.find(0x55), seg(0x5E, b"\x00\x00\x05"))
    add("rgn", c.build(), "RGN")
    # POC in a 2K frame (same order as CPRL would give)
    c = Cs(d2k); c.main.insert(c.find(0x55), seg(0x5F, bytes([0, 0, 0, 1, 6, 3, 4])))
    add("poc_2k", c.build(), "POC")
    # 4K POC with LYEpoc 2 in the first progression
    c = Cs(d4k); s = c.main[c.find(0x5F)]; s[6:8] = b"\x00\x02"
    add("poc_4k_ly2", c.build(), "POC")
    # 4K without its POC
    c = Cs(d4k); del c.main[c.find(0x5F)]
    add("poc_4k_none", c.build(), "POC")
    # QCD repeated in a tile-part header
    c = Cs(d2k); q = bytearray(c.main[c.find(0x5C)]); c.tps[1][0].append(q)
    add("qcd_tph", c.build(), "HDRPOS")
    # error protection marker (EPC, ISO 15444-11)
    c = Cs(d2k); c.main.insert(c.find(0x55), seg(0x68, b"\x00\x00\x00\x00\x00\x00\x00\x00\x00"))
    add("epc", c.build(), "ERRPROT")
    # TPsot out of order (1 and 2 swapped)
    c = Cs(d2k); c.tps[1][0][0][10] = 2; c.tps[2][0][0][10] = 1
    add("tpsot", c.build(), "TILEPARTS")
    # TNsot 0 (allowed by ISO, a warning here)
    c = Cs(d2k)
    for segs, _ in c.tps:
        segs[0][11] = 0
    add("tnsot0", c.build(), "-", "TNSOT0")
    # tile-part 0 split at a packet boundary: four tile-parts, the component 1
    # packets land in tile-part 2
    lens = packet_lengths(d2k, 0)
    cut = sum(lens[: len(lens) // 2])
    c = Cs(d2k)
    segs, body = c.tps[0]
    sot2 = bytearray(segs[0]); sot2[10] = 1
    c.tps[0][1] = body[:cut]
    c.tps.insert(1, [[sot2], body[cut:]])
    for k, (sg, _) in enumerate(c.tps):
        sg[0][10] = k
        sg[0][11] = 4
    add("split_tp0", c.build(), "TILEPARTS,TPCONTENT")
    # byte limits: one byte below the frame size / the largest component, and exact
    flen = len(d2k)
    cmax = max(struct.unpack(">I", t[0][0][6:10])[0] for t in Cs(d2k).tps)
    add("lim_frame_over", d2k, "FRAMESIZE", "-", flen - 1, LIM_COMP)
    add("lim_frame_exact", d2k, "-", "-", flen, LIM_COMP)
    add("lim_comp_over", d2k, "COMPSIZE", "-", LIM_FRAME, cmax - 1)
    add("lim_comp_exact", d2k, "-", "-", LIM_FRAME, cmax)
    # 4K: the per-component limit applies to the 2K part (tile-parts 0..2) only
    c4 = Cs(d4k)
    p2k = max(struct.unpack(">I", t[0][0][6:10])[0] for t in c4.tps[:3])
    p4k = max(struct.unpack(">I", t[0][0][6:10])[0] for t in c4.tps[3:])
    assert p4k > p2k
    add("lim_comp_4k", d4k, "-", "-", LIM_FRAME, p2k)
    add("lim_comp_4k_over", d4k, "COMPSIZE", "-", LIM_FRAME, p2k - 1)
    return out


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--streams", type=Path, required=True)
    args = ap.parse_args()
    d2k = (args.streams / "dci2k_256x136.j2k").read_bytes()
    d4k = (args.streams / "dci4k_520x300.j2k").read_bytes()
    lines = []
    for name, data, lf, lc, viol, warn in mutants(d2k, d4k):
        (args.streams / f"dci_{name}.j2k").write_bytes(data)
        lines.append(f"dci_{name} {lf} {lc} {viol} {warn}")
    (args.streams / "dci.txt").write_text("\n".join(lines) + "\n")
    print(f"{len(lines)} DCI checks in {args.streams}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
