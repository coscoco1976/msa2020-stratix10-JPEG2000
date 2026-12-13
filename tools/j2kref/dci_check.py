#!/usr/bin/env python3
"""DCI codestream conformance check (reference for rtl/dci_checker.sv).

    python3 tools/j2kref/dci_check.py FRAME.j2c [--fps 24|48] [--lim-frame N --lim-comp N]
    python3 tools/j2kref/j2kref.py dci FRAME.j2c ...        (same thing)

Checks one JPEG 2000 codestream (one frame, SOC..EOC) against the DCI
codestream rules and prints one line per finding:

    VIOL <name>: ...   the frame breaks a "shall" of the specification
    WARN <name>: ...   allowed by the specification but worth a look
    INFO ...           allowed, noted (PLT/PLM, SOP/EPH, MCT)

and a summary line "DCI viol=0x... warn=0x...". Exit status 0 when there is no
VIOL, 1 otherwise. The bit numbers are the ones rtl/dci_checker.sv puts on
dci_viol / dci_warn; the regression compares both, frame by frame.

Sources (rule -> where it is written):

* DCI Digital Cinema System Specification 1.4.5, section 4.3.3
  "Codestream Specification" (Rsiz 3 for 2K / 4 for 4K, single tile at the
  origin, NL <= 5 for 2K and 1..6 for 4K with the same NL in every component,
  32x32 code-blocks, SPcod = 0, precincts 128x128 at the lowest resolution and
  256x256 elsewhere, no RGN, COD/COC/QCD/QCC in the main header only, no
  PPM/PPT, 2K CPRL without POC, 4K exactly one main-header POC with the two
  given progressions, 3 / 6 tile-parts with the given content, TLM required,
  one quality layer, byte limits per frame and per colour component).
* ISO/IEC 15444-1:2024 Table A.46 (2K / 4K digital cinema profiles, Rsiz 3 / 4):
  the same, plus Xsiz <= 2048 / 4096, Ysiz <= 1080 / 2160, Csiz = 3,
  Ssiz = 11 (12 bit unsigned), XRsiz = YRsiz = 1, Scod = 0000 0esp with p = 1
  (SOP/EPH optional), PLT optional, error protection markers disallowed,
  9/7 or 5/3 filter, any multiple component transform. A.8: max bytes =
  max bit rate / (8 x frame rate).

Not from a specification: PLM is not mentioned by either text and is therefore
allowed; a 5/3 filter is reported as a warning only (Table A.46 allows it, but
DCI decoders only have to implement 9/7 and DCPs use 9/7).

Byte limits (DCI 4.3.3; "including headers"):
    2K 24 fps: frame <= 1,302,083 bytes, each colour component <= 1,041,666
    2K 48 fps: frame <=   651,041 bytes, each colour component <=   520,833
    4K (24 fps only): frame <= 1,302,083, the 2K part of each component <= 1,041,666
The frame is counted from SOC to EOC inclusive. A colour component is counted
as the Psot of its tile-part among the first three tile-parts (tile-part
header included, main header not). The frame rate is not in the codestream
(it is in the composition playlist), so it is an argument here and a host
register (lim_frame, lim_comp) in the RTL.
"""
from __future__ import annotations

import argparse
import struct
import sys
from pathlib import Path

# bit numbers shared with rtl/dci_checker.sv (keep in sync)
VIOL = [
    "RSIZ",        # 0  Rsiz is not 3 (2K) or 4 (4K)
    "SIZE",        # 1  Xsiz/Ysiz zero or above 2048x1080 (Rsiz 4: 4096x2160)
    "ORIGIN",      # 2  image or tile origin not (0, 0)
    "TILES",       # 3  more than one tile
    "NCOMP",       # 4  Csiz != 3
    "DEPTH",       # 5  Ssiz != 11 (12 bit unsigned)
    "SUBSAMP",     # 6  XRsiz or YRsiz != 1
    "SCOD",        # 7  Scod/Scoc not 0000 0esp with p = 1
    "PROG",        # 8  progression not CPRL
    "LAYERS",      # 9  more than one quality layer
    "LEVELS",      # 10 NL > 5 (2K) or outside 1..6 (4K), or COC NL != COD NL
    "CBLK",        # 11 code-blocks not 32x32
    "CBSTYLE",     # 12 code-block style != 0
    "PRECINCT",    # 13 precincts not 128x128 at r = 0 and 256x256 above
    "HDRPOS",      # 14 COD/COC/QCD/QCC in a tile-part header
    "RGN",         # 15 RGN marker segment
    "PPMPPT",      # 16 PPM or PPT marker segment
    "POC",         # 17 2K: any POC; 4K: not exactly one main-header POC with
                   #    (0,0,1,NL,3,CPRL) and (NL,0,1,NL+1,3,CPRL)
    "NOTLM",       # 18 no TLM marker segment in the main header
    "TLM",         # 19 TLM does not match the tile-parts (Ztlm order, entry
                   #    count, Ttlm, Ptlm vs Psot, ST = 3, partial entry, > 8 entries)
    "TILEPARTS",   # 20 not 3 (2K) / 6 (4K) tile-parts, Isot != 0, TPsot out of
                   #    sequence, TNsot not 0 or 3 / 6
    "TPCONTENT",   # 21 (only without STRUCT) a packet sits in the wrong tile-part (2K: tile-part c
                   #    holds component c; 4K: c holds component c resolutions
                   #    0..NL-1, 3+c holds component c resolution NL)
    "FRAMESIZE",   # 22 frame bytes (SOC..EOC) above the frame limit
    "COMPSIZE",    # 23 Psot of one of the first three tile-parts above the
                   #    per-component limit
    "ERRPROT",     # 24 error protection marker (ISO 15444-11 EPB/ESD/EPC/RED)
    "STRUCT",      # 25 broken structure: no SOC, SIZ not first, missing
                   #    SIZ/COD/QCD/SOT/EOC, bad segment length, Psot = 0,
                   #    TLM in a tile-part header, unknown filter, data where a
                   #    marker is expected
]
WARN = [
    "W53",         # 0 5/3 reversible filter (allowed by A.46, DCPs use 9/7)
    "TNSOT0",      # 1 TNsot = 0 (number of tile-parts not given)
    "TLMST0",      # 2 TLM with ST = 0 (implies one tile-part per tile)
]
VBIT = {n: i for i, n in enumerate(VIOL)}
WBIT = {n: i for i, n in enumerate(WARN)}

FPS_LIMITS = {24: (1302083, 1041666), 48: (651041, 520833)}


def limits_for_fps(fps: int) -> tuple[int, int]:
    """(frame, component) byte limits, ISO 15444-1 formula A-8 with the DCI rates."""
    return 250_000_000 // (8 * fps), 200_000_000 // (8 * fps)


class Report:
    def __init__(self) -> None:
        self.viol = 0
        self.warn = 0
        self.lines: list[str] = []

    def v(self, name: str, msg: str) -> None:
        self.viol |= 1 << VBIT[name]
        self.lines.append(f"VIOL {name}: {msg}")

    def w(self, name: str, msg: str) -> None:
        self.warn |= 1 << WBIT[name]
        self.lines.append(f"WARN {name}: {msg}")

    def i(self, msg: str) -> None:
        self.lines.append(f"INFO {msg}")


def check(d: bytes, lim_frame: int, lim_comp: int, content: bool = True) -> Report:
    rep = Report()
    st = dict(siz=False, cod=False, qcd=False, eoc=False, is4k=False, nl=0,
              coc_nl=[], poc_main=[], poc_tph=0, tlm_seen=False, tlm_z=0,
              tlm=[], tlm_bad=False, ntp=0, psot=[], body=[], psot0=False)

    def spc(sp: bytes, off_name: str, is_coc: bool) -> None:
        """SPcod / SPcoc: NL, xcb, ycb, style, transform, precincts."""
        nl = sp[0]
        if st["is4k"]:
            if not 1 <= nl <= 6:
                rep.v("LEVELS", f"{off_name} NL={nl}, 4K needs 1..6")
        elif nl > 5:
            rep.v("LEVELS", f"{off_name} NL={nl}, 2K allows at most 5")
        if sp[1] != 3 or sp[2] != 3:
            rep.v("CBLK", f"{off_name} code-blocks {1 << (sp[1] + 2)}x{1 << (sp[2] + 2)}, need 32x32")
        if sp[3] != 0:
            rep.v("CBSTYLE", f"{off_name} code-block style 0x{sp[3]:02x}, need 0")
        if sp[4] == 1:
            rep.w("W53", f"{off_name} uses the 5/3 reversible filter")
        elif sp[4] > 1:
            rep.v("STRUCT", f"{off_name} transform {sp[4]} undefined")
        return nl

    def precincts(lst: bytes, nl: int, has_pp: bool, name: str) -> None:
        if not has_pp:
            rep.v("PRECINCT", f"{name} gives no precinct sizes (default 2^15)")
            if lst:
                rep.v("STRUCT", f"{name} length")
            return
        for r, b in enumerate(lst):
            if r > nl:
                rep.v("STRUCT", f"{name} has more precinct sizes than resolutions")
                break
            exp = 0x77 if r == 0 else 0x88
            if b != exp:
                rep.v("PRECINCT", f"{name} resolution {r}: precinct "
                      f"{1 << (b & 15)}x{1 << (b >> 4)}, need {1 << (exp & 15)}x{1 << (exp >> 4)}")
        if len(lst) < nl + 1:
            rep.v("STRUCT", f"{name} has fewer precinct sizes than resolutions")

    n = len(d)
    if d[0:2] != b"\xff\x4f":
        rep.v("STRUCT", "no SOC")
        frame = n
    else:
        pos, frame, tph, sot_pos, nseg = 2, n, False, 0, 0
        while True:
            if pos + 1 >= n:
                rep.v("STRUCT", "stream ended before EOC")
                break
            if d[pos] != 0xFF:
                rep.v("STRUCT", f"no marker at byte {pos}")
                break
            m = d[pos + 1]
            if m == 0xD9 and not tph:
                st["eoc"] = True
                frame = pos + 2
                break
            if m == 0x93:
                if not tph:
                    rep.v("STRUCT", f"SOD outside a tile-part header at byte {pos}")
                    break
                tph = False
                hdr = pos + 2 - sot_pos
                ps = st["psot"][-1]
                if ps == 0:
                    break             # rest of the stream is tile data
                body = ps - hdr
                if body < 0:
                    rep.v("STRUCT", f"Psot {ps} shorter than its tile-part header")
                    break
                st["body"].append(body)
                pos += 2 + body
                continue
            if pos + 3 >= n:
                rep.v("STRUCT", "stream ended inside a marker segment")
                break
            ln = struct.unpack(">H", d[pos + 2:pos + 4])[0]
            if ln < 2:
                rep.v("STRUCT", f"marker FF{m:02X} with length {ln}")
                break
            if pos + 2 + ln > n:
                rep.v("STRUCT", f"marker FF{m:02X} runs past the end of the stream")
                break
            s = d[pos + 4:pos + 2 + ln]
            first = (nseg == 0)
            nseg += 1
            if m == 0x51:
                if not first or tph:
                    rep.v("STRUCT", "SIZ is not the first marker segment")
                if len(s) < 36:
                    rep.v("STRUCT", "SIZ too short")
                else:
                    (rsiz, xs, ys, xo, yo, xt, yt, xto, yto, csiz) = struct.unpack(">HIIIIIIIIH", s[:36])
                    st["siz"] = True
                    st["is4k"] = rsiz == 4
                    if rsiz not in (3, 4):
                        rep.v("RSIZ", f"Rsiz={rsiz}, need 3 (2K) or 4 (4K)")
                    mw, mh = (4096, 2160) if rsiz == 4 else (2048, 1080)
                    if xs == 0 or ys == 0 or xs > mw or ys > mh:
                        rep.v("SIZE", f"image {xs}x{ys}, limit {mw}x{mh}")
                    if xo or yo or xto or yto:
                        rep.v("ORIGIN", f"image origin ({xo},{yo}), tile origin ({xto},{yto})")
                    if xt + xto < xs or yt + yto < ys:
                        rep.v("TILES", f"tile {xt}x{yt} smaller than the image {xs}x{ys}")
                    if csiz != 3:
                        rep.v("NCOMP", f"Csiz={csiz}, need 3")
                    if len(s) != 36 + 3 * csiz:
                        rep.v("STRUCT", "SIZ length does not match Csiz")
                    for c in range((len(s) - 36) // 3):
                        ss, xr, yr = s[36 + 3 * c:39 + 3 * c]
                        if ss != 0x0B:
                            rep.v("DEPTH", f"component {c}: Ssiz=0x{ss:02x} "
                                  f"({(ss & 0x7F) + 1} bit {'signed' if ss & 0x80 else 'unsigned'}), need 12 bit unsigned")
                        if xr != 1 or yr != 1:
                            rep.v("SUBSAMP", f"component {c}: XRsiz={xr} YRsiz={yr}")
            elif first:
                rep.v("STRUCT", f"first marker segment is FF{m:02X}, not SIZ")
            if m == 0x51:
                pass
            elif m in (0x52, 0x53, 0x5C, 0x5D) and tph:
                rep.v("HDRPOS", f"FF{m:02X} in a tile-part header")
            elif m == 0x52:
                if len(s) < 10:
                    rep.v("STRUCT", "COD too short")
                else:
                    st["cod"] = True
                    scod = s[0]
                    if scod & 0xF8 or not scod & 1:
                        rep.v("SCOD", f"Scod=0x{scod:02x}, need 0000 0esp with p=1")
                    if scod & 0x06:
                        rep.i("SOP/EPH markers are on (allowed by DCI; this decoder rejects them)")
                    if s[1] != 4:
                        rep.v("PROG", f"progression {['LRCP', 'RLCP', 'RPCL', 'PCRL', 'CPRL'][s[1]] if s[1] < 5 else s[1]}, need CPRL")
                    nly = struct.unpack(">H", s[2:4])[0]
                    if nly != 1:
                        rep.v("LAYERS", f"{nly} quality layers, need 1")
                    rep.i(f"MCT={s[4]}")
                    st["nl"] = spc(s[5:10], "COD", False)
                    precincts(s[10:], st["nl"], bool(scod & 1), "COD")
            elif m == 0x53:
                if len(s) < 7:
                    rep.v("STRUCT", "COC too short")
                else:
                    scoc = s[1]
                    if scoc & 0xF8 or not scoc & 1:
                        rep.v("SCOD", f"Scoc=0x{scoc:02x} (component {s[0]}), need p=1")
                    nl = spc(s[2:7], f"COC({s[0]})", True)
                    st["coc_nl"].append(nl)
                    precincts(s[7:], nl, bool(scoc & 1), f"COC({s[0]})")
            elif m == 0x5C:
                st["qcd"] = True
            elif m == 0x5E:
                rep.v("RGN", "RGN marker segment (region of interest)")
            elif m in (0x60, 0x61):
                rep.v("PPMPPT", f"{'PPM' if m == 0x60 else 'PPT'} packed packet headers")
            elif m in (0x66, 0x67, 0x68, 0x69):
                rep.v("ERRPROT", f"error protection marker FF{m:02X}")
            elif m == 0x5F:
                if tph:
                    st["poc_tph"] += 1
                else:
                    st["poc_main"].append(s)
            elif m == 0x55:
                if tph:
                    rep.v("STRUCT", "TLM in a tile-part header")
                elif len(s) < 2:
                    rep.v("STRUCT", "TLM too short")
                else:
                    st["tlm_seen"] = True
                    z, stl = s[0], s[1]
                    if z != st["tlm_z"]:
                        rep.v("TLM", f"Ztlm={z}, expected {st['tlm_z']}")
                    st["tlm_z"] = st["tlm_z"] + 1
                    stt, sp = (stl >> 4) & 3, (stl >> 6) & 1
                    if stt == 3:
                        rep.v("TLM", "Stlm ST=3 is reserved")
                    else:
                        if stt == 0:
                            rep.w("TLMST0", "TLM with ST=0 (one tile-part per tile)")
                        esz = stt + (4 if sp else 2)
                        body = s[2:]
                        if len(body) % esz:
                            rep.v("TLM", "TLM ends inside an entry")
                        for k in range(len(body) // esz):
                            e = body[k * esz:(k + 1) * esz]
                            t = int.from_bytes(e[:stt], "big") if stt else 0
                            p = int.from_bytes(e[stt:], "big")
                            st["tlm"].append((t, p))
            elif m == 0x90:
                if tph:
                    rep.v("STRUCT", "SOT inside a tile-part header")
                if len(s) != 8:
                    rep.v("STRUCT", "SOT length")
                    break
                isot, psot, tpsot, tnsot = struct.unpack(">HIBB", s)
                nexp = 6 if st["is4k"] else 3
                if isot != 0:
                    rep.v("TILEPARTS", f"tile-part of tile {isot}")
                if tpsot != st["ntp"]:
                    rep.v("TILEPARTS", f"TPsot={tpsot}, expected {st['ntp']}")
                if tnsot == 0:
                    rep.w("TNSOT0", f"tile-part {st['ntp']}: TNsot=0")
                elif tnsot != nexp:
                    rep.v("TILEPARTS", f"TNsot={tnsot}, need {nexp}")
                if psot == 0:
                    rep.v("STRUCT", "Psot=0 (length up to EOC)")
                    st["psot0"] = True
                st["psot"].append(psot)
                st["ntp"] += 1
                tph = True
                sot_pos = pos
            pos += 2 + ln
    # ------------------------------------------------------------ frame-level rules
    nexp = 6 if st["is4k"] else 3
    if not (st["siz"] and st["cod"] and st["qcd"] and st["ntp"] and st["eoc"]):
        miss = [k for k, ok in (("SIZ", st["siz"]), ("COD", st["cod"]), ("QCD", st["qcd"]),
                                ("SOT", st["ntp"]), ("EOC", st["eoc"])) if not ok]
        rep.v("STRUCT", "missing " + "/".join(miss))
    for nl in st["coc_nl"]:
        if nl != st["nl"]:
            rep.v("LEVELS", f"COC NL={nl} differs from COD NL={st['nl']}")
    if st["ntp"] != nexp:
        rep.v("TILEPARTS", f"{st['ntp']} tile-parts, need {nexp}")
    # POC
    nl = st["nl"]
    if not st["is4k"]:
        if st["poc_main"] or st["poc_tph"]:
            rep.v("POC", "POC in a 2K codestream")
    else:
        want = bytes([0, 0, 0, 1, nl, 3, 4, nl, 0, 0, 1, (nl + 1) & 0xFF, 3, 4])
        if len(st["poc_main"]) != 1 or st["poc_tph"]:
            rep.v("POC", f"{len(st['poc_main'])} main-header POC and {st['poc_tph']} "
                  "tile-part POC, need exactly one in the main header")
        elif st["poc_main"][0] != want:
            rep.v("POC", f"POC {st['poc_main'][0].hex()}, need {want.hex()}")
    # TLM
    if not st["tlm_seen"]:
        rep.v("NOTLM", "no TLM marker segment")
    else:
        tl = st["tlm"]
        if len(tl) > 8:
            rep.v("TLM", f"{len(tl)} TLM entries (more than 8)")
        if len(tl) != st["ntp"]:
            rep.v("TLM", f"{len(tl)} TLM entries for {st['ntp']} tile-parts")
        for k in range(min(len(tl), st["ntp"], 8)):
            t, p = tl[k]
            if t != 0:
                rep.v("TLM", f"entry {k}: Ttlm={t}, tile is 0")
            if p != st["psot"][k]:
                rep.v("TLM", f"entry {k}: Ptlm={p}, Psot={st['psot'][k]}")
    # sizes
    if frame > lim_frame:
        rep.v("FRAMESIZE", f"{frame} bytes, limit {lim_frame}")
    for k, p in enumerate(st["psot"][:3]):
        if p > lim_comp:
            rep.v("COMPSIZE", f"tile-part {k}: {p} bytes, limit {lim_comp}")
    # tile-part content (needs the Tier-2 packet walk of tools/j2kref)
    # (not judged when the structure is broken: the RTL Tier-2 may stop anywhere)
    if content and st["ntp"] and not rep.viol & (1 << VBIT["STRUCT"]):
        try:
            import j2kref  # same directory
            cs = j2kref.Codestream(d)
            j2kref.tier2(cs)
        except Exception as e:  # outside the decoder profile: the RTL does not walk packets either
            rep.i(f"tile-part content not checked ({e})")
        else:
            ends, acc = [], 0
            for b in st["body"]:
                acc += b
                ends.append(acc)
            bad = 0
            for (r, c, _p), off in zip(cs.packets, cs.pkt_pos):
                tp = sum(1 for e in ends if e <= off)
                exp = c + (3 if st["is4k"] and r == nl else 0)
                if tp != exp:
                    if not bad:
                        rep.v("TPCONTENT", f"packet (r={r}, c={c}) at offset {off} is in "
                              f"tile-part {tp}, should be in {exp}")
                    bad += 1
            if bad > 1:
                rep.lines.append(f"     ... {bad} packets in the wrong tile-part")
    if st["ntp"]:
        rep.i(f"{st['ntp']} tile-parts, Psot {st['psot']}, frame {frame} bytes")
    return rep


def main(argv=None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("j2k")
    ap.add_argument("--fps", type=int, default=24, choices=[24, 48])
    ap.add_argument("--lim-frame", type=int)
    ap.add_argument("--lim-comp", type=int)
    ap.add_argument("--mask", action="store_true", help="print only '<viol hex> <warn hex>'")
    ap.add_argument("--quiet", action="store_true", help="print only VIOL/WARN and the summary")
    ap.add_argument("--expect", nargs=2, metavar=("VIOL", "WARN"),
                    help="test mode: comma-separated rule names the frame must raise "
                         "('-' = none may be raised); prints PASS/FAIL, exit 0 on PASS")
    args = ap.parse_args(argv)
    lf, lc = limits_for_fps(args.fps)
    lf = args.lim_frame if args.lim_frame is not None else lf
    lc = args.lim_comp if args.lim_comp is not None else lc
    d = Path(args.j2k).read_bytes()
    rep = check(d, lf, lc)
    if args.mask:
        print(f"{rep.viol:07x} {rep.warn:x}")
        return 0 if rep.viol == 0 else 1
    for ln in rep.lines:
        if args.quiet and ln.startswith("INFO"):
            continue
        print(ln)
    if args.fps == 48 and d[4:6] == b"\x00\x04":
        print("NOTE 4K is defined for 24 fps only (DCI 1.4.5 4.3.2)")
    print(f"DCI {'PASS' if rep.viol == 0 else 'FAIL'} {Path(args.j2k).name}: "
          f"viol=0x{rep.viol:07x} warn=0x{rep.warn:x} (limits {lf}/{lc} bytes)")
    if args.expect:
        ok = True
        for got, names, bits in ((rep.viol, args.expect[0], VBIT), (rep.warn, args.expect[1], WBIT)):
            if names == "-":
                ok = ok and got == 0
            else:
                need = sum(1 << bits[x] for x in names.split(","))
                ok = ok and (got & need) == need
        print(f"{'PASS' if ok else 'FAIL'} expect viol {args.expect[0]} warn {args.expect[1]}")
        return 0 if ok else 1
    return 0 if rep.viol == 0 else 1


if __name__ == "__main__":
    sys.path.insert(0, str(Path(__file__).resolve().parent))
    sys.exit(main())
