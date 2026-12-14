#!/usr/bin/env python3
"""Generate the RTL regression codestreams with OpenJPEG.

Writes <out>/<name>.j2k, the OpenJPEG-decoded gold image (<name>.ppm or .pgm)
and <out>/streams.txt with one line per stream: "<name> <kind> <tol>", where
kind is "ok" (must decode bit-exact / within tol of OpenJPEG) or "err" (outside
the supported profile, the RTL must raise an error flag and stop).

The images reuse tools/make_vectors.py patterns (12-bit unsigned). Options
cover both wavelets, NL 0..5, all five progression orders, odd sizes, one and
three components, several tile-parts and blocks that are not included, and
the DCI codestream features: OpenJPEG's -cinema2K / -cinema4K profiles
(128/256 precincts, CPRL, ICT, one tile-part per component, TLM, and for 4K a
main-header POC) at reduced picture sizes, other precinct sizes in every
progression order, RCT, a POC in the first tile-part header, and SOP/EPH
markers (opj_compress -SOP / -EPH) on 2K and 4K (with POC) cinema streams and
on 5/3 streams. Derived streams check the SOP/EPH rules: a marker that the COD
Scod bits do not announce, a missing EPH and a bad Lsop must be rejected; an
Nsop out of sequence decodes normally and only sets a warning (the name
starts with "nsop_"; tools/j2kref vectors meta "nsop_warn").
MCT is off (-mct 0) unless the options name -mct or a cinema profile.
"""
from __future__ import annotations

import argparse
import random
import struct
import subprocess
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
from make_vectors import make_planes, write_ppm, MAX_SAMPLE  # noqa: E402

# name, WxH, pattern, ncomp, opj options, kind, tolerance vs OpenJPEG
QUICK = [
    ("grad64_53",    "64x64",   "gradient", 3, "-n 6", "ok", 0),
    ("tex100x75_97", "100x75",  "texture",  3, "-I -r 4 -n 6", "ok", 1),
    ("rnd64_53_cprl", "64x64",  "random",   3, "-n 6 -p CPRL", "ok", 0),
    ("dci2k_256x136", "256x136", "texture", 3, "-cinema2K 24", "ok", 1),
    ("sopeph2k_256x136", "256x136", "random", 3, "-cinema2K 24 -SOP -EPH", "ok", 1),
]
P256 = ",".join(["[256,256]"] * 5 + ["[128,128]"])
FULL = QUICK + [
    ("ext33x47_53_rpcl", "33x47", "extremes", 3, "-n 5 -p RPCL", "ok", 0),
    ("lines96x40_97_rlcp", "96x40", "lines",  3, "-I -r 10 -n 3 -p RLCP", "ok", 1),
    ("gray80x64_53",  "80x64",  "random",   1, "-n 4", "ok", 0),
    ("grad128x96_97_tp", "128x96", "gradient", 3, "-I -r 8 -n 6 -TP R", "ok", 1),
    ("white64_53_pcrl", "64x64", "white",   3, "-n 6 -p PCRL", "ok", 0),
    ("black64_97",   "64x64",   "black",    3, "-I -r 4 -n 6", "ok", 1),
    ("rnd200x130_97", "200x130", "random",  3, "-I -r 20 -n 6", "ok", 1),
    ("tex48_53_nl0", "48x48",   "texture",  3, "-n 1", "ok", 0),
    ("grad160x120_97_q", "160x120", "gradient", 3, "-I -r 2 -n 5 -p CPRL", "ok", 1),
    # outside the supported profile: must fail closed
    ("err_cblk64",   "64x64",   "gradient", 3, "-n 6 -b 64,64", "err", 0),
    ("err_layers",   "64x64",   "gradient", 3, "-I -r 20,10,4 -n 6", "err", 0),
    ("err_precinct", "128x128", "gradient", 3, "-n 6 -c [64,64]", "err", 0),
    # DCI codestream features (reduced picture sizes, see the module docstring)
    ("dci2k_600x330", "600x330", "random",  3, "-cinema2K 24", "ok", 1),
    ("dci4k_520x300", "520x300", "texture", 3, "-cinema4K", "ok", 1),
    # -cinema4K keeps OpenJPEG's default NL 5; -n 7 gives the NL 6 of a 4K
    # frame, POC (r0..5 all components) then (r6 all components)
    ("dci4k_nl6_600x330", "600x330", "random", 3, "-cinema4K -n 7", "ok", 1),
    # precinct sizes the other way round (256 at resolution 0, 128 above)
    ("prec_rev_cprl", "333x211", "texture", 3,
     "-I -r 8 -n 6 -c [128,128],[128,128],[128,128],[128,128],[128,128],[256,256] -p CPRL -mct 1",
     "ok", 1),
    ("prec_lrcp_53",  "300x200", "gradient", 3,
     "-n 4 -c [128,128],[128,128],[128,128],[64,64]", "ok", 0),
    ("prec_rpcl_rct", "300x200", "random",  3,
     "-n 4 -c [128,128],[256,64],[256,128],[64,64] -p RPCL -mct 1", "ok", 0),
    ("prec_pcrl_97",  "300x200", "texture", 3,
     "-I -r 8 -n 4 -c [128,128],[64,256],[64,128],[64,64] -p PCRL", "ok", 1),
    ("prec_rlcp_ict", "257x129", "lines",   3, "-I -r 6 -n 3 -c [128,128] -p RLCP -mct 1", "ok", 1),
    ("prec_cprl_odd", "333x211", "random",  3, f"-I -r 8 -n 5 -c {P256} -p CPRL -mct 1", "ok", 1),
    ("poc_tp_53",     "300x200", "extremes", 3,
     "-n 4 -POC T1=0,0,1,4,2,LRCP/T1=0,2,1,4,3,PCRL", "ok", 0),
    ("err_prec32",    "128x128", "gradient", 3, "-n 3 -c [32,32]", "err", 0),
    ("err_poc_ovl",   "128x128", "gradient", 3, "-n 3 -POC T1=0,0,1,3,3,LRCP/T1=2,0,1,4,3,CPRL", "err", 0),
    # SOP / EPH (DCI allows both, ISO 15444-1 A.6.1 Scod bits 1 and 2)
    ("sop64_53",      "64x64",   "gradient", 3, "-n 6 -SOP", "ok", 0),
    ("eph96x40_97",   "96x40",   "lines",    3, "-I -r 10 -n 3 -EPH", "ok", 1),
    ("sopeph_poc_53", "300x200", "extremes", 3,
     "-n 4 -SOP -EPH -POC T1=0,0,1,4,2,LRCP/T1=0,2,1,4,3,PCRL", "ok", 0),
    ("sopeph_rpcl_rct", "300x200", "random", 3,
     "-n 4 -c [128,128],[256,64],[256,128],[64,64] -p RPCL -mct 1 -SOP -EPH", "ok", 0),
    ("sop_dci2k_600x330", "600x330", "texture", 3, "-cinema2K 24 -SOP", "ok", 1),
    ("eph_dci2k_600x330", "600x330", "gradient", 3, "-cinema2K 24 -EPH", "ok", 1),
    ("sopeph_dci2k_600x330", "600x330", "random", 3, "-cinema2K 24 -SOP -EPH", "ok", 1),
    ("sop_dci4k_520x300", "520x300", "random", 3, "-cinema4K -SOP", "ok", 1),
    ("eph_dci4k_520x300", "520x300", "texture", 3, "-cinema4K -EPH", "ok", 1),
    ("sopeph_dci4k_520x300", "520x300", "gradient", 3, "-cinema4K -SOP -EPH", "ok", 1),
    ("sopeph_dci4k_nl6_600x330", "600x330", "texture", 3, "-cinema4K -n 7 -SOP -EPH", "ok", 1),
]


def write_pgm(path: Path, w: int, h: int, plane: list[int]) -> None:
    with path.open("wb") as f:
        f.write(f"P5\n{w} {h}\n{MAX_SAMPLE}\n".encode("ascii"))
        for v in plane:
            f.write(struct.pack(">H", v))


def scod_pos(d: bytes) -> int:
    """Offset of Scod in the main-header COD."""
    return d.index(b"\xff\x52") + 4


def sop_eph_derived(out: Path) -> list[str]:
    """Streams derived from the SOP/EPH streams (see the module docstring)."""
    lines = []

    def put(name: str, data: bytes, kind: str, tol: int, gold: str = "") -> None:
        (out / f"{name}.j2k").write_bytes(data)
        if gold:
            (out / f"{name}.ppm").write_bytes((out / f"{gold}.ppm").read_bytes())
        lines.append(f"{name} {kind} {tol}")

    # SOP markers present, Scod SOP bit cleared (5/3 and a DCI 4K stream)
    for base in ("sop64_53", "sopeph_dci4k_520x300"):
        d = bytearray((out / f"{base}.j2k").read_bytes())
        d[scod_pos(d)] &= ~0x02
        put(f"err_sopbit_{base}", bytes(d), "err", 0)
    # EPH markers present, Scod EPH bit cleared
    for base in ("eph96x40_97", "eph_dci2k_600x330"):
        d = bytearray((out / f"{base}.j2k").read_bytes())
        d[scod_pos(d)] &= ~0x04
        put(f"err_ephbit_{base}", bytes(d), "err", 0)
    # Scod EPH bit set on a stream without EPH markers
    d = bytearray((out / "sop64_53.j2k").read_bytes())
    d[scod_pos(d)] |= 0x04
    put("err_ephmiss", bytes(d), "err", 0)
    # Lsop != 4 in the third packet
    d = bytearray((out / "sopeph_poc_53.j2k").read_bytes())
    k = -1
    for _ in range(3):
        k = d.index(b"\xff\x91\x00\x04", k + 1)
    d[k + 3] = 5
    put("err_lsop", bytes(d), "err", 0)
    # Nsop out of sequence (every Nsop 0x1234): decodes, warning only
    for base, tol in (("sopeph_poc_53", 0), ("sopeph_dci2k_600x330", 1)):
        d = bytearray((out / f"{base}.j2k").read_bytes())
        k = d.find(b"\xff\x91\x00\x04")
        while k >= 0:
            d[k + 4:k + 6] = b"\x12\x34"
            k = d.find(b"\xff\x91\x00\x04", k + 6)
        put(f"nsop_{base}", bytes(d), "ok", tol, gold=base)
    return lines


def run(argv: list[str]) -> None:
    r = subprocess.run(argv, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
    if r.returncode:
        raise SystemExit(f"command failed: {' '.join(argv)}\n{r.stdout}")


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--quick", action="store_true")
    ap.add_argument("--seed", type=int, default=20261211)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    lines = []
    for i, (name, size, pattern, ncomp, opts, kind, tol) in enumerate(QUICK if args.quick else FULL):
        w, h = map(int, size.split("x"))
        planes = make_planes(pattern, w, h, args.seed + i)
        ext = "ppm" if ncomp == 3 else "pgm"
        src = args.out / f"{name}.src.{ext}"
        if ncomp == 3:
            write_ppm(src, w, h, planes)
        else:
            write_pgm(src, w, h, planes[0])
        j2k = args.out / f"{name}.j2k"
        mct = [] if ("-mct" in opts or "-cinema" in opts) else ["-mct", "0"]
        run(["opj_compress", "-i", str(src), "-o", str(j2k), "-b", "32,32", *mct,
             *opts.split()])
        if kind == "ok":
            run(["opj_decompress", "-i", str(j2k), "-o", str(args.out / f"{name}.{ext}")])
        lines.append(f"{name} {kind} {tol}")
    if not args.quick:
        # truncated codestream (cut inside the tile data)
        d = (args.out / "grad64_53.j2k").read_bytes()
        (args.out / "err_trunc.j2k").write_bytes(d[: len(d) * 3 // 5])
        lines.append("err_trunc err 0")
        # corrupted tile data (random bytes in the packet data): any outcome but a hang
        rng = random.Random(args.seed)
        d = bytearray((args.out / "tex100x75_97.j2k").read_bytes())
        sod = d.find(b"\xff\x93") + 2
        for _ in range(40):
            p = rng.randrange(sod, len(d) - 2)
            d[p] = rng.randrange(256)
        (args.out / "fuzz_tex.j2k").write_bytes(bytes(d))
        lines.append("fuzz_tex fuzz 0")
        lines += sop_eph_derived(args.out)
    (args.out / "streams.txt").write_text("\n".join(lines) + "\n")
    print(f"{len(lines)} streams in {args.out}")
    return 0


if __name__ == "__main__":
    sys.exit(main())
