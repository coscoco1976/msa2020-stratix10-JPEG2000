#!/usr/bin/env python3
"""Create deterministic JPEG 2000 decoder bring-up vectors with OpenJPEG.

Small images are module-development vectors, not DCI-conformant picture essence.
The script creates 3-component unsigned 12-bit PPM input, raw .j2k streams,
OpenJPEG-decoded golden PPMs, and a reproducibility manifest.
"""
from __future__ import annotations

import argparse
import hashlib
import json
import random
import shutil
import struct
import subprocess
from pathlib import Path

PATTERNS = ("black", "white", "gradient", "random", "extremes", "texture", "lines")
MAX_SAMPLE = 4095


def make_planes(pattern: str, width: int, height: int, seed: int) -> list[list[int]]:
    rng = random.Random(seed)
    planes = [[0] * (width * height) for _ in range(3)]
    for y in range(height):
        for x in range(width):
            i = y * width + x
            if pattern == "black":
                values = (0, 0, 0)
            elif pattern == "white":
                values = (MAX_SAMPLE,) * 3
            elif pattern == "gradient":
                values = (x * MAX_SAMPLE // max(1, width - 1),
                          y * MAX_SAMPLE // max(1, height - 1),
                          (x + y) * MAX_SAMPLE // max(1, width + height - 2))
            elif pattern == "random":
                values = tuple(rng.randrange(MAX_SAMPLE + 1) for _ in range(3))
            elif pattern == "extremes":
                values = tuple(MAX_SAMPLE if ((x + y + c) & 1) else 0 for c in range(3))
            elif pattern == "texture":
                checker = ((x ^ y) & 1) * MAX_SAMPLE
                values = (checker, MAX_SAMPLE - checker,
                          ((x * 73 + y * 151) ^ (x * y * 13)) & MAX_SAMPLE)
            elif pattern == "lines":
                values = tuple(MAX_SAMPLE if x % (17 + c * 2) == 0 or
                               y % (19 + c * 2) == 0 else 0 for c in range(3))
            else:
                raise ValueError(f"unknown pattern: {pattern}")
            for c, value in enumerate(values):
                planes[c][i] = value
    return planes


def write_ppm(path: Path, width: int, height: int, planes: list[list[int]]) -> None:
    # Netpbm P6: maxval >255 means two-byte, most-significant-byte-first samples.
    with path.open("wb") as f:
        f.write(f"P6\n{width} {height}\n{MAX_SAMPLE}\n".encode("ascii"))
        for i in range(width * height):
            f.write(struct.pack(">HHH", planes[0][i], planes[1][i], planes[2][i]))


def ppm_info(path: Path) -> tuple[int, int, int, bytes]:
    with path.open("rb") as f:
        tokens: list[bytes] = []
        while len(tokens) < 4:
            ch = f.read(1)
            if not ch:
                raise ValueError(f"truncated PPM header: {path}")
            if ch == b"#":
                f.readline()
            elif ch.isspace():
                continue
            else:
                token = bytearray(ch)
                while True:
                    ch = f.read(1)
                    if not ch or ch.isspace():
                        break
                    token.extend(ch)
                tokens.append(bytes(token))
        if tokens[0] != b"P6":
            raise ValueError(f"expected binary P6 PPM in {path}")
        width, height, maxval = map(int, tokens[1:])
        data = f.read()
    bps = 1 if maxval < 256 else 2
    expected = width * height * 3 * bps
    if len(data) != expected:
        raise ValueError(f"{path}: expected {expected} payload bytes, found {len(data)}")
    return width, height, maxval, data


def digest(path: Path) -> str:
    h = hashlib.sha256()
    with path.open("rb") as f:
        for chunk in iter(lambda: f.read(1024 * 1024), b""):
            h.update(chunk)
    return h.hexdigest()


def invoke(argv: list[str], allow_nonzero: bool = False) -> str:
    result = subprocess.run(argv, text=True, stdout=subprocess.PIPE,
                            stderr=subprocess.STDOUT)
    if result.returncode and not allow_nonzero:
        raise subprocess.CalledProcessError(result.returncode, argv, result.stdout)
    return result.stdout.strip()


def version(tool: str) -> str:
    # OpenJPEG help commonly returns a nonzero status; capture it only for version text.
    output = invoke([tool, "-h"], allow_nonzero=True)
    return next((line.strip() for line in output.splitlines() if "openjpeg" in line.lower()),
                output.splitlines()[0] if output else "version unavailable")


def parse_size(value: str) -> tuple[int, int]:
    parts = value.lower().split("x")
    if len(parts) != 2:
        raise argparse.ArgumentTypeError("size must be WIDTHxHEIGHT, e.g. 64x64")
    try:
        width, height = map(int, parts)
    except ValueError as exc:
        raise argparse.ArgumentTypeError("size must contain integers") from exc
    if min(width, height) < 32 or max(width, height) > 4096:
        raise argparse.ArgumentTypeError("dimensions must be in [32,4096]")
    return width, height


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--out", type=Path, default=Path("vectors"))
    ap.add_argument("--sizes", default="64x64,256x256,512x512",
                    help="comma-separated WIDTHxHEIGHT values")
    ap.add_argument("--patterns", default=",".join(PATTERNS))
    ap.add_argument("--seed", type=int, default=20261204)
    ap.add_argument("--rate", default="1",
                    help="OpenJPEG compression ratio for its single quality layer")
    ap.add_argument("--opj-compress", default="opj_compress")
    ap.add_argument("--opj-decompress", default="opj_decompress")
    args = ap.parse_args()
    if not shutil.which(args.opj_compress) or not shutil.which(args.opj_decompress):
        ap.error("OpenJPEG opj_compress and opj_decompress must be on PATH")
    try:
        sizes = [parse_size(s.strip()) for s in args.sizes.split(",")]
    except argparse.ArgumentTypeError as exc:
        ap.error(str(exc))
    patterns = [p.strip() for p in args.patterns.split(",")]
    unknown = sorted(set(patterns) - set(PATTERNS))
    if unknown:
        ap.error(f"unknown patterns: {', '.join(unknown)}")

    args.out.mkdir(parents=True, exist_ok=True)
    manifest = {
        "purpose": "FPGA JPEG 2000 module bring-up; generated streams are not certified DCI",
        "input_format": "P6 PPM, three unsigned 12-bit samples, big-endian",
        "component_semantics": "independent XYZ-like channels; MCT disabled; not color-managed XYZ",
        "coding_request": {"wavelet": "irreversible 9/7", "codeblock": "32x32",
                           "progression": "LRCP", "quality_layers": 1,
                           "mct": False, "tile": "one full-image tile by default",
                           "rate": args.rate},
        "important": "Debug dimensions are not DCI dimensions. Verify the resulting codestream and profile independently.",
        "tools": {"opj_compress": version(args.opj_compress),
                  "opj_decompress": version(args.opj_decompress)},
        "seed": args.seed,
        "vectors": [],
    }
    for width, height in sizes:
        for pattern_index, pattern in enumerate(patterns):
            name = f"{width:04d}x{height:04d}_{pattern}"
            source = args.out / f"{name}.ppm"
            codestream = args.out / f"{name}.j2k"
            golden = args.out / f"{name}.gold.ppm"
            seed = args.seed + width * 1009 + height * 9176 + pattern_index
            write_ppm(source, width, height, make_planes(pattern, width, height, seed))
            enc_cmd = [args.opj_compress, "-i", str(source), "-o", str(codestream),
                       "-I", "-b", "32,32", "-p", "LRCP", "-r", args.rate,
                       "-mct", "0"]
            enc_log = invoke(enc_cmd)
            dec_log = invoke([args.opj_decompress, "-i", str(codestream), "-o", str(golden)])
            gw, gh, maxval, payload = ppm_info(golden)
            if (gw, gh) != (width, height):
                raise RuntimeError(f"wrong golden dimensions for {name}: {gw}x{gh}")
            if maxval > MAX_SAMPLE:
                raise RuntimeError(f"golden samples exceed 12-bit range for {name}: maxval={maxval}")
            manifest["vectors"].append({
                "name": name, "width": width, "height": height, "pattern": pattern,
                "seed": seed, "input": source.name, "input_sha256": digest(source),
                "codestream": codestream.name, "codestream_sha256": digest(codestream),
                "golden": golden.name, "golden_sha256": digest(golden),
                "golden_maxval": maxval, "golden_payload_bytes": len(payload),
                "encoder_command": enc_cmd,
                "encoder_log_tail": enc_log.splitlines()[-4:],
                "decoder_log_tail": dec_log.splitlines()[-4:],
            })
            print(f"{name}: {codestream.stat().st_size} bytes; golden maxval={maxval}")
    manifest_path = args.out / "manifest.json"
    manifest_path.write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")
    print(f"Wrote {len(manifest['vectors'])} vectors: {manifest_path}")


if __name__ == "__main__":
    main()
