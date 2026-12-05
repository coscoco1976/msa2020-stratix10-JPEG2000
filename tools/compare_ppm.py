#!/usr/bin/env python3
"""Compare a hardware-decoded P6 PPM frame against an OpenJPEG golden PPM."""
from __future__ import annotations

import argparse
import hashlib
import json
import math
import struct
from pathlib import Path


def read_ppm(path: Path) -> tuple[int, int, int, list[int]]:
    with path.open("rb") as f:
        tokens: list[bytes] = []
        while len(tokens) < 4:
            ch = f.read(1)
            if not ch:
                raise ValueError(f"truncated PPM: {path}")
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
            raise ValueError(f"{path} is not binary P6 PPM")
        width, height, maxval = map(int, tokens[1:])
        raw = f.read()
    if maxval < 1 or maxval > 65535:
        raise ValueError(f"unsupported PPM maxval {maxval}")
    if maxval < 256:
        values = list(raw)
    else:
        if len(raw) % 2:
            raise ValueError("16-bit PPM payload has odd byte count")
        values = [v[0] for v in struct.iter_unpack(">H", raw)]
    if len(values) != width * height * 3:
        raise ValueError(f"sample count mismatch in {path}: {len(values)}")
    if max(values, default=0) > maxval:
        raise ValueError(f"sample exceeds declared maxval in {path}")
    return width, height, maxval, values


def sha256(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("golden", type=Path)
    ap.add_argument("hardware", type=Path)
    ap.add_argument("--tolerance", type=int, default=0,
                    help="maximum absolute per-sample error; choose by documented numeric policy")
    ap.add_argument("--report", type=Path)
    args = ap.parse_args()
    if args.tolerance < 0:
        ap.error("tolerance must be non-negative")
    gw, gh, gm, gold = read_ppm(args.golden)
    hw, hh, hm, actual = read_ppm(args.hardware)
    if (gw, gh) != (hw, hh) or len(gold) != len(actual):
        raise SystemExit(f"FAIL: dimensions differ (golden {gw}x{gh}, hardware {hw}x{hh})")
    if gm > 4095 or hm > 4095:
        raise SystemExit("FAIL: expected 12-bit-or-less samples")
    per_component = []
    all_errors: list[int] = []
    for c in range(3):
        errors = [abs(actual[i] - gold[i]) for i in range(c, len(gold), 3)]
        per_component.append({
            "component": "XYZ"[c], "samples": len(errors),
            "max_abs_error": max(errors, default=0),
            "mean_abs_error": sum(errors) / max(1, len(errors)),
            "exact_matches": sum(e == 0 for e in errors),
        })
        all_errors.extend(errors)
    max_error = max(all_errors, default=0)
    rmse = math.sqrt(sum(e * e for e in all_errors) / max(1, len(all_errors)))
    report = {
        "result": "PASS" if max_error <= args.tolerance else "FAIL",
        "width": gw, "height": gh, "tolerance": args.tolerance,
        "max_abs_error": max_error, "rmse": rmse,
        "golden_sha256": sha256(args.golden), "hardware_sha256": sha256(args.hardware),
        "components": per_component,
        "warning": "Tolerance is a project acceptance choice; it is not itself a DCI conformance criterion.",
    }
    text = json.dumps(report, indent=2) + "\n"
    print(text, end="")
    if args.report:
        args.report.write_text(text, encoding="utf-8")
    if report["result"] != "PASS":
        raise SystemExit(1)


if __name__ == "__main__":
    main()
