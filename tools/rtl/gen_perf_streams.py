#!/usr/bin/env python3
"""Generate full-size DCI-like codestreams for Tier-1 throughput measurement.

The content is synthetic but shaped like a graded film frame, so that the
entropy decoder sees a realistic mix of code-block activity: smooth gradients
and large shapes (few passes), mid-frequency texture, sharp edges, and film
grain (many passes in the high subbands). 12-bit, 3 components, 9/7, 32x32
code-blocks, no MCT, default precincts (the profile tools/j2kref and the RTL
accept today).

Sizes follow the DCI 1.4.5 per-frame limits: 1,302,083 bytes for 2K and 4K
at 24 fps, 651,041 bytes for 2K at 48 fps. Two 4K60 streams are kept for
comparison: 520,833 bytes (250 Mbit/s) and 1,041,666 bytes (500 Mbit/s); DCI
does not require 4K60.

    tools/rtl/gen_perf_streams.py --out DIR [--only NAME[,NAME]]

Needs numpy and opj_compress. Writes <out>/<name>.j2k and <out>/perf.txt
("<name> <width> <height> <bytes>").
"""
from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

import numpy as np

MAXV = 4095
FRAME_24 = 250_000_000 // 8 // 24      # 1,302,083 bytes
FRAME_60 = 250_000_000 // 8 // 60      #   520,833 bytes
FRAME_2K48 = 651_041                    # DCI 2K 48 FPS cap per frame
FRAME_60_500 = 500_000_000 // 8 // 60  # 1,041,666 bytes (4K60 at 500 Mbit/s)

# name, width, height, NL, target bytes per frame
STREAMS = [
    ("perf2k_24", 2048, 1080, 5, FRAME_24),
    ("perf4k_24", 4096, 2160, 6, FRAME_24),
    ("perf4k_60", 4096, 2160, 6, FRAME_60),
    ("perf2k_48", 2048, 1080, 5, FRAME_2K48),
    ("perf4k_60h", 4096, 2160, 6, FRAME_60_500),
]


def film_frame(w: int, h: int, seed: int) -> np.ndarray:
    rng = np.random.default_rng(seed)
    y, x = np.mgrid[0:h, 0:w].astype(np.float32)
    x /= w
    y /= h
    planes = []
    base_shapes = np.zeros((h, w), np.float32)
    for _ in range(24):            # large soft shapes and hard-edged objects
        cx, cy, r = rng.random(), rng.random(), 0.03 + 0.2 * rng.random()
        d = np.sqrt(((x - cx) * w / h) ** 2 + (y - cy) ** 2)
        if rng.random() < 0.5:
            base_shapes += (d < r) * (rng.random() - 0.5) * 0.5
        else:
            base_shapes += np.exp(-(d / r) ** 2) * (rng.random() - 0.5) * 0.6
    # mid-frequency texture: smoothed noise via FFT low-pass
    n = rng.standard_normal((h, w)).astype(np.float32)
    f = np.fft.rfft2(n)
    fy = np.fft.fftfreq(h)[:, None]
    fx = np.fft.rfftfreq(w)[None, :]
    rad = np.sqrt(fx ** 2 + fy ** 2)
    tex = np.fft.irfft2(f * np.exp(-(rad / 0.02) ** 2), s=(h, w)).astype(np.float32)
    tex /= tex.std() + 1e-6
    for c in range(3):
        g = 0.35 + 0.25 * np.sin(2 * np.pi * (x * (1 + c) * 0.7 + y * 0.9 + rng.random()))
        v = g + base_shapes * (0.8 + 0.2 * c) + 0.05 * tex
        v += 0.012 * rng.standard_normal((h, w)).astype(np.float32)   # film grain
        planes.append(np.clip(v * MAXV, 0, MAXV).astype(np.uint16))
    return np.stack(planes, axis=-1)


def write_ppm(path: Path, img: np.ndarray) -> None:
    h, w, _ = img.shape
    with path.open("wb") as f:
        f.write(f"P6\n{w} {h}\n{MAXV}\n".encode("ascii"))
        f.write(img.astype(">u2").tobytes())


def main() -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--only", default="")
    ap.add_argument("--seed", type=int, default=20261212)
    args = ap.parse_args()
    args.out.mkdir(parents=True, exist_ok=True)
    only = {s for s in args.only.split(",") if s}
    lines = []
    for i, (name, w, h, nl, nbytes) in enumerate(STREAMS):
        if only and name not in only:
            continue
        src = args.out / f"{name}.src.ppm"
        write_ppm(src, film_frame(w, h, args.seed + i))
        raw_bits = w * h * 3 * 12
        ratio = raw_bits / (nbytes * 8)
        j2k = args.out / f"{name}.j2k"
        r = subprocess.run(["opj_compress", "-i", str(src), "-o", str(j2k), "-b", "32,32",
                            "-mct", "0", "-I", "-n", str(nl + 1), "-r", f"{ratio:.4f}"],
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True)
        if r.returncode:
            print(r.stdout)
            return 1
        src.unlink()
        size = j2k.stat().st_size
        lines.append(f"{name} {w} {h} {size}")
        print(lines[-1])
    (args.out / "perf.txt").write_text("\n".join(lines) + "\n")
    return 0


if __name__ == "__main__":
    sys.exit(main())
