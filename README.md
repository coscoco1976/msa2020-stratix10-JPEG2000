# MSA-2020 JPEG 2000 DCI Decoder — Test Data and Acceptance Plan

This repository is the development space for a future MSA-2020 / Stratix 10
JPEG 2000 hardware decoder. It holds test-vector tooling, a Python reference
decoder (`tools/j2kref`) and functional (v0) RTL for the data path from
codestream parsing to the inverse DWT, see [rtl/README.md](rtl/README.md) and
`tools/rtl/regress.sh`. **It does not claim DCI conformance, real-time
throughput or timing closure yet.**

## Target profile (to be verified against the current normative documents)

The project target is one 2K DCI picture essence frame with three unsigned
12-bit XYZ components, one full-image tile, irreversible 9/7 transform,
32×32 code-blocks, one quality layer and no ROI. The DCI codestream profile
itself (checked against OpenJPEG `-cinema2K`/`-cinema4K` output and Bilgin &
Marcellin, ISCAS 2006; still to be confirmed against the normative documents)
uses CPRL progression, the irreversible component transform (ICT),
precincts of 256×256 with 128×128 at the lowest resolution, NL ≤ 5 (2K) or
≤ 6 (4K), one tile-part per component for 2K and, for 4K, one POC marker in
the main header. `tools/make_vectors.py` below still writes LRCP streams
without MCT; the RTL regression (`tools/rtl/gen_streams.py`) adds reduced-size
cinema streams. Use the current DCI Digital Cinema System Specification and
applicable SMPTE/ISO documents as the source of truth. A `.j2k` raw codestream is
not a complete DCP/MXF package.

The small 64×64, 256×256, and 512×512 images below are **debug vectors, not DCI
picture essence**. They let parser, Tier-2, Tier-1/MQ, dequantization, and inverse
DWT modules be tested before full-frame resource and throughput testing.
The 2048×1080 option is a development full-raster vector and must not be called
DCI-conformant until all codestream/profile and packaging constraints are
independently checked.

## Generate deterministic streams and software goldens

Dependencies: Python 3 and OpenJPEG CLI (`opj_compress`, `opj_decompress`).

```bash
python3 tools/make_vectors.py --out vectors
# Optional final-raster development set (large files and longer run time):
python3 tools/make_vectors.py --out vectors-2k --sizes 2048x1080 --patterns black,white,gradient,random,extremes,texture,lines
```

Each case produces:

- `.ppm`: P6 source, three unsigned 12-bit big-endian component planes
- `.j2k`: raw JPEG 2000 codestream, requested with irreversible 9/7, 32×32
  code-blocks, LRCP, one quality layer, and no MCT
- `.gold.ppm`: OpenJPEG software-decoded reference
- `manifest.json`: exact command, tool version, deterministic seed, dimensions,
  file hashes, and tool log tails

Samples are independent XYZ-like test channels, **not color-managed DCI XYZ**.
The generator disables MCT; confirm the generated COD/SIZ/QCD markers using an
independent checker and the actual OpenJPEG build before using the vectors as
profile evidence. DCI maximum essence bitrate/rate allocation must be verified
for the chosen stream; the development default rate is not a DCI bitrate claim.
Regenerating files overwrites the corresponding named vectors and manifest.

## Module-level acceptance matrix

| Stage | Test stimulus / check | Pass condition |
|---|---|---|
| Codestream reader | all generated `.j2k`; SOC/SIZ/COD/QCD/SOT/SOD/EOC paths | Correct dimensions, component count/precision and supported coding flags; unsupported markers/features fail explicitly, never hang |
| Tier-2 packet parser | all packets in each generated stream; packet boundary/truncation cases | Correct packet lengths, code-block contribution bookkeeping, bounded reads; malformed/truncated packet raises status |
| Tier-1 + MQ | deterministic code-block corpus from instrumented software reference | Exact MQ decisions, contexts, significance/refinement/cleanup passes, coefficient signs and magnitudes |
| Dequantization | captured subband vectors | Exact fixed-point results for the defined quantization style and rounding |
| Inverse 9/7 DWT | impulse, constant, ramp and subband vectors | Matches declared fixed-point reference within the pre-approved per-sample tolerance |
| Frame assembly | three components, line/stripe boundaries, all patterns | Exactly W×H×3 samples, correct XYZ ordering, no missing/duplicate/clipped samples |
| End-to-end software/RTL | 64² → 256² → 512² then 2048×1080 | No protocol errors; compare hardware PPM against `.gold.ppm`; report per-component max/mean error and RMSE |
| PCIe/DDR4 integration | one 2K frame, repeated transfers | No BAR/DDR address overruns; complete buffer checks and measured throughput/latency |

Use the comparator after extracting the FPGA result to P6 PPM:

```bash
python3 tools/compare_ppm.py vectors/0064x0064_gradient.gold.ppm fpga_gradient.ppm \
  --tolerance 0 --report comparison.json
```

Tolerance zero is useful as a diagnostic, but the project must decide and
record the intended numerical acceptance policy before treating nonzero error
as a pass. Irreversible 9/7 output may differ between implementations due to
fixed-point precision and rounding. Do not silently relax the threshold.

## Hardware integration direction

Keep the vector/reference layer separate from the eventual Quartus project.
The MSA-2020 source repository has a PCIe BAR processing pattern in
`7_video_accel/` and `8_dct_codec/`, and a PCIe-to-DDR4 path in
`9_ddr4_framebuffer/`. JPEG 2000 needs a new parser, Tier-2/Tier-1 MQ engine,
quantization path, and inverse 9/7 DWT; the existing DCT accelerator is not a
JPEG 2000 transform. Implement and verify each module against the matrix before
integrating PCIe/DDR4 or making real-time claims.

## Standards and licensing note

DCI/SMPTE conformance is determined by the current normative specifications,
not by this development harness. Official conformance streams may have separate
access/licensing conditions. Record the provenance and redistribution terms for
every external test stream. OpenJPEG is a useful independent software reference,
but its output and this harness alone do not certify a DCI decoder.
