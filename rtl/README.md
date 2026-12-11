# RTL status

Functional (v0) RTL for the decoder data path, verified bit by bit against the
Python reference model in `tools/j2kref`, which is itself checked against
OpenJPEG (5/3 bit-exact, 9/7 within ±1 because OpenJPEG uses floating point).
Run everything with `tools/rtl/regress.sh` (see below).

```
codestream_parser -> tier2_packet_parser -> t1_core (+ mq_decoder) -> coef_writer -> DDR
                                                                    coefficient store
DDR coefficient store (dequantized by the host/next stage) -> idwt97 -> samples
```

`j2k_frontend.sv` wires the first four blocks together (codestream in,
Avalon-MM coefficient writes out).

| Module | What it does | Verified by |
|---|---|---|
| `codestream_parser.sv` | SOC, SIZ, COD, QCD (styles 0/1/2, derived style expanded per subband), SOT/Psot, several tile-parts, skips COM/TLM/PLM/CRG/CAP/CPF/PLT; streams tile body bytes; fails closed with `err_code` on anything outside the profile or a truncated stream | `tb_fe` on all streams, 4 out-of-profile streams and a truncated stream |
| `tier2_packet_parser.sv` | packet order for all 5 progressions, subband geometry, inclusion and zero bit-plane tag trees (RAM, OpenJPEG algorithm), pass-count codewords, Lblock, segment lengths, bit unstuffing, header alignment; dispatches every code-block (non-included ones with 0 passes) with its body bytes; `err_range` when zero bit-planes ≥ Mb | `tb_fe` |
| `mq_decoder.sv` | MQ arithmetic decoder (T.800 Annex C): 19 contexts, INITDEC/BYTEIN with 0xFF stuffing, renormalisation, 0xFF fill past the segment end | `tb_t1` |
| `t1_core.sv` | significance propagation, magnitude refinement and cleanup passes incl. run-length and sign coding (T.800 Annex D), code-block style 0, up to 32×32; passes truncated to 3·numbps−2; `err_t1` on malformed commands; output in OpenJPEG half units | `tb_t1` on every code-block of every stream, with random stalls |
| `coef_writer.sv` | packs coefficients into 512-bit words (COEF_W 16 or 32), byte enables for partial words, saturation with sticky `err_ovf` for the wide-mode retry | `tb_fe` with COEF_W 16 and 32 |
| `idwt97.sv` | inverse 5/3 (integer) and 9/7 (fixed point: 8 fraction bits for data, 20 for constants), whole-sample symmetric extension, all levels in place on a Mallat layout through a memory master with waitrequest and variable read latency | `tb_idwt` on every component |

Profile: one tile at the image origin, one quality layer, default precincts,
32×32 code-blocks, code-block style 0, no ROI, no MCT, NL ≤ 6, precision ≤ 16
bits, no SOP/EPH, Psot ≠ 0. DCI streams with 128/256 precincts are not yet
accepted (COD reports `err_code` 6); precinct support is the next Tier-2 step.

## Not done yet (honest gaps)

- Throughput: this is one `t1_core` processing one scan position per cycle and
  at least two cycles per MQ decision, and an IDWT that works one line at a
  time. The review's cycle budget needs the 16-core Tier-1 cluster with a
  dispatcher/reorder stage, the stripe-cache micro-architecture and a 2-sample
  per cycle IDWT pipeline. Example from the regression: a 200×130×3 9/7 stream
  at ratio 20 takes about 324k cycles in the front end (about 1.1 ms at 300 MHz).
- Dequantisation (half units × step size) is in the reference model only; the
  RTL stage between `coef_writer` output and `idwt97` input is still to come.
- Timing closure and resources: only lint and simulation were run. Synthesis,
  fitter and timing at 300 MHz on Stratix 10 SX1100 must be run in Quartus
  Prime Pro.
- The review refers to a C++ model and a `tb_top`; neither is in this
  repository, so the Python model in `tools/j2kref` is the reference here.

## Regression

```bash
tools/rtl/regress.sh            # full: 18 streams, 129 checks, a few minutes
tools/rtl/regress.sh --quick    # 3 streams, 30 checks, under a minute
```

Needs Verilator ≥ 5.0, Python 3 and OpenJPEG 2.x (`opj_compress`,
`opj_decompress`). Logs and generated files go to `build/regress/`.
