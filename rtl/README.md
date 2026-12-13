# RTL status

Functional (v0) RTL for the decoder data path, verified bit by bit against the
Python reference model in `tools/j2kref`, which is itself checked against
OpenJPEG (5/3 bit-exact, 9/7 within ±1 because OpenJPEG uses floating point).
Run everything with `tools/rtl/regress.sh` (see below).

```
codestream_parser -> tier2_packet_parser -> t1_cluster (12 x t1_core + mq_decoder)
                  -> coef_row_writer -> DDR coefficient store
DDR coefficient store (dequantized by the host/next stage) -> idwt97 -> samples
```

`j2k_frontend.sv` wires the front end together (codestream in, Avalon-MM
coefficient writes out); `NT1` sets the number of Tier-1 cores.

| Module | What it does | Verified by |
|---|---|---|
| `codestream_parser.sv` | SOC, SIZ, COD, QCD (styles 0/1/2, derived style expanded per subband), SOT/Psot, several tile-parts, skips COM/TLM/PLM/CRG/CAP/CPF/PLT; streams tile body bytes; fails closed with `err_code` on anything outside the profile or a truncated stream | `tb_fe` on all streams, 4 out-of-profile streams and a truncated stream |
| `tier2_packet_parser.sv` | packet order for all 5 progressions, subband geometry, inclusion and zero bit-plane tag trees (RAM, OpenJPEG algorithm), pass-count codewords, Lblock, segment lengths, bit unstuffing, header alignment; dispatches every code-block (non-included ones with 0 passes) with its body bytes; `err_range` when zero bit-planes ≥ Mb | `tb_fe` |
| `mq_decoder.sv` | MQ arithmetic decoder (T.800 Annex C): 19 contexts, INITDEC/BYTEIN with 0xFF stuffing, renormalisation, 0xFF fill past the segment end | `tb_t1` |
| `t1_core.sv` | significance propagation, magnitude refinement and cleanup passes incl. run-length and sign coding (T.800 Annex D), code-block style 0, up to 32×32; passes truncated to 3·numbps−2; `err_t1` on malformed commands; a stripe column with nothing to code in the pass is skipped in one cycle; magnitudes in 32 column banks; output one block row (32 lanes, OpenJPEG half units) per beat | `tb_t1` on every code-block of every stream, with random stalls |
| `t1_cluster.sv` | `NCORE` t1_cores: central input buffer (4096 commands, 64 KiB bytes) so Tier-2 header parsing overlaps decoding, dispatcher (idle core first; per-core command queue and 2 KiB byte FIFO), round-robin row merger; same interfaces as one t1_core | `tb_fe` with 1, 3 and 12 cores: same coefficient store |
| `t1_fifo.sv` | first-word-fall-through FIFO (registered-read RAM, M20K) used by the cluster | via `tb_fe` |
| `coef_row_writer.sv` | writes one block row per cycle (one 512-bit word for COEF_W 16, two for 32), same layout, byte enables, saturation and `err_ovf` as `coef_writer.sv`; rows of different blocks may interleave | `tb_fe` with COEF_W 16 and 32 |
| `coef_writer.sv` | one coefficient per cycle version of the writer; no longer instantiated by `j2k_frontend` (kept as the reference for the layout; can be removed once the parallel branches are merged) | lint only |
| `idwt97.sv` | inverse 5/3 (integer) and 9/7 (fixed point: 8 fraction bits for data, 20 for constants), whole-sample symmetric extension, all levels in place on a Mallat layout through a memory master with waitrequest and variable read latency | `tb_idwt` on every component |

Profile: one tile at the image origin, one quality layer, default precincts,
32×32 code-blocks, code-block style 0, no ROI, no MCT, NL ≤ 6, precision ≤ 16
bits, no SOP/EPH, Psot ≠ 0. DCI streams with 128/256 precincts are not yet
accepted (COD reports `err_code` 6); precinct support is the next Tier-2 step.

## Not done yet (honest gaps)

- Throughput: the front end (Tier-2 + 12-core Tier-1) meets the DCI frame
  budgets (4K24, 2K24, 2K48 at the largest allowed frame) in simulation, at a
  300 MHz or a 200 MHz entropy clock (see "Tier-1 throughput" below). 4K60 is
  not a DCI requirement and is not targeted. Each core still takes
  at least two cycles per MQ decision (no stripe-cache micro-architecture, no
  two-block interleave), and the IDWT works one line at a time.
- Dequantisation (half units × step size) is in the reference model only; the
  RTL stage between `coef_writer` output and `idwt97` input is still to come.
- Timing closure and resources: only lint and simulation were run. Synthesis,
  fitter and timing at 300 MHz on Stratix 10 SX1100 must be run in Quartus
  Prime Pro.
- The review refers to a C++ model and a `tb_top`; neither is in this
  repository, so the Python model in `tools/j2kref` is the reference here.

## Tier-1 throughput

Frame cycle counts of the front end (codestream in, coefficient store written),
simulated with `tools/rtl/perf_sweep.sh` on full-size DCI-like streams from
`tools/rtl/gen_perf_streams.py` (synthetic film-like content, 12-bit 4:4:4,
9/7, 32×32 blocks, default precincts):

| stream | 1 core | 6 | 8 | 10 | **12** | 16 | 24 |
|---|---|---|---|---|---|---|---|
| perf4k_24: 4096×2160, 1.30 MB (DCI limit, 24 fps) | 68.7 M | 11.47 M | 8.72 M | 7.28 M | **6.33 M** | 5.13 M | 3.95 M |
| perf2k_24: 2048×1080, 1.30 MB (DCI limit, 24 fps) | 52.6 M | 8.78 M | 6.59 M | 5.27 M | **4.40 M** | 3.31 M | 2.25 M |
| perf2k_48: 2048×1080, 651 KB (DCI limit, 48 fps) | – | 5.36 M | 4.03 M | 3.22 M | **2.69 M** | 2.02 M | – |
| perf4k_60: 4096×2160, 521 KB (4K60 at 250 Mbit/s, not DCI) | 31.8 M | – | 4.08 M | – | 2.99 M | 2.54 M | 2.35 M |
| perf4k_60h: 4096×2160, 1.04 MB (4K60 at 500 Mbit/s, not DCI) | – | – | – | – | 5.27 M | 4.34 M | 3.45 M |

The target is DCI 1.4.5: 24 fps for 2K and 4K, 48 fps for 2K only, at most
1,302,083 bytes per frame (651,041 bytes at 2K48). Budgets per frame:

| target | 300 MHz | 200 MHz entropy clock (review §3.1 option 2) |
|---|---|---|
| 24 fps | 12.5 M | 8.33 M |
| 2K 48 fps | 6.25 M | 4.17 M |

12 cores (the default) leave at least 24 % at either clock: 4K24 6.33 M
(49 % / 24 %), 2K24 4.40 M (65 % / 47 %), 2K48 2.69 M (57 % / 35 %). 8 cores
meet only the 300 MHz budgets (at least 30 %), 10 cores meet 200 MHz with 13 %
on 4K24. 4K60 at 500 Mbit/s would need 24 cores at 300 MHz and cannot reach
the 200 MHz budget (3.33 M) with any core count, because Tier-2 itself takes
about 3.1 M cycles on that stream (it parses each packet header bit-serially
before the bodies).

Before the multi-core change one core with one coefficient per output cycle
took 68.8 M cycles on perf4k_60 (26.6 M of them in the output alone).

## Roadmap

1. DCI 1.4.5 (current target): 4K24, 2K24, 2K48 at the largest allowed
   frame, 12 Tier-1 cores.
2. 4K HFR (4K48 and 4K60, up to 500 Mbit/s): not a DCI 1.4.5 requirement;
   planned as a later build of the same RTL. From the sweep above, what it
   needs:
   - Tier-1: `NT1 = 24`. 4K60 at 500 Mbit/s takes 3.45 M cycles (31 % of the
     5.0 M budget left at 300 MHz); 4K48 at 1.30 MB takes 3.95 M (37 % of
     6.25 M).
   - Tier-2: the bit-serial packet header parse takes about 3.1 M cycles on
     the 4K60 500 Mbit/s stream, above the 3.33 M budget at a 200 MHz entropy
     clock once Tier-1 overlaps it; a faster header parser (several bits per
     cycle, or one parser per component) is needed before the entropy part
     can run at 200 MHz for HFR.
   - IDWT: the 4-samples-per-cycle option (evaluated separately, kept as a
     parameter) becomes necessary.
   - DDR: coefficient and pixel traffic scale with frame rate, about 2.5x the
     4K24 case at 60 fps; to be checked against the two 64-bit DDR4-2400
     channels.
   - Timing and resources at 24 cores need their own Quartus run.

## Regression

```bash
tools/rtl/regress.sh            # full: 18 streams, 129 checks, a few minutes
tools/rtl/regress.sh --quick    # 3 streams, 30 checks, under a minute
```

Needs Verilator ≥ 5.0, Python 3 and OpenJPEG 2.x (`opj_compress`,
`opj_decompress`). Logs and generated files go to `build/regress/`.
