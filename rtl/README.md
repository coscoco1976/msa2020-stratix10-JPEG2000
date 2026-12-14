# RTL status

Functional (v0) RTL for the decoder data path, verified bit by bit against the
Python reference model in `tools/j2kref`, which is itself checked against
OpenJPEG (5/3 bit-exact, 9/7 within ±1 because OpenJPEG uses floating point).
Run everything with `tools/rtl/regress.sh` (see below).

```
codestream_parser -> tier2_packet_parser -> t1_core (+ mq_decoder) -> coef_writer -> DDR
                                                                    coefficient store
DDR coefficient store -> dequant -> sample buffer -> idwt97 (in place) -> pixel_out -> pixels
```

`j2k_frontend.sv` wires the first four blocks together (codestream in,
Avalon-MM coefficient writes out) and runs `dci_checker.sv` beside them on the
same input bytes.

| Module | What it does | Verified by |
|---|---|---|
| `codestream_parser.sv` | SOC, SIZ, COD (incl. user precinct sizes and MCT), QCD (styles 0/1/2, derived style expanded per subband), POC in the main header or the first tile-part header, SOT/Psot, several tile-parts, skips COM/TLM/PLM/CRG/CAP/CPF/PLT; publishes the image and quantisation parameters; streams tile body bytes; fails closed with `err_code` on anything outside the profile or a truncated stream | `tb_fe` on all streams (parameters compared with the model), out-of-profile streams and a truncated stream |
| `tier2_packet_parser.sv` | packet order for all 5 progressions and for POC entries (OpenJPEG order, precinct position order for RPCL/PCRL/CPRL), precincts per resolution (default or user sizes such as the DCI 128/256), subband geometry, per-precinct inclusion and zero bit-plane tag trees (RAM, OpenJPEG algorithm), pass-count codewords, Lblock, segment lengths, bit unstuffing, header alignment; dispatches every code-block (non-included ones with 0 passes) with its body bytes; `err_range` when zero bit-planes ≥ Mb | `tb_fe` |
| `dci_checker.sv` | DCI codestream conformance check, passive (watches the input bytes and the Tier-2 packet starts, never stalls the decoder): one sticky bit per broken rule on `dci_viol[25:0]` and per warning on `dci_warn[2:0]` (bit list in `tools/j2kref/dci_check.py`), `dci_done` at EOC or the last byte, `dci_err` = any violation. Byte limits come from the host (`lim_frame`, `lim_comp`), since the frame rate is not in the codestream. After a decode error the front end keeps accepting bytes so the check still reaches the end of the frame | `tb_fe` on every stream, 24 deliberately non-conforming DCI streams and the byte-limit edges, compared bit by bit with the model |
| `mq_decoder.sv` | MQ arithmetic decoder (T.800 Annex C): 19 contexts, INITDEC/BYTEIN with 0xFF stuffing, renormalisation, 0xFF fill past the segment end | `tb_t1` |
| `t1_core.sv` | significance propagation, magnitude refinement and cleanup passes incl. run-length and sign coding (T.800 Annex D), code-block style 0, up to 32×32; passes truncated to 3·numbps−2; `err_t1` on malformed commands; output in OpenJPEG half units | `tb_t1` on every code-block of every stream, with random stalls |
| `coef_writer.sv` | packs coefficients into 512-bit words (COEF_W 16 or 32), byte enables for partial words, saturation with sticky `err_ovf` for the wide-mode retry | `tb_fe` with COEF_W 16 and 32 |
| `dequant.sv` | reads the coefficient store of one component (COEF_W 16 or 32), 9/7: half units × step size (2048 + mantissa, exponent, gain per subband) with round half away from zero into 8 fraction bits; 5/3: quantisation index; writes the Mallat layout at a base address with any row stride; pipelined read master (up to 8 reads in flight, any latency), one sample per cycle; sticky `err_sat` | `tb_dq` on every component, COEF_W 16 and 32, followed by `idwt97` on the same buffer |
| `idwt97.sv` | inverse 5/3 (integer) and 9/7 (fixed point: 8 fraction bits for data, 20 for constants), whole-sample symmetric extension, all levels in place on a Mallat layout through a memory master with waitrequest and variable read latency | `tb_idwt` and `tb_dq` on every component |
| `pixel_out.sv` | per pixel: inverse ICT (9/7) or RCT (5/3) when MCT is set, rounding of the fraction bits, DC level shift, clamp to the component precision; valid/ready stream, one pixel per cycle | `tb_pix` on every image |

Profile: one tile at the image origin, one quality layer, 32×32 code-blocks,
code-block style 0, no ROI, NL ≤ 6, precision ≤ 16 bits, SOP/EPH as the
COD Scod bits allow them (skipped in Tier-2, see below),
Psot ≠ 0. Precincts: default or user sizes of at least 32×32 in the subband
(PP ≥ 5 at resolution 0, ≥ 6 above), which covers the DCI 2K/4K settings
(128×128 at the lowest resolution, 256×256 above). MCT 0 or 1 (ICT with 9/7,
RCT with 5/3, three components). POC: up to 8 entries, one marker, in the main
header or in the first tile-part header; entries that overlap or leave a
(resolution, component) out are rejected (`err_code` 13).

DCI settings checked here (from OpenJPEG 2.5 `-cinema2K` / `-cinema4K` output
and Bilgin & Marcellin, ISCAS 2006): Rsiz 3/4, CPRL, one layer, 9/7, ICT,
32×32 code-blocks, precincts 256×256 with 128×128 at resolution 0, NL 5 (2K)
or 6 (4K), 3 tile-parts (2K) or 6 (4K), one POC in the main header for 4K.
`tools/j2kref/j2kref.py info <file.j2k>` prints the precinct size of every
resolution and the POC entries (the regression writes it for all streams to
`logs/stream_info.txt`). OpenJPEG's `-cinema4K` keeps NL 5 unless `-n 7` is
given; with NL 6 its POC is (resolutions 0..5, all components) then
(resolution 6, all components), i.e. the 2K part first. The regression runs
reduced-size `-cinema2K`, `-cinema4K` (NL 5) and `-cinema4K -n 7` (NL 6)
streams through the RTL, plus a stream with the precinct sizes the other way
round (256×256 at resolution 0, 128×128 above); full 2048×1080 and 4096×2160 cinema streams were decoded with the model
only (max ±1 against OpenJPEG).

## DCI codestream conformance

`tools/j2kref/dci_check.py` (also `j2kref.py dci FRAME`) checks one frame
against DCI 1.4.5 section 4.3.3 and ISO/IEC 15444-1 Table A.46 (Rsiz 3/4) and
lists every broken rule; `rtl/dci_checker.sv` raises the same bits in
hardware. The rules and their sources are in the module docstring. Points
where the usual checklists differ from the texts:

- PLT is optional (A.46), PLM is not mentioned anywhere and is allowed; PPM
  and PPT are forbidden. TLM is required (DCI 4.3.3).
- SOP/EPH are optional (Scod = 0000 0esp), and the decoder takes them:
  `codestream_parser` passes the Scod bits on as `cfg_sop`/`cfg_eph` and
  `tier2_packet_parser` skips an SOP at a packet start (Lsop must be 4; an
  Nsop that is not the packet index only sets the sticky `warn_nsop`) and
  the EPH after each header (required when the bit is set). A marker the Scod
  bits do not allow is an error (Tier-2 `err_code` 5, 6, 8; 7 = EPH missing),
  in j2kref too. Cost: one cycle per packet plus the marker bytes.
- 5/3 is allowed by A.46; it is only a warning here because DCPs use 9/7.
- The byte limits include all headers; the per-component limit is applied to
  the Psot of each of the first three tile-parts (for 4K: the 2K part). Defaults
  are 24 fps (1,302,083 / 1,041,666 bytes); 2K48 is 651,041 / 520,833.

`tools/rtl/dci_mutants.py` builds the non-conforming streams (Rsiz 0, 10-bit
samples, TLM wrong or missing, PPM, PPT, RGN, POC in 2K, wrong or missing 4K
POC, QCD in a tile-part header, EPC, tile-parts out of order or split, byte
limits one byte under and exactly at the frame/component size) and the
allowed variants (PLT, PLM, TNsot 0, TLM ST 0). Each must raise the rule it
breaks in the model, and the RTL must give the same bits.

## Not done yet (honest gaps)

- Throughput: this is one `t1_core` processing one scan position per cycle and
  at least two cycles per MQ decision, and an IDWT that works one line at a
  time. The review's cycle budget needs the 16-core Tier-1 cluster with a
  dispatcher/reorder stage, the stripe-cache micro-architecture and a 2-sample
  per cycle IDWT pipeline. Example from the regression: a 200×130×3 9/7 stream
  at ratio 20 takes about 324k cycles in the front end (about 1.1 ms at 300 MHz).
- `dequant`, `idwt97` and `pixel_out` are separate blocks with their own
  testbenches; a top level that sequences them per component and frame (and a
  `tb_top` from codestream to pixels) is still to come. The per-component
  sample buffer needs W×H×27 bits (about 7.5 MB for 2048×1080 in DDR).
- Tier-2 limits: a precinct of at most `MAXCB`×`MAXCB` code-blocks, a subband
  of at most 128 code-blocks per row/column, at most `MAX_DESC` code-blocks per
  packet; beyond that `err_t2` is raised. Full-size 2048×1080 and 4096×2160
  streams have not been simulated through the RTL (only through the model);
  the RTL runs use reduced sizes with the same cinema settings.
- Timing closure and resources: only lint and simulation were run. Synthesis,
  fitter and timing at 300 MHz on Stratix 10 SX1100 must be run in Quartus
  Prime Pro.
- The review refers to a C++ model and a `tb_top`; neither is in this
  repository, so the Python model in `tools/j2kref` is the reference here.

## Regression

```bash
tools/rtl/regress.sh            # full: 31 streams + 24 DCI checks, 439 checks, about 13 minutes
tools/rtl/regress.sh --quick    # 4 streams, 60 checks, a few minutes
```

Needs Verilator ≥ 5.0, Python 3 and OpenJPEG 2.x (`opj_compress`,
`opj_decompress`). Logs and generated files go to `build/regress/`.
