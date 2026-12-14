#!/usr/bin/env bash
# RTL regression for the JPEG 2000 decoder data path (open-source tools only).
#
#   tools/rtl/regress.sh [--quick] [--work DIR] [--jobs N]
#
# Steps
#   1. lint every RTL module with Verilator -Wall
#   2. generate codestreams with OpenJPEG (tools/rtl/gen_streams.py)
#   3. check the Python reference model (tools/j2kref) against OpenJPEG:
#      5/3 bit-exact, 9/7 within +-1 (OpenJPEG decodes 9/7 in floating point,
#      the model and the RTL use the fixed point of rtl/idwt97.sv); streams
#      outside the profile must be rejected; DCI conformance check
#      (tools/j2kref/dci_check.py) on every stream and on the deliberately
#      non-conforming DCI streams of tools/rtl/dci_mutants.py (full run only),
#      each of which must raise the rule it breaks
#   4. write RTL vectors from the model (coefficient store with COEF_W 16 and 32)
#   5. simulate with Verilator and compare bit by bit with the model:
#        tb_t1   t1_core + mq_decoder, every code-block, with and without stalls
#        tb_idwt idwt97 per component (5/3 and 9/7), random waitrequest/latency
#        tb_t2_markers  tier2_packet_parser SOP/EPH paths that OpenJPEG never
#                produces (header starting with 0xFF, Lsop, marker errors)
#        tb_fe   j2k_frontend (codestream_parser -> tier2_packet_parser ->
#                t1_core -> coef_writer) on the whole .j2k, COEF_W 16 and 32,
#                and the image/quantisation parameters it publishes
#        tb_dq   dequant -> idwt97 per component on the model's coefficient
#                store (COEF_W 16 unless a coefficient saturates there, and 32),
#                output buffer with an offset and a padded row stride
#        tb_pix  pixel_out (inverse ICT/RCT, rounding, level shift, clamp) on
#                the IDWT output, random gaps and backpressure
#        error streams must raise an error flag; a corrupted stream must not hang
#        dci_checker (in j2k_frontend): dci_viol/dci_warn equal to the model on
#                every stream, the DCI mutants and the byte-limit edge cases
#
# Needs: verilator >= 5.0, python3, opj_compress/opj_decompress (OpenJPEG 2.x).
# Icarus Verilog is not used: the testbenches use SystemVerilog constructs
# (break, associative arrays, tasks with return) that iverilog 12 rejects.
# Synthesis and timing (Quartus Prime Pro, Stratix 10) are not part of this
# script and have to be run on a machine with Quartus.
set -u

ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
WORK="$ROOT/build/regress"
QUICK=0
JOBS="$(nproc 2>/dev/null || echo 4)"

while [ $# -gt 0 ]; do
    case "$1" in
        --quick) QUICK=1 ;;
        --work) WORK="$2"; shift ;;
        --jobs) JOBS="$2"; shift ;;
        -h|--help) sed -n '2,25p' "$0"; exit 0 ;;
        *) echo "unknown option $1" >&2; exit 2 ;;
    esac
    shift
done

PY=python3
J2KREF="$ROOT/tools/j2kref/j2kref.py"
RTL="$ROOT/rtl"
LOG="$WORK/logs"
STREAMS="$WORK/streams"
V16="$WORK/vec16"
V32="$WORK/vec32"
mkdir -p "$LOG"

PASS=0
FAIL=0
FAILED=()

say() { printf '%s\n' "$*"; }
ok()  { PASS=$((PASS + 1)); printf '  PASS  %s\n' "$1"; }
bad() { FAIL=$((FAIL + 1)); FAILED+=("$1"); printf '  FAIL  %s  (log: %s)\n' "$1" "$2"; }

# run_sim <name> <cmd...>: passes when the log has a line starting with PASS
# and none starting with FAIL
run_sim() {
    local name="$1"; shift
    local log="$LOG/$name.log"
    if timeout 1800 "$@" >"$log" 2>&1 && grep -q '^PASS' "$log" && ! grep -q '^FAIL' "$log"; then
        ok "$name"
    else
        bad "$name" "$log"
    fi
}

need() {
    command -v "$1" >/dev/null 2>&1 || { echo "missing tool: $1" >&2; exit 2; }
}
need verilator
need "$PY"
need opj_compress
need opj_decompress

VFLAGS=(--binary -j "$JOBS" -Wno-fatal -Wno-lint -Wno-style --timing -O2)

# ------------------------------------------------------------------ 1. lint
say "== lint (verilator -Wall)"
lint() {
    local name="$1"; shift
    if verilator --lint-only -Wall "$@" >"$LOG/lint_$name.log" 2>&1; then
        ok "lint $name"
    else
        bad "lint $name" "$LOG/lint_$name.log"
    fi
}
lint mq_decoder         "$RTL/mq_decoder.sv"
lint t1_core            "$RTL/t1_core.sv" "$RTL/mq_decoder.sv"
lint coef_writer16      "$RTL/coef_writer.sv"
lint coef_writer32      -GCOEF_W=32 "$RTL/coef_writer.sv"
lint idwt97             "$RTL/idwt97.sv"
lint dequant16          "$RTL/dequant.sv"
lint dequant32          -GCOEF_W=32 "$RTL/dequant.sv"
lint pixel_out          "$RTL/pixel_out.sv"
lint codestream_parser  "$RTL/codestream_parser.sv"
lint tier2_packet_parser "$RTL/tier2_packet_parser.sv"
lint dci_checker        "$RTL/dci_checker.sv"
lint j2k_frontend       --top-module j2k_frontend "$RTL/j2k_frontend.sv" "$RTL/dci_checker.sv" \
                        "$RTL/codestream_parser.sv" "$RTL/tier2_packet_parser.sv" \
                        "$RTL/t1_core.sv" "$RTL/mq_decoder.sv" "$RTL/coef_writer.sv"

# ------------------------------------------------------------------ 2. streams
say "== codestreams (OpenJPEG)"
GEN=(--out "$STREAMS")
[ "$QUICK" = 1 ] && GEN+=(--quick)
rm -rf "$STREAMS" "$V16" "$V32"
if ! "$PY" "$ROOT/tools/rtl/gen_streams.py" "${GEN[@]}" >"$LOG/gen_streams.log" 2>&1; then
    cat "$LOG/gen_streams.log"
    echo "stream generation failed" >&2
    exit 1
fi
if [ "$QUICK" = 0 ]; then
    if ! "$PY" "$ROOT/tools/rtl/dci_mutants.py" --streams "$STREAMS" >>"$LOG/gen_streams.log" 2>&1; then
        cat "$LOG/gen_streams.log"
        echo "DCI mutant generation failed" >&2
        exit 1
    fi
else
    : >"$STREAMS/dci.txt"
fi
OKS=$(awk '$2=="ok"{print $1}' "$STREAMS/streams.txt")
ERRS=$(awk '$2=="err"{print $1}' "$STREAMS/streams.txt")
FUZZ=$(awk '$2=="fuzz"{print $1}' "$STREAMS/streams.txt")
say "  $(wc -l <"$STREAMS/streams.txt") streams, $(wc -l <"$STREAMS/dci.txt") DCI checks in $STREAMS"

# ------------------------------------------------------------------ 3. model
say "== reference model vs OpenJPEG"
for n in $OKS; do "$PY" "$J2KREF" info "$STREAMS/$n.j2k"; done >"$LOG/stream_info.txt" 2>&1
for n in $OKS; do
    tol=$(awk -v n="$n" '$1==n{print $3}' "$STREAMS/streams.txt")
    gold="$STREAMS/$n.ppm"; [ -f "$gold" ] || gold="$STREAMS/$n.pgm"
    run_sim "model $n" "$PY" "$J2KREF" check "$STREAMS/$n.j2k" "$gold" --tol "$tol"
done
for n in $ERRS; do
    if "$PY" "$J2KREF" check "$STREAMS/$n.j2k" /dev/null >"$LOG/model_$n.log" 2>&1; then
        bad "model rejects $n" "$LOG/model_$n.log"
    else
        ok "model rejects $n"
    fi
done

# DCI conformance: the model's dci_viol/dci_warn masks (the RTL must match them)
DCI_CHECK="$ROOT/tools/j2kref/dci_check.py"
declare -A DMASK
for n in $OKS $ERRS; do
    DMASK[$n]=$("$PY" "$DCI_CHECK" "$STREAMS/$n.j2k" --mask 2>"$LOG/dci_$n.log")
done
for n in $OKS; do
    case "$n" in
        dci*|*_dci[24]k_*|sopeph2k_*) run_sim "model dci $n conforms" "$PY" "$DCI_CHECK" "$STREAMS/$n.j2k" --expect - - ;;
    esac
done
# each mutant must raise the rules it names in the model ("-": none)
while read -r -u 3 n lf lc ev ew; do
    [ -n "$n" ] || continue
    run_sim "model dci $n" "$PY" "$DCI_CHECK" "$STREAMS/$n.j2k" --lim-frame "$lf" --lim-comp "$lc" \
        --expect "$ev" "$ew"
    DMASK[$n]=$("$PY" "$DCI_CHECK" "$STREAMS/$n.j2k" --lim-frame "$lf" --lim-comp "$lc" --mask)
done 3<"$STREAMS/dci.txt"
# dci_args <name>: tb_fe plusargs comparing dci_viol/dci_warn with the model
dci_args() { local v w; read -r v w <<<"${DMASK[$1]}"; printf '+DCI=%s +DCIW=%s' "$v" "$w"; }

# ------------------------------------------------------------------ 4. vectors
say "== RTL vectors"
for n in $OKS; do
    "$PY" "$J2KREF" vectors "$STREAMS/$n.j2k" --outdir "$V16" >>"$LOG/vectors.log" 2>&1 &&
    "$PY" "$J2KREF" vectors "$STREAMS/$n.j2k" --outdir "$V32" --coef-w 32 >>"$LOG/vectors.log" 2>&1 ||
        bad "vectors $n" "$LOG/vectors.log"
done

# ------------------------------------------------------------------ 5. simulation
say "== build testbenches (verilator)"
build() {
    local name="$1"; shift
    rm -rf "$WORK/obj_$name"
    if verilator "${VFLAGS[@]}" -Mdir "$WORK/obj_$name" -o sim "$@" >"$LOG/build_$name.log" 2>&1; then
        ok "build $name"
    else
        bad "build $name" "$LOG/build_$name.log"
    fi
}
build t1   --top-module tb_t1 "$ROOT/tb/t1/tb_t1.sv" "$RTL/t1_core.sv" "$RTL/mq_decoder.sv"
build idwt --top-module tb_idwt "$ROOT/tb/idwt/tb_idwt.sv" "$RTL/idwt97.sv"
build t2mk --top-module tb_t2_markers "$ROOT/tb/t2/tb_t2_markers.sv" "$RTL/tier2_packet_parser.sv"
FE_SRC=("$ROOT/tb/fe/tb_fe.sv" "$RTL/j2k_frontend.sv" "$RTL/dci_checker.sv" "$RTL/codestream_parser.sv"
        "$RTL/tier2_packet_parser.sv" "$RTL/t1_core.sv" "$RTL/mq_decoder.sv" "$RTL/coef_writer.sv")
build fe16 --top-module tb_fe "${FE_SRC[@]}"
build fe32 --top-module tb_fe -GCOEF_W=32 "${FE_SRC[@]}"
build dq16 --top-module tb_dq "$ROOT/tb/dq/tb_dq.sv" "$RTL/dequant.sv" "$RTL/idwt97.sv"
build dq32 --top-module tb_dq -GCOEF_W=32 "$ROOT/tb/dq/tb_dq.sv" "$RTL/dequant.sv" "$RTL/idwt97.sv"
build pix  --top-module tb_pix "$ROOT/tb/pix/tb_pix.sv" "$RTL/pixel_out.sv"

SIM_T1="$WORK/obj_t1/sim"
SIM_IDWT="$WORK/obj_idwt/sim"
SIM_FE16="$WORK/obj_fe16/sim"
SIM_FE32="$WORK/obj_fe32/sim"
SIM_DQ16="$WORK/obj_dq16/sim"
SIM_DQ32="$WORK/obj_dq32/sim"
SIM_PIX="$WORK/obj_pix/sim"

say "== tier2 SOP/EPH (directed)"
run_sim "t2 sop-eph directed" "$WORK/obj_t2mk/sim"

say "== t1_core (every code-block)"
for n in $OKS; do
    run_sim "t1 $n stall0"  "$SIM_T1" +VEC="$V16/$n.t1.txt" +STALL=0
    [ "$QUICK" = 1 ] || run_sim "t1 $n stall20" "$SIM_T1" +VEC="$V16/$n.t1.txt" +STALL=20 +SEED=11
done

say "== idwt97 (every component)"
for n in $OKS; do
    read -r W H NL REV NC < <("$PY" -c "import json,sys; m=json.load(open(sys.argv[1])); \
print(m['width'], m['height'], m['nl'], int(m['reversible']), m['ncomp'])" "$V16/$n.meta.json")
    for ((c = 0; c < NC; c++)); do
        run_sim "idwt $n c$c" "$SIM_IDWT" +IN="$V16/$n.c$c.idwt_in.txt" +EXP="$V16/$n.c$c.idwt_out.txt" \
            +W="$W" +H="$H" +NL="$NL" +REV="$REV" +STALL=15 +SEED=$((c + 3))
    done
done

say "== front end (codestream -> coefficient store)"
for n in $OKS; do
    nb=$(grep -c '^B' "$V16/$n.t1.txt")
    nsopw=$("$PY" -c "import json,sys; print(json.load(open(sys.argv[1]))['nsop_warn'])" "$V16/$n.meta.json")
    # shellcheck disable=SC2046
    run_sim "fe16 $n" "$SIM_FE16" +J2K="$STREAMS/$n.j2k" +LAYOUT="$V16/$n.layout.txt" \
        +CMEM="$V16/$n.cmem.txt" +NBLK="$nb" +QUANT="$V16/$n.quant.txt" +STALL=20 +SEED=5 \
        +NSOPW="$nsopw" $(dci_args "$n")
    if [ "$QUICK" = 0 ]; then
        run_sim "fe16 $n nostall" "$SIM_FE16" +J2K="$STREAMS/$n.j2k" +LAYOUT="$V16/$n.layout.txt" \
            +CMEM="$V16/$n.cmem.txt" +NBLK="$nb" +STALL=0
        run_sim "fe32 $n" "$SIM_FE32" +J2K="$STREAMS/$n.j2k" +LAYOUT="$V32/$n.layout.txt" \
            +CMEM="$V32/$n.cmem.txt" +NBLK="$nb" +STALL=30 +SEED=9
    fi
done
say "== dequant -> idwt97 (every component)"
for n in $OKS; do
    read -r NC OVF < <("$PY" -c "import json,sys; m=json.load(open(sys.argv[1])); \
print(m['ncomp'], m['coef_ovf'])" "$V16/$n.meta.json")
    for ((c = 0; c < NC; c++)); do
        if [ "$OVF" = 0 ]; then
            run_sim "dq16 $n c$c" "$SIM_DQ16" +QUANT="$V16/$n.quant.txt" +LAYOUT="$V16/$n.layout.txt" \
                +CMEM="$V16/$n.cmem.txt" +IN="$V16/$n.c$c.idwt_in.txt" +EXP="$V16/$n.c$c.idwt_out.txt" \
                +COMP=$c +STALL=20 +SEED=$((c + 7)) +PAD=3 +OBASE=1000
        fi
        if [ "$QUICK" = 0 ] || [ "$OVF" != 0 ]; then
            run_sim "dq32 $n c$c" "$SIM_DQ32" +QUANT="$V32/$n.quant.txt" +LAYOUT="$V32/$n.layout.txt" \
                +CMEM="$V32/$n.cmem.txt" +IN="$V32/$n.c$c.idwt_in.txt" +EXP="$V32/$n.c$c.idwt_out.txt" \
                +COMP=$c +STALL=10 +SEED=$((c + 1))
        fi
    done
done

say "== pixel_out (every image)"
for n in $OKS; do
    run_sim "pix $n" "$SIM_PIX" +QUANT="$V16/$n.quant.txt" +VEC="$V16/$n" +STALL=20 +SEED=4
done

say "== front end error handling"
for n in $ERRS; do
    # shellcheck disable=SC2046
    run_sim "fe16 rejects $n" "$SIM_FE16" +J2K="$STREAMS/$n.j2k" +EXPECT_ERR=1 $(dci_args "$n")
done
for n in $FUZZ; do
    run_sim "fe16 $n terminates" "$SIM_FE16" +J2K="$STREAMS/$n.j2k" +STALL=10 +ANY_END=1
done

say "== DCI conformance flags (dci_checker vs model)"
while read -r -u 3 n lf lc _ _; do
    [ -n "$n" ] || continue
    # shellcheck disable=SC2046
    run_sim "fe16 dci $n" "$SIM_FE16" +J2K="$STREAMS/$n.j2k" +DCI_ONLY=1 +LIMF="$lf" +LIMC="$lc" \
        +STALL=20 +SEED=3 $(dci_args "$n")
done 3<"$STREAMS/dci.txt"

# ------------------------------------------------------------------ summary
say ""
say "== $PASS passed, $FAIL failed (logs in $LOG)"
if [ "$FAIL" -ne 0 ]; then
    for f in "${FAILED[@]}"; do say "   failed: $f"; done
    exit 1
fi
exit 0
