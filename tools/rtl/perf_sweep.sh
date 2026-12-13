#!/usr/bin/env bash
# Tier-1 throughput sweep: frame cycle counts of the front end (codestream ->
# coefficient store) on full-size DCI-like streams for several core counts.
#
#   tools/rtl/perf_sweep.sh [--cores "6 8 10 12 16"] [--work DIR] [--streams "perf4k_60 ..."] [--check]
#
# Generates the streams with tools/rtl/gen_perf_streams.py (numpy, OpenJPEG),
# builds tb_fe once per core count (verilator) and prints one line per run:
#   <stream> <cores> <frame cycles> <tier-2 done> <core busy %>
# Without --check there is no memory comparison (the regression checks that
# the core count does not change the coefficient store). With --check the
# reference model writes the full-size coefficient store (about 3 minutes per
# 4K stream) and every run is compared with it word by word, with 10 % random
# waitrequest on the write master.
set -eu
ROOT="$(cd "$(dirname "$0")/../.." && pwd)"
WORK="$ROOT/build/perf"
CORES="6 8 10 12 16"
STREAMS="perf4k_24 perf2k_24 perf2k_48 perf4k_60 perf4k_60h"
CHECK=0
while [ $# -gt 0 ]; do
    case "$1" in
        --cores) CORES="$2"; shift ;;
        --work) WORK="$2"; shift ;;
        --streams) STREAMS="$2"; shift ;;
        --check) CHECK=1 ;;
        *) echo "unknown option $1" >&2; exit 2 ;;
    esac
    shift
done
RTL="$ROOT/rtl"
mkdir -p "$WORK"
for s in $STREAMS; do
    [ -f "$WORK/$s.j2k" ] || python3 "$ROOT/tools/rtl/gen_perf_streams.py" --out "$WORK" --only "$s"
    if [ "$CHECK" = 1 ] && [ ! -f "$WORK/vec/$s.cmem.txt" ]; then
        python3 "$ROOT/tools/j2kref/j2kref.py" vectors "$WORK/$s.j2k" --outdir "$WORK/vec" >/dev/null
    fi
done
SRC=("$ROOT/tb/fe/tb_fe.sv" "$RTL/j2k_frontend.sv" "$RTL/codestream_parser.sv"
     "$RTL/tier2_packet_parser.sv" "$RTL/t1_cluster.sv" "$RTL/t1_fifo.sv" "$RTL/t1_core.sv"
     "$RTL/mq_decoder.sv" "$RTL/coef_row_writer.sv")
for n in $CORES; do
    verilator --binary -j "$(nproc)" -Wno-fatal -Wno-lint -Wno-style --timing -O2 \
        -Mdir "$WORK/obj_nt$n" -o sim --top-module tb_fe -GNT1="$n" "${SRC[@]}" >"$WORK/build_nt$n.log" 2>&1
    for s in $STREAMS; do
        ARGS=(+J2K="$WORK/$s.j2k" +STALL=0 +MAXCYC=2000000000)
        if [ "$CHECK" = 1 ]; then
            ARGS=(+J2K="$WORK/$s.j2k" +MAXCYC=2000000000 +LAYOUT="$WORK/vec/$s.layout.txt"
                  +CMEM="$WORK/vec/$s.cmem.txt" +NBLK="$(grep -c '^B' "$WORK/vec/$s.t1.txt")"
                  +STALL=10 +SEED=3)
        fi
        out=$("$WORK/obj_nt$n/sim" "${ARGS[@]}")
        line=$(grep '^PERF' <<<"$out")
        verdict=""
        if [ "$CHECK" = 1 ]; then
            if grep -q '^PASS' <<<"$out"; then verdict=" match"; else verdict=" MISMATCH"; fi
        fi
        cyc=$(sed -n 's/.* cycles=\([0-9]*\).*/\1/p' <<<"$line")
        t2=$(sed -n 's/.* t2_done=\([0-9]*\).*/\1/p' <<<"$line")
        pct=$(sed -n 's/.*(\([0-9]*\)% of frame).*/\1/p' <<<"$line")
        printf '%-10s %3s %10s %10s %4s%%%s\n' "$s" "$n" "$cyc" "$t2" "$pct" "$verdict"
    done
done
