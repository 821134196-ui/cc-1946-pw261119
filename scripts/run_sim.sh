#!/usr/bin/env bash
# Build and run the dual-slope ADC controller testbenches.
# Set IVERILOG_BASE if iverilog needs an explicit codepath (e.g. a
# locally extracted package tree: $BASE/usr/lib/x86_64-linux-gnu/ivl).
set -euo pipefail
cd "$(dirname "$0")/.."

BIN=${IVERILOG_BIN:-iverilog}
VVP=${VVP_BIN:-vvp}
BFLAGS=()
if [[ -n "${IVERILOG_BASE:-}" ]]; then
    BFLAGS=(-B"$IVERILOG_BASE")
    export LD_LIBRARY_PATH="${IVERILOG_LIB:-/tmp/iv/usr/lib/x86_64-linux-gnu}${LD_LIBRARY_PATH:+:$LD_LIBRARY_PATH}"
fi

mkdir -p sim
rc=0
for tb in tb/tb_functional.v tb/tb_edge.v; do
    name=$(basename "$tb" .v)
    echo "=== $name ==="
    "$BIN" "${BFLAGS[@]}" -g2012 -Wall -o "sim/$name.vvp" \
        rtl/dual_slope_adc_ctrl.v "$tb"
    if ! "$VVP" "sim/$name.vvp" | tee "sim/$name.log" | tail -3; then
        rc=1
    fi
    grep -q '^RESULT: PASS' "sim/$name.log" || rc=1
done
exit $rc
