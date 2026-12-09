#!/usr/bin/env bash
# Bounded check of pkt_fifo's invariants (`ifdef FORMAL in pkt_fifo.sv, harness
# hw/formal/pkt_fifo_formal.sv) with Yosys' built-in SAT solver:
#   hw/formal/pkt_fifo.sh            (about 2 minutes)
# yowasp-yosys (slang front end) reads the SystemVerilog and writes a JSON
# netlist; the native yosys runs the SAT problem (several times faster than
# the WebAssembly build). DEPTH 8, 10 cycles from the reset state: every
# input sequence the harness allows, the memory's addresses wrap.
# Not an unbounded proof: k-induction does not close without more invariants
# (frame-end ordering, room reserved for a frame being written).
set -euo pipefail
cd "$(dirname "$0")/../.."
mkdir -p build-formal
yowasp-yosys -q -p "read_slang -j 1 -DFORMAL hw/rtl/pkt_fifo.sv hw/formal/pkt_fifo_formal.sv --top pkt_fifo_formal; \
  prep -top pkt_fifo_formal; chformal -lower; flatten; memory_map; opt_clean; write_json build-formal/pkt_fifo.json"
yosys -q -p "read_json build-formal/pkt_fifo.json; sat -seq 10 -prove-asserts -set-assumes -set-init-zero -verify"
echo "pkt_fifo formal (10 cycles): ok"
