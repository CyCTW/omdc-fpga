#!/usr/bin/env bash
# Synthesis estimate of one RTL module for UltraScale+ (open-source flow).
#
#   hw/syn/estimate.sh <top> [-G NAME=VALUE ...]
#
# 1. yowasp-yosys (pip install yowasp-yosys, Yosys 0.71) reads the
#    SystemVerilog with its built-in slang front end and runs synth_xilinx
#    -family xcup up to LUT mapping (memory inference, DSP, carry chains,
#    flip-flops), writing build-syn/<top>_pre.json.
# 2. A native yosys (apt install yosys) finishes synth_xilinx from map_luts
#    (ABC9 LUT mapping; the WebAssembly build cannot start ABC) and writes the
#    cell statistics and the final JSON netlist.
# 3. hw/syn/depth.py estimates register-to-register paths on that netlist.
#
# Results: build-syn/<top>.stat.txt, build-syn/<top>.depth.txt. Numbers are
# estimates for finding problems early (memory mapping, deep logic); Vivado
# remains the reference for utilization and timing.
set -euo pipefail
cd "$(dirname "$0")/../.."
top=$1; shift
gargs=()
tag=$top
while [ $# -gt 0 ]; do
  case $1 in
    -G) gargs+=(-G "$2"); tag="${tag}_${2//=/}"; shift 2;;
    *) echo "unknown argument $1" >&2; exit 2;;
  esac
done
R=hw/rtl
case $top in
  order_table)   src="$R/order_table.sv";;
  book_engine)   src="$R/omdc_pkg.sv $R/order_table.sv $R/price_ladder.sv $R/book_engine.sv";;
  omdc_recovery) src="$R/omdc_pkg.sv $R/omdc_recovery.sv";;
  pkt_fifo)      src="$R/pkt_fifo.sv";;
  rx_cdc)        src="$R/rx_cdc.sv";;
  xgmii_gear|xgmii64_rx) src="$R/xgmii_rx.sv $R/xgmii_gear.sv";;
  snap_dma)      src="$R/snap_dma.sv";;
  axi_line_writer|omdc_regs|price_ladder|frame_inject|xgmii_rx)
                 src="$R/$top.sv";;
  eth_udp_rx|omdc_split|omdc_decode|omdc_arbiter)
                 src="$R/omdc_pkg.sv $R/$top.sv";;
  omdc_frontend) src="$R/omdc_pkg.sv $R/eth_udp_rx.sv $R/omdc_split.sv $R/omdc_decode.sv $R/omdc_arbiter.sv $R/pkt_fifo.sv $R/omdc_frontend.sv";;
  omdc_top)      src="$R/omdc_pkg.sv $R/eth_udp_rx.sv $R/omdc_split.sv $R/omdc_decode.sv $R/omdc_arbiter.sv $R/pkt_fifo.sv $R/omdc_frontend.sv $R/omdc_recovery.sv $R/order_table.sv $R/price_ladder.sv $R/book_engine.sv $R/omdc_top.sv";;
  omdc_system)   src="$R/omdc_pkg.sv $R/eth_udp_rx.sv $R/omdc_split.sv $R/omdc_decode.sv $R/omdc_arbiter.sv $R/pkt_fifo.sv $R/omdc_frontend.sv $R/omdc_recovery.sv $R/order_table.sv $R/price_ladder.sv $R/book_engine.sv $R/omdc_top.sv $R/snap_dma.sv $R/axi_line_writer.sv $R/omdc_regs.sv $R/frame_inject.sv $R/omdc_system.sv";;
  *) echo "unknown top $top" >&2; exit 2;;
esac
mkdir -p build-syn
# The WebAssembly yosys only sees the current directory tree: relative paths.
yowasp-yosys -q -l "build-syn/${tag}.pre.log" -p "read_slang -j 1 -I hw/rtl ${gargs[*]} --top $top $src; synth_xilinx -family xcup -uram -flatten -top $top -run :map_luts; select $top; write_json -selected build-syn/${tag}_pre.json"
cd build-syn
yosys -q -q -l "${tag}.syn.log" -p "read_verilog -lib -specify +/xilinx/cells_sim.v; read_verilog -lib +/xilinx/cells_xtra.v; read_json ${tag}_pre.json; synth_xilinx -family xcup -top $top -run map_luts:; tee -q -o ${tag}.stat.txt stat; write_json ${tag}.json" 2>&1 | grep -v "^Warning: Resizing" || true
grep -E "^mapping memory|^using FF mapping" "${tag}.pre.log" > "${tag}.mem.txt" || true
python3 ../hw/syn/depth.py "${tag}.json" > "${tag}.depth.txt"
sed -n '/Number of cells/,$p' "${tag}.stat.txt"
cat "${tag}.mem.txt"
head -40 "${tag}.depth.txt"
