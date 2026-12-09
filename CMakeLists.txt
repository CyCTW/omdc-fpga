cmake_minimum_required(VERSION 3.20)
project(omdc_fpga LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release)
endif()

option(OBL_NATIVE "Compile with -march=native" ON)
option(OBL_SANITIZE "Build with address/undefined sanitizers" OFF)

add_library(obl INTERFACE)
target_include_directories(obl INTERFACE ${CMAKE_CURRENT_SOURCE_DIR}/include)
target_compile_options(obl INTERFACE -Wall -Wextra -Wpedantic)
if(OBL_NATIVE)
  target_compile_options(obl INTERFACE -march=native)
endif()
if(OBL_SANITIZE)
  target_compile_options(obl INTERFACE -fsanitize=address,undefined -fno-omit-frame-pointer)
  target_link_options(obl INTERFACE -fsanitize=address,undefined)
endif()

enable_testing()
foreach(t test_omdc test_hwmodel)
  add_executable(${t} tests/${t}.cpp)
  target_link_libraries(${t} PRIVATE obl)
  add_test(NAME ${t} COMMAND ${t})
endforeach()

# Host application for the card (Linux: sysfs BAR, hugepage / u-dma-buf ring).
if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  add_executable(omdc_host tools/omdc_host.cpp)
  target_link_libraries(omdc_host PRIVATE obl)
  add_test(NAME omdc_host_check COMMAND omdc_host ${CMAKE_CURRENT_SOURCE_DIR}/tools/omdc_host.example.cfg --check)
  # three securities do not fit a core with two slots
  add_test(NAME omdc_host_check_slots COMMAND omdc_host ${CMAKE_CURRENT_SOURCE_DIR}/tools/omdc_host.example.cfg --check --slot-w 1)
  set_tests_properties(omdc_host_check_slots PROPERTIES WILL_FAIL TRUE)
endif()

# The RTL's key hash tables must match include/obl/hwmodel/key_hash.hpp.
find_package(Python3 COMPONENTS Interpreter QUIET)
if(Python3_FOUND)
  add_test(NAME key_hash_tables COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/gen_key_hash.py --check)
endif()

# RTL (hw/): Verilator testbenches against the C++ reference models.
option(OBL_WITH_RTL "Build the Verilator RTL testbenches (needs verilator)" ON)
if(OBL_WITH_RTL)
  find_package(verilator QUIET HINTS $ENV{VERILATOR_ROOT} /usr/share/verilator)
  if(verilator_FOUND)
    set(OBL_OMDC_RTL
      ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/omdc_pkg.sv
      ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/pkt_fifo.sv
      ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/eth_udp_rx.sv
      ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/omdc_arbiter.sv
      ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/omdc_split.sv
      ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/omdc_decode.sv
      ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/omdc_frontend.sv)
    add_executable(tb_omdc_frontend hw/tb/tb_omdc_frontend.cpp)
    # Headers only: the repo's warning flags would also apply to Verilator's generated code.
    target_include_directories(tb_omdc_frontend PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    verilate(tb_omdc_frontend SOURCES ${OBL_OMDC_RTL} TOP_MODULE omdc_frontend PREFIX Vomdc_frontend
             VERILATOR_ARGS -Wall -Wno-UNUSEDPARAM -O3)
    add_test(NAME tb_omdc_frontend COMMAND tb_omdc_frontend --quick)

    add_executable(tb_book_engine hw/tb/tb_book_engine.cpp)
    target_include_directories(tb_book_engine PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    verilate(tb_book_engine SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/omdc_pkg.sv
             ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/order_table.sv ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/price_ladder.sv ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/book_engine.sv TOP_MODULE book_engine PREFIX Vbook_engine
             VERILATOR_ARGS -Wall -Wno-UNUSEDPARAM -O3 -I${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl)
    add_test(NAME tb_book_engine COMMAND tb_book_engine --quick)
    # The external price ladder alone: 32 book sides x 2^13 ticks, and a small
    # variant (8 book sides x 2^8 ticks, 4-entry cache) where evictions are frequent.
    add_executable(tb_price_ladder hw/tb/tb_price_ladder.cpp)
    verilate(tb_price_ladder SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/price_ladder.sv TOP_MODULE price_ladder
             PREFIX Vprice_ladder VERILATOR_ARGS -Wall -O3 -GBS_W=5 -GTB=13 -GNC=8 -GMAXW=4)
    add_test(NAME tb_price_ladder COMMAND tb_price_ladder --quick)
    add_executable(tb_price_ladder_small hw/tb/tb_price_ladder.cpp)
    target_compile_definitions(tb_price_ladder_small PRIVATE TB_BS_W=3 TB_TB=8 TB_MAXW=2)
    verilate(tb_price_ladder_small SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/price_ladder.sv TOP_MODULE price_ladder
             PREFIX Vprice_ladder VERILATOR_ARGS -Wall -O3 -GBS_W=3 -GTB=8 -GNC=4 -GMAXW=2)
    add_test(NAME tb_price_ladder_small COMMAND tb_price_ladder_small --quick)
    add_executable(tb_order_table hw/tb/tb_order_table.cpp)
    verilate(tb_order_table SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/order_table.sv TOP_MODULE order_table
             PREFIX Vorder_table VERILATOR_ARGS -Wall -O3 -GAW=6 -GDW=64 -GLAT=4)
    add_test(NAME tb_order_table COMMAND tb_order_table --quick)
    # Same testbench, order table read latency 1 (the default is 4): the
    # results must not depend on it.
    add_executable(tb_book_engine_lat1 hw/tb/tb_book_engine.cpp)
    target_include_directories(tb_book_engine_lat1 PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    verilate(tb_book_engine_lat1 SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/omdc_pkg.sv
             ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/order_table.sv ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/price_ladder.sv ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/book_engine.sv
             TOP_MODULE book_engine PREFIX Vbook_engine
             VERILATOR_ARGS -Wall -Wno-UNUSEDPARAM -O3 -GTBL_LAT=1 -I${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl)
    add_test(NAME tb_book_engine_lat1 COMMAND tb_book_engine_lat1 --quick)

    add_executable(tb_omdc_recovery hw/tb/tb_omdc_recovery.cpp)
    target_include_directories(tb_omdc_recovery PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    verilate(tb_omdc_recovery SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/omdc_pkg.sv
             ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/omdc_recovery.sv TOP_MODULE omdc_recovery PREFIX Vomdc_recovery
             VERILATOR_ARGS -Wall -Wno-UNUSEDPARAM -O3 -GBUF_AW=4)
    add_test(NAME tb_omdc_recovery COMMAND tb_omdc_recovery --quick)

    add_executable(tb_omdc_top hw/tb/tb_omdc_top.cpp)
    target_include_directories(tb_omdc_top PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    verilate(tb_omdc_top SOURCES ${OBL_OMDC_RTL} ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/order_table.sv ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/price_ladder.sv ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/book_engine.sv
             ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/omdc_recovery.sv ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/omdc_top.sv TOP_MODULE omdc_top PREFIX Vomdc_top
             VERILATOR_ARGS -Wall -Wno-UNUSEDPARAM -O3 -I${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl)
    add_test(NAME tb_omdc_top COMMAND tb_omdc_top --quick)

    # The core as the board shell sees it, driven through AXI4-Lite by the host
    # driver, records read from a ring in host memory.
    add_executable(tb_omdc_system hw/tb/tb_omdc_system.cpp)
    target_include_directories(tb_omdc_system PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    verilate(tb_omdc_system SOURCES ${OBL_OMDC_RTL} ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/order_table.sv
             ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/price_ladder.sv ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/book_engine.sv ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/omdc_recovery.sv
             ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/omdc_top.sv ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/snap_dma.sv
             ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/axi_line_writer.sv ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/omdc_regs.sv
             ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/frame_inject.sv ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/omdc_system.sv TOP_MODULE omdc_system PREFIX Vomdc_system
             VERILATOR_ARGS -Wall -Wno-UNUSEDPARAM -O3 -I${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl)
    add_test(NAME tb_omdc_system COMMAND tb_omdc_system --quick)

    # pcap replay through the whole core with 256 security slots; its self
    # test writes a synthetic capture and replays it (serial and line rate).
    add_executable(omdc_rtl_replay tools/omdc_rtl_replay.cpp)
    target_include_directories(omdc_rtl_replay PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/hw/tb)
    target_compile_definitions(omdc_rtl_replay PRIVATE OMDC_SLOT_W=8)
    find_package(ZLIB QUIET)
    if(ZLIB_FOUND)  # .pcap.gz captures read directly
      target_compile_definitions(omdc_rtl_replay PRIVATE OBL_HAVE_ZLIB=1)
      target_link_libraries(omdc_rtl_replay PRIVATE ZLIB::ZLIB)
    endif()
    verilate(omdc_rtl_replay SOURCES ${OBL_OMDC_RTL} ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/order_table.sv
             ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/price_ladder.sv ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/book_engine.sv ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/omdc_recovery.sv
             ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/omdc_top.sv ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/snap_dma.sv
             ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/axi_line_writer.sv ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/omdc_regs.sv
             ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/frame_inject.sv ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/omdc_system.sv TOP_MODULE omdc_system PREFIX Vomdc_system
             VERILATOR_ARGS -Wall -Wno-UNUSEDPARAM -O3 -GSLOT_W=8 -I${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl)
    add_test(NAME omdc_rtl_replay_selftest COMMAND omdc_rtl_replay --selftest ${CMAKE_CURRENT_BINARY_DIR}/omdc_replay_selftest.pcap)
    set_tests_properties(omdc_rtl_replay_selftest PROPERTIES FIXTURES_SETUP replay_pcap)

    # The host program on the simulated core (same 256-slot build): the
    # replay self test's capture and config, records read like on the card.
    add_executable(omdc_host_sim tools/omdc_host.cpp)
    target_include_directories(omdc_host_sim PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include ${CMAKE_CURRENT_SOURCE_DIR}/hw/tb)
    target_compile_definitions(omdc_host_sim PRIVATE OMDC_SLOT_W=8 OMDC_HOST_SIM=1)
    verilate(omdc_host_sim SOURCES ${OBL_OMDC_RTL} ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/order_table.sv
             ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/price_ladder.sv ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/book_engine.sv ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/omdc_recovery.sv
             ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/omdc_top.sv ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/snap_dma.sv
             ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/axi_line_writer.sv ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/omdc_regs.sv
             ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/frame_inject.sv ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/omdc_system.sv TOP_MODULE omdc_system PREFIX Vomdc_system
             VERILATOR_ARGS -Wall -Wno-UNUSEDPARAM -O3 -GSLOT_W=8 -I${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl)
    if(ZLIB_FOUND)
      target_compile_definitions(omdc_host_sim PRIVATE OBL_HAVE_ZLIB=1)
      target_link_libraries(omdc_host_sim PRIVATE ZLIB::ZLIB)
    endif()
    add_test(NAME omdc_host_sim COMMAND omdc_host_sim ${CMAKE_CURRENT_BINARY_DIR}/omdc_replay_selftest.pcap.cfg
             --sim ${CMAKE_CURRENT_BINARY_DIR}/omdc_replay_selftest.pcap --stats 1000
             --csv ${CMAKE_CURRENT_BINARY_DIR}/omdc_host_sim.csv)
    set_tests_properties(omdc_host_sim PROPERTIES FIXTURES_REQUIRED replay_pcap FIXTURES_SETUP host_csv)
    # The same capture through the card's frame injector (no MAC traffic).
    add_test(NAME omdc_host_sim_inject COMMAND omdc_host_sim ${CMAKE_CURRENT_BINARY_DIR}/omdc_replay_selftest.pcap.cfg
             --inject ${CMAKE_CURRENT_BINARY_DIR}/omdc_replay_selftest.pcap --stats 1000
             --csv ${CMAKE_CURRENT_BINARY_DIR}/omdc_host_sim_inject.csv)
    set_tests_properties(omdc_host_sim_inject PROPERTIES FIXTURES_REQUIRED replay_pcap FIXTURES_SETUP inject_csv)
    if(Python3_FOUND)
      # The host loop's records against the replay's (same pacing: record by record).
      add_test(NAME omdc_host_sim_vs_replay COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/omdc_csv_compare.py
               --ordered ${CMAKE_CURRENT_BINARY_DIR}/omdc_host_sim.csv ${CMAKE_CURRENT_BINARY_DIR}/omdc_replay_selftest.pcap.rate.csv)
      set_tests_properties(omdc_host_sim_vs_replay PROPERTIES FIXTURES_REQUIRED "replay_pcap;host_csv")
      # Time inside the card (tx_ts - rx_ts) of the line-rate run: tails are packets held for the other line.
      add_test(NAME omdc_latency COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/omdc_latency.py
               ${CMAKE_CURRENT_BINARY_DIR}/omdc_host_sim.csv --clock-mhz 322.265625 --check-p99 100000)
      set_tests_properties(omdc_latency PROPERTIES FIXTURES_REQUIRED host_csv)
      # Injection plays one frame at a time at its capture time: the serial replay's records.
      add_test(NAME omdc_host_sim_inject_vs_serial COMMAND ${Python3_EXECUTABLE}
               ${CMAKE_CURRENT_SOURCE_DIR}/tools/omdc_csv_compare.py --ordered
               ${CMAKE_CURRENT_BINARY_DIR}/omdc_host_sim_inject.csv ${CMAKE_CURRENT_BINARY_DIR}/omdc_replay_selftest.pcap.serial.csv)
      set_tests_properties(omdc_host_sim_inject_vs_serial PROPERTIES FIXTURES_REQUIRED "replay_pcap;inject_csv")
      add_test(NAME omdc_ab_skew COMMAND ${Python3_EXECUTABLE} ${CMAKE_CURRENT_SOURCE_DIR}/tools/omdc_ab_skew.py
               ${CMAKE_CURRENT_BINARY_DIR}/omdc_replay_selftest.pcap ${CMAKE_CURRENT_BINARY_DIR}/omdc_replay_selftest.pcap.cfg
               --check-median 2000:300)
      set_tests_properties(omdc_ab_skew PROPERTIES FIXTURES_REQUIRED replay_pcap)
    endif()
    add_test(NAME omdc_host_sim_probe COMMAND omdc_host_sim ${CMAKE_CURRENT_SOURCE_DIR}/tools/omdc_host.example.cfg --probe)

    add_executable(tb_snap_dma hw/tb/tb_snap_dma.cpp)
    target_include_directories(tb_snap_dma PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    verilate(tb_snap_dma SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/snap_dma.sv TOP_MODULE snap_dma PREFIX Vsnap_dma
             VERILATOR_ARGS -Wall -Wno-UNUSEDPARAM -O3)
    add_test(NAME tb_snap_dma COMMAND tb_snap_dma --quick)
    # Depth 3 (three lines per record, the last one partly empty) and a
    # four-entry record FIFO.
    add_executable(tb_snap_dma_d3 hw/tb/tb_snap_dma.cpp)
    target_include_directories(tb_snap_dma_d3 PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/include)
    target_compile_definitions(tb_snap_dma_d3 PRIVATE TB_DMAX=3 TB_SQ_AW=2)
    verilate(tb_snap_dma_d3 SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/snap_dma.sv TOP_MODULE snap_dma PREFIX Vsnap_dma
             VERILATOR_ARGS -Wall -Wno-UNUSEDPARAM -O3 -GDMAX=3 -GSQ_AW=2)
    add_test(NAME tb_snap_dma_d3 COMMAND tb_snap_dma_d3 --quick)

    # AXI4 line writer at 512 bits (one beat per line) and 128 bits (four).
    foreach(dw 512 128)
      add_executable(tb_axi_line_writer_${dw} hw/tb/tb_axi_line_writer.cpp)
      target_compile_definitions(tb_axi_line_writer_${dw} PRIVATE TB_DW=${dw} TB_MAX_OUT=8)
      verilate(tb_axi_line_writer_${dw} SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/axi_line_writer.sv
               TOP_MODULE axi_line_writer PREFIX Vaxi_line_writer VERILATOR_ARGS -Wall -O3 -GDW=${dw} -GMAX_OUT=8)
      add_test(NAME tb_axi_line_writer_${dw} COMMAND tb_axi_line_writer_${dw} --quick)
    endforeach()

    # MAC receive stream → core clock (board shell), two independent clocks.
    add_executable(tb_rx_cdc hw/tb/tb_rx_cdc.cpp)
    verilate(tb_rx_cdc SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/rx_cdc.sv
             TOP_MODULE rx_cdc PREFIX Vrx_cdc VERILATOR_ARGS -Wall -O3)
    add_test(NAME tb_rx_cdc COMMAND tb_rx_cdc --quick)
    # Receive MAC for the PCS/PMA-only Ethernet subsystem (no MAC license).
    add_executable(tb_xgmii_rx hw/tb/tb_xgmii_rx.cpp)
    verilate(tb_xgmii_rx SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/xgmii_rx.sv
             TOP_MODULE xgmii_rx PREFIX Vxgmii_rx VERILATOR_ARGS -Wall -O3)
    add_test(NAME tb_xgmii_rx COMMAND tb_xgmii_rx --quick)
    # The documented 64-bit PCS-only interface: xgmii_gear (CDC, 64 -> 2 x 32) + xgmii_rx.
    add_executable(tb_xgmii64_rx hw/tb/tb_xgmii64_rx.cpp)
    verilate(tb_xgmii64_rx SOURCES ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/xgmii_gear.sv
             ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/xgmii_rx.sv
             TOP_MODULE xgmii64_rx PREFIX Vxgmii64_rx VERILATOR_ARGS -Wall -O3)
    add_test(NAME tb_xgmii64_rx COMMAND tb_xgmii64_rx --quick)
    # The board shell's top (rx_cdc ×2 + omdc_system, ports by name with .*):
    # lint only, so that it follows omdc_system's ports.
    set(OBL_CARD_RTL ${OBL_OMDC_RTL})
    foreach(f order_table price_ladder book_engine omdc_recovery omdc_top snap_dma axi_line_writer omdc_regs
              frame_inject omdc_system rx_cdc omdc_card_core)
      list(APPEND OBL_CARD_RTL ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/${f}.sv)
    endforeach()
    add_test(NAME omdc_card_core_lint COMMAND ${VERILATOR_BIN} --lint-only -Wall -Wno-UNUSEDPARAM
             -I${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl ${OBL_CARD_RTL} --top-module omdc_card_core)
    # Plain-Verilog wrapper for a Vivado block design (hw/shell/).
    add_test(NAME omdc_card_core_bd_lint COMMAND ${VERILATOR_BIN} --lint-only -Wall -Wno-UNUSEDPARAM
             -I${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl ${OBL_CARD_RTL}
             ${CMAKE_CURRENT_SOURCE_DIR}/hw/shell/omdc_card_core_bd.v --top-module omdc_card_core_bd)
    add_test(NAME omdc_card_core_bd_rxsync_lint COMMAND ${VERILATOR_BIN} --lint-only -Wall -Wno-UNUSEDPARAM
             -I${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl ${OBL_CARD_RTL} -GRX_SYNC=1
             ${CMAKE_CURRENT_SOURCE_DIR}/hw/shell/omdc_card_core_bd.v --top-module omdc_card_core_bd)
    add_test(NAME xgmii64_rx_bd_lint COMMAND ${VERILATOR_BIN} --lint-only -Wall
             ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/xgmii_rx.sv ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/xgmii_gear.sv
             ${CMAKE_CURRENT_SOURCE_DIR}/hw/shell/xgmii64_rx_bd.v --top-module xgmii64_rx_bd)
    add_test(NAME xgmii_rx_bd_lint COMMAND ${VERILATOR_BIN} --lint-only -Wall
             ${CMAKE_CURRENT_SOURCE_DIR}/hw/rtl/xgmii_rx.sv
             ${CMAKE_CURRENT_SOURCE_DIR}/hw/shell/xgmii_rx_bd.v --top-module xgmii_rx_bd)
  else()
    message(STATUS "verilator not found: RTL testbenches skipped")
  endif()
  # Bounded formal check of rx_cdc's pointers (Yosys' built-in SAT solver).
  find_program(YOSYS_BIN yosys)
  if(YOSYS_BIN)
    add_test(NAME rx_cdc_formal COMMAND ${YOSYS_BIN} -q hw/formal/rx_cdc.ys
             WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
    add_test(NAME xgmii_gear_formal COMMAND ${YOSYS_BIN} -q hw/formal/xgmii_gear.ys
             WORKING_DIRECTORY ${CMAKE_CURRENT_SOURCE_DIR})
    find_program(YOWASP_YOSYS_BIN yowasp-yosys)
    if(YOWASP_YOSYS_BIN)
      add_test(NAME pkt_fifo_formal COMMAND ${CMAKE_CURRENT_SOURCE_DIR}/hw/formal/pkt_fifo.sh)
    endif()
  else()
    message(STATUS "yosys not found: formal check skipped")
  endif()
endif()
