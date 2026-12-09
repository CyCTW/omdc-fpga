#pragma once
// Register map of the OMD-C core (hw/rtl/omdc_regs.sv, AXI4-Lite, 4 KiB,
// 32-bit registers). The RTL file's header has the same table; the
// end-to-end testbench (hw/tb/tb_omdc_system.cpp) uses only this map and
// omdc_driver.hpp to drive the core.

#include <array>
#include <cstdint>
#include <string_view>

namespace obl::hwmodel::regs {

inline constexpr std::uint32_t kId = 0x4F4D4443;  // "OMDC"
inline constexpr std::uint32_t kVersion = 0x00010001;  // minor 1: frame injector

enum : std::uint32_t {
  ID = 0x000,
  VERSION = 0x004,
  PARAMS0 = 0x008,  // [7:0] CH_W  [15:8] SLOT_W  [23:16] DMAX  [31:24] NREC
  PARAMS1 = 0x00C,  // [7:0] NTAB  [15:8] EVQ_AW  [23:16] TB  [31:24] counters
  SCRATCH = 0x010,
  CTRL = 0x014,
  STATUS = 0x018,
  BOOK_CFG = 0x01C,  // [3:0] depth  [12:8] order table bucket bits
  HOLD_NS_LO = 0x020,
  HOLD_NS_HI = 0x024,
  DEDUP_NS_LO = 0x028,
  DEDUP_NS_HI = 0x02C,
  TIME_LO = 0x030,  // reading it latches the upper half into TIME_HI
  TIME_HI = 0x034,
  TIME_INC = 0x038,  // ns per cycle, 8.24 fixed point
  TIME_LOAD_LO = 0x03C,
  TIME_LOAD_HI = 0x040,
  TIME_CMD = 0x044,     // write: load TIME_LOAD
  TAB_IP = 0x100,
  TAB_PORT = 0x104,
  TAB_COMMIT = 0x108,   // [7:0] entry  [15:8] channel  [16] line B  [31] valid
  SEC_COMMIT = 0x110,   // [16:0] SecurityCode  [28:17] slot  [31] valid
  SLOT_CFG = 0x120,     // [16:0] SecurityCode  [22:20] spread table  [31:24] channel
  SLOT_COMMIT = 0x124,  // [11:0] slot  [31] valid
  BAND_LO = 0x130,
  BAND_UPPER = 0x134,
  BAND_STEP = 0x138,
  BAND_BASE = 0x13C,
  BAND_RECIP_LO = 0x140,
  BAND_RECIP_HI = 0x144,
  BAND_COMMIT = 0x148,  // [3:0] band  [10:8] spread table  [31] valid
  REC_COMMIT = 0x150,   // [7:0] pair  [15:8] refresh channel  [23:16] real-time channel  [31] valid
  RING_BASE_LO = 0x200,
  RING_BASE_HI = 0x204,
  RING_LOG2 = 0x208,
  RING_CONSUMED = 0x20C,
  REC_STARTED = 0x210,
  REC_WRITTEN = 0x214,
  SNAP_DROPPED = 0x218,
  SNAP_FIFO_HIGH = 0x21C,
  AXI_LINES = 0x220,
  AXI_ERRORS = 0x224,
  LAD_BASE_LO = 0x228,  // price ladder memory (byte address)
  LAD_BASE_HI = 0x22C,
  INJ_MODE = 0x300,    // [0] port A, [1] port B from the frame injector instead of the MAC
  INJ_LEN = 0x304,     // [11:0] frame length in bytes (1..2048)
  INJ_GO = 0x308,      // write: play the buffer; [0] port B  [1] MAC error flag on the last beat
  INJ_STATUS = 0x30C,  // [0] busy  [5:4] selection in effect
  INJ_COUNT = 0x310,   // frames injected
  COUNTERS = 0x400,  // + 4 * index
  INJ_BUF = 0x800,   // + 4 * word, write only: frame bytes 4i..4i+3, byte 4i in [7:0]
};

// CTRL bits
inline constexpr std::uint32_t kCtrlFlush = 1u << 0;
inline constexpr std::uint32_t kCtrlPause = 1u << 1;      // hold the book engine
inline constexpr std::uint32_t kCtrlLateJoin = 1u << 2;
inline constexpr std::uint32_t kCtrlSnapEnable = 1u << 3;
// STATUS bits
inline constexpr std::uint32_t kStIdle = 1u << 0;
inline constexpr std::uint32_t kStEngineIdle = 1u << 1;
inline constexpr std::uint32_t kStSnapIdle = 1u << 2;
inline constexpr std::uint32_t kStAxiIdle = 1u << 3;
inline constexpr int kStRecLiveShift = 8;
// Frame injector
inline constexpr std::uint32_t kInjBufBytes = 2048;
inline constexpr std::uint32_t kInjBusy = 1u << 0;
inline constexpr int kInjSelShift = 4;

// Counters at COUNTERS + 4 * i (omdc_system.sv connects them in this order).
inline constexpr std::array<std::string_view, 65> kCounterNames = {
    "frames_a", "frames_b", "fifo_overflows", "gaps", "messages",
    "accepted_a", "accepted_b", "frame_errors", "packets", "heartbeats",
    "malformed", "duplicate", "partial", "held", "filled",
    "missing", "hb_gaps", "resets", "dup_resets", "reset_plus_one",
    "late_joins", "dropped_held", "pool_exhausted", "store_errors", "short",
    "bad_side", "malformed_stream", "ev_queued", "ev_dropped", "ev_markers",
    "ev_fifo_high", "unsubscribed", "adds", "modifies", "deletes",
    "unknown_order", "duplicate_add", "side_mismatch", "bad_price", "market_orders",
    "table_full", "book_clears", "snapshots", "stash_used", "stash_high",
    "kicks", "busy_cycles", "rec_late_joins", "rec_gaps", "rec_drs",
    "rec_recovered", "rec_snapshots_complete", "rec_snapshots_too_old", "rec_snapshots_broken",
    "rec_refresh_applied", "rec_refresh_ignored", "rec_buffered", "rec_buffered_applied",
    "rec_buffered_discarded", "rec_buffer_restarts", "line_b_events",
    "lad_reads", "lad_writes", "lad_errors", "lad_stalls",
};

constexpr int counter_index(std::string_view name) {
  for (std::size_t i = 0; i < kCounterNames.size(); ++i)
    if (kCounterNames[i] == name) return static_cast<int>(i);
  return -1;
}

}  // namespace obl::hwmodel::regs
