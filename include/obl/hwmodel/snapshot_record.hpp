#pragma once
// Snapshot records as the FPGA writes them to the host ring (plan section 4.9),
// the reference for hw/rtl/snap_dma.sv.
//
// A record is L = 1 + ceil(2 * depth / 5) cache lines of 64 bytes, little
// endian. Bytes 60..63 of every line hold the record index (the ring's write
// count when the record was written); the host polls the record's last line
// and takes the record once that index is the one it expects, so a record is
// never read half written (the lines go out in order).
//
// Line 0, the header:
//    0  u16  slot
//    2  u8   flags: bit 0 stale, bit 1 odd-lot book, bit 2 records were
//            dropped before this one (the ring or the record FIFO was full)
//    3  u8   op of the event that caused it (hwmodel::Op)
//    4  u32  SecurityCode
//    8  u32  sequence number of that event
//   12  u8   channel
//   13  u8   bid levels, 14 u8 ask levels, 15 u8 depth (levels per side in the record)
//   16  u64  rx timestamp of the packet (ns)
//   24  u64  tx timestamp: the FPGA clock (ns) when the writer took the record
//            (the cycle before its first line goes out)
//   32  u32  records dropped so far (cumulative)
//   36..59   zero
// Lines 1..L-1: 2 * depth level entries of 12 bytes, five per line (bids 0..
// depth-1, then asks 0..depth-1): i32 price, u64 quantity (bits 0..43) |
// order count (bits 44..63). Entries past the side's level count are zero,
// and so are the bytes after the last entry.
//
// Ring: 2^ring_log2 records of L lines from `base`; record i goes to
// base + (i mod 2^ring_log2) * L * 64. The FPGA writes record i only when
// i - consumer < 2^ring_log2, where `consumer` is the count of records the
// host has taken (it writes it to a register).

#include <array>
#include <cstdint>
#include <cstring>
#include <vector>

#include "obl/hwmodel/book_engine.hpp"

namespace obl::hwmodel {

using Line = std::array<std::uint8_t, 64>;

inline constexpr int record_lines(int depth) { return 1 + (2 * depth + 4) / 5; }

struct RecordMeta {
  std::uint32_t index = 0;    // record index (ring write count)
  std::uint64_t tx_ts = 0;
  bool lost_before = false;
  std::uint32_t dropped = 0;  // cumulative
};

namespace detail {
inline void put(Line& l, int off, std::uint64_t v, int bytes) {
  for (int i = 0; i < bytes; ++i) l[static_cast<std::size_t>(off + i)] = static_cast<std::uint8_t>(v >> (8 * i));
}
inline std::uint64_t get(const Line& l, int off, int bytes) {
  std::uint64_t v = 0;
  for (int i = 0; i < bytes; ++i) v |= static_cast<std::uint64_t>(l[static_cast<std::size_t>(off + i)]) << (8 * i);
  return v;
}
}  // namespace detail

inline std::vector<Line> pack_record(const Snapshot& s, const RecordMeta& m, int depth) {
  std::vector<Line> v(static_cast<std::size_t>(record_lines(depth)), Line{});
  Line& h = v[0];
  detail::put(h, 0, s.slot, 2);
  detail::put(h, 2, (s.stale ? 1u : 0u) | (s.odd ? 2u : 0u) | (m.lost_before ? 4u : 0u), 1);
  detail::put(h, 3, static_cast<std::uint8_t>(s.op), 1);
  detail::put(h, 4, s.sec, 4);
  detail::put(h, 8, s.seq, 4);
  detail::put(h, 12, s.ch, 1);
  detail::put(h, 13, s.nb, 1);
  detail::put(h, 14, s.na, 1);
  detail::put(h, 15, static_cast<std::uint64_t>(depth), 1);
  detail::put(h, 16, s.ts, 8);
  detail::put(h, 24, m.tx_ts, 8);
  detail::put(h, 32, m.dropped, 4);
  for (int k = 0; k < 2 * depth; ++k) {
    const bool bid = k < depth;
    const int i = bid ? k : k - depth;
    if (i >= (bid ? s.nb : s.na)) continue;
    const SnapLevel& lv = bid ? s.bid[static_cast<std::size_t>(i)] : s.ask[static_cast<std::size_t>(i)];
    Line& l = v[static_cast<std::size_t>(1 + k / 5)];
    const int off = 12 * (k % 5);
    detail::put(l, off, static_cast<std::uint32_t>(lv.price), 4);
    detail::put(l, off + 4, (lv.qty & ((1ull << 44) - 1)) | (static_cast<std::uint64_t>(lv.count & 0xFFFFF) << 44), 8);
  }
  for (Line& l : v) detail::put(l, 60, m.index, 4);
  return v;
}

struct Record {
  Snapshot snap;
  RecordMeta meta;
  int depth = 0;
};

// Decodes a record's lines (false if the lines do not carry one index or the
// header is malformed).
inline bool unpack_record(const std::vector<Line>& v, Record& r) {
  if (v.empty()) return false;
  const Line& h = v[0];
  r = Record{};
  r.depth = static_cast<int>(detail::get(h, 15, 1));
  if (r.depth < 1 || r.depth > kMaxDepth || v.size() != static_cast<std::size_t>(record_lines(r.depth))) return false;
  r.meta.index = static_cast<std::uint32_t>(detail::get(h, 60, 4));
  for (const Line& l : v)
    if (detail::get(l, 60, 4) != r.meta.index) return false;
  Snapshot& s = r.snap;
  s.slot = static_cast<std::uint32_t>(detail::get(h, 0, 2));
  const auto fl = detail::get(h, 2, 1);
  s.stale = fl & 1;
  s.odd = fl & 2;
  r.meta.lost_before = fl & 4;
  s.op = static_cast<Op>(detail::get(h, 3, 1));
  s.sec = static_cast<std::uint32_t>(detail::get(h, 4, 4));
  s.seq = static_cast<std::uint32_t>(detail::get(h, 8, 4));
  s.ch = static_cast<std::uint32_t>(detail::get(h, 12, 1));
  s.nb = static_cast<std::uint8_t>(detail::get(h, 13, 1));
  s.na = static_cast<std::uint8_t>(detail::get(h, 14, 1));
  s.ts = detail::get(h, 16, 8);
  r.meta.tx_ts = detail::get(h, 24, 8);
  r.meta.dropped = static_cast<std::uint32_t>(detail::get(h, 32, 4));
  if (s.nb > r.depth || s.na > r.depth) return false;
  for (int k = 0; k < 2 * r.depth; ++k) {
    const bool bid = k < r.depth;
    const int i = bid ? k : k - r.depth;
    const Line& l = v[static_cast<std::size_t>(1 + k / 5)];
    const int off = 12 * (k % 5);
    SnapLevel lv;
    lv.price = static_cast<std::int32_t>(detail::get(l, off, 4));
    const std::uint64_t qc = detail::get(l, off + 4, 8);
    lv.qty = qc & ((1ull << 44) - 1);
    lv.count = static_cast<std::uint32_t>(qc >> 44);
    (bid ? s.bid : s.ask)[static_cast<std::size_t>(i)] = lv;
  }
  return true;
}

}  // namespace obl::hwmodel
