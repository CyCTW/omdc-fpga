// tb_snap_dma: hw/rtl/snap_dma.sv against the record format in
// include/obl/hwmodel/snapshot_record.hpp.
//
// Random snapshots (levels past nb / na filled with garbage, which the record
// must not show) go in; a host model takes the line writes into a ring in
// memory and reads records the way the driver would: it polls the next
// record's last line for the expected index, then reads and decodes the
// record and advances its consumer count. Every record is checked bit for
// bit against pack_record() of the snapshot it should hold:
//   - the records are the input snapshots in order, with gaps only where the
//     record FIFO was full; the "dropped before" flag is set exactly after a
//     gap and the cumulative count grows by the gap's length;
//   - each line goes to base + (index mod 2^ring_log2) * L * 64 + line * 64,
//     a record's lines in order, and never into a record the host has not
//     consumed yet;
//   - tx_ts is not before the snapshot arrived, never decreases, and is not
//     after the record's last line was accepted;
//   - at the end, records + dropped = snapshots taken while enabled, and the
//     status counters agree with the host.
// Phases: snapshots before cfg_enable (ignored), a fast host with the write
// channel always ready (no drops), a slow host with the producer following
// almost_full as the book engine does (no drops), a slow host and random
// write stalls with bursts of snapshots (drops), a drain, then a disable in
// the middle of traffic and a second run with another ring.
//
//   tb_snap_dma [--quick]

#include <verilated.h>

#include <cstdio>
#include <cstring>
#include <deque>
#include <memory>
#include <random>
#include <type_traits>
#include <vector>

#include "Vsnap_dma.h"
#include "obl/hwmodel/snapshot_record.hpp"

#ifndef TB_DMAX
#define TB_DMAX 10
#endif
#ifndef TB_SQ_AW
#define TB_SQ_AW 4
#endif

namespace {

using namespace obl::hwmodel;

constexpr int kDmax = TB_DMAX;
constexpr int kL = record_lines(kDmax);
constexpr int kSq = 1 << TB_SQ_AW;  // record FIFO entries
constexpr std::uint64_t kNs = 3;  // now_ns step per cycle

// Bit access to a Verilator port: a wide one (VlWide, 32-bit words) or one
// of up to 64 bits (an integer).
template <typename W>
void set_bits(W& w, int off, int width, std::uint64_t v) {
  for (int i = 0; i < width; ++i) {
    const int b = off + i;
    if constexpr (std::is_integral_v<W>) {
      const W m = W{1} << b;
      w = ((v >> i) & 1) ? (w | m) : (w & ~m);
    } else {
      auto& word = w[static_cast<std::size_t>(b / 32)];
      const std::uint32_t m = 1u << (b % 32);
      word = ((v >> i) & 1) ? (word | m) : (word & ~m);
    }
  }
}
template <typename W>
std::uint64_t get_bits(const W& w, int off, int width) {
  std::uint64_t v = 0;
  for (int k = 0; k < width; ++k) {
    const int b = off + k;
    std::uint64_t bit;
    if constexpr (std::is_integral_v<W>)
      bit = (static_cast<std::uint64_t>(w) >> b) & 1;
    else
      bit = (w[static_cast<std::size_t>(b / 32)] >> (b % 32)) & 1;
    v |= bit << k;
  }
  return v;
}

struct In {
  Snapshot s;          // as driven (garbage past nb / na)
  std::uint64_t now;   // now_ns in the cycle it was presented
};

}  // namespace

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);
  bool quick = false;
  for (int i = 1; i < argc; ++i)
    if (std::strcmp(argv[i], "--quick") == 0) quick = true;
  const std::size_t phase_cycles = quick ? 60'000 : 600'000;

  auto ctx = std::make_unique<VerilatedContext>();
  auto t = std::make_unique<Vsnap_dma>(ctx.get());
  std::mt19937_64 rng(7);
  std::uint64_t cycle = 0;
  std::size_t bad = 0;
  const auto fail = [&](const char* what, std::uint64_t a = 0, std::uint64_t b = 0) {
    if (bad++ < 20) std::printf("FAIL @%llu: %s (%llu, %llu)\n", static_cast<unsigned long long>(cycle), what,
                                static_cast<unsigned long long>(a), static_cast<unsigned long long>(b));
  };

  // Host side.
  std::uint64_t base = 0x12340000ull;
  int ring_log2 = 6;
  std::vector<Line> mem;
  std::uint32_t consumed = 0;       // records the host has taken (driven to host_consumed)
  std::uint64_t accepted_lines = 0;
  std::uint32_t exp_line = 0;       // next line expected on the channel (record index * L + line)
  std::deque<In> pending;           // snapshots presented while enabled, not yet seen in a record
  std::uint64_t taken = 0, records = 0, dropped_seen = 0, lost_flags = 0;
  std::uint64_t last_tx = 0;
  std::vector<std::uint64_t> last_line_cycle;  // per ring slot: cycle the record's last line was accepted
  const auto reset_ring = [&](int lg) {
    ring_log2 = lg;
    mem.assign(static_cast<std::size_t>(kL) << lg, Line{});
    for (Line& l : mem) l.fill(0xFF);
    last_line_cycle.assign(std::size_t{1} << lg, 0);
  };

  const auto random_snap = [&]() {
    Snapshot s;
    s.slot = static_cast<std::uint32_t>(rng() & 31);
    s.odd = rng() & 1;
    s.sec = static_cast<std::uint32_t>(rng() % kSecLimit);
    s.ch = static_cast<std::uint32_t>(rng() & 15);
    s.seq = static_cast<std::uint32_t>(rng());
    s.op = static_cast<Op>(rng() % 16);
    s.stale = (rng() % 8) == 0;
    s.ts = rng();
    s.nb = static_cast<std::uint8_t>(rng() % (kDmax + 1));
    s.na = static_cast<std::uint8_t>(rng() % (kDmax + 1));
    if (rng() % 8 == 0) s.nb = static_cast<std::uint8_t>(kDmax);
    for (int i = 0; i < kDmax; ++i) {
      s.bid[static_cast<std::size_t>(i)] = {static_cast<std::int32_t>(rng()), rng() & kQtyMask,
                                            static_cast<std::uint32_t>(rng()) & kCountMask};
      s.ask[static_cast<std::size_t>(i)] = {static_cast<std::int32_t>(rng()), rng() & kQtyMask,
                                            static_cast<std::uint32_t>(rng()) & kCountMask};
    }
    return s;
  };
  const auto drive = [&](const Snapshot& s) {
    t->snap_slot = s.slot;
    t->snap_odd = s.odd;
    t->snap_sec = s.sec;
    t->snap_ch = s.ch;
    t->snap_seq = s.seq;
    t->snap_op = static_cast<std::uint8_t>(s.op);
    t->snap_stale = s.stale;
    t->snap_ts = s.ts;
    t->snap_nb = s.nb;
    t->snap_na = s.na;
    for (int i = 0; i < kDmax; ++i) {
      const auto& b = s.bid[static_cast<std::size_t>(i)];
      const auto& a = s.ask[static_cast<std::size_t>(i)];
      set_bits(t->snap_bid_price, 32 * i, 32, static_cast<std::uint32_t>(b.price));
      set_bits(t->snap_bid_qty, 44 * i, 44, b.qty);
      set_bits(t->snap_bid_cnt, 20 * i, 20, b.count);
      set_bits(t->snap_ask_price, 32 * i, 32, static_cast<std::uint32_t>(a.price));
      set_bits(t->snap_ask_qty, 44 * i, 44, a.qty);
      set_bits(t->snap_ask_cnt, 20 * i, 20, a.count);
    }
  };

  // The host reads the next record if its last line carries the expected index.
  const auto host_poll = [&]() {
    const std::size_t n = std::size_t{1} << ring_log2;
    const std::size_t slot = consumed & (n - 1);
    const Line& last = mem[slot * kL + kL - 1];
    if (detail::get(last, 60, 4) != consumed) return false;
    std::vector<Line> lines(mem.begin() + static_cast<std::ptrdiff_t>(slot * kL),
                            mem.begin() + static_cast<std::ptrdiff_t>(slot * kL + kL));
    Record r;
    if (!unpack_record(lines, r)) {
      fail("record does not decode", consumed);
    } else {
      // Which input is it? Skip the snapshots that were dropped before it.
      std::uint64_t skipped = 0;
      while (!pending.empty() && !(pending.front().s.seq == r.snap.seq && pending.front().s.ts == r.snap.ts &&
                                   pending.front().s.slot == r.snap.slot)) {
        pending.pop_front();
        ++skipped;
      }
      if (pending.empty()) {
        fail("record matches no input", consumed);
      } else {
        const In in = pending.front();
        pending.pop_front();
        RecordMeta m;
        m.index = consumed;
        m.tx_ts = r.meta.tx_ts;
        m.lost_before = skipped != 0;
        m.dropped = static_cast<std::uint32_t>(dropped_seen + skipped);
        if (pack_record(in.s, m, kDmax) != lines) fail("record differs from pack_record", consumed);
        if (r.meta.lost_before != (skipped != 0)) fail("lost flag", r.meta.lost_before, skipped);
        if (r.meta.dropped != dropped_seen + skipped) fail("dropped count", r.meta.dropped, dropped_seen + skipped);
        dropped_seen += skipped;
        lost_flags += r.meta.lost_before;
        if (r.meta.tx_ts < in.now) fail("tx_ts before the snapshot", r.meta.tx_ts, in.now);
        if (r.meta.tx_ts < last_tx) fail("tx_ts went back", r.meta.tx_ts, last_tx);
        if (r.meta.tx_ts > last_line_cycle[slot] * kNs) fail("tx_ts after the last line", r.meta.tx_ts);
        last_tx = r.meta.tx_ts;
        ++records;
      }
    }
    ++consumed;
    return true;
  };

  int ready_pct = 100, snap_pct = 0, poll_pct = 100;
  bool burst = false;
  bool honor = false;   // the producer follows almost_full like the book engine
  bool decided = false;
  const auto step = [&]() {
    // Inputs for this cycle.
    bool sv = burst ? (rng() % 100) < 90 : static_cast<int>(rng() % 100) < snap_pct;
    if (honor) {
      // Decided a cycle ahead while almost_full was low, at least two cycles apart.
      sv = decided;
      decided = !sv && !t->almost_full && static_cast<int>(rng() % 100) < 60;
    }
    t->snap_valid = sv;
    if (sv) drive(random_snap());
    t->wl_ready = static_cast<int>(rng() % 100) < ready_pct;
    t->now_ns = cycle * kNs;
    t->host_consumed = consumed;
    t->clk = 0;
    t->eval();
    // Sample the handshakes before the edge.
    if (sv && t->cfg_enable) {
      Snapshot s;
      s.slot = t->snap_slot;
      s.odd = t->snap_odd;
      s.sec = t->snap_sec;
      s.ch = t->snap_ch;
      s.seq = t->snap_seq;
      s.op = static_cast<Op>(t->snap_op);
      s.stale = t->snap_stale;
      s.ts = t->snap_ts;
      s.nb = t->snap_nb;
      s.na = t->snap_na;
      for (int i = 0; i < kDmax; ++i) {
        const auto get = [](const auto& w, int off, int width) { return get_bits(w, off, width); };
        s.bid[static_cast<std::size_t>(i)] = {static_cast<std::int32_t>(get(t->snap_bid_price, 32 * i, 32)),
                                              get(t->snap_bid_qty, 44 * i, 44),
                                              static_cast<std::uint32_t>(get(t->snap_bid_cnt, 20 * i, 20))};
        s.ask[static_cast<std::size_t>(i)] = {static_cast<std::int32_t>(get(t->snap_ask_price, 32 * i, 32)),
                                              get(t->snap_ask_qty, 44 * i, 44),
                                              static_cast<std::uint32_t>(get(t->snap_ask_cnt, 20 * i, 20))};
      }
      pending.push_back({s, cycle * kNs});
      ++taken;
    }
    if (t->wl_valid && t->wl_ready) {
      const std::uint64_t n = std::uint64_t{1} << ring_log2;
      const std::uint32_t idx = t->wl_data[15];
      const std::uint32_t rec = exp_line / kL;
      const std::uint32_t ln = exp_line % kL;
      const std::uint64_t want = base + (rec & (n - 1)) * kL * 64 + ln * 64ull;
      if (idx != rec) fail("line index", idx, rec);
      if (t->wl_addr != want) fail("line address", t->wl_addr, want);
      if (rec - consumed >= n) fail("wrote a record the host has not consumed", rec, consumed);
      const std::uint64_t off = t->wl_addr - base;
      if (t->wl_addr < base || off % 64 != 0 || off / 64 >= mem.size()) {
        fail("address outside the ring", t->wl_addr);
      } else {
        Line& l = mem[off / 64];
        for (int b = 0; b < 64; ++b)
          l[static_cast<std::size_t>(b)] = static_cast<std::uint8_t>(t->wl_data[static_cast<std::size_t>(b / 4)] >> (8 * (b % 4)));
        if (ln == kL - 1) last_line_cycle[rec & (n - 1)] = cycle;
      }
      ++exp_line;
      ++accepted_lines;
    }
    t->clk = 1;
    t->eval();
    ++cycle;
    if (static_cast<int>(rng() % 100) < poll_pct)
      while (host_poll()) {
      }
  };

  // Reset and configuration.
  reset_ring(4);
  t->rst = 1;
  t->cfg_enable = 0;
  t->cfg_base = base;
  t->cfg_ring_log2 = static_cast<std::uint8_t>(ring_log2);
  for (int i = 0; i < 4; ++i) step();
  t->rst = 0;

  // Snapshots while disabled: ignored, not counted as dropped.
  snap_pct = 50;
  for (int i = 0; i < 200; ++i) step();
  if (t->rec_started != 0 || t->cnt_dropped != 0 || accepted_lines != 0) fail("activity while disabled");

  // Fast host, channel always ready: every snapshot becomes a record.
  t->cfg_enable = 1;
  snap_pct = 100 / (4 * kL);  // a quarter of the writer's rate
  for (std::size_t i = 0; i < phase_cycles; ++i) step();
  const std::uint64_t fast_records = records;
  if (t->cnt_dropped != 0) fail("drops with a fast host", t->cnt_dropped);

  // Slow host and write stalls, the producer as fast as almost_full allows:
  // nothing may be dropped.
  ready_pct = 70;
  poll_pct = 2;
  honor = true;
  for (std::size_t i = 0; i < phase_cycles; ++i) step();
  honor = decided = false;
  if (t->cnt_dropped != 0) fail("drops although almost_full was honoured", t->cnt_dropped);
  const std::uint64_t held_records = records - fast_records;

  // Slow host, write stalls, bursts: the FIFO fills and drops records.
  ready_pct = 70;
  poll_pct = 2;
  snap_pct = 8;
  for (std::size_t i = 0; i < 2 * phase_cycles; ++i) {
    if (i % 5000 == 0) burst = (rng() % 4) == 0;
    if (burst && i % 5000 == 300) burst = false;
    step();
  }
  burst = false;
  const std::uint64_t high = t->fifo_high;

  const auto drain_and_check = [&](std::uint64_t high) {
    snap_pct = 0;
    ready_pct = 100;
    poll_pct = 100;
    for (int i = 0; i < 10'000 && !(t->idle && consumed == t->rec_started); ++i) step();
    for (int i = 0; i < 4; ++i) step();
    if (!t->idle) fail("not idle after the drain");
    if (records + t->cnt_dropped != taken) fail("records + dropped != snapshots", records + t->cnt_dropped, taken);
    if (t->rec_written != records || t->rec_started != records) fail("status counters", t->rec_written, records);
    if (accepted_lines != records * kL) fail("line count", accepted_lines, records * kL);
    if (dropped_seen + pending.size() != t->cnt_dropped)
      fail("dropped seen", dropped_seen + pending.size(), t->cnt_dropped);
    if (t->cnt_dropped == 0) fail("the slow phase dropped nothing");
    if (high != kSq) fail("FIFO high is not the FIFO size", high, kSq);
  };
  drain_and_check(high);
  std::printf("tb_snap_dma: depth %d (%d lines/record), %llu snapshots, %llu records (%llu with a fast host, "
              "%llu with almost_full honoured), %u dropped in %llu gaps, FIFO high %llu\n",
              kDmax, kL, static_cast<unsigned long long>(taken), static_cast<unsigned long long>(records),
              static_cast<unsigned long long>(fast_records), static_cast<unsigned long long>(held_records), t->cnt_dropped,
              static_cast<unsigned long long>(lost_flags), static_cast<unsigned long long>(high));

  // Disable in the middle of traffic: the writer finishes its record, then
  // the FIFO, the ring position and the counters reset. Then a second run
  // with a smaller ring at another base.
  snap_pct = 8;
  ready_pct = 70;
  poll_pct = 2;
  for (int i = 0; i < 3000; ++i) step();
  t->cfg_enable = 0;
  for (int i = 0; i < 200; ++i) step();
  if (t->rec_started != 0 || t->rec_written != 0 || t->cnt_dropped != 0 || t->fifo_high != 0 || !t->idle)
    fail("not reset while disabled", t->rec_started, t->cnt_dropped);
  if (accepted_lines % kL != 0) fail("disable cut a record short", accepted_lines % kL);
  base = 0x000000F0'00000040ull;
  reset_ring(2);
  consumed = 0;
  exp_line = 0;
  pending.clear();
  taken = records = dropped_seen = lost_flags = accepted_lines = 0;
  t->cfg_base = base;
  t->cfg_ring_log2 = static_cast<std::uint8_t>(ring_log2);
  step();
  t->cfg_enable = 1;
  for (std::size_t i = 0; i < phase_cycles; ++i) {
    if (i % 5000 == 0) burst = (rng() % 4) == 0;
    if (burst && i % 5000 == 300) burst = false;
    step();
  }
  burst = false;
  const std::uint64_t high2 = t->fifo_high;
  drain_and_check(high2);
  std::printf("tb_snap_dma: after re-enable, ring of 4: %llu snapshots, %llu records, %u dropped, %llu cycles: %s\n",
              static_cast<unsigned long long>(taken), static_cast<unsigned long long>(records), t->cnt_dropped,
              static_cast<unsigned long long>(cycle), bad ? "FAIL" : "ok");
  t->final();
  return bad ? 1 : 0;
}
