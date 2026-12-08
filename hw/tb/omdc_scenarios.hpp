// Shared by tb_omdc_top and tb_omdc_system: synthetic OMD-C sessions as
// MAC frames, the book configuration, the C++ reference chain and the
// line-rate schedule. Included by one translation unit each.
#pragma once

#include <algorithm>
#include <cstdio>
#include <set>
#include <string>
#include <utility>
#include <vector>

#include "../../tools/omdc_synth.hpp"
#include "obl/hwmodel/book_engine.hpp"
#include "obl/hwmodel/omdc_events.hpp"
#include "obl/hwmodel/recovery.hpp"
#include "obl/omdc/decoder.hpp"
#include "obl/sim/generator.hpp"

namespace {

using namespace obl;
using hwmodel::BookEngine;
using hwmodel::Event;
using hwmodel::Op;
using hwmodel::Snapshot;

constexpr std::size_t kMaxHeld = 7;      // MAXH
#ifndef OMDC_SLOT_W
#define OMDC_SLOT_W 5                    // SLOT_W of the Verilated model
#endif
constexpr int kSlotW = OMDC_SLOT_W;
constexpr std::uint32_t kSlots = 1u << kSlotW;
constexpr int kTickBits = 15;            // TB
constexpr int kDmax = 10;                // DMAX
constexpr std::uint64_t kHoldNs = 50'000;
constexpr std::uint64_t kDedupNs = 1'000'000'000;
constexpr std::size_t kRecBuffer = 4096;  // 2^REC_AW

// ---------------------------------------------------------------- datagrams and frames (as tb_omdc_frontend)

struct Dg {
  std::uint64_t ts = 0;
  std::uint32_t ch = 0;
  std::uint8_t line = 0;
  std::vector<std::uint8_t> payload;
  bool vlan = false;
  std::uint32_t ip = 0;    // destination group and port; 0: group_of / port_of
  std::uint16_t port = 0;
};

std::uint32_t group_of(std::uint32_t ch, std::uint8_t line) { return 0xE9EE0101u + ((ch * 2 + line) << 8); }
std::uint16_t port_of(std::uint32_t ch) { return static_cast<std::uint16_t>(51000 + 100 * ch); }

std::vector<std::uint8_t> make_frame(const Dg& d) {
  std::vector<std::uint8_t> f;
  const std::uint32_t dst = d.ip ? d.ip : group_of(d.ch, d.line);
  const std::uint16_t dport = d.port ? d.port : port_of(d.ch);
  const auto put8 = [&](unsigned v) { f.push_back(static_cast<std::uint8_t>(v)); };
  const auto put16 = [&](unsigned v) { put8(v >> 8); put8(v); };
  const auto put32 = [&](std::uint32_t v) { put16(v >> 16); put16(v & 0xFFFF); };
  put8(0x01); put8(0x00); put8(0x5e); put8((dst >> 16) & 0x7F); put8((dst >> 8) & 0xFF); put8(dst & 0xFF);
  put8(0x02); put8(0); put8(0); put8(0); put8(0); put8(1);
  if (d.vlan) { put16(0x8100); put16(0x0064); }
  put16(0x0800);
  put8(0x45); put8(0);
  put16(static_cast<unsigned>(28 + d.payload.size()));
  put16(0x1234);
  put16(0x4000);
  put8(32);
  put8(17);
  put16(0);
  put32(0x0A000001);
  put32(dst);
  put16(dport); put16(dport);
  put16(static_cast<unsigned>(8 + d.payload.size()));
  put16(0);
  f.insert(f.end(), d.payload.begin(), d.payload.end());
  while (f.size() < 60) f.push_back(0);
  return f;
}

struct CaptureOut {
  std::vector<Dg>* out;
  void packet(int line, std::uint64_t ts, const std::uint8_t* p, std::size_t n) {
    Dg d;
    d.ts = ts;
    d.ch = static_cast<std::uint32_t>(line / 2);
    d.line = static_cast<std::uint8_t>(line % 2);
    d.payload.assign(p, p + n);
    out->push_back(std::move(d));
  }
};

struct XdpCapture {
  std::vector<std::pair<std::uint64_t, std::vector<std::uint8_t>>> packets;
  void packet(std::uint64_t ts, const std::uint8_t* p, std::size_t n) { packets.push_back({ts, {p, p + n}}); }
};

struct RefreshCfg {
  bool on = false;          // refresh channel 1 (line A only)
  double drop = 0;          // per refresh packet: lost
  double late = 0;          // fraction of the real-time datagrams missed at the start
};

std::vector<Dg> synth(std::uint64_t messages, std::uint64_t seed, const tools::OmdcLineConfig& lc,
                      const RefreshCfg& rf = {}) {
  sim::GenConfig cfg;
  cfg.symbols = 40;
  cfg.messages = messages;
  cfg.target_orders = 400;
  cfg.symbol_clear_prob = 0.0005;
  cfg.seed = seed;
  XdpCapture xdp;
  {
    sim::PacketBuilder<XdpCapture> pb(xdp, cfg.max_msgs_per_packet, cfg.seed);
    sim::FlowGenerator<sim::PacketBuilder<XdpCapture>> gen(cfg, pb);
    gen.run();
  }
  std::vector<Dg> dgs;
  CaptureOut out{&dgs};
  tools::OmdcLines<CaptureOut> lines(out, lc);
  tools::OmdcLineConfig rcfg;
  rcfg.first_line = 2;
  rcfg.drop_both = rf.drop;
  rcfg.seed = seed * 13 + 5;
  tools::OmdcLines<CaptureOut> refresh(out, rcfg);
  tools::XdpToOmdc<tools::OmdcLines<CaptureOut>> tr(lines);
  if (rf.on) {
    tools::OmdcRefreshConfig rc;
    rc.every = 3'000;
    rc.msgs_per_batch = 40;
    tr.enable_refresh(refresh, rc);
  }
  for (const auto& [ts, b] : xdp.packets) tr.packet(ts, b.data(), b.size());
  tr.finish();
  std::stable_sort(dgs.begin(), dgs.end(), [](const Dg& a, const Dg& b) { return a.ts < b.ts; });
  if (rf.late > 0) {  // the receiver starts late: real-time datagrams before the cut are never seen
    std::size_t rt = 0;
    for (const Dg& d : dgs) rt += d.ch == 0;
    const auto cut = static_cast<std::size_t>(rf.late * static_cast<double>(rt));
    std::size_t k = 0;
    std::erase_if(dgs, [&](const Dg& d) { return d.ch == 0 && k++ < cut; });
  }
  sim::Rng rng(seed * 31 + 1);
  for (auto& d : dgs) d.vlan = rng.chance(0.3);
  return dgs;
}

// ---------------------------------------------------------------- book configuration

const omdc::SpreadTable kUniformCent(10, {{10 + 10 * 32'767, 10}});  // synthetic prices: HK$0.01 grid
// Spread table 1 (BookCfg::mixed): HK$0.001 steps up to HK$20 (step 1: the
// reciprocal needs its bit 32), HK$0.01 above; prices past the last band are
// bad prices.
const omdc::SpreadTable kFineLow(10, {{20'000, 1}, {20'000 + 10 * 12'700, 10}});

struct SecDefs : omdc::NullVisitor {
  std::vector<std::uint32_t> secs;
  void on_security_definition(const omdc::MsgContext&, const omdc::SecurityDefinition& m) {
    secs.push_back(m.security_code);
  }
};

struct BookCfg {
  int depth = 5;
  int bucket_bits = 12;
  bool refresh = false;     // recovery pair 0: refresh channel 1 -> channel 0
  bool late_join = true;
  std::vector<std::pair<std::uint32_t, std::uint32_t>> secs;  // (slot, SecurityCode)
  // Per security (empty: all table 0, channel 0): spread table and channel.
  std::vector<int> tab;
  std::vector<std::uint32_t> ch;
  int tab_of(std::size_t i) const { return i < tab.size() ? tab[i] : 0; }
  std::uint32_t ch_of(std::size_t i) const { return i < ch.size() ? ch[i] : 0; }
  std::vector<omdc::SpreadTable> spreads;                      // empty: {kUniformCent, kFineLow}
  std::vector<std::pair<std::uint32_t, std::uint32_t>> pairs;  // more recovery pairs (refresh, real-time channel)
  std::uint32_t channels = 2;  // channels 0 .. channels - 1 in the channel table (lines A and B each)
  std::vector<omdc::SpreadTable> spread_list() const {
    return spreads.empty() ? std::vector<omdc::SpreadTable>{kUniformCent, kFineLow} : spreads;
  }
  std::vector<std::pair<std::uint32_t, std::uint32_t>> pair_list() const {
    auto v = pairs;
    if (refresh) v.insert(v.begin(), {1u, 0u});
    return v;
  }
};

// Every other security of the session subscribed. `mixed`: every other one on
// spread table 1 (kFineLow), every fourth on channel 2 (no feed channel: its
// books ignore the resets, gaps and recovery of channel 0).
BookCfg book_cfg(const std::vector<Dg>& dgs, int depth, bool refresh = false, bool mixed = false) {
  SecDefs defs;
  omdc::ArbiterConfig ac;
  ac.hold_ns = kHoldNs;
  omdc::Arbiter arb(ac);
  for (const Dg& d : dgs) arb.on_datagram(d.ch, d.line, d.ts, d.payload.data(), d.payload.size(), defs);
  arb.finish(defs);
  BookCfg c;
  c.depth = depth;
  c.refresh = refresh;
  std::uint32_t slot = 0, k = 0;
  for (const auto sec : defs.secs)
    if (k++ % 2 == 0 && slot < kSlots) {
      if (mixed) {
        c.tab.push_back(static_cast<int>(slot % 2));
        c.ch.push_back(slot % 4 == 3 ? 2 : 0);
      }
      c.secs.push_back({slot++, sec});
    }
  return c;
}

// The C++ chain. Datagrams in the given order with their timestamps.
std::vector<Snapshot> model_run(const std::vector<Dg>& dgs, const std::vector<std::size_t>& order, const BookCfg& bc,
                                hwmodel::Counters* counters, hwmodel::RecoveryCounters* rcounters = nullptr) {
  hwmodel::Config cfg;
  cfg.depth = bc.depth;
  cfg.slots = kSlots;
  cfg.tick_bits = kTickBits;
  cfg.bucket_bits = bc.bucket_bits;
  BookEngine eng(cfg);
  const auto spreads = bc.spread_list();
  for (std::size_t t = 0; t < spreads.size(); ++t) eng.set_spread_table(static_cast<int>(t), hwmodel::HwSpread::from(spreads[t]));
  for (std::size_t i = 0; i < bc.secs.size(); ++i)
    eng.set_security(bc.secs[i].first, bc.secs[i].second, bc.tab_of(i), bc.ch_of(i));
  std::vector<Snapshot> out;
  hwmodel::Recovery rec(kRecBuffer, bc.late_join);
  const auto pairs = bc.pair_list();
  for (std::size_t i = 0; i < pairs.size(); ++i) rec.set_refresh(static_cast<int>(i), pairs[i].first, pairs[i].second);
  auto sink = [&](const Event& e) {
    rec.on_event(e, [&](const Event& x) { eng.on_event(x, [&](const Snapshot& s) { out.push_back(s); }); });
  };
  hwmodel::OmdcEventSink<decltype(sink)> es(sink);
  omdc::ArbiterConfig ac;
  ac.hold_ns = kHoldNs;
  ac.max_held_packets = kMaxHeld;
  ac.reset_dedup_ns = kDedupNs;
  omdc::Arbiter arb(ac);
  for (const std::size_t i : order) {
    const Dg& d = dgs[i];
    arb.on_datagram(d.ch, d.line, d.ts, d.payload.data(), d.payload.size(), es);
  }
  arb.finish(es);
  if (counters) *counters = eng.counters();
  if (rcounters) *rcounters = rec.counters();
  return out;
}

// ---------------------------------------------------------------- line-rate schedule

// Both ports at 10GbE line rate with the capture's time offsets divided by
// `compress`: start cycle of each datagram, its rx time (when the payload
// reaches the FIFO), and the datagrams in rx-time and in start order.
struct Schedule {
  std::vector<Dg> w;                    // the datagrams with their rx time
  std::vector<std::uint64_t> start;     // cycle the frame's first beat goes in
  std::vector<std::size_t> by_ts, by_start;
};

Schedule line_rate_schedule(const std::vector<Dg>& dgs, std::uint64_t compress) {
  Schedule sc;
  const std::size_t n = dgs.size();
  const std::uint64_t t0 = dgs.empty() ? 0 : dgs.front().ts;
  std::vector<Dg>& w = sc.w;
  w = dgs;
  std::vector<std::uint64_t>& start = sc.start;
  start.assign(n, 0);
  std::uint64_t port_free[2] = {0, 0};
  std::set<std::uint64_t> vis_used;
  for (std::size_t i = 0; i < n; ++i) {
    const std::uint64_t target = (dgs[i].ts - t0) / compress * 322 / 1000;
    std::uint64_t st = std::max(target, port_free[dgs[i].line]);
    std::uint64_t vis = st + (dgs[i].vlan ? 1 : 0);
    while (vis_used.count(vis)) ++st, ++vis;
    vis_used.insert(vis);
    start[i] = st;
    port_free[dgs[i].line] = st + (make_frame(dgs[i]).size() + 3) / 4 + 5;
    w[i].ts = t0 + vis * 1000 / 322;  // rx time = when the payload reaches the FIFO
  }
  std::vector<std::size_t>& by_ts = sc.by_ts;
  std::vector<std::size_t>& by_start = sc.by_start;
  by_ts.resize(n);
  by_start.resize(n);
  for (std::size_t i = 0; i < n; ++i) by_ts[i] = by_start[i] = i;
  std::stable_sort(by_ts.begin(), by_ts.end(), [&](std::size_t a, std::size_t b) { return w[a].ts < w[b].ts; });
  std::stable_sort(by_start.begin(), by_start.end(), [&](std::size_t a, std::size_t b) { return start[a] < start[b]; });
  return sc;
}

std::string str(const Snapshot& s) {
  char b[200];
  std::snprintf(b, sizeof(b), "slot=%u odd=%d sec=%u seq=%u op=%u stale=%d ts=%llu nb=%u na=%u bid0=%d/%llu ask0=%d/%llu",
                s.slot, s.odd, s.sec, s.seq, static_cast<unsigned>(s.op), s.stale,
                static_cast<unsigned long long>(s.ts), s.nb, s.na, s.bid[0].price,
                static_cast<unsigned long long>(s.bid[0].qty), s.ask[0].price,
                static_cast<unsigned long long>(s.ask[0].qty));
  return b;
}

}  // namespace
