// tb_omdc_system: the core as the board shell sees it (hw/rtl/omdc_system.sv)
// driven the way the host will drive it: every setting goes through the
// AXI4-Lite registers with the host driver (include/obl/hwmodel/
// omdc_driver.hpp), and the snapshots are read back as records from a ring
// in "host memory" (an AXI4 slave model with random ready and response
// delays) with the driver's RingReader. The records are compared with the C++
// chain (omdc::Arbiter -> OmdcEventSink -> Recovery -> BookEngine) on the
// same sessions as tb_omdc_top.
//
//   serial      one frame at a time with the ns clock stopped and loaded with
//               the frame's capture time before it (so the receive stamps are
//               the capture times): every record equal to the model's
//               snapshot, every field and the rx timestamp included; the
//               counters read through the registers equal the model's
//   line rate   both ports at line rate, the ns clock running: records equal
//               to the model's snapshots except the timestamps, with a fast
//               host and with a slow one (small ring, host memory stalls):
//               the record FIFO then holds the book engine (snap_hold) and
//               nothing is lost
//
//   tb_omdc_system [--quick]

#include <verilated.h>

#include <cstdio>
#include <cmath>
#include <cstring>
#include <deque>
#include <map>
#include <memory>
#include <random>
#include <set>
#include <string>
#include <vector>

#include "Vomdc_system.h"
#include "axi_mem64.hpp"
#include "obl/hwmodel/omdc_driver.hpp"
#include "omdc_scenarios.hpp"

namespace {

using hwmodel::OmdcDriver;
using hwmodel::Record;
using hwmodel::RingReader;
namespace regs = hwmodel::regs;

int g_failures = 0;

#define TB_CHECK(cond)                                                              \
  do {                                                                              \
    if (!(cond)) {                                                                  \
      ++g_failures;                                                                 \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
    }                                                                               \
  } while (0)

constexpr int kDw = 512;
constexpr std::uint64_t kRingBase = 0x0000'0012'3400'0000ull;
constexpr std::uint64_t kLadBase = 0x0000'0400'0000'0000ull;

// ---------------------------------------------------------------- simulation

struct Sim {
  std::unique_ptr<VerilatedContext> ctx = std::make_unique<VerilatedContext>();
  std::unique_ptr<Vomdc_system> t = std::make_unique<Vomdc_system>(ctx.get());
  std::uint64_t cycles = 0;
  std::mt19937_64 rng{17};

  // MAC beats per port
  struct Beat { bool valid; std::uint32_t data; std::uint8_t keep; bool last; };
  std::deque<Beat> q[2];
  std::uint64_t frames[2] = {0, 0};
  bool in_frame[2] = {false, false};
  std::set<std::uint64_t> stamps;                // now_ns at each frame's first beat

  // host memory: the ring
  std::vector<std::uint8_t> mem;
  int aw_pct = 100, w_pct = 100;
  std::uint64_t b_delay = 4;
  std::deque<std::uint64_t> aw;                  // burst addresses accepted
  std::deque<std::uint64_t> b_due;               // write responses, in order
  int w_beat = 0;
  std::uint8_t line[64];
  std::uint64_t axi_bad = 0;
  // The price ladder's memory (second AXI4 master; HBM / DDR on the card).
  obl::tb::AxiMem64 lad{23};

  Sim() {
    t->rst = 1;
    t->a_valid = t->b_valid = 0;
    t->a_err = t->b_err = 0;
    t->s_awvalid = t->s_wvalid = t->s_arvalid = 0;
    t->s_bready = t->s_rready = 1;
    t->m_awready = t->m_wready = t->m_bvalid = 0;
    for (int i = 0; i < 4; ++i) tick();
    t->rst = 0;
  }

  void tick() {
    for (int p = 0; p < 2; ++p) {
      const Beat b = q[p].empty() ? Beat{false, 0, 0, false} : q[p].front();
      if (!q[p].empty()) q[p].pop_front();
      if (b.valid) {
        if (!in_frame[p]) stamps.insert(t->now_ns);  // the clock value in this cycle
        in_frame[p] = !b.last;
      }
      if (p == 0) {
        t->a_valid = b.valid; t->a_data = b.data; t->a_keep = b.keep; t->a_last = b.last;
      } else {
        t->b_valid = b.valid; t->b_data = b.data; t->b_keep = b.keep; t->b_last = b.last;
      }
    }
    t->m_awready = static_cast<int>(rng() % 100) < aw_pct;
    t->m_wready = static_cast<int>(rng() % 100) < w_pct;
    t->m_bvalid = !b_due.empty() && b_due.front() <= cycles;
    t->m_bresp = 0;
    lad.drive(*t);
    t->clk = 0;
    t->eval();
    lad.sample(*t);
    // AXI4 slave: the ring in host memory.
    if (t->m_awvalid && t->m_awready) {
      if (t->m_awlen != 512 / kDw - 1 || (1u << t->m_awsize) != kDw / 8 || t->m_awburst != 1) ++axi_bad;
      aw.push_back(t->m_awaddr);
    }
    if (t->m_wvalid && t->m_wready) {
      for (int k = 0; k < kDw / 8; ++k)
        line[w_beat * (kDw / 8) + k] = static_cast<std::uint8_t>(t->m_wdata[static_cast<std::size_t>(k / 4)] >> (8 * (k % 4)));
      if (t->m_wlast != (w_beat == 512 / kDw - 1)) ++axi_bad;
      if (++w_beat == 512 / kDw) {
        w_beat = 0;
        if (aw.empty()) {
          ++axi_bad;
        } else {
          const std::uint64_t a = aw.front();
          aw.pop_front();
          if (a < kRingBase || a % 64 != 0 || a - kRingBase + 64 > mem.size()) ++axi_bad;
          else std::memcpy(mem.data() + (a - kRingBase), line, 64);
        }
        b_due.push_back(cycles + 1 + rng() % b_delay);
      }
    }
    if (t->m_bvalid) b_due.pop_front();
    t->clk = 1;
    t->eval();
    ++cycles;
  }

  void queue(int port, const std::vector<std::uint8_t>& f, std::size_t gap) {
    for (std::size_t i = 0; i < gap; ++i) q[port].push_back({false, 0, 0, false});
    for (std::size_t i = 0; i < f.size(); i += 4) {
      Beat b{true, 0, 0, false};
      for (std::size_t k = 0; k < 4 && i + k < f.size(); ++k) {
        b.data |= std::uint32_t(f[i + k]) << (8 * k);
        b.keep |= 1u << k;
      }
      b.last = i + 4 >= f.size();
      q[port].push_back(b);
    }
    ++frames[port];
  }
  bool mac_busy() const { return !q[0].empty() || !q[1].empty(); }
};

// AXI4-Lite master: one access at a time, the clock runs meanwhile.
struct SimBus {
  Sim& s;
  std::uint64_t accesses = 0;

  void write32(std::uint32_t off, std::uint32_t v) {
    ++accesses;
    s.t->s_awvalid = 1;
    s.t->s_awaddr = off;
    s.t->s_wvalid = 1;
    s.t->s_wdata = v;
    for (int i = 0;; ++i) {
      s.t->clk = 0;
      s.t->eval();
      const bool done = s.t->s_awready;
      s.tick();
      if (done) break;
      if (i > 100) { std::fprintf(stderr, "AXI-Lite write 0x%03x: no AWREADY\n", off); ++g_failures; break; }
    }
    s.t->s_awvalid = 0;
    s.t->s_wvalid = 0;
    for (int i = 0; !s.t->s_bvalid && i < 100; ++i) s.tick();
    s.tick();  // BVALID taken (BREADY is always 1)
  }
  std::uint32_t read32(std::uint32_t off) {
    ++accesses;
    s.t->s_arvalid = 1;
    s.t->s_araddr = off;
    for (int i = 0;; ++i) {
      s.t->clk = 0;
      s.t->eval();
      const bool done = s.t->s_arready;
      s.tick();
      if (done) break;
      if (i > 100) { std::fprintf(stderr, "AXI-Lite read 0x%03x: no ARREADY\n", off); ++g_failures; break; }
    }
    s.t->s_arvalid = 0;
    for (int i = 0; !s.t->s_rvalid && i < 100; ++i) s.tick();
    const std::uint32_t v = s.t->s_rdata;
    s.tick();  // RVALID taken (RREADY is always 1)
    return v;
  }
  void wait() {
    for (int i = 0; i < 16; ++i) s.tick();
  }
};

// ---------------------------------------------------------------- the host side

struct Host {
  Sim sim;
  SimBus bus{sim};
  OmdcDriver<SimBus> drv{bus};
  std::unique_ptr<RingReader> rd;
  std::vector<Record> recs;
  std::uint32_t acked = 0;
  int ring_log2 = 12;
  std::uint32_t ack_every = 1;

  Host(const BookCfg& bc, int ring_log2_, bool stop_clock) : ring_log2(ring_log2_) {
    TB_CHECK(drv.probe());
    const auto& p = drv.params();
    TB_CHECK(p.ch_w == 4 && p.slot_w == 5 && p.dmax == kDmax && p.nrec == 4 && p.ntab == 8 && p.evq_aw == 12 &&
             p.tick_bits == kTickBits && p.ncnt == 72);
    bus.write32(regs::SCRATCH, 0xA5A55A5Au);
    TB_CHECK(bus.read32(regs::SCRATCH) == 0xA5A55A5Au);
    TB_CHECK(drv.wait_ready());
    // The ns clock: stopped, loaded and read back; then its rate.
    drv.set_time_inc(0);
    drv.load_time(0x0000'0123'89AB'CDEFull);
    TB_CHECK(drv.time() == 0x0000'0123'89AB'CDEFull);
    drv.set_clock_mhz(322.265625);
    drv.load_time(0xFFFF'FF00ull);  // the low half wraps soon
    const std::uint64_t c0 = sim.cycles, t0 = drv.time();
    for (int i = 0; i < 100'000; ++i) sim.tick();
    const std::uint64_t c1 = sim.cycles, t1 = drv.time();
    const double want_ns = static_cast<double>(c1 - c0) * 1000.0 / 322.265625;
    TB_CHECK(std::abs(static_cast<double>(t1 - t0) - want_ns) <= 2.0);
    if (stop_clock) drv.set_time_inc(0);
    drv.load_time(0);
    drv.set_hold_ns(kHoldNs);
    drv.set_dedup_ns(kDedupNs);
    drv.set_late_join(bc.late_join);
    int e = 0;
    for (std::uint32_t ch = 0; ch < 2; ++ch)
      for (std::uint8_t line = 0; line < 2; ++line) drv.set_channel(e++, group_of(ch, line), port_of(ch), ch, line);
    if (bc.refresh) drv.set_recovery_pair(0, 1, 0);
    TB_CHECK(drv.pause());
    sim.lad.base = kLadBase;
    sim.lad.size = drv.ladder_bytes();
    sim.lad.r_lat = sim.lad.b_lat = 25;
    sim.lad.ar_pct = sim.lad.aw_pct = sim.lad.w_pct = 90;
    drv.set_ladder_base(kLadBase);
    TB_CHECK(bus.read32(regs::LAD_BASE_LO) == static_cast<std::uint32_t>(kLadBase) &&
             bus.read32(regs::LAD_BASE_HI) == static_cast<std::uint32_t>(kLadBase >> 32));
    drv.set_book(bc.depth, bc.bucket_bits);
    drv.set_spread_table(0, hwmodel::HwSpread::from(kUniformCent));
    drv.set_spread_table(1, hwmodel::HwSpread::from(kFineLow));
    for (std::size_t i = 0; i < bc.secs.size(); ++i)
      drv.set_security(bc.secs[i].first, bc.secs[i].second, bc.tab_of(i), bc.ch_of(i));
    drv.resume();
    const std::size_t bytes = (std::size_t{1} << ring_log2) * hwmodel::record_lines(kDmax) * 64;
    sim.mem.assign(bytes, 0xFF);
    rd = std::make_unique<RingReader>(sim.mem.data(), ring_log2, kDmax);
    TB_CHECK(drv.start_ring(kRingBase, ring_log2));
  }

  // Takes the complete records from the ring, tells the card every
  // `ack_every` records.
  void poll() {
    Record r;
    for (;;) {
      const auto st = rd->next(r);
      if (st == RingReader::Poll::None) break;
      if (st == RingReader::Poll::Bad) {
        std::fprintf(stderr, "record %u does not decode\n", rd->consumed() - 1);
        ++g_failures;
        continue;
      }
      recs.push_back(r);
    }
    if (rd->consumed() - acked >= ack_every) {
      acked = rd->consumed();
      drv.ack(acked);
    }
  }

  // Until the MAC queues are empty, the core and the output are idle and every
  // record has been read.
  bool stuck = false;  // once the system failed to drain, stop waiting for it
  void drain() {
    if (stuck) return;
    for (int i = 0; i < 1'000'000; ++i) {
      sim.tick();
      if (sim.mac_busy()) continue;
      if (i % 64 == 0) {
        poll();
        const std::uint32_t st = drv.status();
        if ((st & (regs::kStIdle | regs::kStSnapIdle | regs::kStAxiIdle)) ==
                (regs::kStIdle | regs::kStSnapIdle | regs::kStAxiIdle) &&
            bus.read32(regs::REC_STARTED) == rd->consumed())
          return;
      }
    }
    std::fprintf(stderr, "system did not drain: status 0x%x, records started %u, read %u, MAC busy %d\n", drv.status(),
                 bus.read32(regs::REC_STARTED), rd->consumed(), sim.mac_busy());
    ++g_failures;
    stuck = true;
  }
  void finish() {
    drain();
    drv.flush(true);
    drain();
    drv.flush(false);
    drain();
    acked = rd->consumed();
    drv.ack(acked);
  }
};

void check_counters(const char* name, Host& h, const hwmodel::Counters& mc, const hwmodel::RecoveryCounters& rc) {
  const auto c = h.drv.counters();
  const auto at = [&](const char* n) { return c[static_cast<std::size_t>(regs::counter_index(n))]; };
  const std::pair<const char*, std::uint64_t> want[] = {
      {"frames_a", h.sim.frames[0]}, {"frames_b", h.sim.frames[1]},
      {"unsubscribed", mc.unsubscribed}, {"adds", mc.adds}, {"modifies", mc.modifies}, {"deletes", mc.deletes},
      {"unknown_order", mc.unknown_order}, {"duplicate_add", mc.duplicate_add}, {"side_mismatch", mc.side_mismatch},
      {"bad_price", mc.bad_price}, {"market_orders", mc.market_orders}, {"table_full", mc.table_full},
      {"book_clears", mc.book_clears}, {"snapshots", mc.snapshots}, {"stash_high", mc.stash_high},
      {"kicks", mc.kicks}, {"ev_dropped", 0}, {"fifo_overflows", 0},
      {"rec_late_joins", rc.late_joins}, {"rec_gaps", rc.gaps}, {"rec_drs", rc.drs}, {"rec_recovered", rc.recovered},
      {"rec_snapshots_complete", rc.snapshots_complete}, {"rec_snapshots_too_old", rc.snapshots_too_old},
      {"rec_snapshots_broken", rc.snapshots_broken}, {"rec_refresh_applied", rc.refresh_applied},
      {"rec_buffered", rc.buffered}, {"rec_buffered_applied", rc.buffered_applied},
      {"rec_buffered_discarded", rc.buffered_discarded}, {"rec_buffer_restarts", rc.buffer_restarts},
      {"rec_refresh_ignored", rc.refresh_ignored}, {"stash_used", mc.stash_used},
  };
  int bad = 0;
  for (const auto& [n, v] : want)
    if (at(n) != static_cast<std::uint32_t>(v)) {
      if (bad++ < 5) std::fprintf(stderr, "%s: counter %s = %u, model %llu\n", name, n, at(n), static_cast<unsigned long long>(v));
    }
  if (bad) ++g_failures;
  // Line B wins some packets exactly when it delivers frames.
  TB_CHECK((at("line_b_events") > 0) == (h.sim.frames[1] > 0));
  // Registers that mirror one another.
  TB_CHECK(at("snapshots") == h.bus.read32(regs::REC_STARTED) + h.bus.read32(regs::SNAP_DROPPED));
  TB_CHECK(h.bus.read32(regs::REC_WRITTEN) == h.bus.read32(regs::REC_STARTED));
  TB_CHECK(h.bus.read32(regs::AXI_LINES) == h.bus.read32(regs::REC_WRITTEN) * hwmodel::record_lines(kDmax));
  TB_CHECK(h.bus.read32(regs::AXI_ERRORS) == 0);
  TB_CHECK(h.sim.axi_bad == 0);
  // The ladder's memory traffic: well formed, counted (read through the registers), nothing left over.
  TB_CHECK(h.sim.lad.errors == 0 && h.sim.lad.quiet() && h.drv.counter("lad_errors") == 0);
  TB_CHECK(h.drv.counter("lad_reads") == h.sim.lad.reads && h.drv.counter("lad_writes") == h.sim.lad.writes);
}

void report(const char* name, Host& h, std::size_t dgs, std::size_t recs, bool ok, const char* verdict) {
  std::printf("  %-32s %6zu datagrams, %6zu records, %9llu cycles, %6llu register accesses: %s\n", name, dgs, recs,
              static_cast<unsigned long long>(h.sim.cycles), static_cast<unsigned long long>(h.bus.accesses),
              ok ? verdict : "DIFFERENT");
}

// ---------------------------------------------------------------- scenarios

void serial(const char* name, const std::vector<Dg>& dgs, int depth, bool refresh = false) {
  const BookCfg bc = book_cfg(dgs, depth, refresh, true);
  std::vector<std::size_t> order(dgs.size());
  for (std::size_t i = 0; i < order.size(); ++i) order[i] = i;
  hwmodel::Counters mc;
  hwmodel::RecoveryCounters rc;
  const auto want = model_run(dgs, order, bc, &mc, &rc);
  Host h(bc, 12, true);
  for (const Dg& d : dgs) {
    h.drv.load_time(d.ts);  // the clock is stopped: the frame is stamped with its capture time
    h.sim.queue(d.line, make_frame(d), 3);
    h.drain();
    if (h.stuck) break;
  }
  h.finish();
  bool ok = h.recs.size() == want.size();
  if (!ok) std::fprintf(stderr, "%s: %zu snapshots expected, %zu records\n", name, want.size(), h.recs.size());
  std::size_t diff = 0;
  for (std::size_t i = 0; i < std::min(want.size(), h.recs.size()); ++i) {
    const Record& r = h.recs[i];
    const bool same = r.snap == want[i] && r.meta.index == i && !r.meta.lost_before && r.meta.dropped == 0 &&
                      r.meta.tx_ts >= r.snap.ts;
    if (!same && diff++ < 3)
      std::fprintf(stderr, "%s: record %zu\n  want %s\n  got  %s (index %u, tx %llu)\n", name, i, str(want[i]).c_str(),
                   str(r.snap).c_str(), r.meta.index, static_cast<unsigned long long>(r.meta.tx_ts));
  }
  if (diff || !ok) {
    ok = false;
    ++g_failures;
  }
  check_counters(name, h, mc, rc);
  if (refresh) TB_CHECK(rc.recovered > 0 && ((h.drv.status() >> regs::kStRecLiveShift) & 1u));
  report(name, h, dgs.size(), h.recs.size(), ok, "identical (rx ts included)");
}

// Line rate; `slow` = the host polls rarely, acknowledges in batches, the ring
// has 16 records and host memory stalls: the record FIFO fills and holds the
// book engine.
void line_rate(const char* name, const std::vector<Dg>& dgs, int depth, bool slow) {
  const BookCfg bc = book_cfg(dgs, depth, false, true);
  const Schedule sc = line_rate_schedule(dgs, 1);
  const auto want = model_run(sc.w, sc.by_ts, bc, nullptr);
  Host h(bc, slow ? 4 : 12, false);
  if (slow) {
    h.sim.aw_pct = 60;
    h.sim.w_pct = 60;
    h.sim.b_delay = 200;
    h.ack_every = 8;
  }
  // Frames queued up front with their gaps: the MAC side does not wait for the host.
  std::uint64_t port_end[2] = {0, 0};
  for (const std::size_t i : sc.by_start) {
    const Dg& d = sc.w[i];
    const std::uint64_t st = sc.start[i];
    const std::size_t gap = st > port_end[d.line] ? st - port_end[d.line] : 0;
    const auto f = make_frame(d);
    h.sim.queue(d.line, f, gap);
    port_end[d.line] = std::max(st, port_end[d.line]) + (f.size() + 3) / 4;
  }
  const std::uint64_t poll_every = slow ? 2'000 : 50;
  while (h.sim.mac_busy()) {
    for (std::uint64_t i = 0; i < poll_every && h.sim.mac_busy(); ++i) h.sim.tick();
    h.poll();
  }
  h.finish();
  // The records: the model's snapshots in order (but ts). snap_hold holds the
  // book engine while the record FIFO is nearly full, so even the slow host
  // loses nothing: the events wait in the event FIFO instead.
  bool ok = h.recs.size() == want.size();
  std::size_t diff = 0;
  for (std::size_t i = 0; i < std::min(h.recs.size(), want.size()); ++i) {
    const Record& r = h.recs[i];
    Snapshot got = r.snap, w = want[i];
    got.ts = w.ts = 0;
    if (!(got == w) || r.meta.index != i || r.meta.lost_before || r.meta.dropped != 0) {
      if (diff++ < 3)
        std::fprintf(stderr, "%s: record %zu\n  want %s\n  got  %s (index %u, lost %d)\n", name, i, str(w).c_str(),
                     str(got).c_str(), r.meta.index, r.meta.lost_before);
    }
  }
  // The rx time of every record is the clock at the first beat of some frame
  // (gap records carry the time the gap was declared instead).
  std::size_t unstamped = 0;
  for (const Record& r : h.recs) unstamped += r.snap.op != Op::Gap && !h.sim.stamps.count(r.snap.ts);
  if (unstamped) std::fprintf(stderr, "%s: %zu records whose rx time is no frame's first beat\n", name, unstamped);
  const std::uint32_t dropped = h.drv.records_dropped();
  if (diff) {  // where the arbitration went apart: the model's and the RTL's front-end counters
    omdc::ArbiterConfig ac;
    ac.hold_ns = kHoldNs;
    ac.max_held_packets = kMaxHeld;
    ac.reset_dedup_ns = kDedupNs;
    omdc::Arbiter arb(ac);
    omdc::NullVisitor nv;
    for (const std::size_t i : sc.by_ts)
      arb.on_datagram(sc.w[i].ch, sc.w[i].line, sc.w[i].ts, sc.w[i].payload.data(), sc.w[i].payload.size(), nv);
    arb.finish(nv);
    const auto& st = arb.stats();
    std::fprintf(stderr, "  model: packets %llu gaps %llu missing %llu held %llu filled %llu dropped_held %llu resets %llu\n",
                 (unsigned long long)st.packets, (unsigned long long)st.gaps, (unsigned long long)st.missing_messages,
                 (unsigned long long)st.held_packets, (unsigned long long)st.filled_holes,
                 (unsigned long long)st.dropped_held, (unsigned long long)st.resets);
    std::fprintf(stderr, "  rtl:   packets %u gaps %u missing %u held %u filled %u dropped_held %u resets %u pool %u\n",
                 h.drv.counter("packets"), h.drv.counter("gaps"), h.drv.counter("missing"), h.drv.counter("held"),
                 h.drv.counter("filled"), h.drv.counter("dropped_held"), h.drv.counter("resets"),
                 h.drv.counter("pool_exhausted"));
  }
  if (!ok || diff || dropped != 0 || unstamped) {
    std::fprintf(stderr, "%s: %zu records, %zu snapshots, %u dropped, %zu different\n", name, h.recs.size(),
                 want.size(), dropped, diff);
    ok = false;
    ++g_failures;
  }
  TB_CHECK(h.drv.counter("ev_dropped") == 0 && h.drv.counter("fifo_overflows") == 0);
  TB_CHECK(h.drv.counter("snapshots") == want.size());
  TB_CHECK(h.drv.counter("line_b_events") > 0);
  TB_CHECK(h.sim.axi_bad == 0);
  // The ladder's memory traffic: well formed, counted (read through the registers), nothing left over.
  TB_CHECK(h.sim.lad.errors == 0 && h.sim.lad.quiet() && h.drv.counter("lad_errors") == 0);
  TB_CHECK(h.drv.counter("lad_reads") == h.sim.lad.reads && h.drv.counter("lad_writes") == h.sim.lad.writes);
  TB_CHECK(h.bus.read32(regs::AXI_LINES) == h.bus.read32(regs::REC_WRITTEN) * hwmodel::record_lines(kDmax));
  char verdict[120];
  std::snprintf(verdict, sizeof(verdict), "identical (but ts); record FIFO high %u, event FIFO high %u",
                h.bus.read32(regs::SNAP_FIFO_HIGH), h.drv.counter("ev_fifo_high"));
  report(name, h, dgs.size(), h.recs.size(), ok, verdict);
}

}  // namespace

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);
  bool quick = false;
  for (int i = 1; i < argc; ++i)
    if (std::strcmp(argv[i], "--quick") == 0) quick = true;
  std::printf("tb_omdc_system%s\n", quick ? " (quick)" : "");
  const std::uint64_t msgs = quick ? 6'000 : 40'000;
  {
    tools::OmdcLineConfig lc;
    serial("serial, line A", synth(msgs, 3, lc), 5);
  }
  {
    tools::OmdcLineConfig lc;
    lc.line_b = true;
    lc.drop_a = 0.03;
    lc.drop_b = 0.03;
    lc.drop_both = 0.002;
    lc.seed = 9;
    RefreshCfg rf;
    rf.on = true;
    serial("serial, refresh, real gaps", synth(msgs, 6, lc, rf), 10, true);
  }
  {
    tools::OmdcLineConfig lc;
    lc.line_b = true;
    lc.skew_ns = 2'000;  // line B well behind: holes on A are open for a while (and filled from B)
    lc.drop_a = 0.04;
    lc.drop_b = 0.04;
    lc.seed = 77;
    lc.b_same_framing = true;
    const auto dgs = synth(msgs, 5, lc);
    line_rate("line rate, A+B", dgs, 5, false);
    line_rate("line rate, slow host, ring of 16", dgs, 10, true);
  }
  if (g_failures) {
    std::printf("tb_omdc_system: %d FAILURE(S)\n", g_failures);
    return 1;
  }
  std::printf("tb_omdc_system: all checks passed\n");
  return 0;
}
