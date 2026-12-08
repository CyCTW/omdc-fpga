// Shared by tb_omdc_system and tools/omdc_rtl_replay: the Verilated
// omdc_system with its surroundings -- MAC streams, the host-memory ring (an
// AXI4 slave with random ready / response delays), the price ladder's memory
// (AxiMem64), an AXI4-Lite master for the host driver -- and the host side
// (Host: configures the core through the driver like the real host, reads the
// records from the ring). Included by one translation unit each, after
// omdc_scenarios.hpp; that unit defines g_failures and TB_CHECK.
#pragma once

#include <verilated.h>

#include <cmath>
#include <cstring>
#include <deque>
#include <memory>
#include <random>
#include <set>
#include <vector>

#include "Vomdc_system.h"
#include "axi_mem64.hpp"
#include "obl/hwmodel/omdc_config.hpp"
#include "obl/hwmodel/omdc_driver.hpp"

namespace {

using hwmodel::OmdcDriver;
using hwmodel::Record;
using hwmodel::RingReader;
namespace regs = hwmodel::regs;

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
    TB_CHECK(p.ch_w == 4 && p.slot_w == kSlotW && p.dmax == kDmax && p.nrec == 4 && p.ntab == 8 && p.evq_aw == 12 &&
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
    // The rest as the host application does it (omdc_config.hpp).
    hwmodel::OmdcConfig oc;
    oc.hold_ns = kHoldNs;
    oc.dedup_ns = kDedupNs;
    oc.late_join = bc.late_join;
    for (std::uint32_t ch = 0; ch < bc.channels; ++ch)
      for (std::uint8_t line = 0; line < 2; ++line) oc.entries.push_back({group_of(ch, line), port_of(ch), ch, line == 1});
    oc.pairs = bc.pair_list();
    oc.tables = bc.spread_list();
    oc.depth = bc.depth;
    oc.bucket_bits = bc.bucket_bits;
    oc.ladder_base = kLadBase;
    for (std::size_t i = 0; i < bc.secs.size(); ++i) {
      TB_CHECK(bc.secs[i].first == i);  // slots in order
      oc.secs.push_back({bc.secs[i].second, bc.ch_of(i), bc.tab_of(i)});
    }
    sim.lad.base = kLadBase;
    sim.lad.size = drv.ladder_bytes();
    sim.lad.r_lat = sim.lad.b_lat = 25;
    sim.lad.ar_pct = sim.lad.aw_pct = sim.lad.w_pct = 90;
    const std::string err = hwmodel::configure(drv, oc);
    if (!err.empty()) std::fprintf(stderr, "configure: %s\n", err.c_str());
    TB_CHECK(err.empty());
    TB_CHECK(bus.read32(regs::LAD_BASE_LO) == static_cast<std::uint32_t>(kLadBase) &&
             bus.read32(regs::LAD_BASE_HI) == static_cast<std::uint32_t>(kLadBase >> 32));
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

}  // namespace
