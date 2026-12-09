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

#include "omdc_scenarios.hpp"

namespace {


int g_failures = 0;

#define TB_CHECK(cond)                                                              \
  do {                                                                              \
    if (!(cond)) {                                                                  \
      ++g_failures;                                                                 \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
    }                                                                               \
  } while (0)

}  // namespace

#include "omdc_system_sim.hpp"

namespace {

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
    // A load that leaves the clock's value unchanged still resets the
    // arbiter's time (the clock must count as moved, or scans of held
    // packets would pass as conclusive at time 0).
    if (&d == &dgs.front()) h.drv.load_time(d.ts);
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

// The frames through the frame injector (INJ_* registers) instead of the MAC,
// as on the card before a cable is connected; meanwhile the MACs deliver the
// same frames, which test mode must drop. Every second frame with 4 bytes of
// FCS left on. Records identical, rx ts included.
void injected(const char* name, const std::vector<Dg>& dgs, int depth) {
  const BookCfg bc = book_cfg(dgs, depth, false, true);
  std::vector<std::size_t> order(dgs.size());
  for (std::size_t i = 0; i < order.size(); ++i) order[i] = i;
  hwmodel::Counters mc;
  hwmodel::RecoveryCounters rc;
  const auto want = model_run(dgs, order, bc, &mc, &rc);
  Host h(bc, 12, true);
  TB_CHECK(h.drv.has_injector());
  // Test mode is asked for in the middle of a MAC frame (to a group not in the
  // channel table): the selection waits for its end, the frame is not cut.
  Dg junk = dgs.front();
  junk.ip = 0xEF000001u;
  junk.payload.resize(600, 0x55);
  h.sim.queue(0, make_frame(junk), 0);
  for (int i = 0; i < 20; ++i) h.sim.tick();
  h.bus.write32(regs::INJ_MODE, 3);
  TB_CHECK(((h.bus.read32(regs::INJ_STATUS) >> regs::kInjSelShift) & 3u) == 2u);  // B at once, A after the frame
  TB_CHECK(h.drv.set_inject_mode(3));
  TB_CHECK(!h.sim.mac_busy());
  h.drain();
  TB_CHECK(h.drv.counter("frames_a") == 1 && h.drv.counter("frame_errors") == 0);
  // GO with a length of 0 or over 2 KiB is ignored.
  h.bus.write32(regs::INJ_LEN, 0);
  h.bus.write32(regs::INJ_GO, 0);
  h.bus.write32(regs::INJ_LEN, regs::kInjBufBytes + 1);
  h.bus.write32(regs::INJ_GO, 0);
  TB_CHECK(!h.drv.inject_busy() && h.drv.injected() == 0);
  TB_CHECK(!h.drv.inject(0, nullptr, 0) && !h.drv.inject(0, junk.payload.data(), regs::kInjBufBytes + 1));
  std::uint32_t n = 0;
  for (const Dg& d : dgs) {
    h.drv.load_time(d.ts);  // the clock is stopped: the frame is stamped with its capture time
    auto f = make_frame(d);
    h.sim.queue(d.line, f, 0);  // the MAC's copy: dropped in test mode
    --h.sim.frames[d.line];
    // Every second frame keeps a (made-up) FCS, as from a MAC that does not
    // strip it: bytes after the UDP length are padding to the parser.
    if (n % 2) f.insert(f.end(), {0xDE, 0xAD, 0xBE, 0xEF});
    TB_CHECK(h.drv.inject(d.line, f.data(), f.size()));
    ++h.sim.frames[d.line];
    ++n;
    TB_CHECK(h.drv.inject_wait());
    h.drain();
    if (h.stuck) break;
  }
  // A frame with the MAC's error flag: counted, dropped.
  {
    const auto f = make_frame(dgs.back());
    TB_CHECK(h.drv.inject(dgs.back().line, f.data(), f.size(), true));
    ++h.sim.frames[dgs.back().line];
    ++n;
    TB_CHECK(h.drv.inject_wait());
  }
  TB_CHECK(h.drv.injected() == n);
  // Back to the MACs: an injected frame goes nowhere, MAC frames count again.
  TB_CHECK(h.drv.set_inject_mode(0));
  {
    const auto f = make_frame(junk);
    TB_CHECK(h.drv.inject(0, f.data(), f.size()));
    TB_CHECK(h.drv.inject_wait());
    h.sim.queue(1, f, 0);
  }
  h.finish();
  TB_CHECK(h.drv.counter("frame_errors") == 1);
  bool ok = h.recs.size() == want.size();
  if (!ok) std::fprintf(stderr, "%s: %zu snapshots expected, %zu records\n", name, want.size(), h.recs.size());
  std::size_t diff = 0;
  for (std::size_t i = 0; i < std::min(want.size(), h.recs.size()); ++i) {
    const Record& r = h.recs[i];
    const bool same = r.snap == want[i] && r.meta.index == i && !r.meta.lost_before && r.meta.dropped == 0;
    if (!same && diff++ < 3)
      std::fprintf(stderr, "%s: record %zu\n  want %s\n  got  %s\n", name, i, str(want[i]).c_str(), str(r.snap).c_str());
  }
  if (diff || !ok) {
    ok = false;
    ++g_failures;
  }
  check_counters(name, h, mc, rc);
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
    lc.drop_a = 0.02;
    lc.seed = 31;
    injected("frame injector, A+B", synth(quick ? 1'500 : 6'000, 3, lc), 5);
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
