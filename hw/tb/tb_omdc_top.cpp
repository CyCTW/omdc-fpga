// tb_omdc_top: the whole RTL path (hw/rtl/omdc_top.sv: MAC frames -> front
// end -> event FIFO -> refresh recovery -> book engine) against the C++ chain
// omdc::Arbiter -> hwmodel::OmdcEventSink -> hwmodel::Recovery ->
// hwmodel::BookEngine, snapshot by snapshot. With a refresh channel (channel
// 1, recovery pair 1 -> 0) the books recover from gaps and late joins.
//
//   serial      one frame at a time, everything idle in between: the
//               snapshot streams must be identical, every field included
//               (one line; two lossy lines with real gaps; with a refresh
//               channel: real gaps, a late join, a lossy refresh channel)
//   line rate   both MAC ports driven at 10GbE line rate with the capture's
//               time offsets (rx time = arrival on the wire, as in
//               tb_omdc_frontend): identical snapshots except the timestamp
//               (which line delivered a message first depends on timing)
//   overload    the book engine held (cfg_pause) for a while at line rate:
//               the event FIFO fills and drops events; the snapshots up to
//               the all-books-stale marker must equal the model's, every book
//               that published must end up stale, nothing hangs; with a
//               refresh channel the marker starts a recovery instead: every
//               valid snapshot must equal the lossless book after the same
//               message, and the books must end valid and equal to it
//
//   tb_omdc_top [--quick]

#include <verilated.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <map>
#include <memory>
#include <set>
#include <string>
#include <vector>

#include "Vomdc_top.h"
#include "axi_mem64.hpp"
#include "omdc_scenarios.hpp"

namespace {

int g_failures = 0;
// The price ladder's memory (HBM-like: about 80 ns, some stalls).
constexpr std::uint64_t kLadBase = 0x0000'0400'0000'0000ull;
constexpr std::uint64_t kLadSize = ((1ull << (5 + 2 + kTickBits)) + (1ull << (5 + 2 + kTickBits - 6))) * 8;

#define TB_CHECK(cond)                                                              \
  do {                                                                              \
    if (!(cond)) {                                                                  \
      ++g_failures;                                                                 \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
    }                                                                               \
  } while (0)

// ---------------------------------------------------------------- RTL driver

template <std::size_t N>
std::uint64_t field(const VlWide<N>& w, int lsb, int width) {
  std::uint64_t v = 0;
  for (int i = 0; i < width; ++i) {
    const int b = lsb + i;
    if ((w[static_cast<std::size_t>(b / 32)] >> (b % 32)) & 1u) v |= std::uint64_t{1} << i;
  }
  return v;
}

struct Rtl {
  std::unique_ptr<VerilatedContext> ctx = std::make_unique<VerilatedContext>();
  std::unique_ptr<Vomdc_top> t = std::make_unique<Vomdc_top>(ctx.get());
  std::vector<Snapshot> out;
  std::uint64_t cycles = 0;
  bool stuck = false;
  obl::tb::AxiMem64 mem{11};

  struct Beat { bool valid; std::uint32_t data; std::uint8_t keep; bool last; std::uint64_t ts; };
  std::vector<Beat> q[2];
  std::size_t qi[2] = {0, 0};

  explicit Rtl(const BookCfg& bc) {
    t->rst = 1;
    t->a_valid = t->b_valid = 0;
    t->a_err = t->b_err = 0;
    t->tab_we = 0;
    t->flush = 0;
    t->now_ns = 0;
    t->cfg_hold_ns = kHoldNs;
    t->cfg_dedup_ns = kDedupNs;
    t->cfg_sec_we = t->cfg_slot_we = t->cfg_band_we = 0;
    t->cfg_pause = 0;
    t->cfg_depth = static_cast<std::uint8_t>(bc.depth);
    t->cfg_bucket_bits = static_cast<std::uint8_t>(bc.bucket_bits);
    t->cfg_late_join = bc.late_join;
    t->cfg_rec_we = 0;
    t->cfg_lad_base = kLadBase;
    mem.base = kLadBase;
    mem.size = kLadSize;
    mem.r_lat = mem.b_lat = 25;
    mem.ar_pct = mem.aw_pct = mem.w_pct = 90;
    for (int i = 0; i < 4; ++i) tick();
    t->rst = 0;
    run_until_idle(300'000);  // the book engine zeroes its memories first
    unsigned idx = 0;
    for (std::uint32_t ch = 0; ch < 2; ++ch)  // channel 0; channel 1: refresh
      for (std::uint8_t line = 0; line < 2; ++line) {
        t->tab_we = 1;
        t->tab_idx = idx++;
        t->tab_valid = 1;
        t->tab_ip = group_of(ch, line);
        t->tab_port = port_of(ch);
        t->tab_ch = static_cast<std::uint8_t>(ch);
        t->tab_line = line;
        tick();
      }
    t->tab_we = 0;
    if (bc.refresh) {
      t->cfg_rec_we = 1;
      t->cfg_rec_idx = 0;
      t->cfg_rec_valid = 1;
      t->cfg_rec_refresh = 1;
      t->cfg_rec_rt = 0;
      tick();
      t->cfg_rec_we = 0;
    }
    const hwmodel::HwSpread h = hwmodel::HwSpread::from(kUniformCent);
    for (int b = 0; b < hwmodel::kMaxBands; ++b) {
      const auto& d = h.band[static_cast<std::size_t>(b)];
      t->cfg_band_we = 1;
      t->cfg_band_tab = 0;
      t->cfg_band_idx = static_cast<std::uint8_t>(b);
      t->cfg_band_valid = b < h.nbands;
      t->cfg_band_lo = static_cast<std::uint32_t>(b == 0 ? h.min : d.lo);
      t->cfg_band_upper = static_cast<std::uint32_t>(d.upper);
      t->cfg_band_step = static_cast<std::uint32_t>(d.step);
      t->cfg_band_base = d.base;
      t->cfg_band_recip = d.recip;
      tick();
    }
    t->cfg_band_we = 0;
    for (const auto& [slot, sec] : bc.secs) {
      t->cfg_sec_we = 1;
      t->cfg_sec_addr = sec;
      t->cfg_sec_valid = 1;
      t->cfg_sec_slot = static_cast<std::uint8_t>(slot);
      t->cfg_slot_we = 1;
      t->cfg_slot_idx = static_cast<std::uint8_t>(slot);
      t->cfg_slot_valid = 1;
      t->cfg_slot_sec = sec;
      t->cfg_slot_tab = 0;
      t->cfg_slot_ch = 0;
      tick();
    }
    t->cfg_sec_we = t->cfg_slot_we = 0;
    tick();
    cycles = 0;
  }

  void tick() {
    for (int p = 0; p < 2; ++p) {
      const bool have = qi[p] < q[p].size();
      const Beat b = have ? q[p][qi[p]] : Beat{false, 0, 0, false, 0};
      if (p == 0) {
        t->a_valid = b.valid; t->a_data = b.data; t->a_keep = b.keep; t->a_last = b.last; t->a_ts = b.ts;
      } else {
        t->b_valid = b.valid; t->b_data = b.data; t->b_keep = b.keep; t->b_last = b.last; t->b_ts = b.ts;
      }
      if (have) ++qi[p];
    }
    mem.drive(*t);
    t->clk = 0;
    t->eval();
    mem.sample(*t);
    t->clk = 1;
    t->eval();
    ++cycles;
    if (t->snap_valid) out.push_back(snapshot());
  }

  Snapshot snapshot() const {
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
      const auto k = static_cast<std::size_t>(i);
      s.bid[k] = {static_cast<std::int32_t>(t->snap_bid_price[k]), field(t->snap_bid_qty, 44 * i, 44),
                  static_cast<std::uint32_t>(field(t->snap_bid_cnt, 20 * i, 20))};
      s.ask[k] = {static_cast<std::int32_t>(t->snap_ask_price[k]), field(t->snap_ask_qty, 44 * i, 44),
                  static_cast<std::uint32_t>(field(t->snap_ask_cnt, 20 * i, 20))};
    }
    return s;
  }

  void queue(int port, const std::vector<std::uint8_t>& f, std::uint64_t ts, std::size_t gap) {
    if (qi[port] == q[port].size()) {
      q[port].clear();
      qi[port] = 0;
    }
    for (std::size_t i = 0; i < gap; ++i) q[port].push_back({false, 0, 0, false, 0});
    for (std::size_t i = 0; i < f.size(); i += 4) {
      Beat b{true, 0, 0, false, ts};
      for (std::size_t k = 0; k < 4 && i + k < f.size(); ++k) {
        b.data |= std::uint32_t(f[i + k]) << (8 * k);
        b.keep |= 1u << k;
      }
      b.last = i + 4 >= f.size();
      q[port].push_back(b);
    }
  }

  bool busy() const { return qi[0] < q[0].size() || qi[1] < q[1].size(); }

  void run_until_idle(std::uint64_t limit = 2'000'000) {
    int quiet = 0;
    std::uint64_t n = 0;
    while (quiet < 4 && !stuck) {
      tick();
      quiet = (!busy() && t->idle) ? quiet + 1 : 0;
      if (++n > limit) {
        std::fprintf(stderr, "RTL did not go idle\n");
        ++g_failures;
        stuck = true;
      }
    }
  }

  void finish() {
    run_until_idle();
    t->flush = 1;
    run_until_idle();
    t->flush = 0;
    run_until_idle();
  }
};

// ---------------------------------------------------------------- comparison

bool compare(const char* name, const std::vector<Snapshot>& want, const std::vector<Snapshot>& got, bool with_ts) {
  bool ok = want.size() == got.size();
  if (!ok) std::fprintf(stderr, "%s: %zu snapshots expected, RTL emitted %zu\n", name, want.size(), got.size());
  std::size_t diff = 0;
  for (std::size_t i = 0; i < std::min(want.size(), got.size()); ++i) {
    Snapshot a = want[i], b = got[i];
    if (!with_ts) a.ts = b.ts = 0;
    if (!(a == b)) {
      if (diff < 3) std::fprintf(stderr, "%s: snapshot %zu\n  want %s\n  got  %s\n", name, i, str(a).c_str(), str(b).c_str());
      ++diff;
    }
  }
  if (diff) ok = false;
  if (!ok) ++g_failures;
  return ok;
}

void report(const char* name, const Rtl& rtl, std::size_t dgs, std::size_t snaps, bool ok, const char* verdict = "identical") {
  const auto& t = *rtl.t;
  std::printf("  %-28s %6zu datagrams, %6zu snapshots, %9llu cycles: %s\n", name, dgs, snaps,
              static_cast<unsigned long long>(rtl.cycles), ok ? verdict : "DIFFERENT");
  std::printf("      frames refused %u, messages %u, gaps %u, events queued %u, dropped %u, markers %u, event FIFO high %u, "
              "engine busy %.1f%% of cycles\n",
              t.cnt_fifo_overflows, t.cnt_messages, t.cnt_gaps, t.cnt_ev_queued, t.cnt_ev_dropped, t.cnt_ev_markers, t.ev_fifo_high,
              100.0 * t.cnt_busy_cycles / std::max<std::uint64_t>(1, rtl.cycles));
  if (t.cnt_rec_recovered || t.cnt_rec_late_joins || t.cnt_rec_gaps || t.cnt_rec_drs)
    std::printf("      recovered %u (late %u, gaps %u, DR %u), snapshots complete %u, too old %u, broken %u, "
                "refresh orders applied %u, buffered %u, replayed %u, restarts %u\n",
                t.cnt_rec_recovered, t.cnt_rec_late_joins, t.cnt_rec_gaps, t.cnt_rec_drs, t.cnt_rec_snapshots_complete,
                t.cnt_rec_snapshots_too_old, t.cnt_rec_snapshots_broken, t.cnt_rec_refresh_applied, t.cnt_rec_buffered,
                t.cnt_rec_buffered_applied, t.cnt_rec_buffer_restarts);
  // The ladder's memory traffic: well formed, counted, nothing left over.
  if (rtl.mem.errors || !rtl.mem.quiet() || t.cnt_lad_errors != 0 || t.cnt_lad_reads != rtl.mem.reads ||
      t.cnt_lad_writes != rtl.mem.writes) {
    std::fprintf(stderr, "%s: ladder memory: %llu errors, reads %u / %llu, writes %u / %llu\n", name,
                 static_cast<unsigned long long>(rtl.mem.errors), t.cnt_lad_reads,
                 static_cast<unsigned long long>(rtl.mem.reads), t.cnt_lad_writes,
                 static_cast<unsigned long long>(rtl.mem.writes));
    ++g_failures;
  }
  std::printf("      ladder memory: %u reads, %u writes, %u stall cycles\n", t.cnt_lad_reads, t.cnt_lad_writes,
              t.cnt_lad_stalls);
}

// ---------------------------------------------------------------- scenarios

void serial(const char* name, const std::vector<Dg>& dgs, int depth, bool refresh = false) {
  const BookCfg bc = book_cfg(dgs, depth, refresh);
  std::vector<std::size_t> order(dgs.size());
  for (std::size_t i = 0; i < order.size(); ++i) order[i] = i;
  hwmodel::Counters mc;
  hwmodel::RecoveryCounters rc;
  const auto want = model_run(dgs, order, bc, &mc, &rc);
  Rtl rtl(bc);
  for (const Dg& d : dgs) {
    rtl.queue(d.line, make_frame(d), d.ts, 3);
    rtl.run_until_idle();
    if (rtl.stuck) break;
  }
  rtl.finish();
  const bool ok = compare(name, want, rtl.out, true);
  TB_CHECK(rtl.t->cnt_ev_dropped == 0);
  TB_CHECK(rtl.t->cnt_adds == static_cast<std::uint32_t>(mc.adds) &&
           rtl.t->cnt_deletes == static_cast<std::uint32_t>(mc.deletes) &&
           rtl.t->cnt_snapshots == static_cast<std::uint32_t>(mc.snapshots) &&
           rtl.t->cnt_book_clears == static_cast<std::uint32_t>(mc.book_clears));
  TB_CHECK(rtl.t->cnt_rec_recovered == rc.recovered && rtl.t->cnt_rec_late_joins == rc.late_joins &&
           rtl.t->cnt_rec_gaps == rc.gaps && rtl.t->cnt_rec_snapshots_too_old == rc.snapshots_too_old &&
           rtl.t->cnt_rec_snapshots_broken == rc.snapshots_broken &&
           rtl.t->cnt_rec_refresh_applied == rc.refresh_applied && rtl.t->cnt_rec_buffered == rc.buffered &&
           rtl.t->cnt_rec_buffered_applied == rc.buffered_applied &&
           rtl.t->cnt_rec_buffered_discarded == rc.buffered_discarded &&
           rtl.t->cnt_rec_buffer_restarts == rc.buffer_restarts);
  if (refresh) TB_CHECK(rc.recovered > 0 && (rtl.t->rec_live & 1u));
  report(name, rtl, dgs.size(), want.size(), ok);
}

// Both ports at line rate. `compress` divides the capture's time offsets;
// `pause` > 0 holds the book engine from cycle `pause` to cycle 40 * `pause`
// (long enough to overflow the 4,096-event FIFO at these message rates).
void line_rate(const char* name, const std::vector<Dg>& dgs, int depth, std::uint64_t compress,
               std::uint64_t pause = 0, bool refresh = false) {
  const bool overload = pause > 0;
  const BookCfg bc = book_cfg(dgs, depth, refresh);
  const std::size_t n = dgs.size();
  const Schedule sc = line_rate_schedule(dgs, compress);
  const std::vector<Dg>& w = sc.w;
  const std::vector<std::uint64_t>& start = sc.start;
  const std::vector<std::size_t>& by_ts = sc.by_ts;
  const std::vector<std::size_t>& by_start = sc.by_start;
  const auto want = model_run(w, by_ts, bc, nullptr);

  Rtl rtl(bc);
  std::uint64_t c0 = rtl.cycles;
  std::size_t next = 0;
  while ((next < n || rtl.busy()) && !rtl.stuck) {
    if (next < n && !rtl.busy() && rtl.t->idle && start[by_start[next]] > rtl.cycles - c0)
      c0 = rtl.cycles - start[by_start[next]];  // skip quiet stretches
    while (next < n && start[by_start[next]] <= rtl.cycles - c0) {
      const Dg& d = w[by_start[next++]];
      rtl.queue(d.line, make_frame(d), d.ts, 0);
    }
    rtl.t->cfg_pause = overload && rtl.cycles >= pause && rtl.cycles < 40 * pause;
    rtl.tick();
  }
  rtl.finish();
  bool ok;
  if (!overload) {
    ok = compare(name, want, rtl.out, false);
    // With a refresh channel on port A the bursts (a refresh batch right after
    // each real-time packet) can exceed the front end: a refused frame must
    // then not matter (its copy came on line B, or the refresh channel was not
    // in use) -- the snapshots above are compared against a model that saw it.
    TB_CHECK(rtl.t->cnt_ev_dropped == 0 && (refresh || rtl.t->cnt_fifo_overflows == 0));
  } else if (refresh) {
    // The marker started a recovery. `want` (no overload, no real gaps) is the
    // lossless book: every valid RTL snapshot must equal it after the same
    // real-time message, and every book must end valid and equal to it.
    std::map<std::uint32_t, std::vector<std::size_t>> ref_of;  // slot*2+odd -> indices into want
    for (std::size_t i = 0; i < want.size(); ++i) ref_of[want[i].slot * 2 + (want[i].odd ? 1 : 0)].push_back(i);
    const auto same = [](const Snapshot& a, const Snapshot& b) {
      return a.nb == b.nb && a.na == b.na && a.bid == b.bid && a.ask == b.ask;
    };
    std::size_t valid = 0, wrong = 0;
    std::map<std::uint32_t, Snapshot> last;
    for (const Snapshot& s : rtl.out) {
      const std::uint32_t b = s.slot * 2 + (s.odd ? 1 : 0);
      last[b] = s;
      if (s.stale) continue;
      ++valid;
      Snapshot w;  // empty if nothing published yet (the marker and RECOVERY live publish every book)
      if (const auto r = ref_of.find(b); r != ref_of.end())
        for (const std::size_t i : r->second) {
          if (want[i].seq > s.seq) break;
          w = want[i];
        }
      if (!same(s, w) && wrong++ < 3)
        std::fprintf(stderr, "%s: slot %u odd %d seq %u differs from the lossless book\n", name, s.slot, s.odd, s.seq);
    }
    std::size_t end_bad = 0;
    for (const auto& [b, idx] : ref_of) {
      const Snapshot& w = want[idx.back()];
      const auto it = last.find(b);
      if (it == last.end() || !same(it->second, w) || (it->second.stale && !w.stale)) ++end_bad;
    }
    ok = wrong == 0 && end_bad == 0 && rtl.t->cnt_ev_dropped > 0 && rtl.t->cnt_ev_markers > 0 &&
         rtl.t->cnt_rec_drs > 0 && rtl.t->cnt_rec_recovered > 0 && (rtl.t->rec_live & 1u) && !rtl.stuck;
    if (!ok) {
      std::fprintf(stderr, "%s: dropped %u, markers %u, recovered %u, live %u, wrong snapshots %zu, books ending wrong %zu\n",
                   name, rtl.t->cnt_ev_dropped, rtl.t->cnt_ev_markers, rtl.t->cnt_rec_recovered, rtl.t->rec_live, wrong,
                   end_bad);
      ++g_failures;
    }
    std::printf("      %zu valid snapshots, all equal to the lossless book\n", valid);
  } else {
    // Events were lost. Up to the marker (a DR snapshot) the RTL saw exactly
    // the model's events; afterwards every book that published must be stale.
    std::size_t k = 0;
    while (k < rtl.out.size() && rtl.out[k].op != Op::Dr) ++k;
    const std::vector<Snapshot> got(rtl.out.begin(), rtl.out.begin() + static_cast<std::ptrdiff_t>(k));
    const std::vector<Snapshot> pre(want.begin(), want.begin() + static_cast<std::ptrdiff_t>(std::min(k, want.size())));
    const bool prefix_ok = compare(name, pre, got, false);
    // The marker's snapshots: each book as published before, now stale. After
    // it only a clear (Sequence Reset / DR 1) may make a book valid again.
    std::map<std::uint32_t, Snapshot> last;  // slot*2+odd
    std::size_t bad = 0;
    for (std::size_t i = 0; i < rtl.out.size(); ++i) {
      const Snapshot& s = rtl.out[i];
      const std::uint32_t b = s.slot * 2 + (s.odd ? 1 : 0);
      if (i >= k && s.op == Op::Dr && s.seq == 0 && last.count(b)) {  // marker (seq 0)
        Snapshot p = last[b];
        p.stale = true;
        p.op = s.op;
        p.seq = s.seq;
        p.ch = s.ch;
        p.ts = s.ts;
        bad += !(p == s);
      }
      if (i >= k && !s.stale && s.op != Op::SeqReset && s.op != Op::Dr) ++bad;
      if (i >= k && !s.stale && s.op == Op::Dr && s.seq == 0) ++bad;
      last[b] = s;
    }
    std::size_t valid = 0;
    for (const auto& [b, s] : last) valid += !s.stale;
    ok = prefix_ok && rtl.t->cnt_ev_dropped > 0 && rtl.t->cnt_ev_markers > 0 && valid == 0 && bad == 0 &&
         !rtl.stuck && k > 0 && k < rtl.out.size();
    if (!ok) {
      std::fprintf(stderr, "%s: dropped %u, markers %u, books ending valid %zu, bad snapshots after the marker %zu\n",
                   name, rtl.t->cnt_ev_dropped, rtl.t->cnt_ev_markers, valid, bad);
      ++g_failures;
    }
  }
  report(name, rtl, n, overload ? rtl.out.size() : want.size(), ok,
         !overload ? "identical (but ts)"
                   : (refresh ? "recovered from the refresh channel" : "same until the marker, then stale"));
}

}  // namespace

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);
  bool quick = false;
  for (int i = 1; i < argc; ++i)
    if (std::strcmp(argv[i], "--quick") == 0) quick = true;
  std::printf("tb_omdc_top%s\n", quick ? " (quick)" : "");
  const std::uint64_t msgs = quick ? 15'000 : 60'000;
  {
    tools::OmdcLineConfig lc;
    serial("serial, line A", synth(msgs, 3, lc), 5);
  }
  {
    tools::OmdcLineConfig lc;
    lc.line_b = true;
    lc.drop_a = 0.03;
    lc.drop_b = 0.03;
    lc.drop_both = 0.002;  // real gaps: books go stale
    lc.seed = 9;
    serial("serial, A+B with gaps", synth(msgs, 4, lc), 10);
  }
  {
    tools::OmdcLineConfig lc;
    lc.line_b = true;
    lc.skew_ns = 300;
    lc.drop_a = 0.04;
    lc.drop_b = 0.04;
    lc.seed = 77;
    lc.b_same_framing = true;  // line B repeats line A's packets (the real feed)
    const auto dgs = synth(msgs, 5, lc);
    line_rate("line rate, A+B", dgs, 5, 1);
    line_rate("line rate, A+B, depth 10", dgs, 10, 1);
    // lossless copy: no real gaps, so the books are still valid when the FIFO overflows
    lc.drop_a = lc.drop_b = 0;
    line_rate("overload: engine held", synth(msgs, 5, lc), 5, 1, 50'000);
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
    serial("serial, refresh, real gaps", synth(msgs, 6, lc, rf), 5, true);
    rf.late = 0.3;
    rf.drop = 0.002;
    serial("serial, refresh, late, lossy", synth(msgs, 7, lc, rf), 5, true);
  }
  {
    tools::OmdcLineConfig lc;
    lc.line_b = true;
    lc.skew_ns = 300;
    lc.drop_a = 0.04;
    lc.drop_b = 0.04;
    lc.drop_both = 0.002;
    lc.seed = 78;
    lc.b_same_framing = true;
    RefreshCfg rf;
    rf.on = true;
    line_rate("line rate, refresh, real gaps", synth(msgs, 8, lc, rf), 5, 1, 0, true);
    lc.drop_a = lc.drop_b = lc.drop_both = 0;  // the model's books are the lossless ones
    line_rate("overload, refresh", synth(msgs, 9, lc, rf), 5, 1, 50'000, true);
  }
  if (g_failures) {
    std::printf("tb_omdc_top: %d FAILURE(S)\n", g_failures);
    return 1;
  }
  std::printf("tb_omdc_top: all checks passed\n");
  return 0;
}
