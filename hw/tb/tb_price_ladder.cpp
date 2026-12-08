// tb_price_ladder: hw/rtl/price_ladder.sv against a reference ladder (per
// book side, a map tick -> {qty, count}; a level with count 0 is gone).
//
// The external memory is an AXI4 slave model: random ready on AR / AW / W,
// random read and write-response latencies (responses in order), memory that
// starts with garbage (the ladder must never trust a word it has not
// written behind a set bit), and writes that become visible only when their
// response is sent (a read issued earlier sees the old word). It checks
// every transfer (single beat, 64-bit, inside the region, aligned), that no
// word is read while a write of it is outstanding, and the write count limit.
//
// Commands: updates clustered around a moving centre per book side (so
// words are shared and the cache both hits and misses), deletes of existing
// levels (to count 0), random far ticks, clears, and queries (best level
// worse than a random start, or the best of the side) whose answers are
// checked in order against the reference at the time the query was sent.
// At the end every book side is walked with queries and compared level by
// level, and the counters are checked against the memory model.
//
//   tb_price_ladder [--quick]

#include <verilated.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <deque>
#include <map>
#include <memory>
#include <random>
#include <unordered_map>
#include <vector>

#include "Vprice_ladder.h"

#ifndef TB_BS_W
#define TB_BS_W 5
#endif
#ifndef TB_TB
#define TB_TB 13
#endif
#ifndef TB_MAXW
#define TB_MAXW 4
#endif

namespace {

constexpr int kBsW = TB_BS_W;
constexpr int kTb = TB_TB;
constexpr int kNbs = 1 << kBsW;
constexpr std::uint32_t kTicks = 1u << kTb;
constexpr std::uint64_t kQMask = (1ull << 44) - 1;
constexpr std::uint32_t kCMask = (1u << 20) - 1;
constexpr std::uint64_t kBase = 0x0000004000000000ull;
constexpr std::uint64_t kRegion = ((1ull << (kBsW + kTb)) + (1ull << (kBsW + kTb - 6))) * 8;

struct Lvl {
  std::uint64_t qty = 0;
  std::uint32_t cnt = 0;
};
using Side = std::map<std::uint32_t, Lvl>;

struct Answer {
  bool found = false;
  std::uint32_t tick = 0;
  Lvl l;
};

// Best level strictly worse than start (bids: highest below, asks: lowest above).
Answer query(const Side& s, bool ask, bool all, std::uint32_t start) {
  Answer a;
  if (s.empty()) return a;
  if (ask) {
    auto it = all ? s.begin() : s.upper_bound(start);
    if (it == s.end()) return a;
    a = {true, it->first, it->second};
  } else {
    auto it = all ? s.end() : s.lower_bound(start);
    if (it == s.begin()) return a;
    --it;
    a = {true, it->first, it->second};
  }
  return a;
}

std::uint64_t garbage(std::uint64_t addr) {
  std::uint64_t x = addr * 0x9E3779B97F4A7C15ull;
  x ^= x >> 29;
  return x * 0xBF58476D1CE4E5B9ull;
}

int g_fail = 0;
void fail(const char* what, std::uint64_t a = 0, std::uint64_t b = 0) {
  if (g_fail++ < 10) std::fprintf(stderr, "FAIL: %s (%llu, %llu)\n", what, static_cast<unsigned long long>(a),
                                  static_cast<unsigned long long>(b));
}

}  // namespace

int main(int argc, char** argv) {
  bool quick = false;
  for (int i = 1; i < argc; ++i)
    if (std::strcmp(argv[i], "--quick") == 0) quick = true;
  Verilated::commandArgs(argc, argv);
  auto t = std::make_unique<Vprice_ladder>();
  std::mt19937_64 rng(12345);

  // ---------------------------------------------------------------- memory model
  std::unordered_map<std::uint64_t, std::uint64_t> mem;
  const auto mem_rd = [&](std::uint64_t a) {
    auto it = mem.find(a);
    return it == mem.end() ? garbage(a) : it->second;
  };
  struct Rd {
    std::uint64_t due, data;
  };
  struct Wr {
    std::uint64_t due, addr, data;
    bool err;
  };
  std::deque<Rd> rq;                      // read responses
  std::deque<std::uint64_t> awq;          // write addresses waiting for data
  std::deque<std::uint64_t> wdq;          // write data waiting for an address
  std::deque<Wr> bq;                      // writes waiting for the response
  std::unordered_map<std::uint64_t, int> w_out;   // address -> writes outstanding
  int ar_pct = 70, aw_pct = 70, w_pct = 70;
  std::uint64_t r_lat = 40, b_lat = 40;
  std::uint64_t n_ar = 0, n_b = 0, n_berr = 0;
  std::size_t max_wout = 0, wout = 0;

  // ---------------------------------------------------------------- reference and commands
  std::vector<Side> ref(kNbs);
  std::vector<std::uint32_t> centre(kNbs);
  for (auto& c : centre) c = static_cast<std::uint32_t>(rng() % kTicks);
  std::deque<Answer> want;               // query answers in order
  std::uint64_t cycle = 0, n_upd = 0, n_qry = 0, n_clr = 0, n_rsp = 0;

  struct Cmd {
    int op = 0;
    std::uint32_t bs = 0, tick = 0;
    bool all = false;
    bool abs = false;  // UPDATE: dq / dc are the new value
    std::uint64_t dq = 0;
    std::uint32_t dc = 0;
  };
  bool have = false;
  std::uint64_t waiting_since = 0;  // cycle the pending command was first offered
  Cmd cur;
  int v_pct = 60;

  // A command, applied to the reference when it is accepted.
  const auto make_cmd = [&](int qry_pct, int clr_permille) {
    Cmd c;
    c.bs = static_cast<std::uint32_t>(rng() % kNbs);
    Side& s = ref[c.bs];
    const int r = static_cast<int>(rng() % 1000);
    if (r < clr_permille) {
      c.op = 2;
    } else if (r < clr_permille + qry_pct * 10) {
      c.op = 1;
      c.all = rng() % 4 == 0;
      c.tick = rng() % 3 == 0 ? static_cast<std::uint32_t>(rng() % kTicks)
                              : (centre[c.bs] + static_cast<std::uint32_t>(rng() % 200) - 100) & (kTicks - 1);
    } else {
      c.op = 0;
      if (!s.empty() && rng() % 100 < 45) {
        // change or remove an existing level
        auto it = s.begin();
        std::advance(it, static_cast<long>(rng() % s.size()));
        c.tick = it->first;
        if (rng() % 3 == 0 || it->second.cnt == 1) {
          c.dq = (0 - it->second.qty) & kQMask;  // the level's whole quantity
          c.dc = (0 - it->second.cnt) & kCMask;
        } else {
          c.dq = (0 - (rng() % 1000)) & kQMask;
          c.dc = (0 - 1u) & kCMask;
        }
      } else {
        if (rng() % 50 == 0) centre[c.bs] = static_cast<std::uint32_t>(rng() % kTicks);
        c.tick = rng() % 20 == 0 ? static_cast<std::uint32_t>(rng() % kTicks)
                                 : (centre[c.bs] + static_cast<std::uint32_t>(rng() % 160) - 80) & (kTicks - 1);
        c.dq = 1 + rng() % 100000;
        if (rng() % 200 == 0) c.dq = kQMask - rng() % 1000;  // wraps
        c.dc = 1;
      }
      // Half the updates carry the new value instead (as the book engine
      // sends them for levels it knows): no read of the ladder entry.
      if (rng() % 2 == 0) {
        const Lvl l = s.count(c.tick) ? s[c.tick] : Lvl{};
        c.abs = true;
        c.dq = (l.qty + c.dq) & kQMask;
        c.dc = (l.cnt + c.dc) & kCMask;
      }
    }
    return c;
  };
  const auto apply = [&](const Cmd& c) {
    if (c.op == 2) {
      ref[c.bs & ~1u].clear();
      ref[c.bs | 1u].clear();
      ++n_clr;
    } else if (c.op == 1) {
      want.push_back(query(ref[c.bs], c.bs & 1, c.all, c.tick));
      ++n_qry;
    } else {
      Side& s = ref[c.bs];
      Lvl l = s.count(c.tick) ? s[c.tick] : Lvl{};
      l.qty = c.abs ? c.dq : (l.qty + c.dq) & kQMask;
      l.cnt = c.abs ? c.dc : (l.cnt + c.dc) & kCMask;
      if (l.cnt == 0) s.erase(c.tick);
      else s[c.tick] = l;
      ++n_upd;
    }
  };

  // ---------------------------------------------------------------- one cycle
  const auto step = [&]() {
    // inputs before the edge
    t->cmd_valid = have;
    if (have) {
      t->cmd_op = static_cast<std::uint8_t>(cur.op);
      t->cmd_bs = cur.bs;
      t->cmd_tick = cur.tick;
      t->cmd_all = cur.all;
      t->cmd_dq = cur.dq;
      t->cmd_dc = cur.dc;
      t->cmd_abs = cur.abs;
    }
    const bool r_now = !rq.empty() && rq.front().due <= cycle;
    t->m_rvalid = r_now;
    t->m_rdata = r_now ? rq.front().data : 0;
    t->m_rresp = 0;
    t->m_rlast = 1;
    const bool b_now = !bq.empty() && bq.front().due <= cycle;
    t->m_bvalid = b_now;
    t->m_bresp = b_now && bq.front().err ? 2 : 0;
    t->m_arready = static_cast<int>(rng() % 100) < ar_pct;
    t->m_awready = static_cast<int>(rng() % 100) < aw_pct;
    t->m_wready = static_cast<int>(rng() % 100) < w_pct;
    t->clk = 0;
    t->eval();
    // handshakes
    if (t->cmd_valid && t->cmd_ready) {
      apply(cur);
      have = false;
    }
    // Watchdog: a command not taken for a million cycles means the ladder
    // hangs (even the slowest memory phase takes a few thousand): stop at
    // once instead of running into the phase limits.
    if (!have || t->cmd_ready) {
      waiting_since = cycle;
    } else if (cycle - waiting_since > 1'000'000) {
      fail("hang: command not taken for 1M cycles", cycle, n_rsp);
      std::printf("tb_price_ladder: hang after %llu cycles: FAIL\n", static_cast<unsigned long long>(cycle));
      std::exit(1);
    }
    if (t->rsp_valid) {
      ++n_rsp;
      if (want.empty()) {
        fail("answer without a query");
      } else {
        const Answer w = want.front();
        want.pop_front();
        const bool same = t->rsp_found == w.found &&
                          (!w.found || (t->rsp_tick == w.tick && t->rsp_qty == w.l.qty && t->rsp_cnt == w.l.cnt));
        if (!same) {
          fail("query answer (found, tick)", t->rsp_found, t->rsp_tick);
          if (g_fail < 10)
            std::fprintf(stderr, "  want found %d tick %u qty %llu cnt %u, got qty %llu cnt %u\n", w.found, w.tick,
                         static_cast<unsigned long long>(w.l.qty), w.l.cnt,
                         static_cast<unsigned long long>(t->rsp_qty), t->rsp_cnt);
        }
      }
    }
    const auto check_addr = [&](std::uint64_t a, int len, int size, int burst) {
      if (len != 0 || size != 3 || burst != 1) fail("transfer shape", static_cast<std::uint64_t>(len), static_cast<std::uint64_t>(size));
      if (a % 8 != 0 || a < kBase || a >= kBase + kRegion) fail("address outside the region", a);
    };
    if (t->m_arvalid && t->m_arready) {
      check_addr(t->m_araddr, t->m_arlen, t->m_arsize, t->m_arburst);
      if (w_out.count(t->m_araddr) && w_out[t->m_araddr] > 0) fail("read of a word with a write outstanding", t->m_araddr);
      rq.push_back({cycle + 1 + rng() % (2 * r_lat), mem_rd(t->m_araddr)});
      ++n_ar;
    }
    if (r_now && t->m_rready) rq.pop_front();
    if (t->m_awvalid && t->m_awready) {
      check_addr(t->m_awaddr, t->m_awlen, t->m_awsize, t->m_awburst);
      awq.push_back(t->m_awaddr);
      ++w_out[t->m_awaddr];
      ++wout;
      max_wout = std::max(max_wout, wout);
    }
    if (t->m_wvalid && t->m_wready) {
      if (t->m_wstrb != 0xFF || !t->m_wlast) fail("WSTRB / WLAST", t->m_wstrb, t->m_wlast);
      wdq.push_back(t->m_wdata);
    }
    while (!awq.empty() && !wdq.empty()) {
      bq.push_back({cycle + 1 + rng() % (2 * b_lat), awq.front(), wdq.front(), rng() % 64 == 0});
      awq.pop_front();
      wdq.pop_front();
    }
    if (b_now && t->m_bready) {
      const Wr& w = bq.front();
      mem[w.addr] = w.data;  // visible from now on
      --w_out[w.addr];
      --wout;
      ++n_b;
      n_berr += w.err;
      bq.pop_front();
    }
    if (wout > TB_MAXW) fail("too many writes outstanding", wout);
    t->clk = 1;
    t->eval();
    ++cycle;
  };

  t->rst = 1;
  t->cfg_base = kBase;
  t->cmd_valid = 0;
  for (int i = 0; i < 4; ++i) {
    t->clk = 0;
    t->eval();
    t->clk = 1;
    t->eval();
  }
  t->rst = 0;
  for (int i = 0; i < (1 << kBsW) + 10 && !t->ready; ++i) step();
  if (!t->ready) fail("not ready after the L1 initialization");

  // ---------------------------------------------------------------- phases
  const std::uint64_t n_cmds = quick ? 30000 : 400000;
  const auto run = [&](std::uint64_t n, int qry_pct, int clr_permille) {
    const std::uint64_t limit = cycle + 2000 * n + 100000;
    std::uint64_t sent = 0;
    while (sent < n && cycle < limit) {
      if (!have && static_cast<int>(rng() % 100) < v_pct) {
        cur = make_cmd(qry_pct, clr_permille);
        have = true;
        ++sent;
      }
      step();
    }
    while (have && cycle < limit) step();
    if (have) fail("commands no longer taken", sent, n);
  };
  const auto drain = [&]() {
    for (int i = 0; i < 200000 && !(t->idle && want.empty() && bq.empty() && rq.empty()); ++i) step();
    if (!t->idle || !want.empty()) fail("not idle after the drain", t->idle, want.size());
  };

  // 1. random everything, slow memory
  run(n_cmds / 3, 15, 3);
  // 2. fast memory, always ready, back-to-back commands
  ar_pct = aw_pct = w_pct = 100;
  r_lat = b_lat = 2;
  v_pct = 100;
  run(n_cmds / 3, 10, 2);
  // 3. very slow memory with stalls (write limit reached), many queries
  ar_pct = aw_pct = w_pct = 40;
  r_lat = b_lat = 150;
  v_pct = 80;
  run(n_cmds / 3, 30, 1);
  drain();

  // final walk of every book side with queries
  std::uint64_t levels = 0;
  for (std::uint32_t bs = 0; bs < kNbs; ++bs) {
    const bool ask = bs & 1;
    bool all = true;
    std::uint32_t start = 0;
    for (;;) {
      cur = {1, bs, start, all, 0, 0};
      have = true;
      const std::size_t before = n_rsp;
      while (have) step();
      for (int i = 0; i < 100000 && n_rsp == before; ++i) step();
      if (n_rsp == before) {
        fail("walk: no answer", bs);
        break;
      }
      const Answer a = query(ref[bs], ask, all, start);
      if (!a.found) break;
      ++levels;
      all = false;
      start = a.tick;
    }
  }
  drain();
  if (t->cnt_reads != n_ar) fail("cnt_reads", t->cnt_reads, n_ar);
  if (t->cnt_writes != n_b) fail("cnt_writes", t->cnt_writes, n_b);
  if (t->cnt_errors != n_berr) fail("cnt_errors", t->cnt_errors, n_berr);
  if (max_wout != TB_MAXW) fail("write limit never reached", max_wout, TB_MAXW);
  if (n_berr == 0) fail("no error responses injected");

  std::printf("tb_price_ladder: %d book sides, %u ticks, %llu updates, %llu queries, %llu clears, %llu levels walked, "
              "%llu reads, %llu writes, %llu cycles (%.1f per command): %s\n",
              kNbs, kTicks, static_cast<unsigned long long>(n_upd), static_cast<unsigned long long>(n_qry),
              static_cast<unsigned long long>(n_clr), static_cast<unsigned long long>(levels),
              static_cast<unsigned long long>(n_ar), static_cast<unsigned long long>(n_b),
              static_cast<unsigned long long>(cycle),
              static_cast<double>(cycle) / static_cast<double>(n_upd + n_qry + n_clr), g_fail ? "FAIL" : "ok");
  t->final();
  return g_fail ? 1 : 0;
}
