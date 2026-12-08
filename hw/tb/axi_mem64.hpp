#pragma once
// AXI4 slave model of the price ladder's external memory (64-bit, single-beat
// transfers), for the testbenches of every module that contains price_ladder
// (its m_lad_* ports). Random ready signals and response latencies
// (responses in order), memory that starts with garbage, and writes that
// become visible only with their response (a read issued earlier returns the
// old word). Checks: single-beat 64-bit INCR transfers, 8-byte aligned,
// inside [base, base + size), no read of a word while a write of it is
// outstanding. Use per cycle: drive(t) before the falling-edge eval,
// sample(t) after it (before the rising edge).

#include <cstdint>
#include <cstdio>
#include <deque>
#include <random>
#include <unordered_map>

namespace obl::tb {

struct AxiMem64 {
  std::uint64_t base = 0, size = ~0ull;
  int ar_pct = 80, aw_pct = 80, w_pct = 80;   // ready probabilities
  std::uint64_t r_lat = 30, b_lat = 30;       // mean latencies in cycles (uniform 1 .. 2 * mean)
  std::uint64_t reads = 0, writes = 0, errors = 0;
  std::size_t max_out_writes = 0;

  explicit AxiMem64(std::uint64_t seed = 1) : rng_(seed) {}

  template <class T>
  void drive(T& t) {
    const bool r_now = !rq_.empty() && rq_.front().due <= cycle_;
    t.m_lad_rvalid = r_now;
    t.m_lad_rdata = r_now ? rq_.front().data : 0;
    t.m_lad_rresp = 0;
    t.m_lad_rlast = 1;
    const bool b_now = !bq_.empty() && bq_.front().due <= cycle_;
    t.m_lad_bvalid = b_now;
    t.m_lad_bresp = 0;
    t.m_lad_arready = pct(ar_pct);
    t.m_lad_awready = pct(aw_pct);
    t.m_lad_wready = pct(w_pct);
  }

  template <class T>
  void sample(const T& t) {
    if (t.m_lad_arvalid && t.m_lad_arready) {
      check(t.m_lad_araddr, t.m_lad_arlen, t.m_lad_arsize, t.m_lad_arburst);
      auto it = wout_.find(t.m_lad_araddr);
      if (it != wout_.end() && it->second > 0) err("read of a word with a write outstanding", t.m_lad_araddr);
      rq_.push_back({cycle_ + lat(r_lat), read(t.m_lad_araddr)});
      ++reads;
    }
    if (t.m_lad_rvalid && t.m_lad_rready) rq_.pop_front();
    if (t.m_lad_awvalid && t.m_lad_awready) {
      check(t.m_lad_awaddr, t.m_lad_awlen, t.m_lad_awsize, t.m_lad_awburst);
      awq_.push_back(t.m_lad_awaddr);
      ++wout_[t.m_lad_awaddr];
      ++nwout_;
      if (nwout_ > max_out_writes) max_out_writes = nwout_;
    }
    if (t.m_lad_wvalid && t.m_lad_wready) {
      if (t.m_lad_wstrb != 0xFF || !t.m_lad_wlast) err("WSTRB / WLAST", t.m_lad_wstrb);
      wdq_.push_back(t.m_lad_wdata);
    }
    while (!awq_.empty() && !wdq_.empty()) {
      bq_.push_back({cycle_ + lat(b_lat), awq_.front(), wdq_.front()});
      awq_.pop_front();
      wdq_.pop_front();
    }
    if (t.m_lad_bvalid && t.m_lad_bready) {
      const Wr& w = bq_.front();
      mem_[w.addr] = w.data;
      --wout_[w.addr];
      --nwout_;
      ++writes;
      bq_.pop_front();
    }
    ++cycle_;
  }

  bool quiet() const { return rq_.empty() && bq_.empty() && awq_.empty() && wdq_.empty(); }
  std::uint64_t read(std::uint64_t a) const {
    auto it = mem_.find(a);
    if (it != mem_.end()) return it->second;
    std::uint64_t x = a * 0x9E3779B97F4A7C15ull;  // garbage until written
    x ^= x >> 29;
    return x * 0xBF58476D1CE4E5B9ull;
  }

 private:
  struct Rd {
    std::uint64_t due, data;
  };
  struct Wr {
    std::uint64_t due, addr, data;
  };
  bool pct(int p) { return static_cast<int>(rng_() % 100) < p; }
  std::uint64_t lat(std::uint64_t mean) { return 1 + rng_() % (2 * mean); }
  void check(std::uint64_t a, unsigned len, unsigned sz, unsigned burst) {
    if (len != 0 || sz != 3 || burst != 1) err("transfer shape", len);
    if (a % 8 != 0 || a < base || a - base >= size) err("address outside the region", a);
  }
  void err(const char* what, std::uint64_t v) {
    if (errors++ < 5) std::fprintf(stderr, "axi_mem64: %s (0x%llx)\n", what, static_cast<unsigned long long>(v));
  }

  std::mt19937_64 rng_;
  std::uint64_t cycle_ = 0;
  std::unordered_map<std::uint64_t, std::uint64_t> mem_;
  std::deque<Rd> rq_;
  std::deque<std::uint64_t> awq_, wdq_;
  std::deque<Wr> bq_;
  std::unordered_map<std::uint64_t, int> wout_;
  std::size_t nwout_ = 0;
};

}  // namespace obl::tb
