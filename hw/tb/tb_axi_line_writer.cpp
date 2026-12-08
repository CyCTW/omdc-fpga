// tb_axi_line_writer: hw/rtl/axi_line_writer.sv against an AXI4 slave model
// with random AW / W ready, write responses after a random delay (in order)
// and occasional error responses. Random lines with random wl_valid go in;
// checked:
//   - the bursts are the lines in order: address, AWLEN / AWSIZE / AWBURST,
//     the beats reassemble the line, WLAST on the last beat only, full strobes;
//   - no W beat of a line before its AW;
//   - never more than MAX_OUT bursts without a write response;
//   - cnt_lines / cnt_errors equal the responses and error responses sent;
//   - wl_ready depends only on registers (it does not change with the AXI
//     ready inputs within a cycle);
//   - everything is delivered and the writer goes idle.
//
//   tb_axi_line_writer [--quick]      (DW and MAX_OUT set by CMake: TB_DW, TB_MAX_OUT)

#include <verilated.h>

#include <cstdio>
#include <cstring>
#include <deque>
#include <memory>
#include <random>
#include <type_traits>
#include <vector>

#include "Vaxi_line_writer.h"

#ifndef TB_DW
#define TB_DW 512
#endif
#ifndef TB_MAX_OUT
#define TB_MAX_OUT 16
#endif

namespace {

constexpr int kDw = TB_DW;
constexpr int kBeats = 512 / kDw;
constexpr int kWords = kDw / 32;   // 32-bit words per beat

struct LineIn {
  std::uint64_t addr;
  std::uint32_t w[16];
};

template <typename T>
std::uint32_t word(const T& v, int i) {
  if constexpr (std::is_integral_v<T>)
    return static_cast<std::uint32_t>(static_cast<std::uint64_t>(v) >> (32 * i));
  else
    return v[static_cast<std::size_t>(i)];
}

}  // namespace

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);
  bool quick = false;
  for (int i = 1; i < argc; ++i)
    if (std::strcmp(argv[i], "--quick") == 0) quick = true;
  const std::size_t n_lines = quick ? 20'000 : 300'000;

  auto ctx = std::make_unique<VerilatedContext>();
  auto t = std::make_unique<Vaxi_line_writer>(ctx.get());
  std::mt19937_64 rng(5);
  std::uint64_t cycle = 0;
  std::size_t bad = 0;
  const auto fail = [&](const char* what, std::uint64_t a = 0, std::uint64_t b = 0) {
    if (bad++ < 20)
      std::printf("FAIL @%llu: %s (%llu, %llu)\n", static_cast<unsigned long long>(cycle), what,
                  static_cast<unsigned long long>(a), static_cast<unsigned long long>(b));
  };

  std::vector<LineIn> lines(n_lines);
  for (auto& l : lines) {
    l.addr = (rng() & 0x0000FFFFFFFFFFC0ull);
    for (auto& w : l.w) w = static_cast<std::uint32_t>(rng());
  }
  std::size_t next_in = 0;       // next line to offer
  std::size_t aw_seen = 0;       // AW handshakes
  std::size_t w_line = 0, w_beat = 0;
  std::deque<std::pair<std::uint64_t, bool>> resp;  // (cycle due, error) in order
  std::size_t b_sent = 0, b_err = 0, max_out = 0;

  int aw_pct = 70, w_pct = 70, v_pct = 80;
  std::uint64_t b_delay = 20;
  bool offer = false;
  const auto step = [&]() {
    // Inputs.
    if (!offer && next_in < n_lines && static_cast<int>(rng() % 100) < v_pct) offer = true;
    t->wl_valid = offer;
    if (offer) {
      t->wl_addr = lines[next_in].addr;
      for (int i = 0; i < 16; ++i) t->wl_data[static_cast<std::size_t>(i)] = lines[next_in].w[i];
    }
    const bool resp_now = !resp.empty() && resp.front().first <= cycle;
    t->m_bvalid = resp_now;
    t->m_bresp = resp_now && resp.front().second ? 2 : 0;
    // wl_ready must not depend on the ready inputs in the same cycle.
    t->m_awready = 0;
    t->m_wready = 0;
    t->clk = 0;
    t->eval();
    const bool rdy0 = t->wl_ready;
    t->m_awready = static_cast<int>(rng() % 100) < aw_pct;
    t->m_wready = static_cast<int>(rng() % 100) < w_pct;
    t->eval();
    if (t->wl_ready != rdy0) fail("wl_ready follows an AXI ready input");

    // Handshakes, sampled before the edge.
    if (t->wl_valid && t->wl_ready) {
      ++next_in;
      offer = false;
    }
    if (t->m_awvalid && t->m_awready) {
      if (aw_seen >= n_lines) {
        fail("extra AW");
      } else {
        if (t->m_awaddr != lines[aw_seen].addr) fail("AW address", t->m_awaddr, lines[aw_seen].addr);
        if (t->m_awlen != kBeats - 1) fail("AWLEN", t->m_awlen);
        if ((1u << t->m_awsize) != kDw / 8) fail("AWSIZE", t->m_awsize);
        if (t->m_awburst != 1) fail("AWBURST", t->m_awburst);
      }
      ++aw_seen;
      resp.push_back({~0ull, false});  // due time set when the burst's last beat arrives
    }
    if (t->m_wvalid && t->m_wready) {
      if (w_line >= aw_seen - (t->m_awvalid && t->m_awready ? 1 : 0)) fail("W beat before its AW", w_line, aw_seen);
      if (w_line < n_lines) {
        for (int k = 0; k < kWords; ++k)
          if (word(t->m_wdata, k) != lines[w_line].w[w_beat * kWords + static_cast<std::size_t>(k)])
            fail("W data", w_line, w_beat);
        bool strb_full = true;
        for (int k = 0; k < kDw / 8; ++k)
          if (!((word(t->m_wstrb, k / 32) >> (k % 32)) & 1)) strb_full = false;
        if (!strb_full) fail("WSTRB");
      }
      const bool last = static_cast<int>(w_beat) == kBeats - 1;
      if (t->m_wlast != last) fail("WLAST", w_line, w_beat);
      if (last) {
        // Write response for this burst after a random delay.
        const std::size_t done_before = b_sent;
        const std::size_t idx = w_line - done_before;  // queue position of this burst
        if (idx < resp.size()) resp[idx] = {cycle + 1 + rng() % b_delay, (rng() % 50) == 0};
        ++w_line;
        w_beat = 0;
      } else {
        ++w_beat;
      }
    }
    if (resp_now) {
      // In order: the head is due only once its last beat arrived.
      if (resp.front().second) ++b_err;
      resp.pop_front();
      ++b_sent;
    }
    const std::size_t outstanding = aw_seen - b_sent;
    if (outstanding > max_out) max_out = outstanding;
    if (outstanding > TB_MAX_OUT) fail("too many bursts outstanding", outstanding);
    t->clk = 1;
    t->eval();
    ++cycle;
  };

  t->rst = 1;
  t->wl_valid = 0;
  t->m_awready = t->m_wready = t->m_bvalid = 0;
  for (int i = 0; i < 4; ++i) {
    t->clk = 0;
    t->eval();
    t->clk = 1;
    t->eval();
  }
  t->rst = 0;
  // Phases: random everything; slow responses (outstanding limit); all ready.
  // A writer that stops taking lines is a failure, not a hang.
  const std::uint64_t limit = 400 * n_lines;
  const auto run_to = [&](std::size_t n) {
    while (next_in < n && cycle < limit) step();
    if (next_in < n) fail("writer stopped taking lines", next_in, n);
  };
  const std::size_t third = n_lines / 3;
  run_to(third);
  b_delay = 400;
  run_to(2 * third);
  b_delay = 3;
  aw_pct = w_pct = v_pct = 100;
  run_to(n_lines);
  for (int i = 0; i < 5000 && !(t->idle && resp.empty()); ++i) step();
  for (int i = 0; i < 4; ++i) step();
  if (!t->idle) fail("not idle at the end");
  if (aw_seen != n_lines || w_line != n_lines || b_sent != n_lines)
    fail("lines delivered", aw_seen, w_line);
  if (t->cnt_lines != b_sent) fail("cnt_lines", t->cnt_lines, b_sent);
  if (t->cnt_errors != b_err) fail("cnt_errors", t->cnt_errors, b_err);
  if (max_out != TB_MAX_OUT) fail("outstanding limit never reached", max_out, TB_MAX_OUT);

  std::printf("tb_axi_line_writer: DW %d (%d beats/line), %zu lines, %zu error responses, %zu bursts outstanding at most, "
              "%llu cycles: %s\n",
              kDw, kBeats, n_lines, b_err, max_out, static_cast<unsigned long long>(cycle), bad ? "FAIL" : "ok");
  t->final();
  return bad ? 1 : 0;
}
