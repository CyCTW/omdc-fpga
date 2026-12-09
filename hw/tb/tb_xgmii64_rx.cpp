// tb_xgmii64_rx: the PCS-only receive path (hw/rtl/xgmii_gear.sv: xgmii_gear
// then xgmii_rx) with two independent clocks.
//
// A 64-bit XGMII stream (156.25 MHz, a word every cycle, idles between frames)
// carries frames of 1–1600 bytes with /S/ in lane 0 or lane 4, /T/ in any
// lane, mostly a correct FCS; some with a wrong FCS, some cut by an /E/ in a
// random lane. The core-clock output is collected frame by frame (bytes up to
// keep, err on the terminator) and compared with the frames sent:
//   - core clock exactly twice rx_mii_clk (one source; random phase), and
//     322.27 MHz: every frame comes out exactly (bytes, err = FCS wrong; a cut
//     frame as its whole half-words before the /E/ with err, or nothing if the
//     /E/ is in its first half-word), err_cnt / drop_cnt match, w_ovf never;
//     the latency from the edge writing a frame's first byte to its first beat
//     is printed;
//   - core clock 0.05% slower than twice rx_mii_clk: the FIFO overflows
//     (w_ovf); every frame that comes out without err is a frame sent with a
//     correct FCS, in order, and every frame ends with a last beat.
//
//   tb_xgmii64_rx [--quick]

#include <verilated.h>

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <random>
#include <vector>

#include "Vxgmii64_rx.h"

namespace {

uint32_t crc32(const uint8_t* p, size_t n) {
  uint32_t r = 0xFFFFFFFFu;
  for (size_t i = 0; i < n; ++i) {
    r ^= p[i];
    for (int b = 0; b < 8; ++b) r = (r >> 1) ^ (0xEDB88320u & (0u - (r & 1u)));
  }
  return ~r;
}

struct Frame {
  std::vector<uint8_t> bytes;
  bool err;
};

struct Stream {
  std::vector<uint8_t> b;   // one entry per lane on the wire
  std::vector<uint8_t> c;   // control flag per lane
  std::vector<Frame> want;  // expected output frames
  std::vector<bool> good;   // per want: sent with a correct FCS and no /E/
  std::vector<size_t> first;  // per want: lane index of its first frame byte
  uint64_t drops = 0, errs = 0;
  void put(uint8_t byte, bool ctl) {
    b.push_back(byte);
    c.push_back(ctl);
  }
  void idle_to(size_t align) {
    while (b.size() % align) put(0x07, true);
  }
};

Stream build(uint64_t seed, unsigned nframes) {
  std::mt19937_64 rng(seed);
  Stream s;
  for (int i = 0; i < 16; ++i) s.put(0x07, true);
  for (unsigned f = 0; f < nframes; ++f) {
    // idles, then /S/ at lane 0 or 4
    unsigned ipg = 1 + static_cast<unsigned>(rng() % 12);
    for (unsigned i = 0; i < ipg; ++i) s.put(0x07, true);
    s.idle_to(4);
    if (rng() % 2)
      for (int i = 0; i < 4; ++i) s.put(0x07, true);   // the other half of the word
    s.put(0xFB, true);
    for (int i = 0; i < 6; ++i) s.put(0x55, false);
    s.put(0xD5, false);
    const size_t first_byte = s.b.size();
    size_t len = 1 + rng() % 1600;
    std::vector<uint8_t> fb(len);
    for (auto& x : fb) x = static_cast<uint8_t>(rng());
    if (len >= 4) {
      uint32_t fcs = crc32(fb.data(), len - 4);
      for (int i = 0; i < 4; ++i) fb[len - 4 + i] = static_cast<uint8_t>(fcs >> (8 * i));
    }
    unsigned v = static_cast<unsigned>(rng() % 100);
    if (v < 8) fb[rng() % len] ^= static_cast<uint8_t>(1 + rng() % 255);
    bool fcs_ok = len >= 4 && crc32(fb.data(), len - 4) ==
                                  (uint32_t(fb[len - 4]) | uint32_t(fb[len - 3]) << 8 |
                                   uint32_t(fb[len - 2]) << 16 | uint32_t(fb[len - 1]) << 24);
    if (v >= 8 && v < 16 && len > 0) {
      size_t p = rng() % len;   // /E/ at frame byte p
      for (size_t i = 0; i < p; ++i) s.put(fb[i], false);
      s.put(0xFE, true);
      size_t whole = p / 4;   // half-words of frame bytes before the one with /E/
      if (whole == 0) {
        ++s.drops;
      } else {
        s.want.push_back({std::vector<uint8_t>(fb.begin(), fb.begin() + static_cast<long>(4 * whole)), true});
        s.good.push_back(false);
        s.first.push_back(first_byte);
        ++s.errs;
      }
      s.idle_to(4);
      continue;
    }
    for (uint8_t x : fb) s.put(x, false);
    s.put(0xFD, true);
    s.want.push_back({fb, !fcs_ok});
    s.good.push_back(fcs_ok);
    s.first.push_back(first_byte);
    if (!fcs_ok) ++s.errs;
  }
  for (int i = 0; i < 64; ++i) s.put(0x07, true);
  s.idle_to(8);
  return s;
}

// period_r in ps; rx_mii_clk is 6400 ps. mode 0: exact, 1: overflow expected
int run(const char* name, uint64_t seed, unsigned nframes, uint64_t period_r, uint64_t phase_r, bool overflow) {
  Stream s = build(seed, nframes);
  auto m = std::make_unique<Vxgmii64_rx>();
  const uint64_t period_w = 6400;
  uint64_t tw = 0, tr = phase_r;
  size_t wi = 0;                       // next 64-bit word
  const size_t nwords = s.b.size() / 8;
  std::vector<Frame> got;
  Frame cur{{}, false};
  std::vector<uint64_t> wtime(nwords, 0);   // time of the edge that wrote each word
  uint64_t lat_min = ~0ull, lat_max = 0;    // first frame byte written -> first beat out (ps)
  uint64_t ovf = 0, wcyc = 0;
  long failures = 0;
  m->mii_clk = 0;
  m->clk = 0;
  m->mii_rst = 1;
  m->rst = 1;
  m->mii_d = 0x0707070707070707ull;
  m->mii_c = 0xFF;
  m->eval();
  while (wi < nwords || wcyc < nwords + 200) {
    bool w_edge = tw <= tr, r_edge = tr <= tw;
    if (w_edge) {
      if (wcyc == 8) m->mii_rst = 0;
      if (!m->mii_rst && wi < nwords) {
        uint64_t d = 0;
        uint8_t c = 0;
        for (int k = 0; k < 8; ++k) {
          d |= uint64_t(s.b[8 * wi + static_cast<size_t>(k)]) << (8 * k);
          c |= static_cast<uint8_t>(s.c[8 * wi + static_cast<size_t>(k)] << k);
        }
        m->mii_d = d;
        m->mii_c = c;
        wtime[wi] = tw;
        ++wi;
      } else {
        m->mii_d = 0x0707070707070707ull;
        m->mii_c = 0xFF;
      }
      m->mii_clk = 1;
      ++wcyc;
    }
    if (r_edge) {
      if (tr >= 16 * 3200) m->rst = 0;
      m->clk = 1;
    }
    m->eval();
    if (w_edge) ovf += m->mii_ovf;
    if (r_edge && m->m_valid && cur.bytes.empty() && !m->m_last && got.size() < s.first.size()) {
      const uint64_t lat = tr - wtime[s.first[got.size()] / 8];
      lat_min = std::min(lat_min, lat);
      lat_max = std::max(lat_max, lat);
    }
    if (r_edge && m->m_valid) {
      for (int k = 0; k < 4; ++k)
        if (m->m_keep >> k & 1) cur.bytes.push_back(static_cast<uint8_t>(m->m_data >> (8 * k)));
      if (m->m_last) {
        if (m->m_keep != 0 || m->m_data != 0) {
          if (failures++ < 5) std::printf("FAIL %s: terminator with data\n", name);
        }
        cur.err = m->m_err;
        got.push_back(cur);
        cur = {{}, false};
      }
    }
    m->mii_clk = 0;
    m->clk = 0;
    m->eval();
    if (w_edge) tw += period_w;
    if (r_edge) tr += period_r;
  }
  if (!cur.bytes.empty()) {
    ++failures;
    std::printf("FAIL %s: a frame without its last beat at the end\n", name);
  }
  if (!overflow) {
    if (ovf) {
      ++failures;
      std::printf("FAIL %s: %llu words discarded\n", name, static_cast<unsigned long long>(ovf));
    }
    if (got.size() != s.want.size()) {
      ++failures;
      std::printf("FAIL %s: %zu frames out, %zu expected\n", name, got.size(), s.want.size());
    }
    for (size_t i = 0; i < got.size() && i < s.want.size(); ++i) {
      if (got[i].bytes != s.want[i].bytes || got[i].err != s.want[i].err) {
        if (failures++ < 5)
          std::printf("FAIL %s: frame %zu differs (%zu bytes err %d, expected %zu bytes err %d)\n", name, i,
                      got[i].bytes.size(), got[i].err, s.want[i].bytes.size(), s.want[i].err);
      }
    }
    if (m->err_cnt != s.errs || m->drop_cnt != s.drops) {
      ++failures;
      std::printf("FAIL %s: err_cnt %u drop_cnt %u, expected %llu %llu\n", name, m->err_cnt, m->drop_cnt,
                  static_cast<unsigned long long>(s.errs), static_cast<unsigned long long>(s.drops));
    }
  } else {
    if (!ovf) {
      ++failures;
      std::printf("FAIL %s: no overflow with a slow core clock\n", name);
    }
    // frames without err: correct-FCS frames that were sent, in order
    size_t j = 0;
    size_t clean = 0;
    for (const Frame& g : got) {
      if (g.err) continue;
      ++clean;
      while (j < s.want.size() && !(s.good[j] && s.want[j].bytes == g.bytes)) ++j;
      if (j == s.want.size()) {
        if (failures++ < 5) std::printf("FAIL %s: a frame without err that was not sent (or out of order)\n", name);
        break;
      }
      ++j;
    }
    std::printf("  (%llu words discarded, %zu of %zu frames out without err)\n",
                static_cast<unsigned long long>(ovf), clean, s.want.size());
  }
  if (!overflow)
    std::printf("  first frame byte written -> its beat out of xgmii_rx: %.2f .. %.2f core clock cycles\n",
                double(lat_min) / double(period_r), double(lat_max) / double(period_r));
  std::printf("%-44s %zu frames, %zu out: %s\n", name, s.want.size(), got.size(), failures ? "FAIL" : "ok");
  m->final();
  return failures ? 1 : 0;
}

}  // namespace

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);
  bool quick = argc > 1 && std::strcmp(argv[1], "--quick") == 0;
  unsigned n = quick ? 1500 : 8000;
  int bad = 0;
  bad += run("core clock 2 x rx_mii_clk, phase 0", 1, n, 3200, 0, false);
  bad += run("core clock 2 x rx_mii_clk, phase 1.1 ns", 2, n, 3200, 1100, false);
  bad += run("core clock 2 x rx_mii_clk, coincident edges", 3, n, 3200, 6400, false);
  bad += run("core clock 322.27 MHz", 4, n, 3103, 777, false);
  bad += run("core clock 0.05% slower than 2 x rx_mii_clk", 5, n, 3202, 300, true);
  std::printf("%s\n", bad ? "FAILED" : "PASSED");
  return bad ? 1 : 0;
}
