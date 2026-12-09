// tb_xgmii_rx: hw/rtl/xgmii_rx.sv, cycle exact.
//
// A random XGMII word stream is generated together with what the module must
// put out and when, from the role of each word as the generator built it (not
// from a second copy of the module's state machine):
//   - frames of 0–1600 bytes (random data, a correct FCS on most), /T/ in any
//     lane, 0–3 idle words after /T/ (0 = the next /S/ in the next word, below
//     the legal gap, which the module must still handle), sometimes long gaps;
//   - frames with a wrong FCS (one byte flipped): all beats, terminator err;
//   - an /E/ (FE) in a random lane of a random word of frame bytes: the words
//     before it leave, then a terminator with err; nothing at all if it is the
//     first word (counted in drop_cnt);
//   - a new /S/ in place of a word of frame bytes: the same for the cut frame,
//     and the new frame proceeds normally; half of the cut frames have a valid
//     FCS just before the cut, so only the control error can flag them;
//   - a bad SFD word: nothing, counted in drop_cnt; an /S/ word with a wrong
//     preamble byte: nothing, not counted (it is not a start);
//   - en = 0 on 4% of the cycles, with random d / c, inside frames and between.
// Checked every cycle: m_valid / m_data / m_keep / m_last / m_err exactly as
// expected: a word of frame bytes one cycle after its en cycle, the bytes
// before /T/ one cycle after it, the terminator (data 0, keep 0, last) two
// cycles after the /T/ or error word. At the end err_cnt and drop_cnt.
//
//   tb_xgmii_rx [--quick]

#include <verilated.h>

#include <cstdint>
#include <cstdio>
#include <cstring>
#include <map>
#include <memory>
#include <random>
#include <vector>

#include "Vxgmii_rx.h"

namespace {

struct Word {
  uint32_t d;
  uint8_t c;
};
struct Out {
  uint32_t data;
  uint8_t keep;
  bool last, err;
};

uint32_t crc32(const uint8_t* p, size_t n) {
  uint32_t r = 0xFFFFFFFFu;
  for (size_t i = 0; i < n; ++i) {
    r ^= p[i];
    for (int b = 0; b < 8; ++b) r = (r >> 1) ^ (0xEDB88320u & (0u - (r & 1u)));
  }
  return ~r;
}

struct Gen {
  std::mt19937_64 rng;
  std::vector<Word> words;           // one per en cycle
  std::map<size_t, Out> out1;        // expected beat one en-word later (index = word)
  std::map<size_t, Out> term;        // terminator two cycles after word index
  uint64_t drops = 0, errs = 0, frames = 0;
  int pending_abort = -1;            // frame cut by the next /S/: its term

  explicit Gen(uint64_t seed) : rng(seed) {}
  uint32_t u32() { return static_cast<uint32_t>(rng()); }
  unsigned pick(unsigned n) { return static_cast<unsigned>(rng() % n); }

  void idle() { words.push_back({0x07070707u, 0xF}); }
  void push_term(size_t at, bool err) {
    term[at] = {0, 0, true, err};
    if (err) ++errs;
  }

  // one frame (the variant chosen at random), then the gap
  void frame() {
    ++frames;
    unsigned v = pick(100);
    size_t len = pick(20) == 0 ? pick(8) : 1 + pick(1600);
    std::vector<uint8_t> b(len);
    for (auto& x : b) x = static_cast<uint8_t>(rng());
    if (len >= 4) {
      uint32_t f = crc32(b.data(), len - 4);
      for (int i = 0; i < 4; ++i) b[len - 4 + i] = static_cast<uint8_t>(f >> (8 * i));
    }
    if (v >= 70 && v < 78 && len > 0) b[pick(static_cast<unsigned>(len))] ^= static_cast<uint8_t>(1 + pick(255));
    bool fcs_ok = len >= 4 && crc32(b.data(), len - 4) ==
                                  (uint32_t(b[len - 4]) | uint32_t(b[len - 3]) << 8 |
                                   uint32_t(b[len - 2]) << 16 | uint32_t(b[len - 1]) << 24);

    // /S/ word (the cut frame before, if any, is terminated by it)
    if (v >= 97) {
      words.push_back({0x555455FBu, 0x1});      // bad preamble: not a start
    } else {
      words.push_back({0x555555FBu, 0x1});
    }
    if (pending_abort >= 0) {
      if (pending_abort > 0) push_term(words.size() - 1, true);
      else ++drops;
      pending_abort = -1;
    }
    bool started = v < 97;
    // SFD
    if (v >= 94 && v < 97) {
      words.push_back({0xD5555554u, 0x0});
      ++drops;
      started = false;
    } else {
      words.push_back({0xD5555555u, 0x0});
    }
    size_t nfull = len / 4;
    // error / abort position (in words of frame bytes)
    int cut = -1;
    bool abort = false;
    if (v >= 78 && v < 94 && nfull > 0) {
      cut = static_cast<int>(pick(static_cast<unsigned>(nfull)));
      abort = v >= 86;
    }
    // half of the cut frames: the bytes before the cut end with a valid FCS of
    // their own, so only the control error (not the CRC) can flag the frame
    if (cut > 0 && pick(2)) {
      size_t n = 4 * static_cast<size_t>(cut);
      if (n >= 4) {
        uint32_t f = crc32(b.data(), n - 4);
        for (int i = 0; i < 4; ++i) b[n - 4 + i] = static_cast<uint8_t>(f >> (8 * i));
      }
    }
    for (size_t w = 0; w < nfull; ++w) {
      if (static_cast<int>(w) == cut) {
        if (abort) {
          if (started) pending_abort = static_cast<int>(w);
          return;                               // next frame's /S/ comes next
        }
        unsigned L = pick(4);
        uint32_t d = 0;
        uint8_t c = 0;
        for (unsigned i = 0; i < 4; ++i) {
          uint8_t byte = i < L ? b[4 * w + i] : i == L ? 0xFE : 0x07;
          d |= uint32_t(byte) << (8 * i);
          if (i >= L) c |= static_cast<uint8_t>(1u << i);
        }
        words.push_back({d, c});
        if (started) {
          if (w > 0) push_term(words.size() - 1, true);
          else ++drops;
        }
        gap();
        return;
      }
      uint32_t d = uint32_t(b[4 * w]) | uint32_t(b[4 * w + 1]) << 8 | uint32_t(b[4 * w + 2]) << 16 |
                   uint32_t(b[4 * w + 3]) << 24;
      words.push_back({d, 0});
      if (started) out1[words.size() - 1] = {d, 0xF, false, false};
    }
    // /T/ word
    unsigned k = static_cast<unsigned>(len % 4);
    uint32_t d = 0;
    uint8_t c = 0;
    for (unsigned i = 0; i < 4; ++i) {
      uint8_t byte = i < k ? b[4 * nfull + i] : i == k ? 0xFD : 0x07;
      d |= uint32_t(byte) << (8 * i);
      if (i >= k) c |= static_cast<uint8_t>(1u << i);
    }
    words.push_back({d, c});
    if (started) {
      if (k > 0) out1[words.size() - 1] = {d, static_cast<uint8_t>((1u << k) - 1), false, false};
      if (len > 0) push_term(words.size() - 1, !fcs_ok);
    }
    gap();
  }
  void gap() {
    unsigned g = pick(10) == 0 ? 4 + pick(30) : pick(4);
    for (unsigned i = 0; i < g; ++i) idle();
  }
};

int run(uint64_t seed, unsigned nframes) {
  Gen g(seed);
  for (int i = 0; i < 6; ++i) g.idle();
  while (g.frames < nframes) g.frame();
  if (g.pending_abort >= 0) {                // finish with one more /S/ frame
    g.frame();
  }
  for (int i = 0; i < 8; ++i) g.idle();

  auto m = std::make_unique<Vxgmii_rx>();
  std::mt19937_64 rng(seed ^ 0x5a5a);
  auto tick = [&] {
    m->clk = 0;
    m->eval();
    m->clk = 1;
    m->eval();
  };
  m->rst = 1;
  m->en = 0;
  m->d = 0;
  m->c = 0;
  tick();
  tick();
  m->rst = 0;

  // expected output per cycle: cycle -> beat
  std::map<uint64_t, Out> want;
  uint64_t cyc = 0;
  size_t wi = 0;
  long failures = 0;
  uint64_t beats = 0;
  while (wi < g.words.size() || !want.empty()) {
    bool en = wi < g.words.size() && (rng() % 25 != 0);
    if (en) {
      m->en = 1;
      m->d = g.words[wi].d;
      m->c = g.words[wi].c;
      if (auto it = g.out1.find(wi); it != g.out1.end()) want[cyc + 1] = it->second;
      if (auto it = g.term.find(wi); it != g.term.end()) {
        if (want.count(cyc + 2)) {
          std::printf("FAIL seed %llu: generator collision at cycle %llu\n",
                      static_cast<unsigned long long>(seed), static_cast<unsigned long long>(cyc + 2));
          return 1;
        }
        want[cyc + 2] = it->second;
      }
      ++wi;
    } else {
      m->en = 0;
      m->d = static_cast<uint32_t>(rng());
      m->c = static_cast<uint8_t>(rng() & 0xF);
    }
    tick();
    ++cyc;
    // outputs now reflect the edge at the end of cycle cyc-1 → "cycle cyc"
    auto it = want.find(cyc);
    bool exp_v = it != want.end();
    if (m->m_valid != exp_v) {
      if (failures++ < 10)
        std::printf("FAIL seed %llu cycle %llu: m_valid %d, expected %d\n",
                    static_cast<unsigned long long>(seed), static_cast<unsigned long long>(cyc), m->m_valid,
                    exp_v);
    } else if (exp_v) {
      const Out& o = it->second;
      uint32_t mask = 0;
      for (int i = 0; i < 4; ++i)
        if (o.keep >> i & 1) mask |= 0xFFu << (8 * i);
      bool data_ok = o.last ? m->m_data == 0 : (m->m_data & mask) == (o.data & mask);
      if (!data_ok || m->m_keep != o.keep || m->m_last != o.last || m->m_err != o.err) {
        if (failures++ < 10)
          std::printf("FAIL seed %llu cycle %llu: got data %08x keep %x last %d err %d, "
                      "expected %08x keep %x last %d err %d\n",
                      static_cast<unsigned long long>(seed), static_cast<unsigned long long>(cyc), m->m_data,
                      m->m_keep, m->m_last, m->m_err, o.data, o.keep, o.last, o.err);
      }
      ++beats;
    }
    if (exp_v) want.erase(it);
  }
  if (m->err_cnt != static_cast<uint32_t>(g.errs) || m->drop_cnt != static_cast<uint32_t>(g.drops)) {
    ++failures;
    std::printf("FAIL seed %llu: err_cnt %u (expected %llu), drop_cnt %u (expected %llu)\n",
                static_cast<unsigned long long>(seed), m->err_cnt, static_cast<unsigned long long>(g.errs),
                m->drop_cnt, static_cast<unsigned long long>(g.drops));
  }
  std::printf("seed %llu: %llu frames, %zu words, %llu beats, %llu err, %llu dropped: %s\n",
              static_cast<unsigned long long>(seed), static_cast<unsigned long long>(g.frames), g.words.size(),
              static_cast<unsigned long long>(beats), static_cast<unsigned long long>(g.errs),
              static_cast<unsigned long long>(g.drops), failures ? "FAIL" : "ok");
  m->final();
  return failures ? 1 : 0;
}

}  // namespace

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);
  bool quick = argc > 1 && std::strcmp(argv[1], "--quick") == 0;
  unsigned seeds = quick ? 4 : 20, frames = quick ? 3000 : 20000;
  int bad = 0;
  for (unsigned s = 1; s <= seeds; ++s) bad += run(s, frames);
  std::printf("%s\n", bad ? "FAILED" : "PASSED");
  return bad ? 1 : 0;
}
