// tb_rx_cdc: hw/rtl/rx_cdc.sv with two independent clocks.
//
// A MAC-like stream (frames of 1–380 beats, valid 97% of the cycles inside a
// frame, an inter-frame gap of 5+ cycles, random keep on the last beat, 2% of
// the frames with err) goes in on the write clock; the read side is checked
// beat by beat. Word 0 of every frame is its number, so each output frame names
// the input frame it came from. Every beat the FIFO discards is reported by
// w_ovf and attributed to its frame. Checked, for every frame:
//   - no beat discarded → the frame comes out exactly as it went in, in order;
//     it is never lost;
//   - beats discarded → the frame is either absent (its first beat was
//     discarded, and then w_ovf counted all of it) or its first k beats came
//     out intact followed by one terminator (data 0, keep 0, last, err), and
//     w_ovf counted the other len − k;
//   - the frame the writer was in when it came out of reset (or the next one,
//     if it came out between frames) is absent and not counted in w_ovf.
// Scenarios:
//   - read clock 200 ppm slower / faster / equal with coincident edges, at
//     the 10G line rate: nothing discarded, latency ≤ 4 read cycles;
//   - read clock at 60% and back-to-back frames (valid every cycle, no gap):
//     heavy discarding, the rules above hold;
//   - both resets asserted together at random times in the traffic and
//     released separately (either order), read clock 90%: frames that were
//     in flight when the resets were asserted may be lost or cut; all others
//     (from the release on) follow the rules above.
//
//   tb_rx_cdc [--quick]

#include <verilated.h>

#include <algorithm>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <memory>
#include <random>
#include <vector>

#include "Vrx_cdc.h"

namespace {

int g_fail = 0;
#define CHECK(c, ...)                                     \
  do {                                                    \
    if (!(c)) {                                           \
      if (g_fail++ < 20) {                                \
        std::printf("FAIL %s:%d: ", __FILE__, __LINE__);  \
        std::printf(__VA_ARGS__);                         \
        std::printf("\n");                                \
      }                                                   \
    }                                                     \
  } while (0)

struct Beat {
  std::uint32_t data;
  std::uint8_t keep;
  bool last, err;
  bool operator==(const Beat& o) const {
    return data == o.data && keep == o.keep && last == o.last && err == o.err;
  }
};

struct Frame {
  std::vector<Beat> beats;
  int ovf = 0;               // beats reported discarded
  bool startup = false;      // discarded by the writer after reset
  bool free_ = false;        // near a reset: anything allowed
  bool seen = false;
  std::size_t k = 0;         // beats out before the terminator (len if intact)
  std::uint64_t t_last = 0;  // write edge of its last beat (fs)
};

struct Scenario {
  const char* name;
  double read_ratio;    // read clock frequency / write clock frequency
  double duty;          // P(valid) inside a frame
  int gap_min, gap_extra;
  bool coincident;      // both clocks start at t = 0
  bool resets;
  bool expect_clean;    // nothing may be discarded
};

constexpr std::uint64_t kTw = 3103030;  // fs: 322.265625 MHz

int run(const Scenario& sc, std::uint64_t wcycles, std::uint32_t seed) {
  auto top = std::make_unique<Vrx_cdc>();
  std::mt19937 rng(seed);
  auto uni = [&](int lo, int hi) { return std::uniform_int_distribution<int>(lo, hi)(rng); };
  auto p = [&](double x) { return std::uniform_real_distribution<double>(0, 1)(rng) < x; };

  const auto tr = static_cast<std::uint64_t>(static_cast<double>(kTw) / sc.read_ratio);
  std::uint64_t tw_next = sc.coincident ? 0 : static_cast<std::uint64_t>(uni(1, 3000000));
  std::uint64_t tr_next = sc.coincident ? 0 : static_cast<std::uint64_t>(uni(1, 3000000));

  // Reset windows (fs): both asserted at a, write released at a + dw, read at a + dr.
  struct Rst { std::uint64_t a, w, r; };
  std::vector<Rst> rsts;
  rsts.push_back({0, 20 * kTw, 20 * tr});
  if (sc.resets) {
    std::uint64_t t = 0;
    while (true) {
      t += static_cast<std::uint64_t>(uni(20000, 60000)) * kTw;
      if (t > wcycles * kTw) break;
      rsts.push_back({t, t + static_cast<std::uint64_t>(uni(3, 40)) * kTw,
                      t + static_cast<std::uint64_t>(uni(3, 40)) * tr});
    }
  }
  auto in_rst = [&](std::uint64_t t, bool wside) {
    for (const auto& r : rsts)
      if (t >= r.a && t < (wside ? r.w : r.r)) return true;
    return false;
  };
  const std::uint64_t margin = 400 * kTw;
  auto near_rst = [&](std::uint64_t t) {
    for (const auto& r : rsts)
      if (t + margin >= r.a && t < r.w) return true;
    return false;
  };

  std::vector<Frame> frames;
  // generator state
  int gap = 40;          // first frame after the initial reset
  int cur = -1;         // frame being sent
  std::size_t pos = 0;  // next beat of it
  bool tb_init = true;  // mirror of the writer's post-reset discard
  bool prev_wrst = true;
  // current inputs
  Beat in{};
  bool in_valid = false;
  int in_frame = -1;
  std::uint64_t ovf_total = 0;

  // checker state
  std::vector<Beat> out;
  long last_id = -1;
  int max_lat = 0;
  std::uint64_t out_beats = 0;

  auto out_frame = [&](std::uint64_t t) {
    const long id = static_cast<long>(out[0].data);
    CHECK(id > last_id && id < static_cast<long>(frames.size()), "%s: frame id %ld after %ld",
          sc.name, id, last_id);
    if (!(id > last_id && id < static_cast<long>(frames.size()))) return;
    last_id = id;
    Frame& f = frames[static_cast<std::size_t>(id)];
    f.seen = true;
    const std::size_t n = f.beats.size();
    const bool exact = out.size() == n && std::equal(out.begin(), out.end(), f.beats.begin());
    if (exact) {
      f.k = n;
      if (sc.expect_clean) {
        const int lat = static_cast<int>((t - f.t_last + tr - 1) / tr);
        max_lat = std::max(max_lat, lat);
      }
      return;
    }
    const std::size_t k = out.size() - 1;
    const Beat term{0, 0, true, true};
    const bool cut = k >= 1 && k < n && out[k] == term &&
                     std::equal(out.begin(), out.begin() + static_cast<long>(k), f.beats.begin());
    CHECK(cut, "%s: frame %ld out as %zu beats, neither intact (%zu) nor a prefix + terminator",
          sc.name, id, out.size(), n);
    if (cut) f.k = k;
    else f.seen = false, f.free_ = true;   // reported; do not report again below
  };

  std::uint64_t wc = 0;
  const std::uint64_t drain_cycles = 2000;
  while (wc < wcycles + drain_cycles) {
    if (tw_next <= tr_next) {
      const std::uint64_t t = tw_next;
      const bool wrst = in_rst(t, true);
      top->wrst = wrst;
      top->wclk = 1;
      top->eval();
      // the beat just sampled
      if (in_valid) {
        Frame& f = frames[static_cast<std::size_t>(in_frame)];
        if (near_rst(t)) f.free_ = true;
        if (wrst) {
          f.free_ = true;
        } else {
          if (tb_init) {
            f.startup = true;
            CHECK(!top->w_ovf, "%s: w_ovf in the discard after reset", sc.name);
            if (in.last) tb_init = false;
          }
          if (top->w_ovf) ++f.ovf, ++ovf_total;
          if (in.last) f.t_last = t;
        }
      } else if (!wrst) {
        CHECK(!top->w_ovf, "%s: w_ovf without a beat", sc.name);
      }
      if (wrst) tb_init = true;
      prev_wrst = wrst;
      // next beat
      in_valid = false;
      if (wc < wcycles || cur >= 0) {
        if (cur < 0) {
          if (gap > 0) {
            --gap;
          } else {
            cur = static_cast<int>(frames.size());
            pos = 0;
            Frame f;
            const int len = p(0.05) ? uni(1, 3) : uni(16, 380);
            for (int i = 0; i < len; ++i) {
              Beat b{};
              b.data = i == 0 ? static_cast<std::uint32_t>(cur) : static_cast<std::uint32_t>(rng());
              b.keep = 0xF;
              b.last = i == len - 1;
              if (b.last) {
                static const std::uint8_t ks[4] = {1, 3, 7, 15};
                b.keep = ks[uni(0, 3)];
                b.err = p(0.02);
              }
              f.beats.push_back(b);
            }
            frames.push_back(std::move(f));
          }
        }
        if (cur >= 0 && (pos == 0 || p(sc.duty))) {
          in = frames[static_cast<std::size_t>(cur)].beats[pos];
          in_valid = true;
          in_frame = cur;
          if (++pos == frames[static_cast<std::size_t>(cur)].beats.size()) {
            cur = -1;
            gap = sc.gap_min + (sc.gap_extra ? uni(0, sc.gap_extra) : 0);
          }
        }
      }
      top->w_valid = in_valid;
      top->w_data = in.data;
      top->w_keep = in.keep;
      top->w_last = in.last;
      top->w_err = in.err;
      top->wclk = 0;
      top->eval();
      tw_next += kTw;
      ++wc;
    } else {
      const std::uint64_t t = tr_next;
      const bool rrst = in_rst(t, false);
      top->rrst = rrst;
      top->rclk = 1;
      top->eval();
      if (rrst) {
        out.clear();
      } else if (top->r_valid) {
        ++out_beats;
        out.push_back({top->r_data, static_cast<std::uint8_t>(top->r_keep), top->r_last != 0,
                       top->r_err != 0});
        if (top->r_last) {
          out_frame(t);
          out.clear();
        }
      }
      top->rclk = 0;
      top->eval();
      tr_next += tr;
    }
  }
  (void)prev_wrst;
  CHECK(out.empty(), "%s: %zu beats of an unfinished frame at the end", sc.name, out.size());
  // The discarded beats of a cut frame are counted until its input ends, after
  // the terminator went out: check the counts once everything is through.
  for (std::size_t j = 0; j < frames.size(); ++j) {
    const Frame& f = frames[j];
    const std::size_t n = f.beats.size();
    if (f.free_) continue;
    if (f.startup)
      CHECK(!f.seen && f.ovf == 0, "%s: frame %zu should have been discarded after reset",
            sc.name, j);
    else if (!f.seen)
      CHECK(f.ovf == static_cast<int>(n), "%s: frame %zu lost (len %zu, %d reported discarded)",
            sc.name, j, n, f.ovf);
    else
      CHECK(f.ovf == static_cast<int>(n - f.k),
            "%s: frame %zu out with %zu of %zu beats, %d reported discarded", sc.name, j, f.k, n,
            f.ovf);
  }

  std::size_t intact = 0, cut = 0, lost = 0, startup = 0;
  for (const auto& f : frames) {
    if (f.startup) ++startup;
    if (!f.seen) ++lost;
    else if (f.ovf) ++cut;
    else ++intact;
  }
  std::printf("%-22s %8zu frames: %8zu intact, %6zu cut, %6zu absent (%zu after reset), "
              "%9llu beats discarded",
              sc.name, frames.size(), intact, cut, lost, startup,
              static_cast<unsigned long long>(ovf_total));
  if (sc.expect_clean) {
    std::printf(", latency <= %d read cycles", max_lat);
    CHECK(ovf_total == 0, "%s: %llu beats discarded", sc.name,
          static_cast<unsigned long long>(ovf_total));
    CHECK(max_lat <= 4, "%s: latency %d read cycles", sc.name, max_lat);
    CHECK(lost == 1 && startup == 1, "%s: %zu frames absent", sc.name, lost);
  } else {
    CHECK(ovf_total > 0, "%s: nothing discarded", sc.name);
    CHECK(cut > 0, "%s: no frame cut", sc.name);
  }
  std::printf("\n");
  (void)out_beats;
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);
  bool quick = false;
  for (int i = 1; i < argc; ++i)
    if (std::strcmp(argv[i], "--quick") == 0) quick = true;
  const std::uint64_t n = quick ? 200000 : 3000000;

  const Scenario scs[] = {
      {"read 200 ppm slow", 1.0 / 1.0002, 0.97, 5, 20, false, false, true},
      {"read 200 ppm fast", 1.0002, 0.97, 5, 20, false, false, true},
      {"equal, same edges", 1.0, 0.97, 5, 20, true, false, true},
      {"read 60%", 0.6, 0.97, 5, 20, false, false, false},
      {"back-to-back, 99%", 0.99, 1.0, 0, 0, false, false, false},
      {"resets, read 90%", 0.9, 0.97, 5, 20, false, true, false},
  };
  std::uint32_t seed = 1;
  for (const auto& sc : scs) run(sc, n, seed++);
  if (g_fail) {
    std::printf("%d check(s) failed\n", g_fail);
    return 1;
  }
  std::printf("tb_rx_cdc: all checks passed\n");
  return 0;
}
