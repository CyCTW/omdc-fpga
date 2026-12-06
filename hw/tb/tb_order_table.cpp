// tb_order_table: hw/rtl/order_table.sv on its own (AW = 6, DW = 64, LAT = 4,
// set by CMake). Random reads and writes every cycle against the contract:
// accesses take effect in the order they are presented, a read sees the
// writes presented in earlier cycles but not one in the same cycle, and its
// data appears exactly LAT cycles later. (In book_engine the addresses stay
// put while a read is in flight and a write to a bucket is never close to
// the next read of it, so these timing details are checked here.)
//
//   tb_order_table [--quick]

#include <verilated.h>

#include <cstdio>
#include <cstring>
#include <deque>
#include <memory>
#include <random>
#include <vector>

#include "Vorder_table.h"

namespace {

constexpr int kAw = 6;
constexpr int kLat = 4;

}  // namespace

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);
  bool quick = false;
  for (int i = 1; i < argc; ++i)
    if (std::strcmp(argv[i], "--quick") == 0) quick = true;
  const std::size_t cycles = quick ? 200'000 : 2'000'000;

  auto ctx = std::make_unique<VerilatedContext>();
  auto t = std::make_unique<Vorder_table>(ctx.get());
  std::mt19937_64 rng(42);
  std::vector<std::uint64_t> ref(1u << kAw, 0);
  std::deque<std::uint64_t> expect;  // read results in presentation order
  std::size_t checked = 0, bad = 0, same_cycle = 0;

  const auto tick = [&]() {
    t->clk = 0;
    t->eval();
    t->clk = 1;
    t->eval();
  };

  // Start from known contents.
  for (std::uint32_t a = 0; a < (1u << kAw); ++a) {
    t->we = 1;
    t->wa = a;
    t->wd = 0;
    t->ra = 0;
    tick();
  }
  t->we = 0;
  for (int i = 0; i < kLat + 2; ++i) tick();

  for (std::size_t c = 0; c < cycles; ++c) {
    const std::uint64_t r = rng();
    const bool we = (r & 3) != 0;
    // Small address range half the time: many reads right behind / with a write.
    const std::uint32_t mask = (r >> 2) & 1 ? 3u : (1u << kAw) - 1;
    const std::uint32_t wa = static_cast<std::uint32_t>(r >> 8) & mask;
    const std::uint32_t ra = static_cast<std::uint32_t>(r >> 20) & mask;
    const std::uint64_t wd = rng();
    t->we = we;
    t->wa = wa;
    t->wd = wd;
    t->ra = ra;
    expect.push_back(ref[ra]);  // the read sees writes of earlier cycles only
    same_cycle += we && wa == ra;
    if (we) ref[wa] = wd;
    tick();
    if (expect.size() == static_cast<std::size_t>(kLat)) {  // read presented LAT - 1 ticks ago
      ++checked;
      if (t->rd != expect.front()) {
        if (bad < 3)
          std::fprintf(stderr, "cycle %zu: rd %016llx, expected %016llx\n", c,
                       static_cast<unsigned long long>(t->rd), static_cast<unsigned long long>(expect.front()));
        ++bad;
      }
      expect.pop_front();
    }
  }
  std::printf("tb_order_table%s: %zu reads checked (%zu with a write to the same address in the same cycle), "
              "latency %d: %s\n",
              quick ? " (quick)" : "", checked, same_cycle, kLat, bad ? "MISMATCH" : "ok");
  if (bad) {
    std::printf("tb_order_table: %zu FAILURE(S)\n", bad);
    return 1;
  }
  std::printf("tb_order_table: all checks passed\n");
  return 0;
}
