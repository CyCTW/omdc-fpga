// omdc_host: the host side of the OMD-C card (Linux). Maps the card's BAR,
// sets up the snapshot record ring in DMA-able host memory, configures the
// core from a config file (include/obl/hwmodel/omdc_config.hpp, the bring-up
// sequence tb_omdc_system and omdc_rtl_replay run against the RTL), then
// reads the records and prints the counters once a second.
//
//   omdc_host <config> [--csv FILE] [--stats SEC] [--sleep-us N] [--for SEC]
//   omdc_host <config> --check [--slot-w N] [--tick-bits N] [--dmax N]
//       --check: parse and validate the config against a core with the given
//       build parameters (defaults: omdc_system's), touch no hardware
//
// Ring memory (`dma` in the config):
//   hugepage        one 2 MiB (or 1 GiB) hugepage, its physical address from
//                   /proc/self/pagemap. Needs root (CAP_SYS_ADMIN to see the
//                   frame numbers) and the IOMMU off or in passthrough
//                   (iommu=pt): the card writes to the physical address.
//   udmabuf <name>  a buffer of the u-dma-buf driver (/dev/<name>, physical
//                   address in /sys/class/u-dma-buf/<name>/phys_addr).
// With the IOMMU on, the ring needs VFIO (an IOVA mapping); not done here.

#include <fcntl.h>
#include <signal.h>
#include <sys/mman.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <stdexcept>
#include <string>
#include <thread>
#include <vector>

#include "obl/hwmodel/omdc_config.hpp"
#include "obl/hwmodel/omdc_driver.hpp"
#include "obl/hwmodel/record_csv.hpp"

namespace {

using obl::hwmodel::OmdcConfig;
using obl::hwmodel::OmdcDriver;
using obl::hwmodel::Record;
using obl::hwmodel::RingReader;
namespace regs = obl::hwmodel::regs;

std::atomic<bool> g_stop{false};
void on_signal(int) { g_stop = true; }

// ---------------------------------------------------------------- the BAR

class BarBus {
 public:
  explicit BarBus(const std::string& path) {
    fd_ = ::open(path.c_str(), O_RDWR | O_SYNC);
    if (fd_ < 0) throw std::runtime_error("cannot open " + path + ": " + std::strerror(errno));
    void* p = ::mmap(nullptr, kSize, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
    if (p == MAP_FAILED) throw std::runtime_error("cannot map " + path + ": " + std::strerror(errno));
    base_ = static_cast<volatile std::uint32_t*>(p);
  }
  ~BarBus() {
    if (base_) ::munmap(const_cast<std::uint32_t*>(base_), kSize);
    if (fd_ >= 0) ::close(fd_);
  }
  BarBus(const BarBus&) = delete;
  BarBus& operator=(const BarBus&) = delete;
  std::uint32_t read32(std::uint32_t off) { return base_[off / 4]; }
  void write32(std::uint32_t off, std::uint32_t v) { base_[off / 4] = v; }
  void wait() { std::this_thread::sleep_for(std::chrono::microseconds(1)); }

 private:
  static constexpr std::size_t kSize = 4096;
  int fd_ = -1;
  volatile std::uint32_t* base_ = nullptr;
};

// Answers probe() with given build parameters and accepts every write: --check.
struct StubBus {
  int slot_w = 5, tick_bits = 15, dmax = 10;
  std::uint32_t read32(std::uint32_t off) {
    switch (off) {
      case regs::ID: return regs::kId;
      case regs::VERSION: return regs::kVersion;
      case regs::PARAMS0: return 4u | (static_cast<std::uint32_t>(slot_w) << 8) | (static_cast<std::uint32_t>(dmax) << 16) | (4u << 24);
      case regs::PARAMS1: return 8u | (12u << 8) | (static_cast<std::uint32_t>(tick_bits) << 16) | (72u << 24);
      case regs::STATUS: return 0xFFu;
      default: return 0;
    }
  }
  void write32(std::uint32_t, std::uint32_t) {}
  void wait() {}
};

// ---------------------------------------------------------------- DMA memory

struct DmaBuffer {
  std::uint8_t* virt = nullptr;
  std::uint64_t phys = 0;
  std::size_t size = 0;
  int fd = -1;
  ~DmaBuffer() {
    if (virt) ::munmap(virt, size);
    if (fd >= 0) ::close(fd);
  }
};

std::uint64_t phys_of(const void* v) {
  const int fd = ::open("/proc/self/pagemap", O_RDONLY);
  if (fd < 0) throw std::runtime_error(std::string("cannot open /proc/self/pagemap: ") + std::strerror(errno));
  const long page = ::sysconf(_SC_PAGESIZE);
  const auto va = reinterpret_cast<std::uintptr_t>(v);
  std::uint64_t e = 0;
  const ssize_t n = ::pread(fd, &e, sizeof(e), static_cast<off_t>(va / static_cast<std::uintptr_t>(page) * 8));
  ::close(fd);
  if (n != static_cast<ssize_t>(sizeof(e)) || !(e >> 63)) throw std::runtime_error("page not present in pagemap");
  const std::uint64_t pfn = e & ((1ull << 55) - 1);
  if (pfn == 0) throw std::runtime_error("pagemap shows no frame numbers (needs root / CAP_SYS_ADMIN)");
  return pfn * static_cast<std::uint64_t>(page) + (va % static_cast<std::uintptr_t>(page));
}

void alloc_hugepage(DmaBuffer& b, std::size_t need) {
  constexpr std::size_t k2M = 2ull << 20, k1G = 1ull << 30;
  if (need > k1G) throw std::runtime_error("ring larger than one 1 GiB hugepage");
  const bool big = need > k2M;
  b.size = big ? k1G : k2M;
  int flags = MAP_PRIVATE | MAP_ANONYMOUS | MAP_HUGETLB | MAP_POPULATE | MAP_LOCKED;
  if (big) flags |= (30 << MAP_HUGE_SHIFT);
  void* p = ::mmap(nullptr, b.size, PROT_READ | PROT_WRITE, flags, -1, 0);
  if (p == MAP_FAILED)
    throw std::runtime_error(std::string("no ") + (big ? "1 GiB" : "2 MiB") + " hugepage (vm.nr_hugepages / hugepagesz): " +
                             std::strerror(errno));
  b.virt = static_cast<std::uint8_t*>(p);
  b.phys = phys_of(b.virt);  // one hugepage: physically contiguous
}

std::string read_line(const std::string& path) {
  std::FILE* f = std::fopen(path.c_str(), "r");
  if (!f) throw std::runtime_error("cannot read " + path);
  char buf[128] = {};
  const bool ok = std::fgets(buf, sizeof(buf), f) != nullptr;
  std::fclose(f);
  if (!ok) throw std::runtime_error("empty " + path);
  return buf;
}

void alloc_udmabuf(DmaBuffer& b, const std::string& name, std::size_t need) {
  const std::string sys = "/sys/class/u-dma-buf/" + name + "/";
  b.phys = std::stoull(read_line(sys + "phys_addr"), nullptr, 0);
  const std::size_t have = std::stoull(read_line(sys + "size"), nullptr, 0);
  if (have < need) throw std::runtime_error(name + ": " + std::to_string(have) + " bytes, the ring needs " + std::to_string(need));
  b.fd = ::open(("/dev/" + name).c_str(), O_RDWR);
  if (b.fd < 0) throw std::runtime_error("cannot open /dev/" + name + ": " + std::strerror(errno));
  b.size = need;
  void* p = ::mmap(nullptr, b.size, PROT_READ | PROT_WRITE, MAP_SHARED, b.fd, 0);
  if (p == MAP_FAILED) throw std::runtime_error("cannot map /dev/" + name + ": " + std::strerror(errno));
  b.virt = static_cast<std::uint8_t*>(p);
}

// ---------------------------------------------------------------- run

std::uint64_t wall_ns() {
  return static_cast<std::uint64_t>(
      std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::system_clock::now().time_since_epoch()).count());
}

template <class Bus>
OmdcDriver<Bus> bring_up(Bus& bus) {
  OmdcDriver<Bus> drv(bus);
  if (!drv.probe()) throw std::runtime_error("no OMD-C core behind the BAR (ID / version mismatch)");
  const auto& p = drv.params();
  std::printf("core: CH_W %d, SLOT_W %d (%d slots), DMAX %d, %d recovery pairs, %d spread tables, TB %d, %d counters\n",
              p.ch_w, p.slot_w, 1 << p.slot_w, p.dmax, p.nrec, p.ntab, p.tick_bits, p.ncnt);
  if (!drv.wait_ready()) throw std::runtime_error("the book engine did not finish clearing its memories");
  return drv;
}

int check_only(const OmdcConfig& cfg, int slot_w, int tick_bits, int dmax) {
  StubBus bus;
  bus.slot_w = slot_w;
  bus.tick_bits = tick_bits;
  bus.dmax = dmax;
  OmdcDriver<StubBus> drv = bring_up(bus);
  OmdcConfig c = cfg;
  for (auto& s : c.secs)
    if (s.table < 0) s.table = 0;
  const std::string err = obl::hwmodel::configure(drv, c);
  std::printf("config: %zu channel table entries, %zu recovery pairs, %zu spread tables, %zu securities, depth %d\n",
              c.entries.size(), c.pairs.size(), c.hw_tables().size(), c.secs.size(), c.depth);
  for (const auto& e : c.entries)
    std::printf("  channel %u line %c: %s:%u\n", e.ch, e.line_b ? 'B' : 'A', obl::hwmodel::ipv4_str(e.ip).c_str(), e.port);
  std::printf("  price ladder: %llu bytes at 0x%llx; ring: 2^%d records, %d bytes each\n",
              static_cast<unsigned long long>(drv.ladder_bytes()), static_cast<unsigned long long>(c.ladder_base),
              c.ring_log2, obl::hwmodel::record_lines(dmax) * 64);
  if (!err.empty()) {
    std::fprintf(stderr, "omdc_host: %s\n", err.c_str());
    return 1;
  }
  std::printf("config ok\n");
  return 0;
}

int run(const OmdcConfig& cfg, const std::string& csv_path, double stats_s, int sleep_us, double for_s) {
  if (cfg.bar.empty()) throw std::invalid_argument("no `bar` in the config (e.g. /sys/bus/pci/devices/0000:01:00.0/resource0)");
  BarBus bus(cfg.bar);
  OmdcDriver<BarBus> drv = bring_up(bus);
  const int dmax = drv.params().dmax;
  OmdcConfig c = cfg;
  for (auto& s : c.secs)
    if (s.table < 0) s.table = 0;

  // Ring memory, 0xFF so no stale line matches an expected record index.
  const std::size_t bytes = (std::size_t{1} << c.ring_log2) * static_cast<std::size_t>(obl::hwmodel::record_lines(dmax)) * 64;
  DmaBuffer ring;
  if (c.dma == "udmabuf") alloc_udmabuf(ring, c.udmabuf, bytes);
  else alloc_hugepage(ring, bytes);
  std::memset(ring.virt, 0xFF, bytes);
  std::printf("ring: 2^%d records, %zu bytes at phys 0x%llx\n", c.ring_log2, bytes, static_cast<unsigned long long>(ring.phys));

  // Clock: the card's ns counter set to the wall clock (records carry it).
  drv.set_clock_mhz(c.clock_mhz);
  drv.load_time(wall_ns());
  if (const std::string err = obl::hwmodel::configure(drv, c); !err.empty()) throw std::runtime_error(err);
  RingReader rd(ring.virt, c.ring_log2, dmax);
  if (!drv.start_ring(ring.phys, c.ring_log2)) throw std::runtime_error("the record output did not stop / restart");
  std::printf("running (Ctrl-C stops)\n");

  std::FILE* csv = nullptr;
  if (!csv_path.empty()) {
    csv = csv_path == "-" ? stdout : std::fopen(csv_path.c_str(), "w");
    if (!csv) throw std::runtime_error("cannot create " + csv_path);
    obl::hwmodel::csv_header(csv, c.depth);
  }
  ::signal(SIGINT, on_signal);
  ::signal(SIGTERM, on_signal);

  const auto t0 = std::chrono::steady_clock::now();
  auto t_stats = t0;
  std::uint64_t n = 0, bad = 0, lost = 0, n_last = 0;
  std::uint32_t acked = 0;
  std::vector<std::uint32_t> c_last = drv.counters();
  Record r;
  while (!g_stop) {
    bool got = false;
    for (int k = 0; k < 256; ++k) {
      const auto st = rd.next(r);
      if (st == RingReader::Poll::None) break;
      got = true;
      if (st == RingReader::Poll::Bad) {
        ++bad;
        continue;
      }
      ++n;
      lost += r.meta.lost_before;
      if (csv) obl::hwmodel::csv_row(csv, r, c.depth);
    }
    if (rd.consumed() - acked >= 64 || (!got && rd.consumed() != acked)) {
      acked = rd.consumed();
      drv.ack(acked);
    }
    const auto now = std::chrono::steady_clock::now();
    if (std::chrono::duration<double>(now - t_stats).count() >= stats_s) {
      const double dt = std::chrono::duration<double>(now - t_stats).count();
      const auto cv = drv.counters();
      std::fprintf(stderr, "[%.0f s] %llu records (%.0f/s), %llu undecodable, %llu after a loss, card dropped %u, status 0x%x;",
                   std::chrono::duration<double>(now - t0).count(), static_cast<unsigned long long>(n),
                   static_cast<double>(n - n_last) / dt, static_cast<unsigned long long>(bad),
                   static_cast<unsigned long long>(lost), drv.records_dropped(), drv.status());
      for (std::size_t i = 0; i < cv.size(); ++i)  // counters that moved
        if (cv[i] != c_last[i]) std::fprintf(stderr, " %s +%u", std::string(regs::kCounterNames[i]).c_str(), cv[i] - c_last[i]);
      std::fprintf(stderr, "\n");
      if (csv) std::fflush(csv);
      c_last = cv;
      n_last = n;
      t_stats = now;
    }
    if (for_s > 0 && std::chrono::duration<double>(now - t0).count() >= for_s) break;
    if (!got && sleep_us > 0) std::this_thread::sleep_for(std::chrono::microseconds(sleep_us));
  }
  drv.stop_ring();
  drv.ack(rd.consumed());
  if (csv && csv != stdout) std::fclose(csv);
  std::printf("stopped: %llu records, %llu undecodable, card dropped %u\n", static_cast<unsigned long long>(n),
              static_cast<unsigned long long>(bad), drv.records_dropped());
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  try {
    std::string cfg_path, csv;
    bool check = false;
    int slot_w = 5, tick_bits = 15, dmax = 10, sleep_us = 0;
    double stats_s = 1.0, for_s = 0;
    for (int i = 1; i < argc; ++i) {
      const std::string a = argv[i];
      const auto need = [&]() -> std::string {
        if (i + 1 >= argc) throw std::invalid_argument(a + " needs a value");
        return argv[++i];
      };
      if (a == "--check") check = true;
      else if (a == "--csv") csv = need();
      else if (a == "--stats") stats_s = std::stod(need());
      else if (a == "--sleep-us") sleep_us = std::stoi(need());
      else if (a == "--for") for_s = std::stod(need());
      else if (a == "--slot-w") slot_w = std::stoi(need());
      else if (a == "--tick-bits") tick_bits = std::stoi(need());
      else if (a == "--dmax") dmax = std::stoi(need());
      else if (a.rfind("--", 0) == 0) throw std::invalid_argument("unknown option " + a);
      else if (cfg_path.empty()) cfg_path = a;
      else throw std::invalid_argument("one config file");
    }
    if (cfg_path.empty()) {
      std::fprintf(stderr,
                   "usage: omdc_host <config> [--csv FILE|-] [--stats SEC] [--sleep-us N] [--for SEC]\n"
                   "       omdc_host <config> --check [--slot-w N] [--tick-bits N] [--dmax N]\n");
      return 2;
    }
    const OmdcConfig cfg = obl::hwmodel::load_omdc_config(cfg_path);
    if (cfg.auto_n && cfg.secs.empty()) throw std::invalid_argument("auto_securities is for the replay; list `security` lines");
    return check ? check_only(cfg, slot_w, tick_bits, dmax) : run(cfg, csv, stats_s, sleep_us, for_s);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "omdc_host: %s\n", e.what());
    return 2;
  }
}
