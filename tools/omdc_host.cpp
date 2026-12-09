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
//   omdc_host <config> --probe [--for SEC]
//       --probe: registers only (only `bar` and `clock_mhz` of the config are
//       used; no ring, nothing configured): ID / version / build parameters,
//       SCRATCH, the card's ns clock against the host's over SEC seconds
//       (default 1), STATUS and every counter. The first thing to run once the
//       card enumerates. Exit 1 if SCRATCH fails or the clock is off by more
//       than 500 ppm (wrong clock_mhz, or the core on a wrong clock).
//
//   omdc_host <config> --inject <capture.pcap> [--csv FILE]
//       --inject: no network needed. The capture's datagrams on the configured
//       channels are rebuilt as Ethernet frames and played into the core's MAC
//       inputs by the card's frame injector (INJ_* registers), one at a time,
//       with the card's ns clock stopped and loaded with each datagram's
//       capture time: the records are what the replay of the capture gives
//       (tools/omdc_csv_compare.py against omdc_rtl_replay's CSV). Both ports
//       are in test mode meanwhile (their MACs ignored), back to the MACs at
//       the end. Ends once every frame is in and every record read.
//
// Ring memory (`dma` in the config):
//   hugepage        one 2 MiB (or 1 GiB) hugepage, its physical address from
//                   /proc/self/pagemap. Needs root (CAP_SYS_ADMIN to see the
//                   frame numbers) and the IOMMU off or in passthrough
//                   (iommu=pt): the card writes to the physical address.
//   udmabuf <name>  a buffer of the u-dma-buf driver (/dev/<name>, physical
//                   address in /sys/class/u-dma-buf/<name>/phys_addr).
//   vfio            the card's device (from `bar`: .../0000:01:00.0/resource0)
//                   bound to vfio-pci; the BAR is mapped through VFIO and the
//                   ring is ordinary memory mapped for the card at an IOVA.
//                   Works with the IOMMU on; no root needed with access to
//                   /dev/vfio/<group> and a large enough RLIMIT_MEMLOCK.

#include <fcntl.h>
#include <linux/vfio.h>
#include <signal.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <cmath>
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
#include "obl/pcap/pcap.hpp"

#include <algorithm>
#include <map>
#include <memory>

#ifdef OMDC_HOST_SIM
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
#endif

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
  // A mapping someone else owns (VFIO).
  explicit BarBus(volatile std::uint32_t* base) : base_(base), own_(false) {}
  explicit BarBus(const std::string& path) {
    fd_ = ::open(path.c_str(), O_RDWR | O_SYNC);
    if (fd_ < 0) throw std::runtime_error("cannot open " + path + ": " + std::strerror(errno));
    void* p = ::mmap(nullptr, kSize, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, 0);
    if (p == MAP_FAILED) throw std::runtime_error("cannot map " + path + ": " + std::strerror(errno));
    base_ = static_cast<volatile std::uint32_t*>(p);
  }
  ~BarBus() {
    if (base_ && own_) ::munmap(const_cast<std::uint32_t*>(base_), kSize);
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
  bool own_ = true;
};

// ---------------------------------------------------------------- VFIO
// The device through vfio-pci: container (type 1 IOMMU), group, device fd;
// the BAR mapped from its region; bus mastering on; DMA memory mapped at an
// IOVA. Bind the card first, e.g.
//   echo vfio-pci | sudo tee /sys/bus/pci/devices/0000:01:00.0/driver_override
//   echo 0000:01:00.0 | sudo tee /sys/bus/pci/devices/0000:01:00.0/driver/unbind   (if bound)
//   echo 0000:01:00.0 | sudo tee /sys/bus/pci/drivers_probe
class Vfio {
 public:
  // `bar`: the sysfs resource file of the config, .../<domain:bus:dev.fn>/resource<N>.
  explicit Vfio(const std::string& bar) {
    const auto slash = bar.find_last_of('/');
    const std::string file = bar.substr(slash + 1), dir = bar.substr(0, slash);
    if (slash == std::string::npos || file.rfind("resource", 0) != 0 || file.size() != 9 || file[8] < '0' || file[8] > '5')
      throw std::runtime_error("dma vfio: `bar` must be .../<device>/resource0..5, not " + bar);
    bar_index_ = static_cast<unsigned>(file[8] - '0');
    bdf_ = dir.substr(dir.find_last_of('/') + 1);
    char link[256] = {};
    const ssize_t n = ::readlink((dir + "/iommu_group").c_str(), link, sizeof(link) - 1);
    if (n <= 0) throw std::runtime_error("dma vfio: " + dir + "/iommu_group missing (IOMMU off? then use dma hugepage)");
    const std::string grp = std::string(link, static_cast<std::size_t>(n));
    const std::string group_dev = "/dev/vfio/" + grp.substr(grp.find_last_of('/') + 1);

    container_ = ::open("/dev/vfio/vfio", O_RDWR);
    if (container_ < 0) throw sys_error("open /dev/vfio/vfio (vfio-pci module loaded?)");
    if (::ioctl(container_, VFIO_GET_API_VERSION) != VFIO_API_VERSION) throw std::runtime_error("VFIO API version");
    if (!::ioctl(container_, VFIO_CHECK_EXTENSION, VFIO_TYPE1_IOMMU)) throw std::runtime_error("VFIO: no type 1 IOMMU");
    group_ = ::open(group_dev.c_str(), O_RDWR);
    if (group_ < 0) throw sys_error("open " + group_dev + " (card bound to vfio-pci? permission?)");
    vfio_group_status gs{};
    gs.argsz = sizeof(gs);
    if (::ioctl(group_, VFIO_GROUP_GET_STATUS, &gs) < 0) throw sys_error("VFIO_GROUP_GET_STATUS");
    if (!(gs.flags & VFIO_GROUP_FLAGS_VIABLE))
      throw std::runtime_error("VFIO group " + group_dev + " not viable: bind every device of the group to vfio-pci");
    if (::ioctl(group_, VFIO_GROUP_SET_CONTAINER, &container_) < 0) throw sys_error("VFIO_GROUP_SET_CONTAINER");
    if (::ioctl(container_, VFIO_SET_IOMMU, VFIO_TYPE1_IOMMU) < 0) throw sys_error("VFIO_SET_IOMMU");
    device_ = ::ioctl(group_, VFIO_GROUP_GET_DEVICE_FD, bdf_.c_str());
    if (device_ < 0) throw sys_error("VFIO_GROUP_GET_DEVICE_FD " + bdf_);

    vfio_region_info ri{};
    ri.argsz = sizeof(ri);
    ri.index = bar_index_;
    if (::ioctl(device_, VFIO_DEVICE_GET_REGION_INFO, &ri) < 0) throw sys_error("VFIO_DEVICE_GET_REGION_INFO");
    if (!(ri.flags & VFIO_REGION_INFO_FLAG_MMAP) || ri.size < kBarBytes)
      throw std::runtime_error("BAR" + std::to_string(bar_index_) + " not mappable or smaller than 4 KiB");
    void* p = ::mmap(nullptr, kBarBytes, PROT_READ | PROT_WRITE, MAP_SHARED, device_, static_cast<off_t>(ri.offset));
    if (p == MAP_FAILED) throw sys_error("mmap BAR" + std::to_string(bar_index_));
    bar_ = static_cast<volatile std::uint32_t*>(p);

    // PCI command register: memory space and bus master (the card writes the ring).
    vfio_region_info ci{};
    ci.argsz = sizeof(ci);
    ci.index = VFIO_PCI_CONFIG_REGION_INDEX;
    if (::ioctl(device_, VFIO_DEVICE_GET_REGION_INFO, &ci) < 0) throw sys_error("config region");
    std::uint16_t cmd = 0;
    if (::pread(device_, &cmd, 2, static_cast<off_t>(ci.offset + 4)) != 2) throw sys_error("read PCI command");
    cmd |= 0x6;
    if (::pwrite(device_, &cmd, 2, static_cast<off_t>(ci.offset + 4)) != 2) throw sys_error("write PCI command");
  }
  ~Vfio() {
    if (dma_) {
      vfio_iommu_type1_dma_unmap um{};
      um.argsz = sizeof(um);
      um.iova = kIova;
      um.size = dma_size_;
      ::ioctl(container_, VFIO_IOMMU_UNMAP_DMA, &um);
      ::munmap(dma_, dma_size_);
    }
    if (bar_) ::munmap(const_cast<std::uint32_t*>(bar_), kBarBytes);
    if (device_ >= 0) ::close(device_);
    if (group_ >= 0) ::close(group_);
    if (container_ >= 0) ::close(container_);
  }
  Vfio(const Vfio&) = delete;
  Vfio& operator=(const Vfio&) = delete;

  volatile std::uint32_t* bar() const { return bar_; }
  const std::string& device() const { return bdf_; }

  // `bytes` of host memory the card can write, at IOVA kIova (any pages: the
  // IOMMU makes them contiguous for the card). One mapping per run.
  std::pair<std::uint8_t*, std::uint64_t> map_dma(std::size_t bytes) {
    if (dma_) throw std::logic_error("map_dma twice");
    dma_size_ = (bytes + 0x1FFFFF) & ~std::size_t{0x1FFFFF};
    void* p = ::mmap(nullptr, dma_size_, PROT_READ | PROT_WRITE, MAP_SHARED | MAP_ANONYMOUS | MAP_POPULATE, -1, 0);
    if (p == MAP_FAILED) throw sys_error("mmap ring memory");
    vfio_iommu_type1_dma_map m{};
    m.argsz = sizeof(m);
    m.flags = VFIO_DMA_MAP_FLAG_READ | VFIO_DMA_MAP_FLAG_WRITE;
    m.vaddr = reinterpret_cast<std::uintptr_t>(p);
    m.iova = kIova;
    m.size = dma_size_;
    if (::ioctl(container_, VFIO_IOMMU_MAP_DMA, &m) < 0) {
      const auto e = sys_error("VFIO_IOMMU_MAP_DMA (RLIMIT_MEMLOCK too small? ulimit -l)");
      ::munmap(p, dma_size_);
      throw e;
    }
    dma_ = static_cast<std::uint8_t*>(p);
    return {dma_, kIova};
  }

 private:
  static constexpr std::size_t kBarBytes = 4096;
  static constexpr std::uint64_t kIova = 1ull << 32;  // clear of the usual reserved windows below 4 GiB
  static std::runtime_error sys_error(const std::string& what) {
    return std::runtime_error(what + ": " + std::strerror(errno));
  }
  std::string bdf_;
  unsigned bar_index_ = 0;
  int container_ = -1, group_ = -1, device_ = -1;
  volatile std::uint32_t* bar_ = nullptr;
  std::uint8_t* dma_ = nullptr;
  std::size_t dma_size_ = 0;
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
  const std::uint32_t ver = bus.read32(regs::VERSION);
  std::printf("core: version %u.%u, CH_W %d, SLOT_W %d (%d slots), DMAX %d, %d recovery pairs, %d spread tables, TB %d, %d counters\n",
              ver >> 16, ver & 0xFFFF, p.ch_w, p.slot_w, 1 << p.slot_w, p.dmax, p.nrec, p.ntab, p.tick_bits, p.ncnt);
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

// --probe. `now()` is the host's time in ns, `pause(sec)` waits about that long.
template <class Bus, class Now, class Pause>
int probe_only(Bus& bus, const OmdcConfig& cfg, double sec, Now&& now, Pause&& pause) {
  OmdcDriver<Bus> drv = bring_up(bus);
  int fails = 0;
  std::vector<std::uint32_t> pats = {0u, 0xFFFFFFFFu, 0xA5A5A5A5u, 0x5A5A5A5Au};
  for (int b = 0; b < 32; ++b) pats.push_back(1u << b);
  for (const std::uint32_t v : pats) {
    bus.write32(regs::SCRATCH, v);
    const std::uint32_t r = bus.read32(regs::SCRATCH);
    if (r != v) {
      if (fails < 5) std::printf("SCRATCH: wrote 0x%08x, read 0x%08x\n", v, r);
      ++fails;
    }
  }
  std::printf("SCRATCH: %zu patterns, %s\n", pats.size(), fails ? "FAILED" : "ok");

  drv.set_clock_mhz(cfg.clock_mhz);
  drv.load_time(wall_ns());
  const std::uint64_t c0 = drv.time();
  const double h0 = now();
  pause(sec);
  const std::uint64_t c1 = drv.time();
  const double h1 = now();
  const double ratio = static_cast<double>(c1 - c0) / (h1 - h0);
  const double ppm = (ratio - 1.0) * 1e6;
  std::printf("clock: %.6f MHz configured; card %llu ns in %.0f host ns: %+.1f ppm\n", cfg.clock_mhz,
              static_cast<unsigned long long>(c1 - c0), h1 - h0, ppm);
  const bool clock_ok = std::abs(ppm) <= 500;
  if (!clock_ok) std::printf("clock: off by more than 500 ppm (clock_mhz, or the clock the core runs on)\n");

  const std::uint32_t st = drv.status();
  std::printf("STATUS 0x%08x: idle %d, book engine idle %d, record output idle %d, AXI idle %d, recovery pairs live 0x%x\n", st,
              (st & regs::kStIdle) != 0, (st & regs::kStEngineIdle) != 0, (st & regs::kStSnapIdle) != 0,
              (st & regs::kStAxiIdle) != 0, st >> regs::kStRecLiveShift);
  if (drv.has_injector()) {
    const std::uint32_t is = bus.read32(regs::INJ_STATUS);
    std::printf("frame injector: test mode 0x%x (in effect 0x%x), busy %d, %u frames injected\n", bus.read32(regs::INJ_MODE),
                (is >> regs::kInjSelShift) & 3u, (is & regs::kInjBusy) != 0, drv.injected());
  }
  const auto cv = drv.counters();
  for (std::size_t i = 0; i < cv.size(); ++i)
    std::printf("  %-26s %10u%s", std::string(regs::kCounterNames[i]).c_str(), cv[i], i % 3 == 2 || i + 1 == cv.size() ? "\n" : "");
  return fails == 0 && clock_ok ? 0 : 1;
}

// --inject: the capture's datagrams on the configured channels as frames,
// in capture time order.
struct InjFrame {
  std::uint64_t ts;
  int port;
  std::vector<std::uint8_t> bytes;
};

std::vector<InjFrame> inject_frames(const OmdcConfig& cfg, const std::string& path) {
  std::map<std::uint64_t, const OmdcConfig::Entry*> by_ep;
  for (const auto& e : cfg.entries) by_ep[(std::uint64_t{e.ip} << 16) | e.port] = &e;
  const obl::pcap::Capture cap = obl::pcap::load(path);
  std::vector<InjFrame> out;
  std::size_t big = 0;
  for (const auto& d : cap.datagrams) {
    const auto it = by_ep.find((std::uint64_t{d.dst_ip} << 16) | d.dst_port);
    if (it == by_ep.end()) continue;
    InjFrame f{d.ts_ns, it->second->line_b ? 1 : 0,
               obl::pcap::udp_frame(0x0A000001u, d.dst_ip, d.dst_port, d.dst_port, cap.payload(d), d.length)};
    if (f.bytes.size() < 60) f.bytes.resize(60, 0);
    if (f.bytes.size() > regs::kInjBufBytes) {
      ++big;
      continue;
    }
    out.push_back(std::move(f));
  }
  std::stable_sort(out.begin(), out.end(), [](const InjFrame& a, const InjFrame& b) { return a.ts < b.ts; });
  std::printf("inject: %zu frames of %s on the configured channels", out.size(), path.c_str());
  if (big) std::printf(" (%zu over %u bytes left out)", big, regs::kInjBufBytes);
  std::printf("\n");
  return out;
}

// Plays the frames, one whenever the core is idle (so each is processed at its
// own capture time; the record loop runs in between and keeps the ring from
// filling). Then the clock runs again (held packets expire) and the MACs are
// back.
class Injector {
 public:
  Injector(std::vector<InjFrame> f, double clock_mhz) : f_(std::move(f)), clock_mhz_(clock_mhz) {}

  template <class Drv>
  void step(Drv& drv) {
    if (!started_) {
      if (!drv.has_injector()) throw std::runtime_error("this core has no frame injector (VERSION minor < 1)");
      drv.set_time_inc(0);
      if (!drv.set_inject_mode(3, 100'000)) throw std::runtime_error("test mode not in effect (a MAC keeps a frame open)");
      started_ = true;
    }
    for (int k = 0; k < 64 && next_ < f_.size(); ++k) {
      if (drv.inject_busy() || !(drv.status() & regs::kStIdle)) return;
      const InjFrame& f = f_[next_++];
      drv.load_time(f.ts);
      if (!drv.inject(f.port, f.bytes.data(), f.bytes.size())) throw std::runtime_error("frame injector stuck");
    }
    if (next_ == f_.size() && !ended_ && !drv.inject_busy() && (drv.status() & regs::kStIdle)) {
      ended_ = true;
      drv.set_clock_mhz(clock_mhz_);
      if (!drv.set_inject_mode(0, 100'000)) throw std::runtime_error("test mode did not end");
      std::printf("inject: %u frames injected\n", drv.injected());
    }
  }
  // Every frame in, back to the MACs.
  bool ended() const { return ended_; }

 private:
  std::vector<InjFrame> f_;
  double clock_mhz_;
  std::size_t next_ = 0;
  bool started_ = false, ended_ = false;
};

// The run ends once every frame is in, the core and the record output are
// idle and every record has been read.
template <class Drv>
bool inject_done(const Injector& inj, Drv& drv, std::uint32_t consumed) {
  constexpr std::uint32_t idle_bits = regs::kStIdle | regs::kStSnapIdle | regs::kStAxiIdle;
  return inj.ended() && (drv.status() & idle_bits) == idle_bits && drv.records_started() == consumed;
}

struct Opts {
  std::string csv;
  std::string inject_pcap;
  double stats_s = 1.0;
  double for_s = 0;
  int sleep_us = 0;
  std::string sim_pcap;
  std::uint64_t compress = 1;
};

// Bring-up and the record loop. `ring(bytes)` provides the ring memory
// ({virtual, bus address}); `idle(drv)` runs when no record is waiting;
// `done(drv, consumed)` ends the run (the card: never).
template <class Bus, class Ring, class Idle, class Done>
int serve(Bus& bus, const OmdcConfig& cfg, const Opts& o, Ring&& ring, Idle&& idle, Done&& done) {
  OmdcDriver<Bus> drv = bring_up(bus);
  const int dmax = drv.params().dmax;
  OmdcConfig c = cfg;
  for (auto& s : c.secs)
    if (s.table < 0) s.table = 0;
  const std::size_t bytes = (std::size_t{1} << c.ring_log2) * static_cast<std::size_t>(obl::hwmodel::record_lines(dmax)) * 64;
  const auto [ring_virt, ring_phys] = ring(bytes);
  std::memset(ring_virt, 0xFF, bytes);  // no stale line matches an expected record index
  std::printf("ring: 2^%d records, %zu bytes at bus address 0x%llx\n", c.ring_log2, bytes,
              static_cast<unsigned long long>(ring_phys));

  // Clock: the card's ns counter set to the wall clock (records carry it).
  drv.set_clock_mhz(c.clock_mhz);
  drv.load_time(wall_ns());
  if (const std::string err = obl::hwmodel::configure(drv, c); !err.empty()) throw std::runtime_error(err);
  RingReader rd(ring_virt, c.ring_log2, dmax);
  if (!drv.start_ring(ring_phys, c.ring_log2)) throw std::runtime_error("the record output did not stop / restart");
  std::printf("running (Ctrl-C stops)\n");

  std::FILE* csv = nullptr;
  if (!o.csv.empty()) {
    csv = o.csv == "-" ? stdout : std::fopen(o.csv.c_str(), "w");
    if (!csv) throw std::runtime_error("cannot create " + o.csv);
    obl::hwmodel::csv_header(csv, c.depth);
  }
  ::signal(SIGINT, on_signal);
  ::signal(SIGTERM, on_signal);

  const auto t0 = std::chrono::steady_clock::now();
  auto t_stats = t0;
  std::uint64_t n = 0, bad = 0, lost = 0, n_last = 0;
  std::uint32_t acked = 0;
  std::vector<std::uint32_t> c_last = drv.counters();
  bool gone = false;  // the card stopped answering (link down, removed, reset): reads return all ones
  const auto stats = [&](std::chrono::steady_clock::time_point now) {
    if (const std::uint32_t id = bus.read32(regs::ID); id != regs::kId) {
      std::fprintf(stderr, "card not answering: ID reads 0x%08x (PCIe link down, card reset or removed)\n", id);
      gone = true;
      g_stop = true;
      return;
    }
    const double dt = std::chrono::duration<double>(now - t_stats).count();
    const auto cv = drv.counters();
    std::fprintf(stderr, "[%.0f s] %llu records (%.0f/s), %llu undecodable, %llu after a loss, card dropped %u, status 0x%x;",
                 std::chrono::duration<double>(now - t0).count(), static_cast<unsigned long long>(n),
                 dt > 0 ? static_cast<double>(n - n_last) / dt : 0.0, static_cast<unsigned long long>(bad),
                 static_cast<unsigned long long>(lost), drv.records_dropped(), drv.status());
    for (std::size_t i = 0; i < cv.size(); ++i)  // counters that moved
      if (cv[i] != c_last[i]) std::fprintf(stderr, " %s +%u", std::string(regs::kCounterNames[i]).c_str(), cv[i] - c_last[i]);
    std::fprintf(stderr, "\n");
    if (csv) std::fflush(csv);
    c_last = cv;
    n_last = n;
    t_stats = now;
  };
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
    if (std::chrono::duration<double>(now - t_stats).count() >= o.stats_s) stats(now);
    if (o.for_s > 0 && std::chrono::duration<double>(now - t0).count() >= o.for_s) break;
    if (!got) {
      if (done(drv, rd.consumed())) break;
      idle(drv);
    }
  }
  if (gone) {
    if (csv && csv != stdout) std::fclose(csv);
    std::printf("stopped: %llu records, card not answering\n", static_cast<unsigned long long>(n));
    return 1;
  }
  stats(std::chrono::steady_clock::now());
  if (gone) return 1;
  drv.stop_ring();
  drv.ack(rd.consumed());
  if (csv && csv != stdout) std::fclose(csv);
  const std::uint32_t dropped = drv.records_dropped();
  std::printf("stopped: %llu records, %llu undecodable, %llu after a loss, card dropped %u\n",
              static_cast<unsigned long long>(n), static_cast<unsigned long long>(bad),
              static_cast<unsigned long long>(lost), dropped);
  return bad == 0 && lost == 0 && dropped == 0 ? 0 : 1;
}

#ifndef OMDC_HOST_SIM
int run(const OmdcConfig& cfg, const Opts& o) {
  if (cfg.bar.empty()) throw std::invalid_argument("no `bar` in the config (e.g. /sys/bus/pci/devices/0000:01:00.0/resource0)");
  std::unique_ptr<Vfio> vfio;
  if (cfg.dma == "vfio") {
    vfio = std::make_unique<Vfio>(cfg.bar);
    std::printf("vfio: %s, ring at IOVA\n", vfio->device().c_str());
  }
  BarBus bus = vfio ? BarBus(vfio->bar()) : BarBus(cfg.bar);
  DmaBuffer buf;
  const auto ring = [&](std::size_t bytes) {
    if (vfio) return vfio->map_dma(bytes);
    if (cfg.dma == "udmabuf") alloc_udmabuf(buf, cfg.udmabuf, bytes);
    else alloc_hugepage(buf, bytes);
    return std::pair<std::uint8_t*, std::uint64_t>{buf.virt, buf.phys};
  };
  if (!o.inject_pcap.empty()) {
    Injector inj(inject_frames(cfg, o.inject_pcap), cfg.clock_mhz);
    const auto done = [&](OmdcDriver<BarBus>& drv, std::uint32_t consumed) { return inject_done(inj, drv, consumed); };
    return serve(bus, cfg, o, ring, [&](OmdcDriver<BarBus>& drv) { inj.step(drv); }, done);
  }
  const auto idle = [&](auto&) {
    if (o.sleep_us > 0) std::this_thread::sleep_for(std::chrono::microseconds(o.sleep_us));
  };
  return serve(bus, cfg, o, ring, idle, [](auto&, std::uint32_t) { return false; });
}

int probe(const OmdcConfig& cfg, double sec) {
  if (cfg.bar.empty()) throw std::invalid_argument("no `bar` in the config (e.g. /sys/bus/pci/devices/0000:01:00.0/resource0)");
  std::unique_ptr<Vfio> vfio;
  if (cfg.dma == "vfio") vfio = std::make_unique<Vfio>(cfg.bar);
  BarBus bus = vfio ? BarBus(vfio->bar()) : BarBus(cfg.bar);
  const auto now = [] {
    return static_cast<double>(
        std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::steady_clock::now().time_since_epoch()).count());
  };
  return probe_only(bus, cfg, sec, now, [](double s) { std::this_thread::sleep_for(std::chrono::duration<double>(s)); });
}
#endif

#ifdef OMDC_HOST_SIM
// The card replaced by the Verilated omdc_system (hw/tb/omdc_system_sim.hpp):
// the capture's datagrams on the configured channels go into the two MAC
// ports at line rate (time offsets / `compress`); the simulation advances
// with every register access and while the loop is idle. Ends once the
// capture is in, the core is idle and every record has been read.
// --probe on the simulated core: host time = simulated cycles at clock_mhz,
// so the ns clock must agree to well under a ppm.
int probe_sim(const OmdcConfig& cfg) {
  Sim sim;
  SimBus bus{sim};
  const double period = 1e3 / cfg.clock_mhz;
  const auto now = [&] { return static_cast<double>(sim.cycles) * period; };
  const auto pause = [&](double) {
    for (int i = 0; i < 200000; ++i) sim.tick();
  };
  const int rc = probe_only(bus, cfg, 0, now, pause);
  return rc != 0 || g_failures != 0 ? 1 : 0;
}

int inject_sim(const OmdcConfig& cfg, const Opts& o) {
  Injector inj(inject_frames(cfg, o.inject_pcap), cfg.clock_mhz);
  Sim sim;
  SimBus bus{sim};
  sim.lad.base = cfg.ladder_base;
  sim.lad.r_lat = sim.lad.b_lat = 25;
  sim.lad.size = OmdcDriver<SimBus>::ladder_bytes(OMDC_SLOT_W, kTickBits);
  const auto ring = [&](std::size_t bytes) {
    sim.mem.assign(bytes, 0xFF);
    return std::pair<std::uint8_t*, std::uint64_t>{sim.mem.data(), kRingBase};
  };
  const auto idle = [&](OmdcDriver<SimBus>& drv) {
    inj.step(drv);
    for (int i = 0; i < 16; ++i) sim.tick();
  };
  const auto done = [&](OmdcDriver<SimBus>& drv, std::uint32_t consumed) { return inject_done(inj, drv, consumed); };
  const int rc = serve(bus, cfg, o, ring, idle, done);
  std::printf("sim: %llu cycles, %llu register accesses\n", static_cast<unsigned long long>(sim.cycles),
              static_cast<unsigned long long>(bus.accesses));
  return rc != 0 || g_failures != 0 || sim.axi_bad != 0 ? 1 : 0;
}

int run_sim(const OmdcConfig& cfg, const Opts& o) {
  std::map<std::uint64_t, const OmdcConfig::Entry*> by_ep;
  for (const auto& e : cfg.entries) by_ep[(std::uint64_t{e.ip} << 16) | e.port] = &e;
  const pcap::Capture cap = pcap::load(o.sim_pcap);
  std::vector<Dg> dgs;
  for (const auto& d : cap.datagrams) {
    const auto it = by_ep.find((std::uint64_t{d.dst_ip} << 16) | d.dst_port);
    if (it == by_ep.end()) continue;
    Dg g;
    g.ts = d.ts_ns;
    g.ch = it->second->ch;
    g.line = it->second->line_b ? 1 : 0;
    g.ip = d.dst_ip;
    g.port = d.dst_port;
    g.payload.assign(cap.payload(d), cap.payload(d) + d.length);
    dgs.push_back(std::move(g));
  }
  std::stable_sort(dgs.begin(), dgs.end(), [](const Dg& a, const Dg& b) { return a.ts < b.ts; });
  std::printf("sim: %zu datagrams of %s on the configured channels\n", dgs.size(), o.sim_pcap.c_str());
  Sim sim;
  SimBus bus{sim};
  sim.lad.base = cfg.ladder_base;
  sim.lad.r_lat = sim.lad.b_lat = 25;
  bool traffic = false;
  const auto ring = [&](std::size_t bytes) {
    sim.mem.assign(bytes, 0xFF);
    return std::pair<std::uint8_t*, std::uint64_t>{sim.mem.data(), kRingBase};
  };
  const auto idle = [&](auto&) {
    if (!traffic) {  // configured and running: the capture goes in
      traffic = true;
      const Schedule sc = line_rate_schedule(dgs, o.compress);
      std::uint64_t port_end[2] = {0, 0};
      for (const std::size_t i : sc.by_start) {
        const Dg& d = sc.w[i];
        const std::uint64_t st = sc.start[i];
        const std::size_t gap = st > port_end[d.line] ? st - port_end[d.line] : 0;
        const auto f = make_frame(d);
        sim.queue(d.line, f, gap);
        port_end[d.line] = std::max(st, port_end[d.line]) + (f.size() + 3) / 4;
      }
    }
    for (int i = 0; i < 64; ++i) sim.tick();
  };
  const auto done = [&](OmdcDriver<SimBus>& drv, std::uint32_t consumed) {
    if (!traffic || sim.mac_busy()) return false;
    constexpr std::uint32_t idle_bits = regs::kStIdle | regs::kStSnapIdle | regs::kStAxiIdle;
    return (drv.status() & idle_bits) == idle_bits && drv.records_started() == consumed;
  };
  // the ladder size is known after probe(): AxiMem64 accepts the whole region
  sim.lad.size = OmdcDriver<SimBus>::ladder_bytes(OMDC_SLOT_W, kTickBits);
  const int rc = serve(bus, cfg, o, ring, idle, done);
  std::printf("sim: %llu cycles, %llu register accesses, front end refused %u frames\n",
              static_cast<unsigned long long>(sim.cycles), static_cast<unsigned long long>(bus.accesses),
              OmdcDriver<SimBus>(bus).counter("fifo_overflows"));
  return rc != 0 || g_failures != 0 || sim.axi_bad != 0 ? 1 : 0;
}
#endif

}  // namespace

int main(int argc, char** argv) {
  try {
    std::string cfg_path;
    Opts o;
    bool check = false, probe_mode = false;
    int slot_w = 5, tick_bits = 15, dmax = 10;
    for (int i = 1; i < argc; ++i) {
      const std::string a = argv[i];
      const auto need = [&]() -> std::string {
        if (i + 1 >= argc) throw std::invalid_argument(a + " needs a value");
        return argv[++i];
      };
      if (a == "--check") check = true;
      else if (a == "--probe") probe_mode = true;
      else if (a == "--csv") o.csv = need();
      else if (a == "--stats") o.stats_s = std::stod(need());
      else if (a == "--sleep-us") o.sleep_us = std::stoi(need());
      else if (a == "--for") o.for_s = std::stod(need());
      else if (a == "--inject") o.inject_pcap = need();
#ifdef OMDC_HOST_SIM
      else if (a == "--sim") o.sim_pcap = need();
      else if (a == "--compress") o.compress = std::stoull(need());
#endif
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
                   "       omdc_host <config> --inject <capture.pcap> [--csv FILE|-]\n"
                   "       omdc_host_sim <config> --sim <capture.pcap> [--compress K] [--csv FILE|-]\n"
                   "       omdc_host_sim <config> --inject <capture.pcap> [--csv FILE|-]\n"
                   "       omdc_host <config> --check [--slot-w N] [--tick-bits N] [--dmax N]\n"
                   "       omdc_host <config> --probe [--for SEC]\n");
      return 2;
    }
    const OmdcConfig cfg = obl::hwmodel::load_omdc_config(cfg_path);
    if (cfg.auto_n && cfg.secs.empty()) throw std::invalid_argument("auto_securities is for the replay; list `security` lines");
    if (check) return check_only(cfg, slot_w, tick_bits, dmax);
#ifdef OMDC_HOST_SIM
    if (probe_mode) return probe_sim(cfg);
    if (!o.inject_pcap.empty()) return inject_sim(cfg, o);
    if (o.sim_pcap.empty())
      throw std::invalid_argument("this build runs on the simulated core: --sim <capture.pcap> or --inject <capture.pcap>");
    return run_sim(cfg, o);
#else
    if (probe_mode) return probe(cfg, o.for_s > 0 ? o.for_s : 1.0);
    return run(cfg, o);
#endif
  } catch (const std::exception& e) {
    std::fprintf(stderr, "omdc_host: %s\n", e.what());
    return 2;
  }
}
