#pragma once
// Configuration of the OMD-C core: the text format shared by the host
// application (tools/omdc_host.cpp) and the RTL replay (tools/
// omdc_rtl_replay.cpp), and the bring-up sequence that writes it through
// the driver (configure()). The Verilated system's host side (hw/tb/
// omdc_system_sim.hpp) configures the core with configure() too, so the
// sequence the card gets is the one tested against the RTL.
//
// One directive per line, '#' starts a comment:
//   channel <ch> <A group>:<port> [<B group>:<port>]
//                      a feed channel and its lines (channel table entries)
//   refresh <refresh ch> <real-time ch>      a recovery pair
//   spread_file <path> spread tables in omdc::parse_spread_tables format
//                      (a relative path is taken from the config file's directory)
//   spread <table> <code>                    hardware spread table <- table code
//                      (none: table 0 = Part A before 2025, code 1)
//   security <SecurityCode> <ch> [<table>]   subscribed, slots in order; without a
//                      table: from the Security Definition's code (replay), else 0
//   auto_securities <N>                      (replay) the first N securities defined
//   depth <1..DMAX>    bucket_bits <n>       book depth, order table bucket bits
//   late_join <0|1>    hold_ns <ns>          dedup_ns <ns>        clock_mhz <MHz>
//   ladder_base <addr> price ladder region in card memory (HBM / DDR byte address)
//   (host application only)
//   bar <path>         the BAR's sysfs resource file
//   ring_log2 <n>      2^n records in the ring
//   dma hugepage | udmabuf <name> | vfio     where the ring lives (vfio: the
//                      device of `bar`, bound to vfio-pci; works with the IOMMU on)

#include <cstdint>
#include <cstdio>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include "obl/hwmodel/book_engine.hpp"
#include "obl/hwmodel/omdc_driver.hpp"
#include "obl/omdc/spread_table.hpp"

namespace obl::hwmodel {

struct OmdcConfig {
  struct Entry {  // channel table entry
    std::uint32_t ip = 0;
    std::uint16_t port = 0;
    std::uint32_t ch = 0;
    bool line_b = false;
  };
  struct Security {
    std::uint32_t code = 0, ch = 0;
    int table = -1;  // -1: from the Security Definition (replay), else table 0
  };
  std::vector<Entry> entries;
  std::uint32_t channels = 0;  // highest channel + 1
  std::vector<std::pair<std::uint32_t, std::uint32_t>> pairs;
  std::map<int, omdc::SpreadTable> file_tables;  // by table code
  std::map<int, int> table_code;                 // hardware table -> code
  std::vector<omdc::SpreadTable> tables;         // if set: the hardware tables as such
  std::vector<Security> secs;
  std::size_t auto_n = 0;
  int depth = 5;
  int bucket_bits = 12;
  bool late_join = true;
  std::uint64_t hold_ns = 50'000;
  std::uint64_t dedup_ns = 1'000'000'000;
  double clock_mhz = 322.265625;
  std::uint64_t ladder_base = 0;
  // host application
  std::string bar;
  int ring_log2 = 12;
  std::string dma = "hugepage";
  std::string udmabuf;

  // The spread table of a code (spread_file, or the built-in Part A table for code 1).
  omdc::SpreadTable table_for_code(int code) const {
    if (const auto it = file_tables.find(code); it != file_tables.end()) return it->second;
    if (code == 1) return omdc::part_a_pre_2025();
    throw std::invalid_argument("no spread table for code " + std::to_string(code) + " (spread_file)");
  }
  // Hardware spread tables 0 .. n-1 (unused ones: Part A).
  std::vector<omdc::SpreadTable> hw_tables() const {
    if (!tables.empty()) return tables;
    const std::map<int, int> tc = table_code.empty() ? std::map<int, int>{{0, 1}} : table_code;
    std::vector<omdc::SpreadTable> v(static_cast<std::size_t>(tc.rbegin()->first + 1), omdc::part_a_pre_2025());
    for (const auto& [t, code] : tc) v[static_cast<std::size_t>(t)] = table_for_code(code);
    return v;
  }
  // The hardware table that holds a code (-1: none).
  int table_of_code(int code) const {
    if (table_code.empty()) return code == 1 ? 0 : -1;
    for (const auto& [t, c] : table_code)
      if (c == code) return t;
    return -1;
  }
};

inline std::uint32_t parse_ipv4(const std::string& s) {
  unsigned a, b, c, d;
  char tail;
  if (std::sscanf(s.c_str(), "%u.%u.%u.%u%c", &a, &b, &c, &d, &tail) != 4 || a > 255 || b > 255 || c > 255 || d > 255)
    throw std::invalid_argument("bad IPv4 address '" + s + "'");
  return (a << 24) | (b << 16) | (c << 8) | d;
}

inline std::string ipv4_str(std::uint32_t a) {
  char b[16];
  std::snprintf(b, sizeof(b), "%u.%u.%u.%u", a >> 24, (a >> 16) & 255, (a >> 8) & 255, a & 255);
  return b;
}

inline std::string read_text_file(const std::string& path) {
  std::ifstream f(path);
  if (!f) throw std::runtime_error("cannot read " + path);
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

// `dir`: where relative paths (spread_file) are taken from.
inline OmdcConfig parse_omdc_config(const std::string& text, const std::string& name = "config",
                                    const std::string& dir = "") {
  OmdcConfig c;
  std::istringstream lines(text);
  std::string line;
  int n = 0;
  while (std::getline(lines, line)) {
    ++n;
    if (const auto h = line.find('#'); h != std::string::npos) line.resize(h);
    std::istringstream in(line);
    std::string kw;
    if (!(in >> kw)) continue;
    const auto bad = [&](const std::string& why) {
      throw std::invalid_argument(name + ":" + std::to_string(n) + ": " + why);
    };
    const auto endpoint = [&](const std::string& s, std::uint32_t ch, bool line_b) {
      const auto colon = s.rfind(':');
      if (colon == std::string::npos) bad("expected <group>:<port>, got '" + s + "'");
      OmdcConfig::Entry e;
      try {
        e.ip = parse_ipv4(s.substr(0, colon));
        const unsigned long p = std::stoul(s.substr(colon + 1));
        if (p == 0 || p > 65535) bad("bad UDP port in '" + s + "'");
        e.port = static_cast<std::uint16_t>(p);
      } catch (const std::invalid_argument& x) {
        bad(x.what());
      }
      e.ch = ch;
      e.line_b = line_b;
      c.entries.push_back(e);
    };
    try {
      if (kw == "channel") {
        std::uint32_t ch;
        std::string a, b;
        if (!(in >> ch >> a)) bad("channel <ch> <A group>:<port> [<B group>:<port>]");
        endpoint(a, ch, false);
        if (in >> b) endpoint(b, ch, true);
        c.channels = std::max(c.channels, ch + 1);
      } else if (kw == "refresh") {
        std::uint32_t r, t;
        if (!(in >> r >> t)) bad("refresh <refresh ch> <real-time ch>");
        c.pairs.push_back({r, t});
      } else if (kw == "spread_file") {
        std::string p;
        if (!(in >> p)) bad("spread_file <path>");
        if (p[0] != '/' && !dir.empty()) p = dir + "/" + p;
        for (const auto& [code, t] : omdc::parse_spread_tables(read_text_file(p))) c.file_tables[code] = t;
      } else if (kw == "spread") {
        int t, code;
        if (!(in >> t >> code) || t < 0) bad("spread <table> <code>");
        c.table_code[t] = code;
      } else if (kw == "security") {
        OmdcConfig::Security s;
        if (!(in >> s.code >> s.ch)) bad("security <SecurityCode> <ch> [<table>]");
        if (!(in >> s.table)) s.table = -1;
        c.secs.push_back(s);
      } else if (kw == "auto_securities") {
        if (!(in >> c.auto_n)) bad("auto_securities <N>");
      } else if (kw == "depth") {
        if (!(in >> c.depth) || c.depth < 1) bad("depth <n>");
      } else if (kw == "bucket_bits") {
        if (!(in >> c.bucket_bits) || c.bucket_bits < 1) bad("bucket_bits <n>");
      } else if (kw == "late_join") {
        int v;
        if (!(in >> v) || (v != 0 && v != 1)) bad("late_join 0|1");
        c.late_join = v != 0;
      } else if (kw == "hold_ns") {
        if (!(in >> c.hold_ns)) bad("hold_ns <ns>");
      } else if (kw == "dedup_ns") {
        if (!(in >> c.dedup_ns)) bad("dedup_ns <ns>");
      } else if (kw == "clock_mhz") {
        if (!(in >> c.clock_mhz) || c.clock_mhz <= 0) bad("clock_mhz <MHz>");
      } else if (kw == "ladder_base") {
        std::string v;
        if (!(in >> v)) bad("ladder_base <address>");
        c.ladder_base = std::stoull(v, nullptr, 0);
      } else if (kw == "bar") {
        if (!(in >> c.bar)) bad("bar <sysfs resource file>");
      } else if (kw == "ring_log2") {
        if (!(in >> c.ring_log2) || c.ring_log2 < 1 || c.ring_log2 > 24) bad("ring_log2 1..24");
      } else if (kw == "dma") {
        if (!(in >> c.dma) || (c.dma != "hugepage" && c.dma != "udmabuf" && c.dma != "vfio"))
          bad("dma hugepage | udmabuf <name> | vfio");
        if (c.dma == "udmabuf" && !(in >> c.udmabuf)) bad("dma udmabuf <name>");
      } else {
        bad("unknown directive '" + kw + "'");
      }
    } catch (const std::invalid_argument& x) {
      const std::string w = x.what();
      if (w.rfind(name + ":", 0) == 0) throw;
      bad(w);
    } catch (const std::out_of_range&) {
      bad("number out of range");
    }
  }
  return c;
}

inline OmdcConfig load_omdc_config(const std::string& path) {
  const auto sl = path.rfind('/');
  return parse_omdc_config(read_text_file(path), path, sl == std::string::npos ? "" : path.substr(0, sl));
}

// Checks the configuration against the core's build parameters (probe() done).
// Securities must have their tables resolved (table >= 0) by now. Returns "" or
// the first problem.
template <class Bus>
std::string check(const OmdcDriver<Bus>& drv, const OmdcConfig& c, std::size_t chan_entries = 8) {
  const auto& p = drv.params();
  const auto rec_pairs = static_cast<std::size_t>(p.nrec);
  const std::uint32_t nch = 1u << p.ch_w;
  if (c.entries.size() > chan_entries) return "more than " + std::to_string(chan_entries) + " channel table entries";
  for (const auto& e : c.entries)
    if (e.ch >= nch) return "channel " + std::to_string(e.ch) + " beyond the core's " + std::to_string(nch);
  if (c.pairs.size() > rec_pairs) return "more than " + std::to_string(rec_pairs) + " recovery pairs";
  for (const auto& [r, t] : c.pairs)
    if (r >= nch || t >= nch || r == t) return "bad recovery pair " + std::to_string(r) + " -> " + std::to_string(t);
  if (c.depth > p.dmax) return "depth " + std::to_string(c.depth) + " above the core's " + std::to_string(p.dmax);
  const auto tabs = c.hw_tables();
  if (tabs.size() > static_cast<std::size_t>(p.ntab)) return "spread table index beyond the core's " + std::to_string(p.ntab);
  for (std::size_t t = 0; t < tabs.size(); ++t) {
    if (tabs[t].bands().size() > static_cast<std::size_t>(kMaxBands)) return "spread table " + std::to_string(t) + ": too many bands";
    const HwSpread h = HwSpread::from(tabs[t]);
    const auto& last = h.band[static_cast<std::size_t>(h.nbands - 1)];
    const std::uint64_t ticks = last.base + static_cast<std::uint64_t>((last.upper - last.lo) / last.step) + 1;
    if (ticks > (std::uint64_t{1} << p.tick_bits))
      return "spread table " + std::to_string(t) + ": " + std::to_string(ticks) + " ticks, the core has " +
             std::to_string(1u << p.tick_bits);
  }
  if (c.secs.size() > (std::size_t{1} << p.slot_w))
    return std::to_string(c.secs.size()) + " securities, the core has " + std::to_string(1u << p.slot_w) + " slots";
  for (const auto& s : c.secs) {
    if (s.code >= (1u << 17)) return "SecurityCode " + std::to_string(s.code) + " beyond 17 bits";
    if (s.ch >= nch) return "security " + std::to_string(s.code) + ": channel beyond the core's";
    if (s.table < 0 || static_cast<std::size_t>(s.table) >= tabs.size())
      return "security " + std::to_string(s.code) + ": no spread table " + std::to_string(s.table);
  }
  if (c.ladder_base % 8 != 0) return "ladder_base not 8-byte aligned";
  return "";
}

// The bring-up after probe() and wait_ready(): arbitration, channel table,
// recovery pairs, then (paused) the price ladder region, book settings,
// spread tables and securities. The ns clock (set_clock_mhz, load_time) and
// the ring are the caller's. Returns "" or what failed.
template <class Bus>
std::string configure(OmdcDriver<Bus>& drv, const OmdcConfig& c) {
  if (const auto e = check(drv, c); !e.empty()) return e;
  drv.set_hold_ns(c.hold_ns);
  drv.set_dedup_ns(c.dedup_ns);
  drv.set_late_join(c.late_join);
  for (std::size_t i = 0; i < c.entries.size(); ++i) {
    const auto& e = c.entries[i];
    drv.set_channel(static_cast<int>(i), e.ip, e.port, e.ch, e.line_b);
  }
  for (std::size_t i = 0; i < c.pairs.size(); ++i)
    drv.set_recovery_pair(static_cast<int>(i), c.pairs[i].first, c.pairs[i].second);
  if (!drv.pause()) return "the book engine did not pause";
  drv.set_ladder_base(c.ladder_base);
  drv.set_book(c.depth, c.bucket_bits);
  const auto tabs = c.hw_tables();
  for (std::size_t t = 0; t < tabs.size(); ++t) drv.set_spread_table(static_cast<int>(t), HwSpread::from(tabs[t]));
  for (std::size_t i = 0; i < c.secs.size(); ++i)
    drv.set_security(static_cast<std::uint32_t>(i), c.secs[i].code, c.secs[i].table, c.secs[i].ch);
  drv.resume();
  return "";
}

}  // namespace obl::hwmodel
