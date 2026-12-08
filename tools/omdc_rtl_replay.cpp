// omdc_rtl_replay: an HKEX OMD-C Securities FullTick capture through the RTL
// (the Verilated omdc_system, configured through the host driver exactly as
// the host will configure the card, records read back from the DMA ring) and
// through the C++ reference chain (omdc::Arbiter -> OmdcEventSink ->
// Recovery -> BookEngine), compared record by record. For the day a capture
// (or the HKEX test feed) is available, before the card is.
//
//   omdc_rtl_replay <capture.pcap[.gz]> <config> [options]
//     --mode serial    one frame at a time, the ns clock stopped and loaded
//                      with the frame's capture time: every field compared,
//                      the receive timestamps included (default)
//     --mode rate      both ports at 10GbE line rate with the capture's time
//                      offsets (divided by --compress K): timestamps excluded
//     --max N          only the first N matching datagrams
//     --csv FILE       the RTL's records as CSV
//   omdc_rtl_replay --selftest [FILE.pcap]
//                      writes a synthetic two-line session as a pcap (with a
//                      matching config next to it) and replays it both ways
//
// Config, one directive per line ('#' comments):
//   channel <ch> <A group>:<port> [<B group>:<port>]
//                      a feed channel (0 .. 3: the channel table has 8 entries)
//   refresh <refresh ch> <real-time ch>      a recovery pair (at most 4)
//   spread_file <path> spread tables in omdc::parse_spread_tables format
//                      (a relative path: from the config file's directory)
//   spread <table> <code>                    hardware table 0 .. 7 = code's table
//                      (default: table 0 = Part A before 2025, code 1)
//   security <SecurityCode> <ch> [<table>]   a subscribed security
//   auto_securities <N>                      else the first N securities whose
//                      definitions arrive on a configured channel
//   depth <1..10>
// Datagrams to groups / ports not configured are skipped. The arbitration hold
// time and reset dedup window are the testbenches' (50 us, 1 s).

#include <verilated.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <map>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "obl/omdc/spread_table.hpp"
#include "obl/pcap/pcap.hpp"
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

namespace {

// ---------------------------------------------------------------- configuration

struct Endpoint {
  std::uint32_t ip = 0;
  std::uint16_t port = 0;
};

struct ReplayCfg {
  std::map<std::uint64_t, std::pair<std::uint32_t, std::uint8_t>> by_ep;  // (ip << 16 | port) -> (ch, line)
  std::uint32_t channels = 0;
  std::vector<std::pair<std::uint32_t, std::uint32_t>> pairs;
  std::map<int, omdc::SpreadTable> file_tables;
  std::map<int, int> table_code;  // hardware table -> spread table code
  struct Sec {
    std::uint32_t code, ch;
    int table;
  };
  std::vector<Sec> secs;
  std::size_t auto_n = 0;
  int depth = 5;
};

std::uint64_t ep_key(std::uint32_t ip, std::uint16_t port) { return (std::uint64_t{ip} << 16) | port; }

Endpoint parse_ep(const std::string& s) {
  const auto c = s.rfind(':');
  if (c == std::string::npos) throw std::invalid_argument("expected <group>:<port>, got '" + s + "'");
  unsigned a, b, cc, d;
  if (std::sscanf(s.substr(0, c).c_str(), "%u.%u.%u.%u", &a, &b, &cc, &d) != 4 || a > 255 || b > 255 || cc > 255 ||
      d > 255)
    throw std::invalid_argument("bad IPv4 address in '" + s + "'");
  Endpoint e;
  e.ip = (a << 24) | (b << 16) | (cc << 8) | d;
  e.port = static_cast<std::uint16_t>(std::stoul(s.substr(c + 1)));
  return e;
}

std::string slurp(const std::string& path) {
  std::ifstream f(path);
  if (!f) throw std::runtime_error("cannot read " + path);
  std::stringstream ss;
  ss << f.rdbuf();
  return ss.str();
}

ReplayCfg parse_config(const std::string& path) {
  ReplayCfg c;
  std::istringstream lines(slurp(path));
  std::string line;
  int n = 0;
  while (std::getline(lines, line)) {
    ++n;
    if (const auto h = line.find('#'); h != std::string::npos) line.resize(h);
    std::istringstream in(line);
    std::string kw;
    if (!(in >> kw)) continue;
    const auto bad = [&](const std::string& why) {
      throw std::invalid_argument(path + ":" + std::to_string(n) + ": " + why);
    };
    if (kw == "channel") {
      std::uint32_t ch;
      std::string a, b;
      if (!(in >> ch >> a)) bad("channel <ch> <A group>:<port> [<B group>:<port>]");
      if (ch >= 4) bad("channel numbers 0 .. 3 (the channel table has 8 entries)");
      const Endpoint ea = parse_ep(a);
      c.by_ep[ep_key(ea.ip, ea.port)] = {ch, 0};
      if (in >> b) {
        const Endpoint eb = parse_ep(b);
        c.by_ep[ep_key(eb.ip, eb.port)] = {ch, 1};
      }
      c.channels = std::max(c.channels, ch + 1);
    } else if (kw == "refresh") {
      std::uint32_t r, t;
      if (!(in >> r >> t)) bad("refresh <refresh ch> <real-time ch>");
      c.pairs.push_back({r, t});
    } else if (kw == "spread_file") {
      std::string p;
      if (!(in >> p)) bad("spread_file <path>");
      if (p[0] != '/')  // relative to the config file
        if (const auto sl = path.rfind('/'); sl != std::string::npos) p = path.substr(0, sl + 1) + p;
      c.file_tables = omdc::parse_spread_tables(slurp(p));
    } else if (kw == "spread") {
      int t, code;
      if (!(in >> t >> code) || t < 0 || t > 7) bad("spread <table 0..7> <code>");
      c.table_code[t] = code;
    } else if (kw == "security") {
      ReplayCfg::Sec s{0, 0, -1};
      if (!(in >> s.code >> s.ch)) bad("security <SecurityCode> <ch> [<table>]");
      in >> s.table;
      c.secs.push_back(s);
    } else if (kw == "auto_securities") {
      if (!(in >> c.auto_n)) bad("auto_securities <N>");
    } else if (kw == "depth") {
      if (!(in >> c.depth) || c.depth < 1 || c.depth > kDmax) bad("depth 1 .. 10");
    } else {
      bad("unknown directive '" + kw + "'");
    }
  }
  if (c.channels == 0) throw std::invalid_argument(path + ": no channel");
  if (c.table_code.empty()) c.table_code[0] = 1;
  return c;
}

omdc::SpreadTable table_for_code(const ReplayCfg& c, int code) {
  if (const auto it = c.file_tables.find(code); it != c.file_tables.end()) return it->second;
  if (code == 1) return omdc::part_a_pre_2025();
  throw std::invalid_argument("no spread table for code " + std::to_string(code) + " (spread_file)");
}

// Security definitions seen on the configured channels: code -> (channel, spread table code).
struct DefScan : omdc::NullVisitor {
  std::vector<std::uint32_t> order;
  std::map<std::uint32_t, std::pair<std::uint32_t, int>> info;
  void on_security_definition(const omdc::MsgContext& ctx, const omdc::SecurityDefinition& m) {
    if (!info.count(m.security_code)) order.push_back(m.security_code);
    info[m.security_code] = {ctx.channel, m.spread_table()};
  }
};

BookCfg book_config(const ReplayCfg& rc, const std::vector<Dg>& dgs) {
  BookCfg bc;
  bc.depth = rc.depth;
  bc.channels = rc.channels;
  bc.pairs = rc.pairs;
  bc.refresh = false;
  // hardware tables
  int ntab = 0;
  for (const auto& [t, code] : rc.table_code) ntab = std::max(ntab, t + 1);
  bc.spreads.assign(static_cast<std::size_t>(ntab), omdc::part_a_pre_2025());
  std::map<int, int> code_table;
  for (const auto& [t, code] : rc.table_code) {
    bc.spreads[static_cast<std::size_t>(t)] = table_for_code(rc, code);
    code_table[code] = t;
  }
  DefScan defs;
  {
    omdc::ArbiterConfig ac;
    ac.hold_ns = kHoldNs;
    omdc::Arbiter arb(ac);
    for (const Dg& d : dgs) arb.on_datagram(d.ch, d.line, d.ts, d.payload.data(), d.payload.size(), defs);
    arb.finish(defs);
  }
  const auto table_of = [&](std::uint32_t code, int given) {
    if (given >= 0) return given;
    const auto it = defs.info.find(code);
    if (it == defs.info.end()) return 0;
    const auto t = code_table.find(it->second.second);
    if (t == code_table.end()) {
      std::fprintf(stderr, "security %u: spread table code %d not configured, using table 0\n", code, it->second.second);
      return 0;
    }
    return t->second;
  };
  std::vector<ReplayCfg::Sec> secs = rc.secs;
  if (secs.empty())
    for (const auto code : defs.order) {
      if (secs.size() >= std::min<std::size_t>(rc.auto_n ? rc.auto_n : kSlots, kSlots)) break;
      std::uint32_t ch = defs.info[code].first;
      for (const auto& [r, t] : rc.pairs)  // a definition first seen in a refresh: the real-time channel
        if (ch == r) ch = t;
      secs.push_back({code, ch, -1});
    }
  if (secs.size() > kSlots) throw std::invalid_argument("more securities than slots (" + std::to_string(kSlots) + ")");
  for (std::size_t i = 0; i < secs.size(); ++i) {
    bc.secs.push_back({static_cast<std::uint32_t>(i), secs[i].code});
    bc.tab.push_back(table_of(secs[i].code, secs[i].table));
    bc.ch.push_back(secs[i].ch);
  }
  return bc;
}

std::vector<Dg> load_datagrams(const std::string& path, const ReplayCfg& rc, std::size_t max_n, std::size_t* skipped) {
  const pcap::Capture cap = pcap::load(path);
  std::vector<Dg> out;
  *skipped = 0;
  for (const auto& d : cap.datagrams) {
    const auto it = rc.by_ep.find(ep_key(d.dst_ip, d.dst_port));
    if (it == rc.by_ep.end()) {
      ++*skipped;
      continue;
    }
    if (out.size() >= max_n) break;
    Dg g;
    g.ts = d.ts_ns;
    g.ch = it->second.first;
    g.line = it->second.second;
    g.payload.assign(cap.payload(d), cap.payload(d) + d.length);
    out.push_back(std::move(g));
  }
  std::stable_sort(out.begin(), out.end(), [](const Dg& a, const Dg& b) { return a.ts < b.ts; });
  return out;
}

// ---------------------------------------------------------------- runs

void write_csv(const std::string& path, const std::vector<Record>& recs) {
  std::FILE* f = std::fopen(path.c_str(), "w");
  if (!f) throw std::runtime_error("cannot create " + path);
  std::fprintf(f, "index,slot,odd,sec,ch,seq,op,stale,rx_ts,tx_ts,nb,na");
  for (int i = 0; i < kDmax; ++i) std::fprintf(f, ",bid%d_px,bid%d_qty,bid%d_n", i, i, i);
  for (int i = 0; i < kDmax; ++i) std::fprintf(f, ",ask%d_px,ask%d_qty,ask%d_n", i, i, i);
  std::fprintf(f, "\n");
  for (const Record& r : recs) {
    const Snapshot& s = r.snap;
    std::fprintf(f, "%u,%u,%d,%u,%u,%u,%u,%d,%llu,%llu,%u,%u", r.meta.index, s.slot, s.odd, s.sec, s.ch, s.seq,
                 static_cast<unsigned>(s.op), s.stale, static_cast<unsigned long long>(s.ts),
                 static_cast<unsigned long long>(r.meta.tx_ts), s.nb, s.na);
    for (int i = 0; i < kDmax; ++i)
      std::fprintf(f, ",%d,%llu,%u", s.bid[static_cast<std::size_t>(i)].price,
                   static_cast<unsigned long long>(s.bid[static_cast<std::size_t>(i)].qty),
                   s.bid[static_cast<std::size_t>(i)].count);
    for (int i = 0; i < kDmax; ++i)
      std::fprintf(f, ",%d,%llu,%u", s.ask[static_cast<std::size_t>(i)].price,
                   static_cast<unsigned long long>(s.ask[static_cast<std::size_t>(i)].qty),
                   s.ask[static_cast<std::size_t>(i)].count);
    std::fprintf(f, "\n");
  }
  std::fclose(f);
}

// Compares the records with the model's snapshots; returns the number of differences.
std::size_t compare(const char* name, const std::vector<Record>& recs, const std::vector<Snapshot>& want, bool with_ts) {
  std::size_t diff = 0;
  if (recs.size() != want.size()) {
    std::fprintf(stderr, "%s: %zu snapshots expected, %zu records\n", name, want.size(), recs.size());
    ++diff;
  }
  for (std::size_t i = 0; i < std::min(recs.size(), want.size()); ++i) {
    const Record& r = recs[i];
    Snapshot got = r.snap, w = want[i];
    if (!with_ts) got.ts = w.ts = 0;
    if (!(got == w) || r.meta.index != i || r.meta.lost_before || r.meta.dropped != 0) {
      if (diff++ < 5)
        std::fprintf(stderr, "%s: record %zu\n  want %s\n  got  %s (index %u, lost %d, dropped %u)\n", name, i,
                     str(w).c_str(), str(got).c_str(), r.meta.index, r.meta.lost_before, r.meta.dropped);
    }
  }
  return diff;
}

struct RunResult {
  std::vector<Record> recs;
  std::uint64_t cycles = 0;
  std::uint32_t fifo_overflows = 0, ev_dropped = 0;
};

RunResult run_serial(const BookCfg& bc, const std::vector<Dg>& dgs) {
  Host h(bc, 12, true);
  std::size_t k = 0;
  for (const Dg& d : dgs) {
    h.drv.load_time(d.ts);
    h.sim.queue(d.line, make_frame(d), 3);
    h.drain();
    if (h.stuck) break;
    if (++k % 10'000 == 0) std::fprintf(stderr, "  %zu / %zu datagrams\n", k, dgs.size());
  }
  h.finish();
  return {h.recs, h.sim.cycles, h.drv.counter("fifo_overflows"), h.drv.counter("ev_dropped")};
}

RunResult run_rate(const BookCfg& bc, const Schedule& sc) {
  Host h(bc, 12, false);
  std::uint64_t port_end[2] = {0, 0};
  for (const std::size_t i : sc.by_start) {
    const Dg& d = sc.w[i];
    const std::uint64_t st = sc.start[i];
    const std::size_t gap = st > port_end[d.line] ? st - port_end[d.line] : 0;
    const auto f = make_frame(d);
    h.sim.queue(d.line, f, gap);
    port_end[d.line] = std::max(st, port_end[d.line]) + (f.size() + 3) / 4;
  }
  while (h.sim.mac_busy()) {
    for (int i = 0; i < 50 && h.sim.mac_busy(); ++i) h.sim.tick();
    h.poll();
  }
  h.finish();
  return {h.recs, h.sim.cycles, h.drv.counter("fifo_overflows"), h.drv.counter("ev_dropped")};
}

int replay(const std::vector<Dg>& dgs, const BookCfg& bc, const std::string& mode, std::uint64_t compress,
           const std::string& csv) {
  std::printf("  %zu datagrams, %zu securities, %u channels, %zu recovery pairs, depth %d, mode %s\n", dgs.size(),
              bc.secs.size(), bc.channels, bc.pair_list().size(), bc.depth, mode.c_str());
  hwmodel::Counters mc;
  RunResult r;
  std::size_t diff;
  if (mode == "serial") {
    std::vector<std::size_t> order(dgs.size());
    for (std::size_t i = 0; i < order.size(); ++i) order[i] = i;
    const auto want = model_run(dgs, order, bc, &mc);
    r = run_serial(bc, dgs);
    diff = compare("serial", r.recs, want, true);
  } else {
    const Schedule sc = line_rate_schedule(dgs, compress);
    const auto want = model_run(sc.w, sc.by_ts, bc, &mc);
    r = run_rate(bc, sc);
    diff = compare("rate", r.recs, want, false);
  }
  if (r.fifo_overflows || r.ev_dropped)
    // The core did not keep up. The model sees every frame, so the records
    // still match only where the other line or recovery covered the loss.
    std::printf("  warning: %u frames refused by the front end, %u events dropped%s\n", r.fifo_overflows, r.ev_dropped,
                mode == "rate" && compress > 1 ? " (a smaller --compress plays the capture slower)" : "");
  if (!csv.empty()) write_csv(csv, r.recs);
  std::printf("  %zu records, %llu cycles; model: %llu adds, %llu deletes, %llu unknown orders, %llu bad prices: %s\n",
              r.recs.size(), static_cast<unsigned long long>(r.cycles), static_cast<unsigned long long>(mc.adds),
              static_cast<unsigned long long>(mc.deletes), static_cast<unsigned long long>(mc.unknown_order),
              static_cast<unsigned long long>(mc.bad_price), diff == 0 && g_failures == 0 ? "identical" : "DIFFERENT");
  return diff == 0 && g_failures == 0 ? 0 : 1;
}

// ---------------------------------------------------------------- self test

int selftest(std::string pcap_path) {
  if (pcap_path.empty()) pcap_path = "omdc_replay_selftest.pcap";
  tools::OmdcLineConfig lc;
  lc.line_b = true;
  lc.skew_ns = 2'000;
  lc.drop_a = 0.03;
  lc.drop_b = 0.03;
  lc.drop_both = 0.002;
  lc.seed = 21;
  RefreshCfg rf;
  rf.on = true;
  const auto dgs = synth(20'000, 4, lc, rf);
  {
    pcap::Writer w(pcap_path);
    for (const Dg& d : dgs) w.write_udp(d.ts, 0x0A000001, group_of(d.ch, d.line), port_of(d.ch), port_of(d.ch),
                                        d.payload.data(), d.payload.size());
  }
  const std::string cfg_path = pcap_path + ".cfg";
  {
    std::FILE* f = std::fopen(cfg_path.c_str(), "w");
    if (!f) throw std::runtime_error("cannot create " + cfg_path);
    const auto ip = [](std::uint32_t a) {
      char b[32];
      std::snprintf(b, sizeof(b), "%u.%u.%u.%u", a >> 24, (a >> 16) & 255, (a >> 8) & 255, a & 255);
      return std::string(b);
    };
    std::fprintf(f, "# written by omdc_rtl_replay --selftest\n");
    for (std::uint32_t ch = 0; ch < 2; ++ch)
      std::fprintf(f, "channel %u %s:%u %s:%u\n", ch, ip(group_of(ch, 0)).c_str(), port_of(ch),
                   ip(group_of(ch, 1)).c_str(), port_of(ch));
    const auto sl = pcap_path.rfind('/');
    std::fprintf(f, "refresh 1 0\nspread_file %s.spreads\nspread 0 0\nauto_securities 40\ndepth 5\n",
                 (sl == std::string::npos ? pcap_path : pcap_path.substr(sl + 1)).c_str());
    std::fclose(f);
    // The synthetic session's prices: a HK$0.01 grid (kUniformCent), its definitions say code 0.
    std::FILE* s = std::fopen((pcap_path + ".spreads").c_str(), "w");
    if (!s) throw std::runtime_error("cannot create spreads file");
    std::fprintf(s, "0 10 %d:10\n", 10 + 10 * 32'767);
    std::fclose(s);
  }
  std::printf("selftest: %s (+ .cfg, .spreads)\n", pcap_path.c_str());
  const ReplayCfg rc = parse_config(cfg_path);
  std::size_t skipped = 0;
  const auto loaded = load_datagrams(pcap_path, rc, ~std::size_t{0}, &skipped);
  if (loaded.size() != dgs.size() || skipped != 0) {
    std::fprintf(stderr, "selftest: %zu datagrams written, %zu loaded, %zu skipped\n", dgs.size(), loaded.size(), skipped);
    return 1;
  }
  const BookCfg bc = book_config(rc, loaded);
  int rcode = replay(loaded, bc, "serial", 1, "");
  rcode |= replay(loaded, bc, "rate", 1, "");
  return rcode;
}

}  // namespace

int main(int argc, char** argv) {
  Verilated::commandArgs(argc, argv);
  try {
    std::vector<std::string> pos;
    std::string mode = "serial", csv;
    std::uint64_t compress = 1;
    std::size_t max_n = ~std::size_t{0};
    bool self = false;
    for (int i = 1; i < argc; ++i) {
      const std::string a = argv[i];
      const auto need = [&]() -> std::string {
        if (i + 1 >= argc) throw std::invalid_argument(a + " needs a value");
        return argv[++i];
      };
      if (a == "--selftest") self = true;
      else if (a == "--mode") mode = need();
      else if (a == "--compress") compress = std::stoull(need());
      else if (a == "--max") max_n = std::stoull(need());
      else if (a == "--csv") csv = need();
      else if (a.rfind("+verilator", 0) == 0) continue;
      else if (a.rfind("--", 0) == 0) throw std::invalid_argument("unknown option " + a);
      else pos.push_back(a);
    }
    if (self) return selftest(pos.empty() ? "" : pos[0]);
    if (pos.size() != 2 || (mode != "serial" && mode != "rate") || compress == 0) {
      std::fprintf(stderr,
                   "usage: omdc_rtl_replay <capture.pcap> <config> [--mode serial|rate] [--compress K] [--max N] "
                   "[--csv FILE]\n       omdc_rtl_replay --selftest [FILE.pcap]\n");
      return 2;
    }
    const ReplayCfg rc = parse_config(pos[1]);
    std::size_t skipped = 0;
    const auto dgs = load_datagrams(pos[0], rc, max_n, &skipped);
    std::printf("omdc_rtl_replay: %s: %zu datagrams on the configured channels, %zu others skipped\n", pos[0].c_str(),
                dgs.size(), skipped);
    if (dgs.empty()) return 1;
    return replay(dgs, book_config(rc, dgs), mode, compress, csv);
  } catch (const std::exception& e) {
    std::fprintf(stderr, "omdc_rtl_replay: %s\n", e.what());
    return 2;
  }
}
