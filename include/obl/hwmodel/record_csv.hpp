#pragma once
// Snapshot records as CSV (tools/omdc_host, tools/omdc_rtl_replay): one row
// per record, `depth` levels per side (prices in OMD units, 3 implied
// decimals; rx_ts / tx_ts in ns of the card's clock).

#include <cstdio>

#include "obl/hwmodel/snapshot_record.hpp"

namespace obl::hwmodel {

inline void csv_header(std::FILE* f, int depth) {
  std::fprintf(f, "index,lost_before,dropped,slot,odd,sec,ch,seq,op,stale,rx_ts,tx_ts,nb,na");
  for (int i = 0; i < depth; ++i) std::fprintf(f, ",bid%d_px,bid%d_qty,bid%d_n", i, i, i);
  for (int i = 0; i < depth; ++i) std::fprintf(f, ",ask%d_px,ask%d_qty,ask%d_n", i, i, i);
  std::fprintf(f, "\n");
}

inline void csv_row(std::FILE* f, const Record& r, int depth) {
  const Snapshot& s = r.snap;
  std::fprintf(f, "%u,%d,%u,%u,%d,%u,%u,%u,%u,%d,%llu,%llu,%u,%u", r.meta.index, r.meta.lost_before, r.meta.dropped,
               s.slot, s.odd, s.sec, s.ch, s.seq, static_cast<unsigned>(s.op), s.stale,
               static_cast<unsigned long long>(s.ts), static_cast<unsigned long long>(r.meta.tx_ts), s.nb, s.na);
  for (int side = 0; side < 2; ++side)
    for (int i = 0; i < depth; ++i) {
      const SnapLevel& l = (side == 0 ? s.bid : s.ask)[static_cast<std::size_t>(i)];
      std::fprintf(f, ",%d,%llu,%u", l.price, static_cast<unsigned long long>(l.qty), l.count);
    }
  std::fprintf(f, "\n");
}

}  // namespace obl::hwmodel
