#!/usr/bin/env python3
"""Time inside the card per record: tx_ts - rx_ts from a snapshot record CSV
(omdc_host --csv, omdc_host_sim --csv; format in
include/obl/hwmodel/record_csv.hpp).

rx_ts is the card's ns clock at the frame's first beat out of the MAC, tx_ts
the clock when the record's DMA write started: the difference is parse,
arbitration (including time a packet waited for a hole to be filled from the
other line), event FIFO, book update, snapshot and record FIFO. It does not
include the MAC, PCIe or the host's polling. Records without a frame (rx_ts
0: book clears, recovery markers) and gap records (declared by the hold
timeout, their rx_ts is the declaration time) are left out. Recovery records
(a book rebuilt from the refresh channel) carry the rx time of the refresh
packet that started the rebuild: shown, but not part of `all` and the check.
With omdc_host --inject the card's clock is stopped: the values mean nothing.

    tools/omdc_latency.py records.csv [--clock-mhz F] [--by op|ch] [--check-p99 NS]

--clock-mhz also shows cycles. --check-p99 NS: exit 1 if the 99th percentile
is above NS (or there is nothing to measure). Exit 2 on bad input.
"""
import argparse
import csv
import signal
import sys
from collections import defaultdict

OPS = {0: "none", 1: "add", 2: "modify", 3: "delete", 4: "add_odd", 5: "delete_odd", 6: "trade",
       7: "trade_cancel", 8: "seq_reset", 9: "dr", 10: "refresh_end", 11: "other", 12: "gap",
       13: "malformed", 14: "recovery"}
GAP = 12
RECOVERY = 14


def pct(sorted_v, p):
    if not sorted_v:
        return 0
    k = min(len(sorted_v) - 1, max(0, int(round(p / 100.0 * (len(sorted_v) - 1)))))
    return sorted_v[k]


def main():
    ap = argparse.ArgumentParser(description="tx_ts - rx_ts of snapshot records.")
    ap.add_argument("csv")
    ap.add_argument("--clock-mhz", type=float, default=0.0, help="also show cycles at this clock")
    ap.add_argument("--by", choices=["op", "ch"], default="op", help="group rows (default: op)")
    ap.add_argument("--check-p99", type=float, default=None, metavar="NS")
    a = ap.parse_args()
    try:
        with open(a.csv, newline="") as f:
            r = csv.reader(f)
            hdr = next(r)
            col = {n: i for i, n in enumerate(hdr)}
            for n in ("rx_ts", "tx_ts", "op", "ch"):
                if n not in col:
                    raise ValueError(f"no column {n}")
            groups = defaultdict(list)
            allv = []
            total = skipped = negative = n_rec = 0
            for row in r:
                total += 1
                rx, tx, op = int(row[col["rx_ts"]]), int(row[col["tx_ts"]]), int(row[col["op"]])
                if rx == 0 or op == GAP:
                    skipped += 1
                    continue
                if tx < rx:
                    negative += 1
                    continue
                key = OPS.get(op, str(op)) if a.by == "op" else "ch " + row[col["ch"]]
                groups[key].append(tx - rx)
                if op == RECOVERY:
                    n_rec += 1
                else:
                    allv.append(tx - rx)
    except (OSError, ValueError, StopIteration, IndexError) as e:
        print(f"omdc_latency: {a.csv}: {e}", file=sys.stderr)
        return 2

    allv = sorted(allv)
    print(f"{a.csv}: {total} records, {len(allv)} measured, {skipped} without a frame or gap records"
          + (f", {negative} with tx_ts < rx_ts (clock loaded in between?)" if negative else ""))
    cols = ["p50", "p90", "p99", "p99.9", "max"]
    print(f"  {'':16s} {'n':>8s} " + " ".join(f"{c:>9s}" for c in cols) + "   (ns)")

    def line(name, v):
        v = sorted(v)
        q = [pct(v, 50), pct(v, 90), pct(v, 99), pct(v, 99.9), v[-1]]
        s = f"  {name:16s} {len(v):8d} " + " ".join(f"{x:9d}" for x in q)
        if a.clock_mhz > 0:
            s += "   cycles " + "/".join(str(round(x * a.clock_mhz / 1000.0)) for x in q)
        print(s)

    for k in sorted(groups, key=lambda k: -len(groups[k])):
        line(k, groups[k])
    if allv:
        line("all" if not n_rec else "all but recovery", allv)
        # coarse histogram, powers of two
        b = defaultdict(int)
        for v in allv:
            b[max(0, v.bit_length() - 1)] += 1
        print("  histogram: " + ", ".join(f"<{1 << (e + 1)} ns: {b[e]}" for e in sorted(b)))
    if a.check_p99 is not None:
        if not allv:
            print("check: nothing measured")
            return 1
        p99 = pct(allv, 99)
        ok = p99 <= a.check_p99
        print(f"check: p99 {p99} ns {'<=' if ok else '>'} {a.check_p99:g} ns")
        return 0 if ok else 1
    return 0


if __name__ == "__main__":
    signal.signal(signal.SIGPIPE, signal.SIG_DFL)
    sys.exit(main())
