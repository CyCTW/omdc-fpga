#!/usr/bin/env python3
"""Compares two snapshot record CSVs (omdc_host --csv, omdc_host_sim --csv,
omdc_rtl_replay --csv; format in include/obl/hwmodel/record_csv.hpp).

    tools/omdc_csv_compare.py A.csv B.csv [--ordered] [--ignore COL,COL] [--show N]

By default the records are compared per security: the sequence of records
for each (slot, odd lot) must be the same in both files. Records of
different channels can interleave differently when the same capture arrives
with different timing (tcpreplay into the card, line rate in the
simulation), the books cannot. --ordered compares the files record by record
instead (same pacing, e.g. the simulation against the replay).

Ignored by default: index (the ring position, i.e. the interleaving),
rx_ts and tx_ts (the card's clock). The depth may differ: the deeper file's
extra levels are ignored.

Exit status 0 if they agree, 1 if not, 2 on bad input.
"""
import argparse
import csv
import sys
from collections import defaultdict


def load(path):
    with open(path, newline="") as f:
        rows = list(csv.reader(f))
    if not rows or rows[0][:3] != ["index", "lost_before", "dropped"]:
        raise ValueError(f"{path}: not a record CSV (header {rows[0][:3] if rows else 'missing'})")
    return rows[0], rows[1:]


def main():
    ap = argparse.ArgumentParser(description="Compare two snapshot record CSVs.")
    ap.add_argument("a")
    ap.add_argument("b")
    ap.add_argument("--ordered", action="store_true", help="compare record by record")
    ap.add_argument("--ignore", default="index,rx_ts,tx_ts", help="columns not compared")
    ap.add_argument("--show", type=int, default=10, help="differences printed")
    args = ap.parse_args()
    try:
        ha, ra = load(args.a)
        hb, rb = load(args.b)
    except (OSError, ValueError) as e:
        print(f"omdc_csv_compare: {e}", file=sys.stderr)
        return 2
    ignore = {c for c in args.ignore.split(",") if c}
    common = [c for c in ha if c in hb and c not in ignore]
    ia = [ha.index(c) for c in common]
    ib = [hb.index(c) for c in common]
    key_cols = [common.index("slot"), common.index("odd")]

    def proj(row, idx):
        return tuple(row[i] for i in idx)

    pa = [proj(r, ia) for r in ra]
    pb = [proj(r, ib) for r in rb]
    diffs = []

    def report(where, x, y):
        if len(diffs) < args.show:
            if x is None or y is None:
                diffs.append(f"{where}: only in {'B' if x is None else 'A'}")
            else:
                cols = [f"{c} {u}≠{v}" for c, u, v in zip(common, x, y) if u != v]
                diffs.append(f"{where}: " + ", ".join(cols))
        else:
            diffs.append(None)

    if args.ordered:
        for i in range(max(len(pa), len(pb))):
            x = pa[i] if i < len(pa) else None
            y = pb[i] if i < len(pb) else None
            if x != y:
                report(f"record {i}", x, y)
        groups = 1
    else:
        ga, gb = defaultdict(list), defaultdict(list)
        for r in pa:
            ga[tuple(r[k] for k in key_cols)].append(r)
        for r in pb:
            gb[tuple(r[k] for k in key_cols)].append(r)
        keys = sorted(set(ga) | set(gb), key=lambda k: (int(k[0]), int(k[1])))
        groups = len(keys)
        for k in keys:
            xa, xb = ga.get(k, []), gb.get(k, [])
            for i in range(max(len(xa), len(xb))):
                x = xa[i] if i < len(xa) else None
                y = xb[i] if i < len(xb) else None
                if x != y:
                    report(f"slot {k[0]}{' odd' if k[1] != '0' else ''} record {i}", x, y)

    print(f"A: {len(pa)} records, B: {len(pb)} records, {groups} "
          f"{'sequence' if args.ordered else 'securities'}; compared {len(common)} columns "
          f"(ignored {', '.join(sorted(ignore & set(ha))) or 'none'})")
    for d in diffs:
        if d is not None:
            print("  " + d)
    if len(diffs) > args.show:
        print(f"  ... {len(diffs) - args.show} more")
    print("identical" if not diffs else f"{len(diffs)} difference(s)")
    return 0 if not diffs else 1


if __name__ == "__main__":
    sys.exit(main())
