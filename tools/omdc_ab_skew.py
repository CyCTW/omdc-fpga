#!/usr/bin/env python3
"""A/B line skew of an OMD-C capture: how far line B runs behind (or ahead
of) line A, per channel. This is what the arbiter's hold time (hold_ns) has
to cover: a packet lost on one line is waited for until the other line's copy
arrives, and only declared a gap after hold_ns.

    tools/omdc_ab_skew.py capture.pcap[.gz] feed.cfg [--check-median NS:TOL]

The config is omdc_host's (only the `channel N A-group:port B-group:port`
lines are used). Packets are matched across the lines by (channel, sequence
number of the first message); heartbeats (no messages) are skipped. The
capture needs both lines on one clock (one capture host, or hardware
timestamps from a synchronized tap); pcap with µs or ns time stamps, plain
or gzip, Ethernet with an optional 802.1Q tag, IPv4 without fragments.

Prints per channel: packets per line, matched, only on A / only on B, and
B − A in ns (min, 1%, median, 99%, 99.9%, max), then a suggested hold_ns.
--check-median NS:TOL: exit 1 unless the median of every channel seen on both
lines is NS ± TOL
(used by ctest on the replay selftest's capture, B 2 µs behind A).
"""
import argparse
import gzip
import struct
import sys
from collections import defaultdict


def read_pcap(path):
    opener = gzip.open if path.endswith(".gz") else open
    with opener(path, "rb") as f:
        data = f.read()
    if len(data) < 24:
        raise ValueError(f"{path}: too short for a pcap")
    magic = data[:4]
    table = {b"\xd4\xc3\xb2\xa1": ("<", 1000), b"\xa1\xb2\xc3\xd4": (">", 1000),
             b"\x4d\x3c\xb2\xa1": ("<", 1), b"\xa1\xb2\x3c\x4d": (">", 1)}
    if magic not in table:
        raise ValueError(f"{path}: not a pcap file (pcapng is not supported)")
    end, mult = table[magic]
    linktype = struct.unpack(end + "I", data[20:24])[0]
    if linktype != 1:
        raise ValueError(f"{path}: link type {linktype}, expected Ethernet (1)")
    off = 24
    while off + 16 <= len(data):
        sec, frac, incl, _ = struct.unpack(end + "IIII", data[off:off + 16])
        off += 16
        yield sec * 1_000_000_000 + frac * mult, data[off:off + incl]
        off += incl


def udp(frame):
    """(dst ip, dst port, payload) of an IPv4 UDP frame, or None."""
    if len(frame) < 14:
        return None
    et = struct.unpack(">H", frame[12:14])[0]
    p = 14
    if et == 0x8100:
        if len(frame) < 18:
            return None
        et = struct.unpack(">H", frame[16:18])[0]
        p = 18
    if et != 0x0800 or len(frame) < p + 20:
        return None
    ihl = (frame[p] & 0x0F) * 4
    if frame[p + 9] != 17 or struct.unpack(">H", frame[p + 6:p + 8])[0] & 0x3FFF:
        return None
    dst = struct.unpack(">I", frame[p + 16:p + 20])[0]
    u = p + ihl
    if len(frame) < u + 8:
        return None
    port, ulen = struct.unpack(">HH", frame[u + 2:u + 6])
    return dst, port, frame[u + 8:u + ulen]


def ipv4(s):
    a = [int(x) for x in s.split(".")]
    if len(a) != 4 or any(not 0 <= x <= 255 for x in a):
        raise ValueError(f"bad IPv4 address {s}")
    return (a[0] << 24) | (a[1] << 16) | (a[2] << 8) | a[3]


def read_channels(path):
    eps = {}
    with open(path) as f:
        for ln, line in enumerate(f, 1):
            w = line.split("#", 1)[0].split()
            if not w or w[0] != "channel":
                continue
            if len(w) < 3:
                raise ValueError(f"{path}:{ln}: channel N A-group:port [B-group:port]")
            ch = int(w[1])
            for line_b, ep in enumerate(w[2:4]):
                ip, port = ep.rsplit(":", 1)
                eps[(ipv4(ip), int(port))] = (ch, line_b)
    if not eps:
        raise ValueError(f"{path}: no channel lines")
    return eps


def pct(v, q):
    return v[min(len(v) - 1, int(q * (len(v) - 1) + 0.5))]


def main():
    ap = argparse.ArgumentParser(description="A/B line skew of an OMD-C capture.")
    ap.add_argument("pcap")
    ap.add_argument("cfg")
    ap.add_argument("--check-median", help="NS:TOL")
    args = ap.parse_args()
    try:
        eps = read_channels(args.cfg)
        first = defaultdict(dict)     # (ch, line) -> {seq: ts}
        counts = defaultdict(int)
        for ts, frame in read_pcap(args.pcap):
            u = udp(frame)
            if u is None or (u[0], u[1]) not in eps or len(u[2]) < 16:
                continue
            ch, line_b = eps[(u[0], u[1])]
            _pkt_size, msg_count, _filler, seq = struct.unpack("<HBBI", u[2][:8])
            if msg_count == 0:
                continue
            counts[(ch, line_b)] += 1
            first[(ch, line_b)].setdefault(seq, ts)   # the first copy on that line
    except (OSError, ValueError) as e:
        print(f"omdc_ab_skew: {e}", file=sys.stderr)
        return 2

    ok = True
    matched_any = False
    worst = 0
    chans = sorted({ch for ch, _ in counts})
    if not chans:
        print("no OMD-C packets on the configured channels")
        return 1
    print(f"{'ch':>3} {'A pkts':>8} {'B pkts':>8} {'matched':>8} {'only A':>7} {'only B':>7}   "
          f"B - A (ns): {'min':>9} {'1%':>9} {'median':>9} {'99%':>9} {'99.9%':>9} {'max':>9}")
    for ch in chans:
        a, b = first.get((ch, 0), {}), first.get((ch, 1), {})
        both = sorted(b[s] - a[s] for s in a.keys() & b.keys())
        row = (f"{ch:>3} {counts[(ch, 0)]:>8} {counts[(ch, 1)]:>8} {len(both):>8} "
               f"{len(a.keys() - b.keys()):>7} {len(b.keys() - a.keys()):>7}   ")
        if not both:
            print(row + "            (no packet seen on both lines)")
            continue
        print(row + "            " + " ".join(f"{x:>9}" for x in
                                               (both[0], pct(both, 0.01), pct(both, 0.5), pct(both, 0.99),
                                                pct(both, 0.999), both[-1])))
        matched_any = True
        worst = max(worst, abs(pct(both, 0.001)), abs(pct(both, 0.999)))
        if args.check_median:
            want, tol = (int(x) for x in args.check_median.split(":"))
            if abs(pct(both, 0.5) - want) > tol:
                ok = False
    if not matched_any:
        print("no packet seen on both lines of any channel")
        return 1
    hold = max(1000, int(worst * 1.5 + 999) // 1000 * 1000)
    print(f"99.9% of |B - A| within {worst} ns: hold_ns {hold} or more (the arbiter waits that long "
          f"before declaring a gap; the core also buffers what arrives meanwhile, see the README on frame refusals)")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
