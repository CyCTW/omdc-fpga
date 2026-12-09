#!/usr/bin/env python3
"""Rough register-to-register path estimate on a Yosys synth_xilinx netlist.

    depth.py netlist.json [--top N] [--budget NS] [--path REG] [--by-src] [--src]

Reads the JSON that `write_json` produces after `synth_xilinx`, walks the
combinational cells (LUTs, MUXF7-9, carry chains, LUTRAM reads) between
sequential elements (FD*, block RAM, URAM, DSP, SRL) and reports the slowest
endpoints with an estimated delay and the number of LUT levels.

The delays are typical UltraScale+ -2 values including an average net, not a
timing signoff: they are meant to find the paths that need a pipeline stage
long before Vivado's router is involved. At 322 MHz a cycle is 3.1 ns;
allowing for clock uncertainty and skew, paths above ~2.8 ns (about 5-6 LUT
levels) are the ones to cut.
"""

import argparse
import json
import sys
from collections import defaultdict

# Combinational cell delays (ns, cell + typical net).
W_LUT = 0.40
W_MUXF = 0.15
W_CARRY = 0.05   # per CARRY4: Yosys maps CARRY4 only; Vivado packs pairs into
                 # UltraScale+ CARRY8s (about 0.1 ns per CARRY8 along the chain)
W_LUTRAM = 0.55   # asynchronous read through a distributed RAM
# Launch (clock to output) and capture (setup) times.
CLK2Q = {"FD": 0.10, "RAMB": 0.90, "URAM": 1.20, "DSP": 0.35, "SRL": 0.90}
SETUP = 0.05


def kind(t):
    if t.startswith("LUT"):
        return "lut"
    if t.startswith("MUXF"):
        return "muxf"
    if t.startswith("CARRY"):
        return "carry"
    if t in ("INV", "BUFG", "IBUF", "OBUF"):
        return t.lower()
    if t.startswith("RAM") and not t.startswith("RAMB"):
        return "lutram"
    for p in ("FD", "RAMB", "URAM", "DSP", "SRL"):
        if t.startswith(p):
            return "seq:" + p
    return "unknown"


def lutram_comb_input(port):
    # RAM32M16 / RAM64M8 / RAM32M / RAM64M: ADDRA.. are read addresses, the
    # last port's address (ADDRH / ADDRD) is the write address. RAMnnX1D: DPRA.
    if port.startswith("DPRA"):
        return True
    if port.startswith("ADDR") and len(port) == 5:
        return port[4] in "ABCDEFG"
    return False


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("json")
    ap.add_argument("--top", type=int, default=15)
    ap.add_argument("--budget", type=float, default=2.8)
    ap.add_argument("--module")
    ap.add_argument("--path", help="print the slowest path into the register with this name")
    ap.add_argument("--src", action="store_true", help="with the paths: the source line of every cell")
    ap.add_argument("--list", action="store_true",
                    help="every endpoint above the budget with the register its slowest path starts at")
    ap.add_argument("--by-src", action="store_true",
                    help="group the endpoints above the budget by register")
    a = ap.parse_args()

    d = json.load(open(a.json))
    mods = d["modules"]
    name = a.module or next(n for n, m in mods.items() if m.get("attributes", {}).get("top"))
    m = mods[name]

    # Readable names for nets.
    bitname = {}
    for n, info in m["netnames"].items():
        hidden = info.get("hide_name", 0) or n.startswith("$")
        for i, b in enumerate(info["bits"]):
            if isinstance(b, str):
                continue
            lbl = n if len(info["bits"]) == 1 else f"{n}[{i}]"
            if b not in bitname or (not hidden and bitname[b][1]):
                bitname[b] = (lbl, hidden)

    driver = {}               # bit -> cell name
    comb_in = {}              # cell -> list of input bits feeding its outputs
    sinks = []                # (cell, bit) sequential / output captures
    cells = m["cells"]
    for cn, c in cells.items():
        k = kind(c["type"])
        dirs = c.get("port_directions", {})
        for p, bits in c["connections"].items():
            if dirs.get(p) == "output":
                for b in bits:
                    if not isinstance(b, str):
                        driver[b] = cn
        if k.startswith("seq:") or k in ("obuf",):
            for p, bits in c["connections"].items():
                if dirs.get(p) == "input" and not p.startswith("CLK") and p != "C":
                    sinks += [(cn, b) for b in bits if not isinstance(b, str)]
        elif k in ("lut", "muxf", "carry", "inv", "lutram"):
            ins = []
            for p, bits in c["connections"].items():
                if dirs.get(p) != "input":
                    continue
                if k == "lutram" and not lutram_comb_input(p):
                    continue
                ins += [b for b in bits if not isinstance(b, str)]
            comb_in[cn] = ins

    # Arrival time per cell output (all outputs of a combinational cell share
    # it; good enough for LUTs, pessimistic along a carry chain).
    arr = {}      # cell -> (ns, lut levels, predecessor cell)
    weight = {"lut": W_LUT, "muxf": W_MUXF, "carry": W_CARRY, "inv": 0.0, "lutram": W_LUTRAM}

    def bit_arrival(b):
        cn = driver.get(b)
        if cn is None:
            return (0.0, 0, None)
        k = kind(cells[cn]["type"])
        if k.startswith("seq:"):
            return (CLK2Q[k[4:]], 0, cn)
        if k in ("ibuf", "bufg", "unknown"):
            return (0.0, 0, cn)
        return cell_arrival(cn)

    sys.setrecursionlimit(1000000)
    memo_stack = set()

    def cell_arrival(cn):
        if cn in arr:
            return arr[cn]
        # Iterative DFS to stay clear of deep recursion on long chains.
        stack = [cn]
        while stack:
            top = stack[-1]
            if top in arr:
                stack.pop()
                continue
            pending = []
            for b in comb_in[top]:
                dc = driver.get(b)
                if dc is not None and dc not in arr and dc in comb_in:
                    if dc in memo_stack:
                        continue  # combinational loop: ignore the back edge
                    pending.append(dc)
            if pending:
                memo_stack.add(top)
                stack.extend(pending)
                continue
            best = (0.0, 0, None)
            for b in comb_in[top]:
                t = bit_arrival(b) if (driver.get(b) not in comb_in or driver.get(b) in arr) else (0.0, 0, None)
                if t[0] > best[0]:
                    best = (t[0], t[1], driver.get(b))
            k = kind(cells[top]["type"])
            arr[top] = (best[0] + weight[k], best[1] + (k in ("lut", "lutram")), best[2])
            memo_stack.discard(top)
            stack.pop()
        return arr[cn]

    ends = {}
    for cn, b in sinks:
        t = bit_arrival(b)
        tot = t[0] + SETUP
        key = (cn, b)
        ends[key] = (tot, t[1], driver.get(b))

    def label_cell(cn):
        c = cells[cn]
        outs = [bb for p, bits in c["connections"].items() if c.get("port_directions", {}).get(p) == "output"
                for bb in bits if not isinstance(bb, str)]
        names = [bitname[x][0] for x in outs if x in bitname and not bitname[x][1]]
        return names[0] if names else (bitname[outs[0]][0] if outs and outs[0] in bitname else cn)

    def label_end(cn, b):
        if b in bitname:
            return bitname[b][0]
        return label_cell(cn)

    def src_of(cn):
        s = cells[cn].get("attributes", {}).get("src", "")
        # "a.sv:12.3-12.9|b.sv:40.1-40.7" -> "a.sv:12"
        s = s.split("|")[0]
        if ":" in s:
            f, rest = s.rsplit(":", 1)
            return f.split("/")[-1] + ":" + rest.split(".")[0]
        return "?"

    def path(src):
        out = []
        while src is not None and src in arr:
            t = cells[src]["type"]
            nm = label_cell(src)
            out.append(t + ("(" + nm + ")" if not nm.startswith(("$", "_")) else "") + ("@" + src_of(src) if a.src else ""))
            src = arr[src][2]
        if src is not None:
            out.append(label_cell(src) + "@" + src_of(src) + " (launch)")
        return out[::-1]

    over = [v for v in ends.values() if v[0] > a.budget]
    worst = sorted(ends.items(), key=lambda kv: -kv[1][0])
    print(f"module {name}: {len(ends)} endpoints, {len(over)} above {a.budget:.2f} ns")
    lv = defaultdict(int)
    for v in ends.values():
        lv[v[1]] += 1
    print("LUT levels histogram: " + ", ".join(f"{k}:{lv[k]}" for k in sorted(lv)))
    if a.path:
        best = None
        for (cn, b), v in ends.items():
            if label_cell(cn).split("[")[0] == a.path and (best is None or v[0] > best[1][0]):
                best = ((cn, b), v)
        if best is None:
            print(f"no register {a.path}")
            return
        (cn, b), (ns, lev, drv) = best
        print(f"  {ns:5.2f} ns  {lev:2d} LUT  -> {label_cell(cn)}")
        for x in (path(drv) if drv is not None and drv in arr else []):
            print("        " + x)
        return
    if a.by_src:
        grp = defaultdict(lambda: [0, 0.0, 0])
        for (cn, b), (ns, lev, drv) in ends.items():
            if ns <= a.budget:
                continue
            q = label_cell(cn)   # the register (its output net), or the RAM / DSP cell
            k = q.split("[")[0] if not q.startswith(("$", "_")) else cells[cn]["type"] + "@" + src_of(cn)
            g = grp[k]
            g[0] += 1
            if ns > g[1]:
                g[1], g[2] = ns, lev
        for k, (n, ns, lev) in sorted(grp.items(), key=lambda kv: -kv[1][1])[:a.top]:
            print(f"  {ns:5.2f} ns  {lev:2d} LUT  {n:6d} endpoints  {k}")
        return
    if a.list:
        for (cn, b), (ns, lev, drv) in worst:
            if ns <= a.budget:
                break
            start = path(drv)[0] if drv is not None and drv in arr else "?"
            print(f"  {ns:5.2f} ns  {lev:2d} LUT  {label_end(cn, b)}  <-  {start}")
        return
    seen = set()
    shown = 0
    for (cn, b), (ns, lev, drv) in worst:
        lbl = label_end(cn, b)
        base = src_of(cn) if lbl.startswith(("$", "_")) else lbl.split("[")[0]
        if base in seen:
            continue
        seen.add(base)
        print(f"  {ns:5.2f} ns  {lev:2d} LUT  -> {lbl}  @{src_of(cn)}")
        if shown < 5 and drv is not None and drv in arr:
            p = path(drv)
            # Compress: show distinct named nets only.
            uniq = []
            for x in p:
                if not uniq or uniq[-1] != x:
                    uniq.append(x)
            print("        via " + " > ".join(uniq if len(uniq) <= 24 else uniq[:6] + ["..."] + uniq[-17:]))
        shown += 1
        if shown >= a.top:
            break


if __name__ == "__main__":
    main()
