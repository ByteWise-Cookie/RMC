#!/usr/bin/env python3
# plot_normal.py
#
# Slide-ready graphs for the "axi_normal" benchmark (normal AXI traffic through the REAL STAGE-24
# address map, driven into the rmc_mc_top scheduler; DUT refresh-free, refresh modeled in C).
#
# Inputs  (produced by the harness):
#   logs/trace_axi_normal.csv  : cycle,rank,bg,ba,kind,tag   (one line per issued CA command)
#   logs/lat_axi_normal.csv    : lat_nck                     (one accept->first-CAS sample per line)
# Outputs (plots/):
#   bandwidth_vs_ceiling.{svg,png}   ca_util_timeseries.{svg,png}
#   latency_cdf.{svg,png}            bank_spread.{svg,png}
#
# No matplotlib: SVG is emitted by hand (full control of fonts/axes/labels), then rasterized to a
# 150+ dpi PNG with cairosvg. Light background, legible fonts, titled/labelled axes, caption line.

import os, sys, csv
import numpy as np
import cairosvg

HERE = os.path.dirname(os.path.abspath(__file__))
LOG  = os.path.join(HERE, "logs")
OUT  = os.path.join(HERE, "plots")
os.makedirs(OUT, exist_ok=True)

T_REFI, T_RFC1 = 12480.0, 1312.0       # real DDR5-6400 refresh numbers (C refresh model)
F_CK, LINE_B   = 3.2e9, 64.0           # gear-1 mclk = nCK = 3.2 GHz; one CAS = 64 B line
CEIL_AGG, CEIL_RANK = 51.2, 25.6       # shared-bus aggregate / per-rank command bandwidth ceiling

FONT = "DejaVu Sans, Verdana, Arial, sans-serif"
FG, GRID, AXIS = "#1a1a2e", "#e2e5ec", "#9aa0ab"
BLUE, GREEN, AMBER, RED, GREY = "#2563eb", "#059669", "#d97706", "#dc2626", "#64748b"

# ---------------------------------------------------------------- tiny SVG chart helpers
class Svg:
    def __init__(self, w=900, h=520):
        self.w, self.h = w, h
        self.s = [f'<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 {w} {h}" '
                  f'font-family="{FONT}">']
        self.rect(0, 0, w, h, "#ffffff")
    def rect(self, x, y, w, h, fill, rx=0, op=1.0, stroke=None, sw=0):
        st = f' stroke="{stroke}" stroke-width="{sw}"' if stroke else ''
        self.s.append(f'<rect x="{x:.1f}" y="{y:.1f}" width="{w:.1f}" height="{h:.1f}" '
                      f'rx="{rx}" fill="{fill}" fill-opacity="{op}"{st}/>')
    def line(self, x1, y1, x2, y2, c, sw=1.5, dash=None):
        d = f' stroke-dasharray="{dash}"' if dash else ''
        self.s.append(f'<line x1="{x1:.1f}" y1="{y1:.1f}" x2="{x2:.1f}" y2="{y2:.1f}" '
                      f'stroke="{c}" stroke-width="{sw}"{d}/>')
    def poly(self, pts, c, sw=2.0, fill="none"):
        p = " ".join(f"{x:.1f},{y:.1f}" for x, y in pts)
        self.s.append(f'<polyline points="{p}" fill="{fill}" stroke="{c}" stroke-width="{sw}" '
                      f'stroke-linejoin="round" stroke-linecap="round"/>')
    def text(self, x, y, t, size=14, c=FG, anchor="start", weight="normal"):
        self.s.append(f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" fill="{c}" '
                      f'text-anchor="{anchor}" font-weight="{weight}">{t}</text>')
    def vtext(self, x, y, t, size=13, c=AXIS):     # rotated -90 y-axis title
        self.s.append(f'<text x="{x:.1f}" y="{y:.1f}" font-size="{size}" fill="{c}" '
                      f'text-anchor="middle" transform="rotate(-90 {x:.1f} {y:.1f})">{t}</text>')
    def save(self, name):
        self.s.append("</svg>")
        svg = "\n".join(self.s)
        sp = os.path.join(OUT, name + ".svg"); pp = os.path.join(OUT, name + ".png")
        open(sp, "w").write(svg)
        cairosvg.svg2png(bytestring=svg.encode(), write_to=pp, output_width=self.w*2, output_height=self.h*2)
        print("wrote", sp, "and", pp)

def frame(sv, title, caption, L=92, R=40, T=60, B=92):
    sv.text(sv.w/2, 36, title, size=22, anchor="middle", weight="bold")
    lines = caption.split("\n")
    for i, ln in enumerate(lines):
        sv.text(sv.w/2, sv.h-30+i*16, ln, size=11.5, c=GREY, anchor="middle")
    x0, y0, x1, y1 = L, T, sv.w-R, sv.h-B
    return x0, y0, x1, y1

# ---------------------------------------------------------------- load data
def load_trace():
    rows = []
    with open(os.path.join(LOG, "trace_axi_normal.csv")) as f:
        r = csv.reader(f); next(r)
        for c, rk, bg, ba, kind, tag in r:
            rows.append((int(c), int(rk), int(bg), int(ba), kind))
    return rows

def load_lat():
    v = []
    with open(os.path.join(LOG, "lat_axi_normal.csv")) as f:
        next(f)
        for ln in f:
            ln = ln.strip()
            if ln: v.append(int(ln))
    return np.array(v, dtype=float)

rows = load_trace()
lat  = load_lat()
cyc  = np.array([r[0] for r in rows], dtype=float)
kind = np.array([r[4] for r in rows])
rank = np.array([r[1] for r in rows])
bg   = np.array([r[2] for r in rows])
ba   = np.array([r[3] for r in rows])
TOTAL = float(cyc.max()) + 1.0

nACT = int((kind == "ACT").sum()); nRD = int((kind == "RD").sum())
nWR  = int((kind == "WR").sum());  nPRE = int((kind == "PRE").sum()); nREF = int((kind == "REF").sum())
CAS  = nRD + nWR
raw_gbps = CAS / TOTAL * LINE_B * F_CK / 1e9
refr   = int(TOTAL // T_REFI)
factor = TOTAL / (TOTAL + refr * T_RFC1)
adj_gbps = raw_gbps * factor
rowhit = 100.0 * (CAS - nACT) / CAS if CAS else 0.0
cabusy = 100.0 * (2*(nACT+nRD+nWR) + (nPRE+nREF)) / TOTAL

CAP = ("Normal AXI traffic through the real STAGE-24 address map into rmc_mc_top (command path; no data path).\n"
       "2:1 R:W, 70% sequential / 30% random bursts up to 4 KB. DUT refresh-free; tRFC charged per tREFI in C.")

# ---------------------------------------------------------------- FIG 1: bandwidth vs ceiling
def fig_bw():
    sv = Svg()
    x0, y0, x1, y1 = frame(sv, "Achieved command bandwidth vs ceiling", CAP)
    bars = [("Raw", raw_gbps, BLUE), ("Refresh-\nadjusted", adj_gbps, GREEN),
            ("Bank-parallel\npeak (synth.)", 50.68, AMBER)]
    ymax = 56.0
    def Y(v): return y1 - (v/ymax)*(y1-y0)
    for gv in range(0, 57, 10):
        yy = Y(gv); sv.line(x0, yy, x1, yy, GRID, 1); sv.text(x0-8, yy+4, str(gv), 12, AXIS, "end")
    sv.vtext(26, (y0+y1)/2, "GB/s")
    # ceilings
    yc = Y(CEIL_AGG); sv.line(x0, yc, x1, yc, RED, 2, "7,5")
    sv.text(x0+6, yc-7, f"aggregate command ceiling {CEIL_AGG:.1f} GB/s (2 ranks)", 12.5, RED, "start")
    yr = Y(CEIL_RANK); sv.line(x0, yr, x1, yr, GREY, 1.6, "4,4")
    sv.text(x0+6, yr-7, f"per-rank ceiling {CEIL_RANK:.1f} GB/s", 12, GREY, "start")
    n = len(bars); span = (x1-x0); bw = span/(n*1.9)
    for i, (lab, v, col) in enumerate(bars):
        cx = x0 + span*(i+0.5)/n; bx = cx - bw/2
        sv.rect(bx, Y(v), bw, y1-Y(v), col, rx=4)
        sv.text(cx, Y(v)-9, f"{v:.1f}", 15, col, "middle", "bold")
        for j, part in enumerate(lab.split("\n")):
            sv.text(cx, y1+20+j*15, part, 12.5, FG, "middle")
    sv.line(x0, y1, x1, y1, AXIS, 1.5)
    sv.save("bandwidth_vs_ceiling")

# ---------------------------------------------------------------- FIG 2: CA-bus utilisation over run
def fig_util():
    sv = Svg()
    x0, y0, x1, y1 = frame(sv, "CA-bus utilisation over the run", CAP)
    NB = 70
    edges = np.linspace(0, TOTAL, NB+1)
    w = {"ACT":2,"RD":2,"WR":2,"PRE":1,"REF":1}
    busy = np.zeros(NB)
    idx = np.clip(((cyc/TOTAL)*NB).astype(int), 0, NB-1)
    wt  = np.array([w.get(k,0) for k in kind], dtype=float)
    for b in range(NB):
        busy[b] = wt[idx == b].sum()
    binw = TOTAL/NB
    util = 100.0*busy/binw
    def X(c): return x0 + (c/TOTAL)*(x1-x0)
    def Y(v): return y1 - (v/100.0)*(y1-y0)
    for gv in range(0, 101, 20):
        yy = Y(gv); sv.line(x0, yy, x1, yy, GRID, 1); sv.text(x0-8, yy+4, str(gv), 12, AXIS, "end")
    sv.vtext(26, (y0+y1)/2, "CA busy %")
    for k in range(0, 6):
        cx = (TOTAL*k/5); sv.text(X(cx), y1+20, f"{cx/1000:.0f}k", 12, AXIS, "middle")
    sv.text((x0+x1)/2, y1+40, "mclk cycle (nCK)", 13, AXIS, "middle")
    mean = util.mean()
    ym = Y(mean); sv.line(x0, ym, x1, ym, AMBER, 1.6, "6,4")
    sv.text(x1-4, ym-7, f"mean {mean:.1f}%", 12.5, AMBER, "end")
    pts = [(X((edges[b]+edges[b+1])/2), Y(util[b])) for b in range(NB)]
    sv.poly(pts, BLUE, 2.2)
    sv.text(x0+6, y0+16, "periodic dips = harness segment reset/refill (sub-tREFI windows), not DRAM refresh",
            12, GREY, "start")
    sv.line(x0, y1, x1, y1, AXIS, 1.5); sv.line(x0, y0, x0, y1, AXIS, 1.5)
    sv.save("ca_util_timeseries")

# ---------------------------------------------------------------- FIG 3: latency CDF
def fig_lat():
    sv = Svg()
    x0, y0, x1, y1 = frame(sv, "Accept to first-CAS latency (CDF)", CAP)
    s = np.sort(lat); n = len(s)
    cdf = np.arange(1, n+1)/n*100.0
    p50 = s[int(0.50*n)]; p95 = s[int(0.95*n)]; xmax = float(s[int(0.99*n)])*1.05
    def X(v): return x0 + min(v/xmax,1.0)*(x1-x0)
    def Y(v): return y1 - (v/100.0)*(y1-y0)
    for gv in range(0, 101, 20):
        yy = Y(gv); sv.line(x0, yy, x1, yy, GRID, 1); sv.text(x0-8, yy+4, str(gv), 12, AXIS, "end")
    sv.vtext(26, (y0+y1)/2, "cumulative %")
    for k in range(0, 6):
        xv = xmax*k/5; sv.text(X(xv), y1+20, f"{xv:.0f}", 12, AXIS, "middle")
    sv.text((x0+x1)/2, y1+40, "latency (nCK)", 13, AXIS, "middle")
    step = max(1, n//600)
    pts = [(X(s[i]), Y(cdf[i])) for i in range(0, n, step)] + [(X(s[-1]), Y(100))]
    sv.poly(pts, GREEN, 2.4)
    for val, lab, col in [(p50,"p50",BLUE),(p95,"p95",AMBER)]:
        sv.line(X(val), y0, X(val), y1, col, 1.3, "4,4")
        sv.text(X(val)+4, y0+14, f"{lab}={val:.0f}", 12, col, "start")
    sv.text(x1-4, y1-10, f"mean {lat.mean():.0f}  max {lat.max():.0f} nCK  (n={n})", 12, GREY, "end")
    sv.line(x0, y1, x1, y1, AXIS, 1.5); sv.line(x0, y0, x0, y1, AXIS, 1.5)
    sv.save("latency_cdf")

# ---------------------------------------------------------------- FIG 4: per-bank spread
def fig_bank():
    sv = Svg(980, 520)
    x0, y0, x1, y1 = frame(sv, "Per-bank command spread (STAGE-24 interleave)", CAP, L=92, R=36)
    casmask = (kind == "RD") | (kind == "WR")
    bank = (bg*4 + ba).astype(int)
    NR = int(rank.max())+1
    counts = np.zeros((NR, 32))
    for rk, bk in zip(rank[casmask], bank[casmask]):
        counts[int(rk), int(bk)] += 1
    flat = counts.reshape(-1)
    ymax = flat.max()*1.15 if flat.max() else 1
    nb = NR*32
    span = x1-x0; bw = span/nb
    def Y(v): return y1 - (v/ymax)*(y1-y0)
    for gv in np.linspace(0, ymax, 5):
        yy = Y(gv); sv.line(x0, yy, x1, yy, GRID, 1); sv.text(x0-8, yy+4, f"{gv:.0f}", 11, AXIS, "end")
    sv.vtext(26, (y0+y1)/2, "CAS count")
    cols = [BLUE, GREEN, AMBER, RED]
    for rk in range(NR):
        for bk in range(32):
            i = rk*32+bk; bx = x0 + i*bw
            sv.rect(bx+0.6, Y(counts[rk,bk]), bw-1.2, y1-Y(counts[rk,bk]), cols[rk % 4])
        mid = x0 + (rk*32+16)*bw
        sv.text(mid, y1+20, f"rank {rk}  (banks 0-31)", 12.5, cols[rk % 4], "middle", "bold")
    mean = flat.mean(); ym = Y(mean)
    sv.line(x0, ym, x1, ym, GREY, 1.6, "6,4")
    sv.text(x1-4, y0+15, f"mean {mean:.0f}/bank  (range {int(flat.min())}-{int(flat.max())})", 12.5, GREY, "end")
    sv.line(x0, y1, x1, y1, AXIS, 1.5); sv.line(x0, y0, x0, y1, AXIS, 1.5)
    sv.save("bank_spread")

fig_bw(); fig_util(); fig_lat(); fig_bank()

print("\n--- axi_normal (computed from trace) ---")
print(f"cycles={TOTAL:.0f}  CAS={CAS}  ACT={nACT} RD={nRD} WR={nWR} PRE={nPRE}")
print(f"CA busy={cabusy:.1f}%  CAS/cyc={CAS/TOTAL:.4f}  row-hit={rowhit:.1f}%")
print(f"raw={raw_gbps:.2f} GB/s  adj={adj_gbps:.2f} GB/s  factor={factor:.3f}  refr={refr}")
print(f"latency nCK: mean={lat.mean():.0f} p50={np.sort(lat)[len(lat)//2]:.0f} "
      f"p95={np.sort(lat)[int(0.95*len(lat))]:.0f} max={lat.max():.0f}")
