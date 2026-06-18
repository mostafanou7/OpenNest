#!/usr/bin/env python3
# Group every path in an OpenNest debug SVG by the sheet it sits on, and report per-sheet packing:
# bbox, left/right margin, and horizontal gaps between adjacent part-columns.
#   usage: python svg_gap_check.py <file.svg>
import re, sys

path = sys.argv[1] if len(sys.argv) > 1 else r"C:\Users\Mostafa\Downloads\open_nest_debug.svg"
svg = open(path, "r", encoding="utf-8").read()
paths = re.findall(r'<path\s+d="([^"]+)"', svg)
num = re.compile(r'-?\d+\.?\d*(?:[eE][-+]?\d+)?')

def bbox(d):
    n = [float(x) for x in num.findall(d)]
    xs, ys = n[0::2], n[1::2]
    return (min(xs), min(ys), max(xs), max(ys)) if xs else None

items = [(bbox(d), d) for d in paths]
items = [(bb, d) for bb, d in items if bb]

# A "sheet" = a big axis-aligned rectangle (4 distinct corners), much larger than any part.
def is_axis_rect(d):
    n = [float(x) for x in num.findall(d)]
    pts = list(zip(n[0::2], n[1::2]))
    if len(pts) < 4: return False
    xs = set(round(p[0], 1) for p in pts); ys = set(round(p[1], 1) for p in pts)
    return len(xs) <= 2 and len(ys) <= 2

bbs = [bb for bb, d in items]
maxw = max(b[2]-b[0] for b in bbs)
sheet_cands = [bb for bb, d in items if is_axis_rect(d) and (bb[2]-bb[0]) > 0.5*maxw and (bb[3]-bb[1]) > 0.3*(max(b[3]-b[1] for b in bbs))]
uniq = {}
for bb in sheet_cands:
    uniq.setdefault(round(bb[0]), bb)
sheets = sorted(uniq.values(), key=lambda b: b[0])
print(f"{path.split(chr(92))[-1]}: {len(sheets)} sheets")
for i, s in enumerate(sheets):
    print(f"  sheet {i}: x[{s[0]:.1f},{s[2]:.1f}] y[{s[1]:.1f},{s[3]:.1f}]  W={s[2]-s[0]:.1f} H={s[3]-s[1]:.1f}")

def is_sheet(bb):
    return any(abs(bb[0]-s[0])<1 and abs(bb[2]-s[2])<1 and abs(bb[1]-s[1])<1 for s in sheets)

def sheet_of(bb):
    cx = 0.5*(bb[0]+bb[2]); cy = 0.5*(bb[1]+bb[3])
    for i, s in enumerate(sheets):
        if s[0]-1 <= cx <= s[2]+1 and s[1]-1 <= cy <= s[3]+1: return i
    return -1

ymin_band = min(s[1] for s in sheets) - 5
groups = {i: [] for i in range(len(sheets))}
for bb, d in items:
    if is_sheet(bb) or bb[3] < ymin_band: continue
    si = sheet_of(bb)
    if si >= 0: groups[si].append(bb)

for i, s in enumerate(sheets):
    parts = groups[i]
    if not parts:
        print(f"\nsheet {i}: (no parts)"); continue
    xmin = min(p[0] for p in parts); xmax = max(p[2] for p in parts)
    iv = sorted((p[0], p[2]) for p in parts); merged = []
    for a, b in iv:
        if merged and a <= merged[-1][1]+1e-6: merged[-1] = (merged[-1][0], max(merged[-1][1], b))
        else: merged.append((a, b))
    gaps = [merged[k][0]-merged[k-1][1] for k in range(1, len(merged))]
    biggest = max(gaps) if gaps else 0.0
    at = None
    for k in range(1, len(merged)):
        if merged[k][0]-merged[k-1][1] == biggest: at = (merged[k-1][1], merged[k][0])
    print(f"\nsheet {i}: {len(parts)} parts, {len(merged)} columns, used x[{xmin:.1f},{xmax:.1f}]")
    print(f"  left margin={xmin-s[0]:.2f}  right margin={s[2]-xmax:.2f}")
    if gaps:
        g = sorted(gaps)
        print(f"  column gaps: min={min(gaps):.2f} median={g[len(g)//2]:.2f} max={biggest:.2f} (n={len(gaps)})" +
              (f"  biggest at x[{at[0]:.0f},{at[1]:.0f}]" if at else ""))
        if biggest > 30:
            print(f"  COLUMNS: " + ", ".join(f"[{a:.0f},{b:.0f}]" for a, b in merged))
