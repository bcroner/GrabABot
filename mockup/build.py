"""Full-size BPJ-2H cabin mock-up: parts, cut list, sheet layouts, drawings and 3D model.

    python3 mockup/build.py        (needs matplotlib; cadquery for the 3D files)
Inches. X runs aft along the aisle, Y across it, Z up. Change the numbers at the top and rerun.
"""
import csv, math, os
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
from matplotlib.backends.backend_pdf import PdfPages
from matplotlib.patches import Circle, Rectangle as Rc
H = os.path.dirname(os.path.abspath(__file__)); T = 0.75; AISLE = 20.4; A = AISLE / 2; KERF = 0.125
GAL, BAY, SUITE, DEEP = 40, 42, 78, 38.4; X1, X2, X3 = GAL, GAL + BAY, GAL + BAY + SUITE; WALL, COUNTER, TABLE, SEAT = 42, 36, 28.75, 18
P = []                                              # name, x0, y0, z0, dx, dy, dz
def part(n, x, y, z, dx, dy, dz): P.append((n, x, y, z, dx, dy, dz))
for tag, s in (("right", 1), ("left", -1)):         # galley counters, both sides
    y = lambda a, w: a if s > 0 else -a - w
    part(f"Galley {tag} front", 0, y(A, T), 0, GAL, T, COUNTER - T); part(f"Galley {tag} back", 0, y(A + 24 - T, T), 0, GAL, T, COUNTER - T)
    for e, x in (("fwd", 0), ("aft", GAL - T)): part(f"Galley {tag} {e} end", x, y(A + T, 24 - 2 * T), 0, T, 24 - 2 * T, COUNTER - T)
    part(f"Galley {tag} top", 0, y(A, 24), COUNTER - T, GAL, 24, T)
part("Dock back", X1, A + 24 - T, 0, BAY, T, WALL)                                              # right: robot dock
part("Lavatory wall", X1, -A - T, 0, BAY, T, WALL); part("Opposite suite wall", X2, -A - T, 0, SUITE, T, WALL)
part("Suite fwd wall", X2, A, 0, T, DEEP - T, WALL); part("Suite aft wall", X3 - T, A, 0, T, DEEP - T, WALL); part("Suite outer wall", X2, A + DEEP - T, 0, SUITE, T, WALL)
part("Suite table front", X2 + T, A, 0, 24, T, TABLE - T); part("Suite table side", X2 + 24, A + T, 0, T, 14.8, TABLE - T); part("Suite table top", X2 + T, A, TABLE - T, 24, 16, T)
part("Suite aft privacy panel", X3 - T - 23.25, A, 0, 23.25, T, WALL)
by = A + DEEP - T - 22; part("Seat top", X2 + 3, by, SEAT - T, 72, 22, T); part("Seat front", X2 + 3, by, 0, 72, T, SEAT - T)
for i, x in enumerate((X2 + 3, X2 + 38.6, X2 + 75 - T)): part(f"Seat rib {i + 1}", x, by + T, 0, T, 22 - T, SEAT - T)
G = [("Lavatory wall", X1 + 3), ("Lavatory wall", X2 - 3 - T), ("Opposite suite wall", X2 + 3), ("Opposite suite wall", X2 + 39), ("Opposite suite wall", X3 - 3 - T)]   # triangular feet, behind the left walls
LOOSE = [("Tilt board", 48, 48, 1), ("Gusset 12 x 12 square, cut corner to corner", 12, 12, 3)]

def flat(p): d = sorted(p[4:], reverse=True); return d[0], d[1]
def checks():
    e = 1e-6
    for i, a in enumerate(P):
        assert min(a[4:]) == T, a
        for b in P[i + 1:]: assert not all(a[1+k] + a[4+k] > b[1+k] + e and b[1+k] + b[4+k] > a[1+k] + e for k in range(3)), (a[0], b[0])
        assert a[2] >= A - e or a[2] + a[5] <= -A + e, a[0]                          # nothing intrudes on the aisle
    r = math.hypot(33, 34) / 2 / 2.54; c = A - r; reach = (17 + 52) / 2.54                 # base half-width plus arm travel, from the aisle centre
    assert c > 0 and A + 8 < reach
    return {"gap each side when turning in place, in": c, "arm reach past the aisle edge, in": reach - A}
def nest():
    """Shelf packing on 4 x 8 ft sheets with a saw kerf."""
    todo = [(flat(p)[0], flat(p)[1], p[0]) for p in P] + [(max(a, b), min(a, b), n if q == 1 else f"{n.split(' 12')[0]} square {i + 1}") for n, a, b, q in LOOSE for i in range(q)]
    todo.sort(key=lambda t: (-t[1], -t[0])); S = []
    for l, w, n in todo:
        for sh in S:
            for row in sh["rows"]:
                if w <= row["h"] + 1e-9 and row["x"] + l <= 96 + 1e-9: sh["parts"].append((row["x"], row["y"], l, w, n)); row["x"] += l + KERF; break
                if l <= row["h"] + 1e-9 and row["x"] + w <= 96 + 1e-9: sh["parts"].append((row["x"], row["y"], w, l, n)); row["x"] += w + KERF; break      # turned 90 degrees
            else:
                if sh["y"] + w <= 48 + 1e-9: sh["rows"].append({"x": l + KERF, "y": sh["y"], "h": w}); sh["parts"].append((0, sh["y"], l, w, n)); sh["y"] += w + KERF; break
                continue
            break
        else: S.append({"rows": [{"x": l + KERF, "y": 0, "h": w}], "y": w + KERF, "parts": [(0, 0, l, w, n)]})
    for s in S:
        for i, a in enumerate(s["parts"]):
            assert a[0] + a[2] <= 96.001 and a[1] + a[3] <= 48.001
            for b in s["parts"][i + 1:]: assert a[0] + a[2] <= b[0] or b[0] + b[2] <= a[0] or a[1] + a[3] <= b[1] or b[1] + b[3] <= a[1], (a, b)
    assert sum(len(s["parts"]) for s in S) == len(todo); return S
fr = lambda v: f'{v:g}"'
def dim(ax, a, b, t, off, vert=False):
    p, q = ((off, a), (off, b)) if vert else ((a, off), (b, off)); ax.annotate("", p, q, arrowprops=dict(arrowstyle="<->", color="#333", lw=.9))
    ax.text(*((off, (a + b) / 2) if vert else ((a + b) / 2, off)), t, ha="center", va="center", fontsize=8, rotation=90 if vert else 0, bbox=dict(fc="white", ec="none", pad=1))
def plan():
    f, ax = plt.subplots(figsize=(14, 8.5)); N = "#19407a"
    ax.add_patch(Rc((0, -A), X3, AISLE, fc="#eef3f9", ec="none"))
    for n, x, y, z, dx, dy, dz in sorted(P, key=lambda p: p[3] + p[6]):
        top = dz == T; ax.add_patch(Rc((x, y), dx, dy, fc="#efe3cd" if top else "#c9a66b", ec="#5b4522", lw=.8, alpha=.75 if top else 1))
    for n, x in G: ax.add_patch(Rc((x, -A - T - 12), T, 12, fc="#c9a66b", ec="#5b4522", lw=.6))
    ax.add_patch(Rc((X1 + 14, A + 5), 13.4, 13, fc="#dcefe3", ec="#2d7a4b", lw=1.5)); ax.text(X1 + 20.7, A + 11.5, "robot\ndocked", ha="center", va="center", fontsize=8, color="#2d7a4b")
    ax.add_patch(Rc((X2 + 6, -6.5), 13.4, 13, fc="#e9dff0", ec="#7a2f8f", lw=1.5)); ax.add_patch(Circle((X2 + 12.7, 0), 9.33, fill=False, ec="#7a2f8f", ls="--")); ax.text(X2 + 24, 0, "turning circle", fontsize=8, color="#7a2f8f", va="center")
    for x, y, t in ((20, 22, "GALLEY\ncounter 36 high"), (20, -22, "GALLEY\ncounter 36 high"), (X1 + 21, 27, "DOCK BAY"), (X1 + 21, -27, "LAVATORY\nwall 42 high"), (X2 + 13, 18.5, "table\n28.75 high"), (X2 + 39, 37, "SEAT / BED   72 x 22, 18 high"), (X2 + 39, -27, "OPPOSITE SUITE\nwall 42 high"), (X2 + 39, 14, "way in"), (X1 + 10, 0, "AISLE")): ax.text(x, y, t, ha="center", va="center", fontsize=9, color=N, weight="bold")
    for a, b in ((0, X1), (X1, X2), (X2, X3)): dim(ax, a, b, fr(b - a), 56)
    dim(ax, 0, X3, f'{fr(X3)}  (13 ft 4 in)', 62); dim(ax, -A, A, fr(AISLE), -5, True); dim(ax, A, A + 24, '24"', -5, True); dim(ax, A, A + DEEP, fr(DEEP), X3 + 6, True); dim(ax, X2 + 24 + T, X3 - T - 23.25, fr(round(SUITE - 2 * T - 24 + T - 23.25, 2)), 7.2); dim(ax, X2 + T, X2 + 24 + T, '24"', 7.2)
    ax.set(xlim=(-14, X3 + 14), ylim=(-44, 67), title="BPJ-2H cabin mock-up: plan view, inches"); ax.set_aspect("equal"); ax.axis("off"); f.tight_layout(); return f
def side():
    f, ax = plt.subplots(figsize=(14, 4.6))
    for n, x, y, z, dx, dy, dz in sorted((p for p in P if p[2] >= A), key=lambda p: -p[2]): ax.add_patch(Rc((x, z), dx, dz, fc="#d9bd8a" if y < A + 1 else "#f1e7d3", ec="#5b4522", lw=.8))
    ax.plot([-4, X3 + 4], [0, 0], color="#333", lw=2); dim(ax, 0, COUNTER, '36"', -5, True); dim(ax, 0, WALL, '42"', X3 + 6, True); dim(ax, 0, TABLE, '28.75"', X2 + 29, True); dim(ax, 0, SEAT, '18"', X2 + 44, True)
    for x, t in ((20, "galley"), (X1 + 21, "dock bay"), (X2 + 12, "table"), (X3 - 12, "privacy panel")): ax.text(x, 5, t, ha="center", color="#19407a", weight="bold", fontsize=9)
    ax.set(xlim=(-12, X3 + 12), ylim=(-3, 48), title="Right side, seen from the aisle"); ax.set_aspect("equal"); ax.axis("off"); f.tight_layout(); return f
def sheets(S):
    k = math.ceil(len(S) / 2); f, axs = plt.subplots(k, 2, figsize=(14, 3.75 * k)); axs = axs.ravel()
    for i, ax in enumerate(axs):
        ax.axis("off")
        if i >= len(S): continue
        ax.add_patch(Rc((0, 0), 96, 48, fc="#fbf6ea", ec="#333", lw=1.4))
        for x, y, l, w, n in S[i]["parts"]: ax.add_patch(Rc((x, y), l, w, fc="#e6cf9f", ec="#5b4522", lw=.8)); ax.text(x + l / 2, y + w / 2, f"{n}\n{l:g} x {w:g}" if w > 5 and l > 25 else f"{n} {l:g}x{w:g}", ha="center", va="center", fontsize=6.3 if l > 25 else 4.6, wrap=True)
        ax.set(xlim=(-1, 97), ylim=(-1, 49), title=f"Sheet {i + 1} of {len(S)}"); ax.set_aspect("equal")
    f.suptitle('Cutting layout: 3/4" plywood, 48 x 96, 1/8" saw kerf', fontsize=13); f.tight_layout(); return f
def model():
    import cadquery as cq
    A3 = cq.Assembly(name="BPJ-2H cabin mock-up")
    for n, x, y, z, dx, dy, dz in P: A3.add(cq.Workplane("XY").box(dx * 25.4, dy * 25.4, dz * 25.4, centered=False), name=n, loc=cq.Location(cq.Vector(x * 25.4, y * 25.4, z * 25.4)), color=cq.Color(.82, .68, .45))
    for i, (n, x) in enumerate(G): A3.add(cq.Workplane("YZ").polyline([((-A - T) * 25.4, 0), ((-A - T - 12) * 25.4, 0), ((-A - T) * 25.4, 12 * 25.4)]).close().extrude(T * 25.4), name=f"Gusset {i + 1}", loc=cq.Location(cq.Vector(x * 25.4, 0, 0)), color=cq.Color(.75, .6, .4))
    A3.export(f"{H}/mockup.step")
if __name__ == "__main__":
    c = checks(); S = nest(); used = sum(l * w for s in S for _, _, l, w, _ in s["parts"])
    with open(f"{H}/cut_list.csv", "w", newline="") as fh:
        w = csv.writer(fh); w.writerow(["part", "length_in", "width_in", "thickness_in", "quantity"]); [w.writerow([p[0], *(f"{v:g}" for v in flat(p)), T, 1]) for p in P]; [w.writerow([n, a, b, T, q]) for n, a, b, q in LOOSE]
    F = [plan(), side(), sheets(S)]
    with PdfPages(f"{H}/mockup_drawings.pdf") as pdf: [pdf.savefig(f) for f in F]
    [f.savefig(f"{H}/{n}.png", dpi=110) for f, n in zip(F, ("plan", "side", "sheets"))]
    print(len(P), "panels,", len(S), "sheets,", round(used / 144), "sq ft,", round(used / 144 * 2.2), "lb", {k: round(v, 2) for k, v in c.items()})
    try: model()
    except ImportError: print("cadquery not installed: 3D file skipped")
