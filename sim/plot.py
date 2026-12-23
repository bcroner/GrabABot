"""Charts from `make sim`. Needs matplotlib."""
import csv, json, os
import matplotlib; matplotlib.use("Agg")
import matplotlib.pyplot as plt
H = os.path.dirname(os.path.abspath(__file__)); D = os.path.join(H, "..", "docs"); R = {r["name"]: r for r in json.load(open(f"{H}/results.json"))}
C = ["#19407a", "#c4622d"]
T = list(csv.DictReader(open(f"{H}/trace.csv")))
fig, ax = plt.subplots(2, 1, figsize=(12, 6), sharex=True, gridspec_kw={"height_ratios": [3, 1.3]})
for i, n in ((0, "Robot 1 (forward dock)"), (1, "Robot 2 (aft dock)")):
    q = [t for t in T if t["robot"] == str(i)]; h = [float(t["hour"]) for t in q]
    ax[0].plot(h, [float(t["station_ft"]) for t in q], lw=.8, color=C[i], label=n); ax[1].plot(h, [100 * float(t["charge"]) for t in q], color=C[i], lw=1.2)
for x, t in ((8, "crew stop"), (16, "severe\nturbulence"), (20, "robot 1 battery\noverheats")):
    for a in ax: a.axvline(x, color="#666", ls=":", lw=1)
    ax[0].text(x + .15, 60.5, t, fontsize=9, va="top")
ax[0].set(ylabel="Position in cabin, ft from flight deck", ylim=(0, 62), title="One bad-day flight: two robots, tray of 3"); ax[0].legend(loc="upper center", bbox_to_anchor=(.5, -.02), ncol=2, frameon=False, fontsize=9)
ax[1].set(ylabel="Battery, %", xlabel="Hours into the flight", ylim=(0, 105), xlim=(0, 44.4))
for a in ax: a.spines[["top", "right"]].set_visible(False); a.grid(alpha=.2)
fig.tight_layout(); fig.savefig(f"{D}/shift_trace.png", dpi=120); plt.close(fig)
S = [("1 robot", "1 robot, tray of 3"), ("2 robots,\nboth docks forward", "2 robots, tray of 3, both docks forward"), ("2 robots,\ndocks at both ends", "2 robots, tray of 3, docks at both ends")]
fig, ax = plt.subplots(figsize=(8, 4.2)); K = [("meal", "Meals"), ("drink", "Drinks"), ("clear", "Clearing trays"), ("lavatory", "Lavatories"), ("bed", "Beds")]
for j, (l, n) in enumerate(S): ax.bar([i + (j - 1) * .26 for i in range(5)], [100 * R[n][k]["late"] for k, _ in K], .24, label=l.replace("\n", " "), color=["#b9bec7", "#7f9cc6", "#19407a"][j])
ax.set_xticks(range(5), [n for _, n in K]); ax.set(ylabel="Jobs finished late, %", title="Normal flights, average of 200"); ax.legend(frameon=False, fontsize=9); ax.spines[["top", "right"]].set_visible(False); ax.grid(axis="y", alpha=.25); ax.set_axisbelow(True)
fig.tight_layout(); fig.savefig(f"{D}/shift_late.png", dpi=120)
