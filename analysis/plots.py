# plots.py
# reads the CSVs that build/study.exe writes into out/ and saves the figures into out/figures/
# run from the repository root:  python analysis/plots.py

import csv
import os

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

OUT = "out"
FIG = os.path.join(OUT, "figures")
os.makedirs(FIG, exist_ok=True)

BLUE, ORANGE, AQUA, YELLOW = "#2a78d6", "#eb6834", "#1baf7a", "#eda100"
INK, MUTED, GRID = "#0b0b0b", "#52514e", "#e4e3df"

plt.rcParams.update({
    "font.size": 9, "axes.edgecolor": MUTED, "axes.labelcolor": INK, "xtick.color": MUTED,
    "ytick.color": MUTED, "axes.spines.top": False, "axes.spines.right": False,
    "axes.grid": True, "axes.axisbelow": True, "grid.color": GRID, "grid.linewidth": 0.6, "lines.linewidth": 2,
    "legend.frameon": False, "savefig.dpi": 200, "savefig.bbox": "tight",
})


def Read(name):
    with open(os.path.join(OUT, name), newline="") as f:
        return list(csv.DictReader(f))


def Pct(row):
    return 100.0 * float(row["right"]) / float(row["runs"])


def Save(fig, name):
    fig.savefig(os.path.join(FIG, name))
    plt.close(fig)
    print("wrote", os.path.join(FIG, name))


# 1. one cliff run: what the range shows, and what each decision rule does to the height-above-ground estimate
def TimeSeries():
    latch = Read("run_cliff_latch.csv")
    a = Read("run_cliff_A.csv")
    c = Read("run_cliff_C.csv")
    t = [float(r["t"]) for r in c]

    fig, (top, bot) = plt.subplots(2, 1, figsize=(6.0, 4.6), sharex=True)
    top.plot(t, [float(r["z"]) for r in c], color=BLUE, label="range reading z")
    top.plot(t, [float(r["h_est"]) for r in c], color=MUTED, linewidth=1.2, label="filter height")
    top.axvline(5, color=MUTED, linestyle=":", linewidth=1)
    top.set_ylabel("m")
    top.set_title("40 m cliff at t = 5 s (a 40 m bias gives the same z)", loc="left", fontsize=9)
    top.legend(loc="upper right")

    for rows, color, label in ((latch, ORANGE, "latch (HAKUTO-R rule)"), (a, YELLOW, "three-state, set A"), (c, AQUA, "three-state, set C")):
        bot.plot(t, [abs(float(r["agl_est"]) - float(r["agl_true"])) for r in rows], color=color, label=label)
    bot.axvline(5, color=MUTED, linestyle=":", linewidth=1)
    bot.set_ylabel("height-above-ground error (m)")
    bot.set_xlabel("time (s)")
    bot.legend(loc="upper left")
    Save(fig, "fig1_timeseries.png")


# 2. set C boundary map: right calls vs jump size and map height error
def MapBoundary():
    rows = Read("e3_map_height.csv")
    fig, axes = plt.subplots(1, 2, figsize=(7.0, 3.0), sharey=True)
    for ax, world in zip(axes, ("cliff", "bias")):
        sub = [r for r in rows if r["world"] == world]
        ds = sorted({float(r["d"]) for r in sub})
        es = sorted({float(r["map_height_error"]) for r in sub})
        grid = [[0.0] * len(es) for _ in ds]
        for r in sub:
            grid[ds.index(float(r["d"]))][es.index(float(r["map_height_error"]))] = Pct(r)
        im = ax.imshow(grid, origin="lower", cmap="Blues", vmin=0, vmax=100, aspect="auto")
        ax.set_xticks(range(len(es)), [f"{e:g}" for e in es])
        ax.set_yticks(range(len(ds)), [f"{d:g}" for d in ds])
        ax.grid(False)
        for i in range(len(ds)):
            for j in range(len(es)):
                v = grid[i][j]
                ax.text(j, i, f"{v:.0f}", ha="center", va="center", fontsize=7, color="white" if v > 60 else INK)
        ax.set_title(f"{world}: right calls (%)", loc="left", fontsize=9)
        ax.set_xlabel("map height error bound (m)")
    axes[0].set_ylabel("jump size d (m)")
    fig.colorbar(im, ax=axes, shrink=0.85, label="% of 200 runs")
    Save(fig, "fig2_map_boundary.png")


# 3. frozen sensor (set B) vs descent rate
def Frozen():
    rows = Read("e4_frozen_vz.csv")
    vz = [float(r["vz"]) for r in rows]
    fig, ax = plt.subplots(figsize=(5.0, 2.8))
    ax.axvspan(0, 5, color=GRID, alpha=0.8, linewidth=0)
    ax.text(2.5, 50, "ambiguous:\nslopes up to 0.1\ncan explain it", ha="center", va="center", color=MUTED, fontsize=8)
    ax.plot(vz, [Pct(r) for r in rows], color=BLUE, marker="o", markersize=5)
    ax.set_xlabel("descent rate (m/s)")
    ax.set_ylabel("frozen sensor caught (%)")
    ax.set_ylim(-3, 103)
    ax.set_xlim(0, 21)
    Save(fig, "fig3_frozen_vz.png")


# 4. set D: beam spacing
def Spacing():
    rows = Read("e5_spacing.csv")
    fig, ax = plt.subplots(figsize=(5.0, 2.8))
    # cliff and shared bias land on the same line (both hinge on the stagger), so the shared one is dashed on top
    for case, color, style in (("cliff", BLUE, "-"), ("bias independent", ORANGE, "-"), ("bias shared", AQUA, "--")):
        sub = [r for r in rows if r["case"] == case]
        ax.plot([float(r["spacing_m"]) for r in sub], [Pct(r) for r in sub], color=color, linestyle=style,
                marker="o", markersize=7 if style == "-" else 4, label=case)
    ax.set_xlabel("beam 2 look-ahead along the track (m)")
    ax.set_ylabel("right calls (%)")
    ax.set_ylim(-3, 103)
    ax.legend(loc="center right")
    Save(fig, "fig4_spacing.png")


# 5. range noise
def Noise():
    rows = Read("e2_noise.csv")
    fig, ax = plt.subplots(figsize=(5.0, 2.8))
    for (setup, world), color in ((("C", "cliff"), BLUE), (("C", "bias"), ORANGE), (("D", "cliff"), AQUA), (("D", "bias"), YELLOW)):
        sub = [r for r in rows if r["setup"] == setup and r["world"] == world]
        ax.plot([float(r["sigma_range"]) for r in sub], [Pct(r) for r in sub], color=color, marker="o", markersize=5, label=f"set {setup}, {world}")
    ax.set_xlabel("range noise sigma (m), 40 m jump")
    ax.set_ylabel("right calls (%)")
    ax.set_ylim(-3, 103)
    ax.legend(loc="lower left")
    Save(fig, "fig5_noise.png")


# 6. navigation cost by setup
def NavCost():
    rows = Read("e1_infosets.csv")
    setups = ["A latch (HAKUTO-R)", "A always accept", "A three-state", "B three-state", "C three-state", "D three-state"]
    labels = ["A latch\n(HAKUTO-R)", "A always\naccept", "A three-\nstate", "B three-\nstate", "C three-\nstate", "D three-\nstate"]
    fig, ax = plt.subplots(figsize=(6.0, 2.8))
    width = 0.38
    for k, (world, color) in enumerate((("cliff", BLUE), ("bias", ORANGE))):
        vals = [next(float(r["nav_cost_m"]) for r in rows if r["world"] == world and r["setup"] == s) for s in setups]
        xs = [i + (k - 0.5) * (width + 0.02) for i in range(len(setups))]
        ax.bar(xs, vals, width=width, color=color, label=f"40 m {world}")
    ax.set_xticks(range(len(setups)), labels)
    ax.set_ylabel("mean height-above-ground error (m)")
    ax.grid(axis="x", visible=False)
    ax.legend(loc="upper right")
    Save(fig, "fig6_navcost.png")


# 7. stress test: real map error past the bound the lander is told, and a cliff left off the map
def Stress():
    rows = Read("e8_stress.csv")

    def Series(test, setup, field):
        sub = [r for r in rows if r["test"] == test and r["setup"] == setup]
        xs = [float(r["param"]) for r in sub]
        if field == "nocall":
            ys = [100.0 * (float(r["runs"]) - float(r["committed"])) / float(r["runs"]) for r in sub]
        else:
            ys = [100.0 * float(r[field]) / float(r["runs"]) for r in sub]
        return xs, ys

    fig, axes = plt.subplots(1, 3, figsize=(7.4, 2.7), sharey=True)
    titles = {"height_scale": "real height error\n(x the 5 m bound)", "position_scale": "real position error\n(x the 20 m bound)",
              "unmapped": "cliff missing from the map\n(cliff size d, m)"}
    for ax, test in zip(axes, ("height_scale", "position_scale", "unmapped")):
        ax.plot(*Series(test, "C", "wrong"), color=ORANGE, marker="o", markersize=5, label="set C (map): wrong calls")
        ax.plot(*Series(test, "E", "wrong"), color=BLUE, marker="o", markersize=5, label="set E (map + beam 2): wrong calls")
        ax.plot(*Series(test, "E", "nocall"), color=BLUE, linestyle="--", linewidth=1.4, label="set E: no call")
        ax.set_xlabel(titles[test])
        ax.set_ylim(-3, 103)
    axes[0].set_ylabel("% of 200 runs (40 m cliff)")
    handles, labels = axes[0].get_legend_handles_labels()
    fig.legend(handles, labels, loc="upper center", ncol=3, bbox_to_anchor=(0.5, 1.06))
    Save(fig, "fig7_stress.png")


# 8. closed loop on the 40 m cliff: the descent law flown on the latch rule's estimate vs the map's
def Landing():
    latch = Read("land_cliff_latch.csv")
    c = Read("land_cliff_C.csv")

    fig, (top, bot) = plt.subplots(2, 1, figsize=(6.0, 4.6), sharex=True)
    for rows, color, label in ((latch, ORANGE, "latch (HAKUTO-R rule)"), (c, AQUA, "three-state, set C")):
        t = [float(r["t"]) for r in rows]
        top.plot(t, [float(r["agl_true"]) for r in rows], color=color, label=label + ": true")
        top.plot(t, [float(r["agl_est"]) for r in rows], color=color, linestyle="--", linewidth=1.2, label=label + ": estimate")
        bot.plot(t, [-float(r["v_true"]) for r in rows], color=color, label=label)
    top.axvline(5, color=MUTED, linestyle=":", linewidth=1)
    top.set_ylabel("height above ground (m)")
    top.set_title("closed-loop landing, 40 m cliff at t = 5 s", loc="left", fontsize=9)
    top.legend(loc="upper right", fontsize=7)

    bot.axhline(3, color=MUTED, linestyle=":", linewidth=1)
    bot.text(1, 3.4, "safe touchdown limit, 3 m/s", color=MUTED, fontsize=7)
    bot.set_ylabel("descent speed (m/s)")
    bot.set_xlabel("time (s)")
    bot.legend(loc="upper right")
    Save(fig, "fig8_landing.png")


# 9. cliff left off the map, set E can't decide: flying the midpoint vs the bracket fallback
def Fallback():
    mid = Read("land_unmapped_E_midpoint.csv")
    brk = Read("land_unmapped_E_bracket.csv")

    fig, (top, bot) = plt.subplots(2, 1, figsize=(6.0, 4.6), sharex=True)
    for rows, color, label in ((mid, ORANGE, "midpoint fallback"), (brk, BLUE, "bracket fallback")):
        t = [float(r["t"]) for r in rows]
        top.plot(t, [float(r["agl_true"]) for r in rows], color=color, label=label + ": true height")
        bot.plot(t, [-float(r["v_true"]) for r in rows], color=color, label=label)
    top.axvline(5, color=MUTED, linestyle=":", linewidth=1)
    top.set_ylabel("height above ground (m)")
    top.set_title("40 m cliff missing from the map, set E unresolved", loc="left", fontsize=9)
    top.legend(loc="upper right", fontsize=7)

    bot.axhline(3, color=MUTED, linestyle=":", linewidth=1)
    bot.text(1, 3.4, "safe touchdown limit, 3 m/s", color=MUTED, fontsize=7)
    bot.set_ylabel("descent speed (m/s)")
    bot.set_xlabel("time (s)")
    bot.legend(loc="upper right")
    Save(fig, "fig9_fallback.png")


if __name__ == "__main__":
    TimeSeries()
    MapBoundary()
    Frozen()
    Spacing()
    Noise()
    NavCost()
    Stress()
    Landing()
    Fallback()
