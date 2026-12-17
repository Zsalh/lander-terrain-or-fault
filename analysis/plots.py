"""Plot study CSV files from the supplied output directory (default: out/)."""

import csv
import os
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt

OUT = sys.argv[1] if len(sys.argv) > 1 else "out"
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
        rows = list(csv.DictReader(f))
    for row in rows:
        if row.get("setup") == "A latch (HAKUTO-R)":
            row["setup"] = "A latch"
    return rows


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

    for rows, color, label in ((latch, ORANGE, "single-beam latch"), (a, YELLOW, "three-state, set A"), (c, AQUA, "three-state, set C")):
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
    setups = ["A latch", "A always accept", "A three-state", "B three-state", "C three-state", "D three-state"]
    labels = ["A latch", "A always\naccept", "A three-\nstate", "B three-\nstate", "C three-\nstate", "D three-\nstate"]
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
    for rows, color, label in ((latch, ORANGE, "single-beam latch"), (c, AQUA, "three-state, set C")):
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


# 10. accelerometer calibration: safe landings by the bias error the earlier descent hands over
def Imu():
    rows = Read("e10_imu.csv")
    fig, ax = plt.subplots(figsize=(5.0, 2.8))
    cases = ((("frozen", "B three-state"), BLUE, "frozen, set B (one beam, coasts on the IMU)"),
             (("cliff", "B three-state"), AQUA, "cliff, set B (unresolved)"),
             (("frozen", "E three-state"), YELLOW, "frozen, set E (beam 2 takes over)"),
             (("bias", "A latch"), ORANGE, "bias, latch rule"))
    for (world, setup), color, label in cases:
        sub = [r for r in rows if r["world"] == world and r["setup"] == setup]
        mg = [float(r["handoff_bias_mps2"]) / 9.81e-3 for r in sub]
        ax.plot(mg, [100.0 * float(r["safe"]) / float(r["runs"]) for r in sub], color=color, marker="o", markersize=5, label=label)
    ax.set_xscale("log")
    ax.set_xticks([0.03, 0.1, 0.3, 1.0], ["0.03", "0.1", "0.3", "1"])
    ax.set_xlabel("accelerometer bias error handed over (mg)")
    ax.set_ylabel("safe landings (%)")
    ax.set_ylim(-3, 103)
    ax.legend(loc="lower left", fontsize=7)
    Save(fig, "fig10_imu.png")


# 11. events right after the filter starts: right calls and safe landings by event time
def Early():
    rows = Read("e11_early.csv")
    fig, (left, right) = plt.subplots(1, 2, figsize=(7.0, 2.8), sharey=True)
    cases = ((("cliff", "C three-state"), BLUE, "cliff, set C"), (("cliff", "D three-state"), ORANGE, "cliff, set D"),
             (("cliff", "E three-state"), AQUA, "cliff, set E"), (("bias", "E three-state"), YELLOW, "bias, set E"))
    for (world, setup), color, label in cases:
        sub = [r for r in rows if r["world"] == world and r["setup"] == setup]
        t = [float(r["t_event"]) for r in sub]
        left.plot(t, [100.0 * float(r["right"]) / float(r["runs"]) for r in sub], color=color, marker="o", markersize=5, label=label)
        right.plot(t, [100.0 * float(r["safe"]) / float(r["runs"]) for r in sub], color=color, marker="o", markersize=5, label=label)
    left.set_title("right calls (%)", loc="left", fontsize=9)
    right.set_title("safe landings (%)", loc="left", fontsize=9)
    for ax in (left, right):
        ax.set_xlabel("event time after the filter starts (s)")
        ax.set_ylim(-3, 103)
    left.legend(loc="center right", fontsize=7)
    Save(fig, "fig11_early.png")


# 12. event size against event time, closed loop: worst touchdown speed in every cell
def EventGrid():
    rows = Read("e12_event_grid.csv")
    labels = []
    grid = []
    unsafe = []
    times = sorted({float(r["t_event"]) for r in rows})
    keys = []
    for r in rows:
        key = (r["world"], r["setup"], r["size_m"])
        if key not in keys:
            keys.append(key)
    for world, setup, size in keys:
        sub = {float(r["t_event"]): r for r in rows if (r["world"], r["setup"], r["size_m"]) == (world, setup, size)}
        size_text = "" if world == "frozen" else f", {float(size):g} m"
        labels.append(f"{world}, set {setup[0]}{size_text}")
        grid.append([float(sub[t]["max_impact_mps"]) for t in times])
        unsafe.append([float(sub[t]["safe"]) < float(sub[t]["runs"]) for t in times])
    fig, ax = plt.subplots(figsize=(4.6, 0.24 * len(keys) + 1.0))
    im = ax.imshow(grid, cmap="Blues", vmin=0, vmax=3, aspect="auto")
    ax.set_xticks(range(len(times)), [f"{t:g} s" for t in times])
    ax.set_yticks(range(len(labels)), labels, fontsize=7)
    ax.grid(False)
    for i in range(len(labels)):
        for j in range(len(times)):
            v = grid[i][j]
            text = f"{v:.1f}" + ("*" if unsafe[i][j] else "")
            ax.text(j, i, text, ha="center", va="center", fontsize=6.5, color="white" if v > 1.8 else INK)
    ax.set_xlabel("event time")
    ax.set_title("worst touchdown (m/s), limit 3 m/s; * = a run not safe", loc="left", fontsize=9)
    fig.colorbar(im, ax=ax, shrink=0.6, label="m/s")
    Save(fig, "fig12_event_grid.png")


# 13. 6-DOF flight on the 40 m cliff, side view: the latch rule against map + beam 2, with the lander's attitude
def Flight():
    import math
    latch = Read("flight_cliff_latch.csv")
    both = Read("flight_cliff_E.csv")
    x0 = float(both[0]["ground_x0"])
    step = float(both[0]["ground_step"])

    fig, (top, bot) = plt.subplots(2, 1, figsize=(6.4, 5.0), gridspec_kw={"height_ratios": [2.2, 1]})
    xmax = max(max(float(r["x"]) for r in rows) for rows in (latch, both)) + 40
    top.fill_between([-20, x0, x0, xmax], [0, 0, step, step], -80, color=GRID, linewidth=0)
    top.plot([-20, x0, x0, xmax], [0, 0, step, step], color=MUTED, linewidth=1)
    for rows, color, label in ((latch, ORANGE, "single-beam latch"), (both, BLUE, "three-state, map + beam 2")):
        xs = [float(r["x"]) for r in rows]
        zs = [float(r["z"]) for r in rows]
        top.plot(xs, zs, color=color, label=label)
        # body axis every 3 s, drawn long enough to read the tilt
        for r in rows[::30]:
            qw, qx, qy, qz = (float(r[k]) for k in ("qw", "qx", "qy", "qz"))
            ux = 2.0 * (qx * qz + qw * qy)
            uz = 1.0 - 2.0 * (qx * qx + qy * qy)
            px, pz = float(r["x"]), float(r["z"])
            top.plot([px - 18 * ux, px + 18 * ux], [pz - 18 * uz, pz + 18 * uz], color=color, linewidth=2.6, solid_capstyle="round")
    top.set_xlim(-20, xmax)
    top.set_ylim(-60, 640)
    top.set_ylabel("height (m)")
    top.set_title("6-DOF flight over a 40 m cliff, lander axis every 3 s", loc="left", fontsize=9)
    top.legend(loc="upper right")

    for rows, color in ((latch, ORANGE), (both, BLUE)):
        t = [float(r["t"]) for r in rows]
        bot.plot(t, [math.hypot(float(r["vx"]), float(r["vy"])) for r in rows], color=color, linewidth=1.4, linestyle="--")
        bot.plot(t, [-float(r["vz"]) for r in rows], color=color)
    bot.axhline(3, color=MUTED, linestyle=":", linewidth=1)
    bot.text(1, 3.6, "safe touchdown limit, 3 m/s", color=MUTED, fontsize=7)
    bot.set_xlabel("time (s)")
    bot.set_ylabel("speed (m/s)")
    bot.set_title("descent speed (solid) and horizontal speed (dashed)", loc="left", fontsize=8)
    Save(fig, "fig13_flight.png")


def FinalApproach():
    """Compare the last 10 Hz samples before contact in the two seed 1 flights."""
    latch = Read("flight_cliff_latch.csv")
    adaptive = Read("flight_cliff_E.csv")
    cut = next((r for r in latch if r["engine_on"] == "0"), None)
    bg, grid, text, dim = "#10161c", "#35404a", "#f1f4f7", "#b2bec9"
    amber, blue = "#ffb768", "#83cdfa"
    fig, (left, right) = plt.subplots(1, 2, figsize=(10.8, 3.55), facecolor=bg)
    fig.subplots_adjust(left=.065, right=.974, top=.74, bottom=.17, wspace=.20)
    for ax, title, ticks in [(left, "Latch clearance  (m)", [0, 10, 20, 30, 40, 50]),
                             (right, "Descent speed  (m/s)", [0, 3, 6, 9, 12])]:
        ax.set_facecolor(bg)
        ax.set_title(title, loc="left", color=text, fontsize=13, weight="bold", pad=31)
        ax.set_xlim(42, 58)
        ax.set_xticks([42, 46, 50, 54, 58], ["42 s", "46 s", "50 s", "54 s", "58 s"])
        ax.set_yticks(ticks)
        ax.set_ylim(0, ticks[-1])
        ax.tick_params(colors=dim, length=0, pad=7, labelsize=10)
        ax.grid(color=grid)
        for edge in ax.spines.values():
            edge.set_visible(False)
    times = [float(r["t"]) for r in latch]
    left.plot(times, [float(r["agl_true"]) for r in latch], color=text, label="True")
    left.plot(times, [float(r["agl_est"]) for r in latch], color=amber, ls="--", label="Estimated")
    if cut:
        t, h = float(cut["t"]), float(cut["agl_true"])
        left.vlines(t, 0, h, color=amber, ls=":", lw=1.4)
        left.scatter(t, h, color=amber, s=34, zorder=3)
        left.text(t-.5, h-5, f"Engine cutoff\n{h:.1f} m up", ha="right", va="top", color=amber, fontsize=11)
    for rows, color, label in [(latch, amber, "Latch"), (adaptive, blue, "Adaptive")]:
        right.plot([float(r["t"]) for r in rows], [-float(r["vz"]) for r in rows],
                   color=color, label=label, ls="--" if rows is adaptive else "-")
        right.scatter(float(rows[-1]["t"]), -float(rows[-1]["vz"]), color=color, s=25, zorder=3)
    right.axhline(3, color=dim, ls=":", lw=1.2)
    right.text(42.5, 3.45, "Touchdown limit", color=dim, fontsize=10)
    for ax in (left, right):
        ax.legend(loc="lower left", bbox_to_anchor=(0, 1.02), ncol=2, borderaxespad=0,
                  labelcolor=text, handlelength=2.2, fontsize=10)
    fig.savefig(os.path.join(FIG, "final_approach.png"), bbox_inches=None, pad_inches=.25)
    plt.close(fig)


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
    Imu()
    Early()
    EventGrid()
    Flight()
    FinalApproach()
