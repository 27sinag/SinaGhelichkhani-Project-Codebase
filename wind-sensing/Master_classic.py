# same numbers as Master.py but plain graphs, one per png. saves to Graphs/classic_style/
#
#   .venv/bin/python Master_classic.py            saves them and opens them
#   .venv/bin/python Master_classic.py --no-show  just saves them
#
# 01 to 06 = log_19, the main flight
# 07 to 09 = all the flights together
# 10 and up = other flights within 20% of era5
#
# these graphs dont say that Xu was tuned, so writing it here:
#   Xu tuned on log_19 = 0.2043 N*s/m, log_19 = 4.10 m/s. same as era5 because thats what i tuned it to
#   Xu from the paper  = 0.24, log_19 = 3.49 m/s (-15%)
#   one Xu for all the flights = 0.168, rmse 0.48 m/s but log_19 is off by +22%
# flights i didnt tune on: rmse 1.20 m/s, about 20% too low, direction off by 10 deg
#   best speed     = log_15, 5.12 vs 5.77 m/s
#   best direction = log_17, 282 vs 280 deg
# anemometer at 6 ft, whole session = 2.67 m/s from 237 deg, so lower than era5
#
# no wind down line because tilt only tells you the sideways wind

import argparse
import os

import matplotlib
import numpy as np

import Master
from Master import CALIBRATE_TO, CLOSE_PCT, DRAG_MODEL, PRIMARY_TRIAL, SHOW_ANEMOMETER, Z0_M

OUT_DIR = os.path.join(Master.OUTPUT_DIR, "classic_style")
PDT = "America/Los_Angeles"


# helpers

def text_box(ax, text, facecolor="white"):
    ax.text(0.02, 0.98, text, transform=ax.transAxes, fontsize=10, va="top", ha="left",
            bbox=dict(boxstyle="round,pad=0.4", facecolor=facecolor, edgecolor="gray", alpha=0.9))


# little extra space on top so the text box fits
def headroom(ax, frac=0.08):
    ymin, ymax = ax.get_ylim()
    ax.set_ylim(ymin, ymax + frac * (ymax - ymin) if ymax != ymin else ymax + 0.5)


# leave a gap in the line where samples got cut out
def gapped(t, y, max_gap_s=1.0):
    y = np.asarray(y, dtype=float).copy()
    y[np.r_[False, np.diff(t) > max_gap_s]] = np.nan
    return y


def hover_span(r):
    a = r.flight.utc(r.flight.t0).tz_convert(PDT)
    b = r.flight.utc(r.flight.t1).tz_convert(PDT)
    return f"{a:%H:%M:%S}–{b:%H:%M:%S} PDT"


def tag(r):
    return f"{r.flight.short}, {r.height_label}"


# average every 2 s
def two_second_bins(t, wN, wE):
    edges = np.arange(t.min(), t.max() + 2.0, 2.0)
    idx = np.digitize(t, edges)
    centers, N, E = [], [], []
    for b in range(1, len(edges)):
        m = idx == b
        if m.any():
            centers.append((edges[b] + edges[b - 1]) / 2)
            N.append(wN[m].mean())
            E.append(wE[m].mean())
    N, E = np.array(N), np.array(E)
    return np.array(centers), N, E, np.hypot(N, E)


def save(plt, name, saved):
    path = os.path.join(OUT_DIR, name)
    plt.tight_layout()
    plt.savefig(path, dpi=150)
    saved.append(name)


# graphs

def raw_components(plt, r, name, saved):
    s = r.series
    t = s.index.total_seconds().to_numpy()
    plt.figure(figsize=(10, 6))
    plt.plot(t, gapped(t, s.wN), label="Wind North", color="blue")
    plt.plot(t, gapped(t, s.wE), label="Wind East", color="orange")
    plt.plot(t, gapped(t, np.hypot(s.wN, s.wE)), linestyle="--", label="Horizontal Wind", color="red")
    plt.xlabel("Time (seconds)")
    plt.ylabel("Wind Velocity (m/s)")
    plt.title(f"Raw Wind Components vs Time — {tag(r)} ({hover_span(r)})")
    plt.legend(loc="upper right")
    plt.grid(True)
    ax = plt.gca()
    headroom(ax)
    text_box(ax, f"Average Wind Bearing from North (wind from): {r.dir_from:.1f}°")
    save(plt, name, saved)


def binned_averages(plt, r, name, saved):
    s = r.series
    c, N, E, H = two_second_bins(s.index.total_seconds().to_numpy(), s.wN.to_numpy(), s.wE.to_numpy())
    plt.figure(figsize=(10, 6))
    plt.scatter(c, N, label="Avg Wind North", color="blue")
    plt.scatter(c, E, label="Avg Wind East", color="orange")
    plt.scatter(c, H, label="Avg Horizontal Wind", color="red")
    plt.xlabel("Time (seconds)")
    plt.ylabel("Wind Velocity (m/s)")
    plt.title(f"2-Second Binned Average Wind Velocities — {tag(r)}")
    plt.legend(loc="upper right")
    plt.grid(True)
    ax = plt.gca()
    headroom(ax)
    text_box(ax, f"Average Wind Bearing from North (wind from): {r.dir_from:.1f}°")
    save(plt, name, saved)


def averages_overlay(plt, r, name, saved):
    from matplotlib.patheffects import withStroke
    effect = [withStroke(linewidth=4, foreground="black")]
    s = r.series
    t = s.index.total_seconds().to_numpy()
    c, N, E, H = two_second_bins(t, s.wN.to_numpy(), s.wE.to_numpy())
    plt.figure(figsize=(10, 6))
    plt.plot(t, gapped(t, s.wN), label="Wind North", color="blue", alpha=0.4)
    plt.plot(t, gapped(t, s.wE), label="Wind East", color="orange", alpha=0.4)
    plt.plot(t, gapped(t, np.hypot(s.wN, s.wE)), label="Horizontal Wind", color="red", alpha=0.4)
    plt.plot(c, gapped(c, N, 2.5), color="blue", linewidth=2, path_effects=effect)
    plt.plot(c, gapped(c, E, 2.5), color="orange", linewidth=2, path_effects=effect)
    plt.plot(c, gapped(c, H, 2.5), color="red", linewidth=2, path_effects=effect)
    plt.xlabel("Time (seconds)")
    plt.ylabel("Wind Velocity (m/s)")
    plt.title(f"Wind Velocities with 2-Second Averages Overlay — {tag(r)}")
    plt.legend(loc="upper right")
    plt.grid(True)
    ax = plt.gca()
    headroom(ax)
    text_box(ax, f"Average Wind Bearing from North (wind from): {r.dir_from:.1f}°")
    save(plt, name, saved)


def speed_vs_era5(plt, r, name, saved):
    s = r.series
    t = s.index.total_seconds().to_numpy()
    t0, t1 = t.min(), t.max()
    era5 = r.ref["speed"]
    plt.figure(figsize=(10, 6))
    plt.plot(t, gapped(t, s.speed_1s), color="red", alpha=0.25, label="UAV Horizontal Wind (1 s average)")
    plt.plot(t, gapped(t, s.speed_10s), color="red", linewidth=2, label="UAV Horizontal Wind (10 s running mean)")
    plt.hlines(r.speed, t0, t1, colors="red", linestyles="-.", linewidth=1.5,
               label=f"UAV Hover Mean ({r.speed:.2f} m/s)")
    plt.fill_between([t0, t1], r.ref["speed_lo"], r.ref["speed_hi"], color="green", alpha=0.12,
                     label="ERA5 range (ground roughness z0 = 0.01–0.1 m)")
    plt.hlines(era5, t0, t1, colors="green", linestyles="--", linewidth=2,
               label=f"ERA5 Reference at {r.height_label} ({era5:.2f} m/s)")
    ok = np.isfinite(s.speed_1s.to_numpy())
    trend = np.poly1d(np.polyfit(t[ok], s.speed_1s.to_numpy()[ok], 1))
    plt.plot(t, trend(t), color="orange", linestyle=":", linewidth=2, label="Trend Line")
    plt.text(t1, trend(t1), f"{trend(t1):.2f} m/s", color="orange", fontsize=9, va="bottom", ha="right",
             bbox=dict(boxstyle="round,pad=0.2", facecolor="white", alpha=0.7))
    plt.text(t0, era5, f"{era5:.2f} m/s", color="green", fontsize=9, va="bottom", ha="left",
             bbox=dict(boxstyle="round,pad=0.2", facecolor="white", alpha=0.7))
    plt.xlabel("Time (seconds)")
    plt.ylabel("Wind Speed (m/s)")
    plt.title(f"UAV Wind Velocity Estimation vs. ERA5 Reanalysis — {tag(r)} ({hover_span(r)})")
    plt.grid(True)
    plt.legend(loc="upper right", fontsize=9)
    ax = plt.gca()
    ax.set_ylim(0, max(np.nanpercentile(s.speed_1s, 99), r.ref["speed_hi"]) * 1.45)
    text_box(ax, f"UAV Avg Bearing (wind from): {r.dir_from:.1f}°\n"
                 f"ERA5 Wind Direction (from): {r.ref['dir_from']:.1f}°\n"
                 f"UAV Mean Speed: {r.speed:.2f} m/s\n"
                 f"ERA5 Speed at {r.height_label}: {era5:.2f} m/s\n"
                 f"Speed Delta: {abs(r.speed - era5):.2f} m/s ({100 * (r.speed - era5) / era5:+.1f}%)",
             facecolor="lightyellow")
    save(plt, name, saved)


def mean_speed_bars(plt, r, anemo, name, saved):
    labels = ["UAV Estimate", f"ERA5 at {r.height_label}\n(log law, z0 = {Z0_M} m)", "ERA5 at 10 m\n(native level)"]
    values = [r.speed, r.ref["speed"], r.ref["speed_10m"]]
    colors = ["red", "green", "lightgreen"]
    errs = [[r.speed_block_std, r.ref["speed"] - r.ref["speed_lo"], 0],
            [r.speed_block_std, r.ref["speed_hi"] - r.ref["speed"], 0]]
    if anemo is not None:
        labels.append("Sonic Anemometer 6 ft\n(session mean)")
        values.append(anemo["vector_mean_speed"])
        colors.append("purple")
        errs[0].append(0)
        errs[1].append(0)
    plt.figure(figsize=(10, 6))
    x = np.arange(len(values))
    plt.bar(x, values, color=colors, width=0.55, yerr=errs, capsize=6, edgecolor="black")
    for xi, v, top in zip(x, values, errs[1]):
        plt.text(xi, v + top + 0.12, f"{v:.2f} m/s", ha="center", va="bottom", fontsize=10)
    plt.xticks(x, labels)
    plt.ylabel("Mean Horizontal Wind Speed (m/s)")
    plt.title(f"Mean Horizontal Wind Speed — {tag(r)} ({hover_span(r)})")
    plt.grid(True, axis="y")
    ax = plt.gca()
    ax.set_ylim(0, max(values) * 1.35)
    text_box(ax, f"UAV vs ERA5 at {r.height_label}\n"
                 f"Speed Delta: {abs(r.speed - r.ref['speed']):.2f} m/s "
                 f"({100 * (r.speed - r.ref['speed']) / r.ref['speed']:+.1f}%)\n"
                 f"Error bars: UAV ±1σ of 30 s means; ERA5 z0 range", facecolor="lightyellow")
    save(plt, name, saved)


def direction_compass(plt, r, name, saved):
    d10 = r.series.dir_10s.dropna().to_numpy()
    plt.figure(figsize=(8, 8))
    ax = plt.subplot(projection="polar")
    ax.set_theta_zero_location("N")
    ax.set_theta_direction(-1)
    bins = np.radians(np.arange(0, 361, 10))
    hist, _ = np.histogram(np.radians(d10), bins=bins)
    ax.bar(bins[:-1] + np.radians(5), hist / hist.max(), width=np.radians(9), color="red", alpha=0.2,
           label="UAV 10 s directions")
    ax.annotate("", xy=(np.radians(r.dir_from), 1.0), xytext=(0, 0),
                arrowprops=dict(arrowstyle="-|>", color="red", lw=2.5, mutation_scale=16))
    ax.annotate("", xy=(np.radians(r.ref["dir_from"]), 1.0), xytext=(0, 0),
                arrowprops=dict(arrowstyle="-|>", color="green", lw=2.5, mutation_scale=16))
    ax.plot([], [], color="red", lw=2.5, label=f"UAV Avg Bearing (from): {r.dir_from:.1f}°")
    ax.plot([], [], color="green", lw=2.5, label=f"ERA5 Wind Direction (from): {r.ref['dir_from']:.1f}°")
    ax.set_xticks(np.radians([0, 45, 90, 135, 180, 225, 270, 315]), ["N", "NE", "E", "SE", "S", "SW", "W", "NW"])
    ax.set_rticks([])
    ax.set_title(f"Wind Direction (blowing from) — {tag(r)}", pad=20)
    ax.legend(loc="upper center", bbox_to_anchor=(0.5, -0.05))
    save(plt, name, saved)


def wind_profile(plt, results, profile, name, saved):
    z = np.geomspace(1.5, 40, 200)
    plt.figure(figsize=(10, 6))
    plt.fill_betweenx(z, profile["lo"](z), profile["hi"](z), color="green", alpha=0.12,
                      label="ERA5 range (z0 = 0.01–0.1 m)")
    plt.plot(profile["mid"](z), z, color="green", linestyle="--", linewidth=2, label="ERA5 Wind Profile")
    rs = sorted(results, key=lambda r: r.height_m)
    for r in rs:
        plt.errorbar(r.speed, r.height_m, xerr=r.speed_block_std, fmt="o", color="red", capsize=4, markersize=7)
    plt.plot([], [], "o", color="red", label="UAV Hover Mean (±1σ of 30 s means)")
    # spread out the labels of flights at almost the same height so they dont overlap
    groups, cur = [], [rs[0]]
    for r in rs[1:]:
        if r.height_m / cur[-1].height_m < 1.12:
            cur.append(r)
        else:
            groups.append(cur)
            cur = [r]
    groups.append(cur)
    for g in groups:
        for i, r in enumerate(g):
            dy = (i - (len(g) - 1) / 2) * 13
            plt.annotate(f"{r.flight.short} ({r.speed:.2f} m/s)", (r.speed - r.speed_block_std, r.height_m),
                         xytext=(-8, dy), textcoords="offset points", ha="right", va="center", fontsize=9,
                         arrowprops=dict(arrowstyle="-", color="gray", lw=0.5) if dy else None)
    plt.yscale("log")
    plt.yticks([2, 5, 10, 20, 35], ["2", "5", "10", "20", "35"])
    plt.gca().yaxis.set_minor_formatter(plt.NullFormatter())
    plt.ylim(1.5, 42)
    plt.xlim(0, max(profile["hi"](40), max(r.speed + r.speed_block_std for r in results)) * 1.1)
    plt.xlabel("Horizontal Wind Speed (m/s)")
    plt.ylabel("Height Above Take-off (m, log scale)")
    plt.title("Wind Speed Profile — UAV Hover Means vs ERA5 (25 Jul 2025, 16:43–17:23 PDT)")
    plt.legend(loc="upper left")
    plt.grid(True)
    save(plt, name, saved)


def speed_comparison(plt, results, name, saved):
    rs = sorted(results, key=lambda r: r.height_m)
    x = np.arange(len(rs))
    w = 0.38
    uav = [r.speed for r in rs]
    era = [r.ref["speed"] for r in rs]
    plt.figure(figsize=(10, 6))
    plt.bar(x - w / 2, uav, w, color="red", yerr=[r.speed_block_std for r in rs], capsize=4,
            edgecolor="black", label="UAV Estimate")
    plt.bar(x + w / 2, era, w, color="green", edgecolor="black", label="ERA5 at Same Height & Time")
    for xi, u, e, r in zip(x, uav, era, rs):
        plt.text(xi, max(u + r.speed_block_std, e) + 0.25, f"{100 * (u - e) / e:+.0f}%", ha="center", fontsize=10,
                 bbox=dict(boxstyle="round,pad=0.2", facecolor="white", alpha=0.7))
    labels = [f"{r.flight.short}\n{r.height_label}\n"
              f"{r.flight.utc((r.flight.t0 + r.flight.t1) / 2).tz_convert(PDT):%H:%M} PDT" for r in rs]
    plt.xticks(x, labels)
    plt.ylabel("Mean Horizontal Wind Speed (m/s)")
    plt.title("UAV vs ERA5 Mean Horizontal Wind Speed — All Steady Hovers (sorted by height)")
    plt.legend(loc="upper right")
    plt.grid(True, axis="y")
    plt.ylim(0, max(max(uav), max(era)) * 1.35)
    save(plt, name, saved)


def direction_comparison(plt, results, name, saved):
    rs = sorted(results, key=lambda r: r.height_m)
    x = np.arange(len(rs))
    plt.figure(figsize=(10, 6))
    for xi, r in zip(x, rs):
        plt.plot([xi, xi], [r.dir_from, r.ref["dir_from"]], color="gray", linewidth=1.5)
        err = (r.dir_from - r.ref["dir_from"] + 180) % 360 - 180
        plt.text(xi + 0.08, (r.dir_from + r.ref["dir_from"]) / 2, f"{err:+.1f}°", va="center", fontsize=9)
    plt.plot(x, [r.dir_from for r in rs], "o", color="red", markersize=9, label="UAV Avg Bearing (wind from)")
    plt.plot(x, [r.ref["dir_from"] for r in rs], "s", color="green", markersize=8, label="ERA5 Wind Direction (10 m)")
    plt.xticks(x, [f"{r.flight.short}\n{r.height_label}" for r in rs])
    plt.yticks([225, 247.5, 270, 292.5, 315], ["SW (225°)", "WSW (247.5°)", "W (270°)", "WNW (292.5°)", "NW (315°)"])
    plt.ylim(225, 315)
    plt.ylabel("Wind Direction, blowing from (° from North)")
    plt.title("Wind Direction — UAV vs ERA5, All Steady Hovers (sorted by height)")
    plt.legend(loc="upper right")
    plt.grid(True)
    save(plt, name, saved)


def main():
    ap = argparse.ArgumentParser(description="Classic-style charts, one per file, in Graphs/classic_style/")
    ap.add_argument("--no-show", action="store_true", help="save charts without opening windows")
    ap.add_argument("--calibrate", choices=["primary", "all", "none"], default=CALIBRATE_TO)
    ap.add_argument("--model", choices=["linear", "quadratic"], default=DRAG_MODEL)
    ap.add_argument("--primary", default=PRIMARY_TRIAL)
    args = ap.parse_args()
    if args.no_show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    A = Master.run_analysis(args.calibrate, args.model, args.primary)
    os.makedirs(OUT_DIR, exist_ok=True)
    for old in os.listdir(OUT_DIR):  # delete the old graphs first
        if old.endswith(".png"):
            os.remove(os.path.join(OUT_DIR, old))

    saved = []
    p = A.primary
    if p is not None:
        k = p.flight.short
        raw_components(plt, p, f"01_{k}_raw_wind_components.png", saved)
        binned_averages(plt, p, f"02_{k}_2s_binned_averages.png", saved)
        averages_overlay(plt, p, f"03_{k}_2s_average_overlay.png", saved)
        speed_vs_era5(plt, p, f"04_{k}_wind_speed_vs_ERA5.png", saved)
        mean_speed_bars(plt, p, A.anemo if SHOW_ANEMOMETER else None, f"05_{k}_mean_speed_bars.png", saved)
        direction_compass(plt, p, f"06_{k}_wind_direction_compass.png", saved)
    wind_profile(plt, A.results, A.profile, "07_all_flights_wind_profile.png", saved)
    speed_comparison(plt, A.results, "08_all_flights_speed_comparison.png", saved)
    direction_comparison(plt, A.results, "09_all_flights_direction_comparison.png", saved)
    for i, r in enumerate(A.close, start=10):
        speed_vs_era5(plt, r, f"{i:02d}_{r.flight.short}_wind_speed_vs_ERA5.png", saved)

    print(f"\n[5] {len(saved)} classic-style charts written to {os.path.relpath(OUT_DIR, Master.HERE)}/"
          f" (other flights within ±{CLOSE_PCT}% of ERA5 are charts 10+)")
    for name in saved:
        print(f"    {name}")
    if not args.no_show:
        plt.show()


if __name__ == "__main__":
    main()
