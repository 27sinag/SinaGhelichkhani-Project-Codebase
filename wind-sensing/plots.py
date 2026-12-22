# the 3 figures Master.py makes
# colors: blue = drone, orange = era5, green = anemometer, grey = not tuned

from zoneinfo import ZoneInfo

import matplotlib.dates as mdates
import matplotlib.pyplot as plt
import numpy as np
from matplotlib.gridspec import GridSpec
from matplotlib.lines import Line2D
from matplotlib.patches import Patch

PDT = ZoneInfo("America/Los_Angeles")

SURFACE = "#fcfcfb"
INK = "#0b0b0b"
INK_2 = "#52514e"
MUTED = "#898781"
GRID = "#e1e0d9"
AXIS = "#c3c2b7"
UAV = "#2a78d6"
ERA5 = "#eb6834"
ANEMO = "#1baf7a"

plt.rcParams.update({
    "font.family": ["Helvetica Neue", "Arial", "DejaVu Sans"],
    "font.size": 10,
    "figure.facecolor": SURFACE,
    "axes.facecolor": SURFACE,
    "savefig.facecolor": SURFACE,
    "axes.edgecolor": AXIS,
    "axes.labelcolor": INK_2,
    "axes.titlecolor": INK,
    "axes.titlesize": 11,
    "axes.titleweight": "bold",
    "axes.titlelocation": "left",
    "axes.spines.top": False,
    "axes.spines.right": False,
    "axes.grid": True,
    "grid.color": GRID,
    "grid.linewidth": 0.8,
    "grid.linestyle": "-",
    "xtick.color": MUTED,
    "ytick.color": MUTED,
    "xtick.labelcolor": INK_2,
    "ytick.labelcolor": INK_2,
    "legend.frameon": False,
    "legend.fontsize": 9,
    "lines.solid_capstyle": "round",
    "lines.solid_joinstyle": "round",
})


def _pdt(res, t_s):
    return list(res.flight.utc(np.asarray(t_s)).tz_convert(PDT).floor("us").to_pydatetime())


def _time_axis(ax):
    ax.xaxis.set_major_formatter(mdates.DateFormatter("%H:%M:%S", tz=PDT))
    ax.xaxis.set_major_locator(mdates.AutoDateLocator(minticks=4, maxticks=7, tz=PDT))


# drone wind over time with the era5 line on top
def _timeseries(ax, res, show_raw=True, legend=True):
    ts = res.series
    t = ts.index.total_seconds().to_numpy()
    x = _pdt(res, t)
    gap = np.r_[False, np.diff(t) > 1.0]      # leave a gap where i cut out the flying around

    def gapped(col):
        y = ts[col].to_numpy(float).copy()
        y[gap] = np.nan
        return y

    if show_raw:
        ax.plot(x, gapped("speed_1s"), color=UAV, lw=1, alpha=0.28, label="UAV estimate, 1 s average")
    ax.plot(x, gapped("speed_10s"), color=UAV, lw=2, label="UAV estimate, 10 s running mean")
    ax.axhline(res.speed, color=UAV, lw=1, alpha=0.9, label=f"UAV hover mean  {res.speed:.2f} m/s")
    ax.axhspan(res.ref["speed_lo"], res.ref["speed_hi"], color=ERA5, alpha=0.12, lw=0,
               label=f"ERA5 range for ground roughness z0 = 0.01–0.1 m")
    ax.axhline(res.ref["speed"], color=ERA5, lw=2,
               label=f"ERA5 at {res.height_label}  {res.ref['speed']:.2f} m/s")
    _time_axis(ax)
    ax.set_ylim(0, max(np.nanpercentile(ts.speed_1s, 99) if show_raw else ts.speed_10s.max(),
                       res.ref["speed_hi"]) * 1.12)
    ax.set_ylabel("Horizontal wind speed (m/s)")
    if legend:
        ax.legend(loc="upper left", ncol=2, fontsize=8.5)


# figure 1, the main flight
def figure_primary(res, xu_tuned, xu_paper_speed, xu_paper, anemo=None, calib_note="", model_note="",
                   param_label=""):
    fig = plt.figure(figsize=(13.5, 8.6))
    gs = GridSpec(2, 3, figure=fig, height_ratios=[1.3, 1], width_ratios=[1.15, 1.0, 0.95],
                  hspace=0.42, wspace=0.22, left=0.06, right=0.97, top=0.86, bottom=0.13)
    t_a, t_b = res.flight.utc(res.flight.t0).tz_convert(PDT), res.flight.utc(res.flight.t1).tz_convert(PDT)
    fig.text(0.06, 0.955, f"UAV-derived wind vs ERA5 reanalysis — {res.height_label} hover ({res.flight.short})",
             fontsize=15, weight="bold", color=INK)
    fig.text(0.06, 0.918, f"{t_a:%d %b %Y}, {t_a:%H:%M:%S}–{t_b:%H:%M:%S} PDT  ·  UCSC field site "
             f"(36.990 N, 122.053 W)  ·  {model_note}", fontsize=10, color=INK_2)
    fig.text(0.06, 0.888, calib_note, fontsize=9, color=MUTED)

    ax = fig.add_subplot(gs[0, :])
    _timeseries(ax, res)
    ax.set_title("Wind speed through the hover")

    # speed bars
    axb = fig.add_subplot(gs[1, :2])
    rows = [
        (f"UAV estimate ({param_label})", res.speed, UAV, 1.0, res.speed_block_std),
        (f"ERA5 at {res.height_label} (log law, z0 = 0.03 m)", res.ref["speed"], ERA5, 1.0,
         (res.ref["speed"] - res.ref["speed_lo"], res.ref["speed_hi"] - res.ref["speed"])),
        ("ERA5 at 10 m (native model level)", res.ref["speed_10m"], ERA5, 0.45, None),
    ]
    if xu_paper_speed is not None:
        rows.append((f"UAV estimate with paper's Xu = {xu_paper:.2f} N·s/m (untuned)", xu_paper_speed, MUTED, 1.0, None))
    if anemo is not None:
        rows.append(("Sonic anemometer, 6 ft (whole-session mean)", anemo["vector_mean_speed"], ANEMO, 1.0,
                     anemo["speed_std"]))
    y = np.arange(len(rows))[::-1] * 1.25
    for yi, (lab, val, col, alpha, err) in zip(y, rows):
        axb.barh(yi, val, height=0.42, color=col, alpha=alpha, lw=0)
        if err is not None:
            xerr = np.array(err).reshape(2, 1) if np.ndim(err) else err
            axb.errorbar(val, yi, xerr=xerr, color=INK_2, lw=1, capsize=3)
        axb.text(val + 0.08 + (np.max(err) if err is not None else 0), yi, f"{val:.2f} m/s",
                 va="center", fontsize=9.5, color=INK)
        axb.text(0.02, yi + 0.36, lab, va="bottom", fontsize=9, color=INK_2)
    axb.set_yticks([])
    axb.set_ylim(y.min() - 0.45, y.max() + 0.85)
    axb.set_xlim(0, max(r[1] for r in rows) * 1.3)
    axb.set_xlabel("Mean horizontal wind speed (m/s)")
    axb.grid(axis="y", visible=False)
    axb.spines["left"].set_visible(False)
    axb.set_title("Mean speed")

    # compass
    axd = fig.add_subplot(gs[1, 2], projection="polar")
    axd.set_theta_zero_location("N")
    axd.set_theta_direction(-1)
    d10 = res.series.dir_10s.dropna().to_numpy()
    bins = np.radians(np.arange(0, 361, 15))
    hist, _ = np.histogram(np.radians(d10), bins=bins)
    axd.bar(bins[:-1] + np.radians(7.5), hist / hist.max(), width=np.radians(13), color=UAV, alpha=0.18, lw=0)
    for ang, col, lab in [(res.dir_from, UAV, f"UAV mean  from {res.dir_from:.0f}°"),
                          (res.ref["dir_from"], ERA5, f"ERA5 10 m  from {res.ref['dir_from']:.0f}°")]:
        axd.annotate("", xy=(np.radians(ang), 1.0), xytext=(0, 0),
                     arrowprops=dict(arrowstyle="-|>", color=col, lw=2.2, mutation_scale=14))
        axd.plot([], [], color=col, lw=2.2, label=lab)
    axd.set_rticks([])
    axd.set_xticks(np.radians([0, 90, 180, 270]), ["N", "E", "S", "W"], color=INK_2)
    axd.grid(color=GRID)
    axd.spines["polar"].set_color(AXIS)
    axd.set_title("Direction wind blows from", pad=14)
    axd.plot([], [], color=UAV, alpha=0.3, lw=6, label="UAV 10 s directions")
    axd.legend(loc="upper center", bbox_to_anchor=(0.5, -0.1), fontsize=8.5, ncol=1)
    return fig


# figure 2, every flight: profile, speed, direction
def figure_all_trials(results, profile_ref, calib_name, primary_name, calib_label, close_pct):
    res_sorted = sorted(results, key=lambda r: r.height_m)
    fig = plt.figure(figsize=(15, 7.6))
    gs = GridSpec(1, 3, figure=fig, width_ratios=[1.0, 1.25, 0.8], wspace=0.5,
                  left=0.055, right=0.985, top=0.8, bottom=0.11)
    fig.text(0.06, 0.945, "All steady hovers, 25 Jul 2025 (16:43–17:23 PDT): UAV estimate vs ERA5 at the same height and time",
             fontsize=14, weight="bold", color=INK)
    fig.text(0.06, 0.905, calib_label, fontsize=9.5, color=INK_2)

    # (a) profile
    ax = fig.add_subplot(gs[0, 0])
    z = np.geomspace(1.5, 40, 200)
    ax.fill_betweenx(z, profile_ref["lo"](z), profile_ref["hi"](z), color=ERA5, alpha=0.12, lw=0)
    ax.plot(profile_ref["mid"](z), z, color=ERA5, lw=2)
    for r in res_sorted:
        is_cal = r.flight.name == calib_name
        ax.errorbar(r.speed, r.height_m, xerr=r.speed_block_std, fmt="none", ecolor=UAV, alpha=0.45, lw=1)
        ax.plot(r.speed, r.height_m, "o", ms=8, mfc=SURFACE if is_cal else UAV, mec=UAV,
                mew=2, zorder=5)
    cal = next((r for r in results if r.flight.name == (calib_name or primary_name)), None)
    if cal is not None:
        ax.annotate(f"{cal.flight.short} ({cal.height_label})", (cal.speed, cal.height_m),
                    xytext=(10, -2), textcoords="offset points", fontsize=8.5, color=INK_2, va="center")
    ax.set_yscale("log")
    ax.set_ylim(1.5, 42)
    ax.set_yticks([2, 5, 10, 20, 35], ["2", "5", "10", "20", "35"])
    ax.yaxis.set_minor_formatter(plt.NullFormatter())
    ax.set_ylabel("Height above take-off (m, log scale)")
    ax.set_xlabel("Horizontal wind speed (m/s)")
    ax.set_xlim(0, max(max(r.speed + r.speed_block_std for r in results), profile_ref["hi"](40)) * 1.1)
    ax.set_title("(a) Wind profile")
    ax.legend(handles=[
        Line2D([], [], color=ERA5, lw=2, label="ERA5 profile (session mid-time)"),
        Patch(color=ERA5, alpha=0.12, label="ERA5, z0 = 0.01–0.1 m"),
        Line2D([], [], marker="o", ls="none", mfc=UAV, mec=UAV, ms=8, label="UAV mean, ±1σ of 30 s means"),
    ] + ([Line2D([], [], marker="o", ls="none", mfc=SURFACE, mec=UAV, mew=2, ms=8, label="calibration flight")]
         if calib_name else []), loc="upper left", fontsize=8)

    # (b) speed
    axs = fig.add_subplot(gs[0, 1])
    y = np.arange(len(res_sorted))
    labels = []
    for yi, r in zip(y, res_sorted):
        is_cal = r.flight.name == calib_name
        axs.plot([r.speed, r.ref["speed"]], [yi, yi], color=AXIS, lw=2, zorder=1)
        axs.plot(r.ref["speed"], yi, "o", ms=9, color=ERA5, mec=SURFACE, mew=2, zorder=3)
        axs.plot(r.speed, yi, "o", ms=9, mfc=SURFACE if is_cal else UAV, mec=UAV, mew=2, zorder=4)
        err = 100 * (r.speed - r.ref["speed"]) / r.ref["speed"]
        tag = "calibration" if is_cal else ("within ±%d%%" % close_pct if abs(err) <= close_pct else "")
        axs.text(0.99, yi + 0.28, f"{err:+.0f}%" + (f"  {tag}" if tag else ""), transform=axs.get_yaxis_transform(),
                 va="bottom", ha="right", fontsize=8.5, color=INK if abs(err) <= close_pct else MUTED)
        t_mid = r.flight.utc((r.flight.t0 + r.flight.t1) / 2).tz_convert(PDT)
        labels.append(f"{r.flight.short}  ·  {r.height_label}  ·  {t_mid:%H:%M}")
    axs.set_yticks(y, labels, fontsize=9, color=INK_2)
    axs.tick_params(axis="y", length=0)
    axs.grid(axis="y", visible=False)
    axs.set_xlim(0, max(max(r.speed for r in results), max(r.ref["speed"] for r in results)) * 1.12)
    axs.set_ylim(-0.6, len(res_sorted) - 0.3)
    axs.set_xlabel("Mean horizontal wind speed (m/s)")
    axs.set_title("(b) Speed by flight (lowest at bottom)")
    axs.legend(handles=[
        Line2D([], [], marker="o", ls="none", color=UAV, ms=9, label="UAV estimate"),
        Line2D([], [], marker="o", ls="none", color=ERA5, ms=9, label="ERA5 at same height & time"),
    ], loc="lower left", fontsize=8.5)

    # (c) direction
    axc = fig.add_subplot(gs[0, 2])
    for yi, r in zip(y, res_sorted):
        axc.plot([r.dir_from, r.ref["dir_from"]], [yi, yi], color=AXIS, lw=2, zorder=1)
        axc.plot(r.ref["dir_from"], yi, "o", ms=9, color=ERA5, mec=SURFACE, mew=2, zorder=3)
        axc.plot(r.dir_from, yi, "o", ms=9, color=UAV, mec=SURFACE, mew=2, zorder=4)
    axc.set_yticks(y, [lab.split("  ·  ")[0] for lab in labels], fontsize=9, color=INK_2)
    axc.set_ylim(-0.6, len(res_sorted) - 0.3)
    axc.tick_params(axis="y", length=0)
    axc.grid(axis="y", visible=False)
    axc.set_xlim(225, 315)
    axc.set_xticks([225, 247.5, 270, 292.5, 315], ["SW\n225°", "WSW", "W\n270°", "WNW", "NW\n315°"])
    axc.set_xlabel("Direction the wind blows from")
    axc.set_title("(c) Direction by flight")
    axc.legend(handles=[
        Line2D([], [], marker="o", ls="none", color=UAV, ms=9, label="UAV"),
        Line2D([], [], marker="o", ls="none", color=ERA5, ms=9, label="ERA5 (10 m)"),
    ], loc="lower left", fontsize=8.5)
    return fig


# figure 3, the other flights that got close to era5
def figure_close_trials(results, close_pct, how):
    n = len(results)
    ncol = 2 if n > 1 else 1
    nrow = int(np.ceil(n / ncol))
    fig, axes = plt.subplots(nrow, ncol, figsize=(13.5, 3.4 * nrow + 1.4), squeeze=False)
    fig.subplots_adjust(left=0.06, right=0.98, top=1 - 1.25 / (3.4 * nrow + 1.2), bottom=0.07,
                        hspace=0.55, wspace=0.14)
    fig.text(0.06, 1 - 0.35 / (3.4 * nrow + 1.2),
             f"Other hovers whose mean agrees with ERA5 within ±{close_pct}% ({how})",
             fontsize=14, weight="bold", color=INK, va="top")
    for ax, r in zip(axes.ravel(), results):
        _timeseries(ax, r, show_raw=False, legend=False)
        err = 100 * (r.speed - r.ref["speed"]) / r.ref["speed"]
        ax.set_title(f"{r.flight.short}  ·  {r.height_label}  ·  UAV {r.speed:.2f} vs ERA5 "
                     f"{r.ref['speed']:.2f} m/s ({err:+.0f}%)  ·  from {r.dir_from:.0f}° vs {r.ref['dir_from']:.0f}°",
                     fontsize=10)
    for ax in axes.ravel()[n:]:
        ax.set_visible(False)
    fig.legend(handles=[
        Line2D([], [], color=UAV, lw=2, label="UAV estimate, 10 s running mean (gaps = pilot manoeuvres, excluded)"),
        Line2D([], [], color=UAV, lw=1, label="UAV hover mean"),
        Line2D([], [], color=ERA5, lw=2, label="ERA5 at flight height (z0 = 0.03 m)"),
        Patch(color=ERA5, alpha=0.12, label="ERA5, z0 = 0.01–0.1 m"),
    ], loc="upper left", bbox_to_anchor=(0.055, 1 - 0.62 / (3.4 * nrow + 1.2)), ncol=4, fontsize=8.5)
    return fig
