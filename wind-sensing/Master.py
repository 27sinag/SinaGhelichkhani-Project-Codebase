"""
main script. gets the wind from the drone logs and compares it to era5

    .venv/bin/python Master.py                  makes the figures and opens them
    .venv/bin/python Master.py --no-show        just saves them
    .venv/bin/python Master.py --calibrate all  fits the drag to every flight, not just log_19

everything gets saved in Graphs/
"""

# what it does:
#   1. load every log in Drone/ and find the hover
#   2. get era5 at the same time and height
#   3. tune the drag number Xu so log_19 matches era5, then use the same Xu on the rest.
#      so log_19 matching doesnt prove anything, the other flights are the real test
#   4. print the table and save the csv
#   5. make the figures

import argparse
import glob
import os
from dataclasses import dataclass
from types import SimpleNamespace

import matplotlib
import numpy as np
import pandas as pd

from Calculate import (PAPER_XU, RHO_0, air_density, drag_param_from_gain, drag_response, estimate_wind,
                       fit_gain, gain_from_drag_param, specific_drag, wind_from_direction)
from era5DataExtract import SITE_LAT, SITE_LON, era5_reference, get_era5_table, wind_speed_at_height, era5_at
from flight_data import Flight, find_hover_window, load_flight

# settings, change stuff here
HERE = os.path.dirname(os.path.abspath(__file__))
DRONE_DIR = os.path.join(HERE, "Drone")
ANEMOMETER_DIR = os.path.join(HERE, "Anemometer")
OUTPUT_DIR = os.path.join(HERE, "Graphs")

MASS_KG = 1.3                      # drone with battery
PRIMARY_TRIAL = "log_19"           # 4:59 pm flight, 6 ft, right next to the anemometer

# heights i wrote down, in feet. the rest use the barometer
HEIGHT_OVERRIDE_FT = {"log_19": 6.0}

# to pick the hover by hand, s after log start, ex {"log_19": (20, 130)}
WINDOW_OVERRIDE_S = {}
MIN_HOVER_S = 30.0                 # skip hovers shorter than this

# "linear" (what the paper uses) or "quadratic"
DRAG_MODEL = "linear"
XU_GIVEN = PAPER_XU                # N·s/m, from the paper. only used if CALIBRATE_TO = "none"
PROP_DIAMETER_M = 0.254            # 10 in props, only for quadratic
CD_GIVEN = 1.0                     # only for quadratic with no tuning

# "primary" = tune Xu on PRIMARY_TRIAL only
# "all"     = one Xu that fits all the flights best
# "none"    = no tuning, use XU_GIVEN / CD_GIVEN
CALIBRATE_TO = "primary"

Z0_M = 0.03                        # ground roughness, tall grass
Z0_RANGE_M = (0.01, 0.1)           # could be anywhere in here, its the shaded band on the graphs
CLOSE_PCT = 20                     # flights within this % of era5 go in figure 3
MIN_CLEAN_FRACTION = 0.85          # but only if i was holding still for this much of it
SHOW_ANEMOMETER = False            # put the anemometer average on figure 1


@dataclass
class TrialResult:
    flight: Flight
    height_m: float
    height_label: str
    height_source: str
    mean_vel: np.ndarray      # average ground velocity (north, east)
    mean_resp: np.ndarray     # average drag response (north, east)
    samples: pd.DataFrame     # just the hover
    ref: dict = None          # era5 at the same height and time
    speed: float = np.nan
    dir_from: float = np.nan
    speed_block_std: float = np.nan
    series: pd.DataFrame = None
    clean_fraction: float = 1.0   # how much of the hover i wasnt flying around, 0 to 1


def fmt_height(m, ft=None):
    return f"{ft:g} ft" if ft is not None else f"{m:.1f} m"


# finds the hover and works out the drag. returns None if theres no good hover
def analyse_flight(flight, model=DRAG_MODEL):
    key = flight.short
    if key in WINDOW_OVERRIDE_S:
        flight.t0, flight.t1 = WINDOW_OVERRIDE_S[key]
    else:
        flight.t0, flight.t1 = find_hover_window(flight)
    if not np.isfinite(flight.t0) or flight.t1 - flight.t0 < MIN_HOVER_S:
        return None

    d = flight.df
    kN, kE = specific_drag(d.t, d.vx, d.vy, d.vz, d.q0, d.q1, d.q2, d.q3)
    respN, respE = drag_response(kN, kE, model)
    hover = flight.hover
    rho_ratio = air_density(hover.h.median()) / RHO_0
    scale = 1.0 / rho_ratio if model == "linear" else 1.0 / np.sqrt(rho_ratio)
    samples = pd.DataFrame({"t": hover.t, "vN": hover.vx, "vE": hover.vy,
                            "respN": respN[hover.index] * scale, "respE": respE[hover.index] * scale})

    if key in HEIGHT_OVERRIDE_FT:
        ft = HEIGHT_OVERRIDE_FT[key]
        h, label, src = ft * 0.3048, fmt_height(None, ft), f"field notes ({ft:g} ft); barometer {hover.h.median():.2f} m"
    else:
        h = float(hover.h.median())
        label, src = f"{h:.1f} m", "barometer"
    n_window = int(((d.t >= flight.t0) & (d.t <= flight.t1)).sum())
    return TrialResult(flight=flight, height_m=h, height_label=label, height_source=src,
                       mean_vel=samples[["vN", "vE"]].mean().to_numpy(),
                       mean_resp=samples[["respN", "respE"]].mean().to_numpy(), samples=samples,
                       clean_fraction=len(samples) / max(n_window, 1))


# turns the drag into actual wind speed + direction once the gain is known
def apply_gain(r, gain):
    s = r.samples
    wN, wE = estimate_wind(s.vN, s.vE, s.respN, s.respE, gain)
    mN, mE = r.mean_vel + gain * r.mean_resp
    r.speed = float(np.hypot(mN, mE))
    r.dir_from = float(wind_from_direction(mN, mE))

    w = pd.DataFrame({"wN": np.asarray(wN), "wE": np.asarray(wE)}, index=pd.to_timedelta(s.t.to_numpy(), unit="s"))
    r1, r10 = w.rolling("1s", center=True).mean(), w.rolling("10s", center=True, min_periods=30).mean()
    r.series = pd.DataFrame({
        "wN": w.wN, "wE": w.wE,
        "speed_1s": np.hypot(r1.wN, r1.wE), "speed_10s": np.hypot(r10.wN, r10.wE),
        "dir_10s": wind_from_direction(r10.wN, r10.wE),
    }, index=w.index)
    blocks = w.groupby((w.index.total_seconds() - w.index.total_seconds()[0]) // 30).mean()
    r.speed_block_std = float(np.hypot(blocks.wN, blocks.wE).std()) if len(blocks) > 1 else 0.0


# steps 1 to 4. returns everything the figures need
def run_analysis(calibrate=CALIBRATE_TO, model=DRAG_MODEL, primary_name=PRIMARY_TRIAL):
    os.makedirs(OUTPUT_DIR, exist_ok=True)
    print("=" * 78)
    print("UAV WIND vs ERA5  --  dynamic particle model (Gonzalez-Rocha et al., 2019)")
    print("=" * 78)

    # 1. flights
    results, skipped = [], []
    for path in sorted(glob.glob(os.path.join(DRONE_DIR, "*.ulg"))):
        try:
            fl = load_flight(path)
        except ValueError as exc:
            skipped.append((os.path.basename(path), str(exc)))
            continue
        r = analyse_flight(fl, model)
        if r is None:
            skipped.append((fl.name, f"no steady hover >= {MIN_HOVER_S:.0f} s"))
        else:
            results.append(r)
    if not results:
        raise SystemExit("No usable hovers found in " + DRONE_DIR)
    print(f"\n[1] {len(results)} steady hovers found in {os.path.relpath(DRONE_DIR, HERE)}/")
    for name, why in skipped:
        print(f"    skipped {name}: {why}")

    # 2. era5 for each flight
    mids = [r.flight.utc((r.flight.t0 + r.flight.t1) / 2) for r in results]
    table, source = get_era5_table(min(mids), max(mids), SITE_LAT, SITE_LON, HERE)
    print(f"\n[2] ERA5 source: {source}")
    for r, mid in zip(results, mids):
        r.ref = era5_reference(table, mid, r.height_m, Z0_M, Z0_RANGE_M)

    # 3. drag number
    primary = next((r for r in results if r.flight.short == primary_name), None)
    ref_area = 4 * np.pi * (PROP_DIAMETER_M / 2) ** 2
    param_name, unit = ("Xu", "N·s/m") if model == "linear" else ("C_D", "")
    given = XU_GIVEN if model == "linear" else CD_GIVEN
    if calibrate == "primary" and primary is None:
        raise SystemExit(f"Primary trial {primary_name} has no usable hover; set --calibrate all or none")
    if calibrate == "none":
        gain = gain_from_drag_param(given, MASS_KG, model, RHO_0, ref_area)
        calib_note = f"Drag coefficient not tuned: {param_name} = {given:g} {unit}."
    else:
        cal_set = [primary] if calibrate == "primary" else results
        gain = fit_gain([r.mean_vel for r in cal_set], [r.mean_resp for r in cal_set],
                        [r.ref["speed"] for r in cal_set])
        if calibrate == "primary":
            calib_note = (f"{param_name} tuned so the UAV mean matches ERA5 for {primary.flight.short} "
                          f"({primary.height_label}); every other flight uses this same value (independent check).")
        else:
            calib_note = (f"One {param_name} fitted by least squares to all {len(results)} hovers "
                          "(no flight is held out, so no flight is an independent check).")
    param = drag_param_from_gain(gain, MASS_KG, model, RHO_0, ref_area)
    for r in results:
        apply_gain(r, gain)
    print(f"\n[3] Drag model: {model}.  {param_name} = {param:.4f} {unit} "
          f"(= {param / MASS_KG:.3f} per kg; paper: {PAPER_XU} N·s/m for its 0.40 kg quad)"
          if model == "linear" else f"\n[3] Drag model: quadratic.  C_D = {param:.3f} with S = {ref_area:.3f} m^2")
    print("    " + calib_note)

    # 4. table
    rows = []
    for r in sorted(results, key=lambda r: r.height_m):
        t_mid = r.flight.utc((r.flight.t0 + r.flight.t1) / 2)
        err = r.speed - r.ref["speed"]
        rows.append({
            "flight": r.flight.short, "file": r.flight.name,
            "start_PDT": r.flight.utc(r.flight.t0).tz_convert("America/Los_Angeles").strftime("%H:%M:%S"),
            "end_PDT": r.flight.utc(r.flight.t1).tz_convert("America/Los_Angeles").strftime("%H:%M:%S"),
            "mid_UTC": t_mid.strftime("%Y-%m-%d %H:%M:%S"),
            "window_s": f"{r.flight.t0:.0f}-{r.flight.t1:.0f}",
            "height_m": round(r.height_m, 2), "height_source": r.height_source,
            "uav_speed_mps": round(r.speed, 2), "uav_speed_30s_std": round(r.speed_block_std, 2),
            "uav_dir_from_deg": round(r.dir_from, 1),
            "era5_speed_mps": round(r.ref["speed"], 2),
            "era5_speed_lo": round(r.ref["speed_lo"], 2), "era5_speed_hi": round(r.ref["speed_hi"], 2),
            "era5_10m_mps": round(r.ref["speed_10m"], 2), "era5_100m_mps": round(r.ref["speed_100m"], 2),
            "era5_dir_from_deg": round(r.ref["dir_from"], 1),
            "speed_error_mps": round(err, 2), "speed_error_pct": round(100 * err / r.ref["speed"], 1),
            "dir_error_deg": round((r.dir_from - r.ref["dir_from"] + 180) % 360 - 180, 1),
            "clean_hover_fraction": round(r.clean_fraction, 2),
            "calibration_flight": r.flight.short == primary_name and calibrate == "primary",
        })
    summary = pd.DataFrame(rows)
    summary.to_csv(os.path.join(OUTPUT_DIR, "wind_comparison_summary.csv"), index=False)
    show_cols = ["flight", "start_PDT", "height_m", "uav_speed_mps", "era5_speed_mps", "speed_error_pct",
                 "uav_dir_from_deg", "era5_dir_from_deg"]
    print("\n[4] Results (sorted by height)\n")
    print(summary[show_cols].to_string(index=False))
    others = summary[~summary.calibration_flight]
    if calibrate == "all":
        others, what = summary, "All flights (all used in the fit)"
    else:
        what = "Flights not used for tuning" if calibrate == "primary" else "All flights (untuned)"
    if len(others):
        rmse = np.sqrt((others.speed_error_mps ** 2).mean())
        print(f"\n    {what}: RMSE {rmse:.2f} m/s, mean error {others.speed_error_pct.mean():+.0f}%, "
              f"direction error {others.dir_error_deg.abs().mean():.0f}° (mean abs)")

    # anemometer. clock is wrong so only the whole average means anything
    anemo = None
    if os.path.isdir(ANEMOMETER_DIR):
        from anemometer import load_anemometer, session_stats
        adf = load_anemometer(ANEMOMETER_DIR)
        if adf is not None:
            anemo = session_stats(adf)
            print(f"\n    Sonic anemometer at 6 ft, whole {anemo['minutes']:.0f}-min session: "
                  f"{anemo['vector_mean_speed']:.2f} m/s (vector mean), {anemo['speed_mean']:.2f} ± "
                  f"{anemo['speed_std']:.2f} m/s (mean ± sd), from {anemo['dir_from']:.0f}°")

    tuned = calibrate != "none"
    paper_speed = None
    if primary is not None and tuned and model == "linear":
        paper_gain = gain_from_drag_param(PAPER_XU, MASS_KG, "linear")
        paper_speed = float(np.hypot(*(primary.mean_vel + paper_gain * primary.mean_resp)))
        print(f"\n    {primary.flight.short}: paper's untuned Xu = {PAPER_XU} N·s/m would give "
              f"{paper_speed:.2f} m/s; tuned Xu = {param:.3f} N·s/m gives {primary.speed:.2f} m/s")

    # era5 speed vs height, halfway through the session
    mid_all = min(mids) + (max(mids) - min(mids)) / 2
    e = era5_at(table, mid_all)
    s10, s100 = np.hypot(e["u10"], e["v10"]), np.hypot(e["u100"], e["v100"])
    profile = {"mid": lambda z: wind_speed_at_height(s10, s100, z, Z0_M),
               "lo": lambda z: np.minimum(*(wind_speed_at_height(s10, s100, z, z0) for z0 in Z0_RANGE_M)),
               "hi": lambda z: np.maximum(*(wind_speed_at_height(s10, s100, z, z0) for z0 in Z0_RANGE_M))}

    # flights for figure 3
    close = [r for r in sorted(results, key=lambda r: abs(r.speed - r.ref["speed"]) / r.ref["speed"])
             if (primary is None or r is not primary) and abs(r.speed - r.ref["speed"]) / r.ref["speed"] * 100 <= CLOSE_PCT]
    for r in [r for r in close if r.clean_fraction < MIN_CLEAN_FRACTION]:
        print(f"\n    {r.flight.short} is within ±{CLOSE_PCT}% but left out of the close-flight figures: only "
              f"{100 * r.clean_fraction:.0f}% of its hover was free of pilot manoeuvres.")
    close = [r for r in close if r.clean_fraction >= MIN_CLEAN_FRACTION]

    return SimpleNamespace(results=results, primary=primary, calibrate=calibrate, model=model,
                           primary_name=primary_name, gain=gain, param=param, param_name=param_name, unit=unit,
                           tuned=tuned, calib_note=calib_note, source=source, summary=summary, anemo=anemo,
                           paper_speed=paper_speed, profile=profile, close=close)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--no-show", action="store_true", help="save figures without opening windows")
    ap.add_argument("--calibrate", choices=["primary", "all", "none"], default=CALIBRATE_TO)
    ap.add_argument("--model", choices=["linear", "quadratic"], default=DRAG_MODEL)
    ap.add_argument("--primary", default=PRIMARY_TRIAL, help="flight to calibrate on / feature in Figure 1")
    args = ap.parse_args()
    if args.no_show:
        matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import plots

    A = run_analysis(args.calibrate, args.model, args.primary)
    primary, param_name, unit, param = A.primary, A.param_name, A.unit, A.param

    # 5. figures
    saved = []
    if primary is not None:
        model_note = ("dynamic particle model, linear drag (paper Eq. 4)" if A.model == "linear"
                      else "dynamic particle model, quadratic drag (paper Eq. 9)")
        fig1 = plots.figure_primary(primary, param, A.paper_speed, PAPER_XU,
                                    A.anemo if SHOW_ANEMOMETER else None, A.calib_note, model_note,
                                    param_label=(f"{'tuned ' if A.tuned else ''}{param_name} = {param:.3f} {unit}").strip())
        saved.append(("Fig1_primary_trial_vs_ERA5.png", fig1))

    param_txt = f"{param_name} = {param:.3f} {unit}".strip()
    cal_name = primary.flight.name if (primary is not None and A.calibrate == "primary") else ""
    fig2 = plots.figure_all_trials(A.results, A.profile, cal_name, primary.flight.name if primary else "",
                                   f"{A.calib_note}  {param_txt}.  ERA5: {A.source}.", CLOSE_PCT)
    saved.append(("Fig2_all_trials_vs_ERA5.png", fig2))

    if A.close:
        how = {"primary": f"same {param_name} as {A.primary_name}, no re-tuning",
               "all": f"one {param_name} fitted to all hovers", "none": f"untuned {param_name}"}[A.calibrate]
        saved.append(("Fig3_other_close_trials.png", plots.figure_close_trials(A.close, CLOSE_PCT, how)))
    else:
        stale = os.path.join(OUTPUT_DIR, "Fig3_other_close_trials.png")
        if os.path.exists(stale):
            os.remove(stale)   # left over from an old run, wouldnt match anymore
        print(f"\n    No other clean hover is within ±{CLOSE_PCT}% of ERA5, so Figure 3 was not made.")

    print(f"\n[5] Figures and CSV written to {os.path.relpath(OUTPUT_DIR, HERE)}/")
    for name, fig in saved:
        fig.savefig(os.path.join(OUTPUT_DIR, name), dpi=200)
        print(f"    {name}")
    print("    wind_comparison_summary.csv")
    if not args.no_show:
        plt.show()


if __name__ == "__main__":
    main()
