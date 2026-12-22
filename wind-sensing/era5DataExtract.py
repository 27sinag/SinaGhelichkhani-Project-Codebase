# gets the era5 wind for the field at the flight time
#
# looks in this order:
#   1. any .grib in this folder that covers the flights
#      (FinalSantaCruzJuly25.grib doesnt, its 9-10 am and the flights were in the afternoon)
#   2. the csv in era5_cache/
#   3. downloads it from open-meteo and saves it in era5_cache/. no key needed
#
# era5 only has wind at 10 m and 100 m. below 10 m use the log law:
#   U(z) = U10 * ln(z / z0) / ln(10 / z0)
# in between just interpolate in ln(z)

import glob
import json
import os
import ssl
import urllib.request

import numpy as np
import pandas as pd

SITE_LAT = 36.9899
SITE_LON = -122.0526
ERA5_GRID = 0.25   # deg

HERE = os.path.dirname(os.path.abspath(__file__))
CACHE_DIR = os.path.join(HERE, "era5_cache")
_EPOCH = pd.Timestamp("1970-01-01", tz="UTC")


def _to_seconds(times):
    return (pd.DatetimeIndex(times) - _EPOCH) / pd.Timedelta(seconds=1)


# hourly wind from the grib point closest to the field
# u = toward east, v = toward north
def load_era5_grib(path, lat=SITE_LAT, lon=SITE_LON):
    import xarray as xr
    ds = xr.open_dataset(path, engine="cfgrib", backend_kwargs={"indexpath": ""})
    pt = ds.sel(latitude=lat, longitude=lon, method="nearest")
    tname = "valid_time" if "valid_time" in pt.coords else "time"
    times = pd.to_datetime(np.atleast_1d(pt[tname].values)).tz_localize("UTC")
    table = pd.DataFrame({v: np.atleast_1d(pt[v].values).astype(float).ravel()
                          for v in ["u10", "v10", "u100", "v100"]}, index=times)
    table.index.name = "time_utc"
    return table.sort_index()


# same table but from open-meteo. averages the 4 grid cells around the field, closer ones count more
def fetch_era5_openmeteo(start_date, end_date, lat=SITE_LAT, lon=SITE_LON):
    la0 = np.floor(lat / ERA5_GRID) * ERA5_GRID
    lo0 = np.floor(lon / ERA5_GRID) * ERA5_GRID
    cells = [(la0, lo0), (la0, lo0 + ERA5_GRID), (la0 + ERA5_GRID, lo0), (la0 + ERA5_GRID, lo0 + ERA5_GRID)]
    url = ("https://archive-api.open-meteo.com/v1/archive?"
           f"latitude={','.join(f'{c[0]:.2f}' for c in cells)}"
           f"&longitude={','.join(f'{c[1]:.2f}' for c in cells)}"
           f"&start_date={start_date}&end_date={end_date}"
           "&hourly=wind_speed_10m,wind_direction_10m,wind_speed_100m,wind_direction_100m"
           "&models=era5&wind_speed_unit=ms&timezone=GMT&cell_selection=nearest")
    try:  # python on mac doesnt come with certificates, certifi fixes that
        import certifi
        ctx = ssl.create_default_context(cafile=certifi.where())
    except ImportError:
        ctx = ssl.create_default_context()
    with urllib.request.urlopen(url, timeout=60, context=ctx) as resp:
        payload = json.load(resp)

    per_cell = []
    for block in payload:
        h = pd.DataFrame(block["hourly"])
        idx = pd.to_datetime(h["time"]).dt.tz_localize("UTC")
        uv = {}
        for lev, tag in (("10m", "10"), ("100m", "100")):
            spd = h[f"wind_speed_{lev}"].to_numpy(float)
            frm = np.radians(h[f"wind_direction_{lev}"].to_numpy(float))
            uv[f"u{tag}"] = -spd * np.sin(frm)
            uv[f"v{tag}"] = -spd * np.cos(frm)
        per_cell.append(pd.DataFrame(uv, index=idx))

    fy = (lat - la0) / ERA5_GRID
    fx = (lon - lo0) / ERA5_GRID
    w = [(1 - fy) * (1 - fx), (1 - fy) * fx, fy * (1 - fx), fy * fx]
    table = sum(wi * c for wi, c in zip(w, per_cell))
    table.index.name = "time_utc"
    return table


def _covers(table, t_first, t_last):
    return len(table) >= 1 and table.index.min() <= t_first and table.index.max() >= t_last


# returns the hourly table and a string saying where it came from. times are UTC
def get_era5_table(t_first, t_last, lat=SITE_LAT, lon=SITE_LON, project_dir=HERE, allow_download=True):
    need_lo = pd.Timestamp(t_first).floor("h")
    need_hi = pd.Timestamp(t_last).ceil("h")
    messages = []

    for grib in sorted(glob.glob(os.path.join(project_dir, "*.grib"))):
        try:
            table = load_era5_grib(grib, lat, lon)
        except Exception as exc:          # cant read it, skip it
            messages.append(f"  - {os.path.basename(grib)}: could not read ({exc})")
            continue
        if _covers(table, need_lo, need_hi):
            return table, f"ERA5 GRIB {os.path.basename(grib)}"
        span = f"{table.index.min():%Y-%m-%d %H:%M} to {table.index.max():%H:%M} UTC"
        messages.append(f"  - {os.path.basename(grib)} only covers {span}; flights are "
                        f"{need_lo:%Y-%m-%d %H:%M} to {need_hi:%Y-%m-%d %H:%M} UTC -> not used")

    os.makedirs(CACHE_DIR, exist_ok=True)
    for csv in sorted(glob.glob(os.path.join(CACHE_DIR, "*.csv"))):
        table = pd.read_csv(csv, comment="#", index_col=0)
        table.index = pd.to_datetime(table.index, utc=True)
        if _covers(table, need_lo, need_hi):
            for m in messages:
                print(m)
            return table, f"ERA5 hourly (cached, {os.path.basename(csv)})"

    if not allow_download:
        raise RuntimeError("No ERA5 source covers the flight times:\n" + "\n".join(messages))
    start = (need_lo - pd.Timedelta(days=1)).strftime("%Y-%m-%d")
    end = (need_hi + pd.Timedelta(days=1)).strftime("%Y-%m-%d")
    print(f"  Downloading ERA5 {start}..{end} from the Open-Meteo archive (one time only) ...")
    table = fetch_era5_openmeteo(start, end, lat, lon)
    out = os.path.join(CACHE_DIR, f"era5_site_{start}_{end}.csv")
    with open(out, "w") as fp:
        fp.write(f"# ERA5 hourly wind at lat={lat}, lon={lon} (bilinear from 4 x 0.25-deg cells)\n")
        fp.write("# source: Open-Meteo ERA5 archive (models=era5). u/v in m/s, wind blowing TOWARD +east/+north\n")
        table.to_csv(fp)
    for m in messages:
        print(m)
    return table, f"ERA5 hourly (downloaded, {os.path.basename(out)})"


# wind at an exact time (interpolates between the hours)
def era5_at(table, when_utc):
    x = _to_seconds([pd.Timestamp(when_utc)])[0]
    xs = _to_seconds(table.index)
    return {c: float(np.interp(x, xs, table[c].to_numpy(float))) for c in ["u10", "v10", "u100", "v100"]}


# z0 = ground roughness, 0.03 is grass
def wind_speed_at_height(s10, s100, z, z0=0.03):
    z = np.asarray(z, dtype=float)
    below = s10 * np.log(z / z0) / np.log(10.0 / z0)
    above = s10 + (s100 - s10) * np.log(z / 10.0) / np.log(10.0)
    return np.where(z <= 10.0, below, above)


# direction the wind comes FROM, deg clockwise from north
def from_direction(u, v):
    return float((np.degrees(np.arctan2(-u, -v)) + 360.0) % 360.0)


# era5 speed + direction at the drones height and time
# speed_lo and speed_hi = how much it changes if the roughness guess is off
def era5_reference(table, when_utc, height_m, z0=0.03, z0_range=(0.01, 0.1)):
    e = era5_at(table, when_utc)
    s10, s100 = np.hypot(e["u10"], e["v10"]), np.hypot(e["u100"], e["v100"])
    lo, hi = sorted(float(wind_speed_at_height(s10, s100, height_m, z)) for z in z0_range)
    return {
        "speed": float(wind_speed_at_height(s10, s100, height_m, z0)),
        "speed_lo": lo, "speed_hi": hi,
        "dir_from": from_direction(e["u10"], e["v10"]),
        "speed_10m": float(s10), "speed_100m": float(s100),
        **e,
    }


# run this file by itself to check the era5 numbers
if __name__ == "__main__":
    t_a = pd.Timestamp("2025-07-25 23:00", tz="UTC")
    t_b = pd.Timestamp("2025-07-26 01:00", tz="UTC")
    tbl, src = get_era5_table(t_a, t_b)
    print(src)
    for t in tbl.loc[t_a:t_b].index:
        r = era5_reference(tbl, t, 1.83)
        print(f"{t:%Y-%m-%d %H:%M} UTC  10 m {r['speed_10m']:.2f} m/s from {r['dir_from']:.0f} deg | "
              f"100 m {r['speed_100m']:.2f} | at 6 ft {r['speed']:.2f} ({r['speed_lo']:.2f}-{r['speed_hi']:.2f})")
