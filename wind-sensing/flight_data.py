# reads the px4 .ulg logs and finds the part of each flight where its just hovering
#
# careful: the time in the file name is california time at the END of the log, not the start.
# log_19 says 17-02-18 but it started 16:59:56. use the gps time for anything that matters

import os
from dataclasses import dataclass, field

import numpy as np
import pandas as pd
from pyulog import ULog

from Calculate import quat_to_euler

TOPICS = ["vehicle_local_position", "vehicle_attitude", "vehicle_land_detected",
          "vehicle_status", "vehicle_gps_position", "sensor_gps"]

# px4 modes where the drone holds itself still
HOVER_NAV_STATES = (1, 2, 4)   # altitude, position, loiter


@dataclass
class Flight:
    name: str
    path: str
    df: pd.DataFrame                 # 10 Hz, t in s, h = height above take-off in m
    utc_start: pd.Timestamp          # UTC time when t = 0
    t0: float = np.nan               # hover start and end, s after log start
    t1: float = np.nan
    notes: list = field(default_factory=list)

    @property
    def short(self):
        return "_".join(self.name.split("_")[:2])   # "log_19"

    def utc(self, t_s):
        return self.utc_start + pd.to_timedelta(t_s, unit="s")

    @property
    def hover(self):
        # only the hover, skips the parts where i was flying it around
        d = self.df
        win = d[(d.t >= self.t0) & (d.t <= self.t1)]
        return win[(np.hypot(win.vx, win.vy) < 0.5) & (win.vz.abs() < 0.5)]


def _dataset(ulog, name):
    try:
        return pd.DataFrame(ulog.get_dataset(name).data)
    except (KeyError, IndexError, ValueError):
        return None


def load_flight(path):
    ulog = ULog(path, TOPICS)
    t_boot = int(ulog.start_timestamp)

    lp = _dataset(ulog, "vehicle_local_position")
    att = _dataset(ulog, "vehicle_attitude")
    land = _dataset(ulog, "vehicle_land_detected")
    status = _dataset(ulog, "vehicle_status")
    gps = _dataset(ulog, "vehicle_gps_position")
    if gps is None or "time_utc_usec" not in gps:
        gps = _dataset(ulog, "sensor_gps")
    if lp is None or att is None:
        raise ValueError("log has no vehicle_local_position / vehicle_attitude")

    for d in (lp, att, land, status, gps):
        if d is not None:
            d["t"] = (d["timestamp"].astype("int64") - t_boot) / 1e6

    utc_start = None
    if gps is not None and "time_utc_usec" in gps:
        fix = gps[gps["time_utc_usec"] > 0]
        if len(fix):
            row = fix.iloc[0]
            utc_start = pd.Timestamp(int(row["time_utc_usec"]), unit="us", tz="UTC") \
                - pd.to_timedelta(float(row["t"]), unit="s")
    if utc_start is None:
        raise ValueError("log never got a GPS time fix; cannot match it to ERA5")

    df = lp[["t", "z", "vx", "vy", "vz"]].sort_values("t")
    q = att[["t", "q[0]", "q[1]", "q[2]", "q[3]"]].rename(
        columns={"q[0]": "q0", "q[1]": "q1", "q[2]": "q2", "q[3]": "q3"}).sort_values("t")
    df = pd.merge_asof(df, q, on="t", direction="nearest")
    if land is not None:
        df = pd.merge_asof(df, land[["t", "landed"]].sort_values("t"), on="t", direction="backward")
    else:
        df["landed"] = 0
    if status is not None:
        df = pd.merge_asof(df, status[["t", "nav_state"]].sort_values("t"), on="t", direction="backward")
    else:
        df["nav_state"] = 2
    df["landed"] = df["landed"].fillna(1).astype(int)
    df["nav_state"] = df["nav_state"].bfill().fillna(-1).astype(int)

    # ekf z = 0 is some random spot, so subtract the height it had on the ground
    airborne = df.index[df.landed == 0]
    before = df[df.t < df.t[airborne[0]]] if len(airborne) else df.iloc[:20]
    ground = np.median(-before.z) if len(before) else -df.z.iloc[0]
    df["h"] = -df.z - ground

    df["roll"], df["pitch"], df["yaw"] = quat_to_euler(df.q0, df.q1, df.q2, df.q3)
    return Flight(name=os.path.basename(path), path=path, df=df.reset_index(drop=True), utc_start=utc_start)


# longest stretch in the air where its not climbing or dropping
# gaps shorter than merge_gap_s are ok. returns start and end, nan if theres no hover
def find_hover_window(flight, min_height_m=1.0, max_climb_mps=0.25, merge_gap_s=5.0,
                      trim_start_s=5.0, trim_end_s=3.0):
    d = flight.df
    vz_s = d.vz.rolling(20, center=True, min_periods=1).mean()
    steady = ((d.landed == 0) & d.nav_state.isin(HOVER_NAV_STATES)
              & (vz_s.abs() < max_climb_mps) & (d.h > min_height_m))
    idx = np.flatnonzero(steady.values)
    if len(idx) == 0:
        return np.nan, np.nan
    runs, start, prev = [], idx[0], idx[0]
    for i in idx[1:]:
        if d.t[i] - d.t[prev] > merge_gap_s:
            runs.append((start, prev))
            start = i
        prev = i
    runs.append((start, prev))
    s, e = max(runs, key=lambda r: d.t[r[1]] - d.t[r[0]])
    t0, t1 = d.t[s] + trim_start_s, d.t[e] - trim_end_s
    return (t0, t1) if t1 > t0 else (np.nan, np.nan)
