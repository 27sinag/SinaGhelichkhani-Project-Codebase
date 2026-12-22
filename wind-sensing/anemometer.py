# reads the sonic anemometer files (Anemometer/File_*.txt, 5 Hz)
# line looks like: Time YY:MM:DD:hh:mm:ss.sss S speed D direction U east V north W up T temp ...
#
# i never set its clock (it thinks its oct 2000) so theres no way to match it to one flight.
# only use the average of the whole ~50 min

import glob
import os
import re

import numpy as np
import pandas as pd

_LINE = re.compile(r"Time\s+(\d+):(\d+):(\d+):(\d+):(\d+):([\d.]+)\s+\S*S\s+([-\d.]+)\s+D\s+([-\d.]+)"
                   r"\s+U\s+([-\d.]+)\s+V\s+([-\d.]+)\s+W\s+([-\d.]+)\s+T\s+([-\d.]+)")


def load_anemometer(folder):
    rows = []
    for path in sorted(glob.glob(os.path.join(folder, "File_*.txt"))):
        with open(path, encoding="latin-1") as fp:
            for line in fp:
                m = _LINE.search(line)
                if m:
                    rows.append([float(x) for x in m.groups()])
    if not rows:
        return None
    df = pd.DataFrame(rows, columns="yy mo dd hh mi ss speed dir_from u v w temp_c".split())
    df["clock_s"] = df.hh * 3600 + df.mi * 60 + df.ss
    df = df.sort_values("clock_s").drop_duplicates("clock_s")
    return df[df.temp_c > -50].reset_index(drop=True)   # first line of each file is garbage


def session_stats(df):
    u, v = df.u.mean(), df.v.mean()
    return {
        "n": len(df),
        "minutes": (df.clock_s.max() - df.clock_s.min()) / 60,
        "speed_mean": df.speed.mean(),
        "speed_std": df.speed.std(),
        "vector_mean_speed": float(np.hypot(u, v)),
        "dir_from": float((np.degrees(np.arctan2(-u, -v)) + 360) % 360),
    }
