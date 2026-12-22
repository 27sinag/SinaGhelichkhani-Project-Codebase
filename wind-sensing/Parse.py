# turns one px4 .ulg log into a csv: imu, position, attitude and motor outputs
# all lined up on the same time. just for looking at a log, Master.py doesnt need it

import os
from pyulog import ULog
import pandas as pd

# change these
INPUT_FILE = "TestFlight.ulg"        # log to read
OUTPUT_FILE = "full_flight_data.csv"  # csv it writes
DOWNSAMPLE_FACTOR = 50                # keep 1 out of every 50 samples

print(f"📂 Loading ULog from {INPUT_FILE}...")
ulog = ULog(INPUT_FILE)

# print whats in the log
print("Available datasets:")
for msg in ulog.data_list:
    print(f" - {msg.name} (instance {msg.multi_id})")

# returns None if the log doesnt have it
def load_dataset(name):
    try:
        ds = ulog.get_dataset(name, 0).data
        df = pd.DataFrame(ds)
        df["timestamp"] = (df["timestamp"] - df["timestamp"].iloc[0]) / 1e6  # us to s
        return df
    except Exception as e:
        print(f"⚠️ Dataset '{name}' not found: {e}")
        return None

df_imu = load_dataset("sensor_combined")
df_pos = load_dataset("vehicle_local_position")
df_att = load_dataset("vehicle_attitude")
df_act = load_dataset("actuator_outputs")  # ok if this ones missing

# line everything up with the position times
df = df_pos.copy() if df_pos is not None else pd.DataFrame()

def merge_on_timestamp(df_main, df_to_merge, suffix=""):
    if df_to_merge is None or df_to_merge.empty:
        return df_main
    return pd.merge_asof(df_main.sort_values("timestamp"),
                         df_to_merge.sort_values("timestamp"),
                         on="timestamp", direction="nearest",
                         suffixes=("", suffix))

df = merge_on_timestamp(df, df_imu, "_imu")
df = merge_on_timestamp(df, df_att, "_att")
df = merge_on_timestamp(df, df_act, "_act")

if DOWNSAMPLE_FACTOR > 1 and not df.empty:
    df = df.iloc[::DOWNSAMPLE_FACTOR, :]

df.to_csv(OUTPUT_FILE, index=False)
print(f"✅ Saved merged flight data ({len(df)} rows) → {OUTPUT_FILE}")

print("Columns in CSV:")
for c in df.columns:
    print(f" - {c}")
