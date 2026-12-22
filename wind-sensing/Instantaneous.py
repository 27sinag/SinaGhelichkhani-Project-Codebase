# old script: zooms in on 1 second of log_18 (17:00:00) and plots it against era5 at 178 m
# uses the raw accelerometer so its noisy, Master.py is the good one
# change qgc_log_dir to wherever the Drone folder is before running

import os
import numpy as np
import pandas as pd
import matplotlib.pyplot as plt
from pyulog import ULog
from Calculate import compute_wind_velocity

# change these
qgc_log_dir = os.path.expanduser("~/Documents/Qgroundcontrol_DATA/Drone")
ULOG_FILENAME = "log_18_2025-7-25-16-58-10.ulg"
ALTITUDE_FT = 6.0
ERA5_SPEED_100M = np.array([3.899423, 3.3223271])  # m/s
ERA5_DIR_100M   = np.array([319.5938, 328.4834])   # deg from north

Mass = 0.75  # kg
RHO_0 = 1.199  # kg/m³
SCALE_HEIGHT = 8500  # m
Z_OBS = 178
Z_REF = 100
Z0 = 0.03

# air gets thinner higher up so drag goes down a bit
alt_m = ALTITUDE_FT * 0.3048
air_density = RHO_0 * np.exp(-alt_m / SCALE_HEIGHT)
base_drag = Mass / 0.5
Xu = base_drag * (air_density / RHO_0)
Yv = base_drag * (air_density / RHO_0)
Zw = base_drag * (air_density / RHO_0)

ulog_path = os.path.join(qgc_log_dir, ULOG_FILENAME)
if not os.path.exists(ulog_path):
    raise FileNotFoundError(f"ULog not found: {ulog_path}")

ulog = ULog(ulog_path)
df_pos = pd.DataFrame(ulog.get_dataset("vehicle_local_position").data)
df_imu = pd.DataFrame(ulog.get_dataset("sensor_combined").data)
df_att = pd.DataFrame(ulog.get_dataset("vehicle_attitude").data)
df_act = pd.DataFrame(ulog.get_dataset("vehicle_thrust_setpoint").data)

# us to s, starting at 0
for df in [df_pos, df_imu, df_att, df_act]:
    df["timestamp"] = (df["timestamp"] - df["timestamp"].iloc[0]) / 1e6

# only keep what we need
df_pos = df_pos[["timestamp", "vx", "vy", "vz"]]
df_imu = df_imu[["timestamp", "accelerometer_m_s2[0]", "accelerometer_m_s2[1]", "accelerometer_m_s2[2]"]]
df_att = df_att[["timestamp", "q[0]", "q[1]", "q[2]", "q[3]"]]
df_act = df_act[["timestamp", "xyz[2]"]]  # thrust, 0 to -1 not newtons

# quaternion to roll, pitch, yaw
def quat_to_euler(qw, qx, qy, qz):
    roll  = np.arctan2(2*(qw*qx + qy*qz), 1 - 2*(qx**2 + qy**2))
    pitch = np.arcsin(2*(qw*qy - qz*qx))
    yaw   = np.arctan2(2*(qw*qz + qx*qy), 1 - 2*(qy**2 + qz**2))
    return np.degrees(roll), np.degrees(pitch), np.degrees(yaw)

df_att[["roll", "pitch", "yaw"]] = df_att.apply(
    lambda r: pd.Series(quat_to_euler(r["q[0]"], r["q[1]"], r["q[2]"], r["q[3]"])),
    axis=1
)
df_att = df_att[["timestamp", "roll", "pitch", "yaw"]]

# line everything up with the position times
merged = pd.merge_asof(df_pos.sort_values("timestamp"),
                       df_imu.sort_values("timestamp"),
                       on="timestamp")
merged = pd.merge_asof(merged, df_att.sort_values("timestamp"), on="timestamp")
merged = pd.merge_asof(merged, df_act.sort_values("timestamp"), on="timestamp")

# pick the 1 second at 17:00:00
# this takes the file name time as the start of the log, but its really the end
LOG_START_HOUR = 16
LOG_START_MIN  = 58
LOG_START_SEC  = 10
LOG_START_TOTAL_SEC = LOG_START_HOUR*3600 + LOG_START_MIN*60 + LOG_START_SEC

TARGET_HOUR = 17
TARGET_MIN  = 0
TARGET_SEC  = 0
TARGET_TOTAL_SEC = TARGET_HOUR*3600 + TARGET_MIN*60 + TARGET_SEC

window_start = TARGET_TOTAL_SEC - LOG_START_TOTAL_SEC  # 110 s
window_end   = window_start + 1.0

filtered = merged[(merged["timestamp"] >= window_start) & (merged["timestamp"] <= window_end)]
if filtered.empty:
    raise RuntimeError(f"No data in 17:00:00–17:00:01 window (timestamps {window_start}-{window_end}s).")
print(f"✅ {len(filtered)} samples in 17:00:00–17:00:01 window")

wind_data = []
for _, row in filtered.iterrows():
    ThO_N = row["xyz[2]"] * Mass * 9.81
    wind = compute_wind_velocity(
        VN=row["vx"], VE=row["vy"], VD=row["vz"],
        AccX=row["accelerometer_m_s2[0]"],
        AccY=row["accelerometer_m_s2[1]"],
        AccZ=row["accelerometer_m_s2[2]"],
        Roll=row["roll"], Pitch=row["pitch"], Yaw=row["yaw"],
        ThO=ThO_N, Xu=Xu, Yv=Yv, Zw=Zw
    )
    wind_data.append([row["timestamp"], wind[0], wind[1], wind[2]])

wind_df = pd.DataFrame(wind_data, columns=["timestamp", "wind_N", "wind_E", "wind_D"])
wind_df["wind_horizontal"] = np.sqrt(wind_df["wind_N"]**2 + wind_df["wind_E"]**2)

# direction, 0 = north
wind_from_east = np.degrees(np.arctan2(wind_df["wind_E"], wind_df["wind_N"]))
wind_from_east = (wind_from_east + 360) % 360
wind_df["wind_direction_deg"] = (90 - wind_from_east) % 360

# cant just average angles (359 and 1 would give 180), so average sin and cos
sin_mean = np.mean(np.sin(np.radians(wind_df["wind_direction_deg"])))
cos_mean = np.mean(np.cos(np.radians(wind_df["wind_direction_deg"])))
avg_direction = (np.degrees(np.arctan2(sin_mean, cos_mean)) + 360) % 360

# scale era5 from 100 m to 178 m
ERA5_SPEED_178M = ERA5_SPEED_100M * (np.log(Z_OBS/Z0)/np.log(Z_REF/Z0))
era5_val = ERA5_SPEED_178M.mean()

# plot
plt.figure(figsize=(12,6))
plt.plot(wind_df["timestamp"], wind_df["wind_horizontal"], color="blue", label="Drone Horizontal Wind")

# era5 line
plt.hlines(era5_val, window_start, window_end,
           color="green", linestyle="--", label=f"ERA5 178m ({era5_val:.2f} m/s)")
plt.text(window_start, era5_val, f"{era5_val:.2f} m/s", color="green", fontsize=9,
         va="bottom", ha="left", bbox=dict(boxstyle="round,pad=0.2", facecolor="white", alpha=0.7))

# trend line
if len(wind_df) > 1:
    trend = np.poly1d(np.polyfit(wind_df["timestamp"], wind_df["wind_horizontal"], 1))
    plt.plot(wind_df["timestamp"], trend(wind_df["timestamp"]),
             color="orange", linestyle=":", label="Trend Line")
    plt.text(window_end, trend(window_end), f"{trend(window_end):.2f} m/s",
             color="orange", fontsize=9, va="bottom", ha="right",
             bbox=dict(boxstyle="round,pad=0.2", facecolor="white", alpha=0.7))

plt.xlim(window_start, window_end)
plt.xlabel("Time (s)")
plt.ylabel("Wind Speed (m/s)")
plt.title("Instantaneous Drone Wind vs ERA5 178 m Reference (17:00:00–17:00:01)")
plt.grid(True)
plt.legend(loc="upper right")

# directions in the top left corner
dir_text = "\n".join([f"Drone Avg: {avg_direction:.1f}°",
                      f"ERA5 Avg: {np.mean(ERA5_DIR_100M):.1f}°"])
plt.text(0.02, 0.98, dir_text, transform=plt.gca().transAxes,
         fontsize=10, va="top", ha="left",
         bbox=dict(boxstyle="round,pad=0.4", facecolor="lightyellow", edgecolor="gray", alpha=0.9))

plt.tight_layout()
plt.show()
