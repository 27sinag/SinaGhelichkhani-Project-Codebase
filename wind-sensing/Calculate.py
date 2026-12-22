# the wind math. from the paper "Sensing Wind from Quadrotor Motion"
# (Gonzalez-Rocha et al. 2019), the dynamic particle model
#
# idea: wind pushes the drone, so it has to tilt to stay in place. more tilt = more wind
#   drag per kg:  k = a + (g - a_down) * (body z axis, sideways part / down part)
#   wind       =  ground velocity + (mass / Xu) * k          (linear drag, eq 4 and 31)
#   if its just sitting still k is g * tan(tilt)
# theres also a quadratic drag version (eq 9 and 12), DRAG_MODEL = "quadratic"
#
# everything is NED (north, east, down), so down is positive
#
# dont use the raw accelerometer for a. the motors shake it by ~7 m/s^2 and the wind
# is only ~0.6. use the ekf velocity, smooth it over 1 s and take the derivative

import numpy as np

GRAVITY = 9.81            # m/s^2
RHO_0 = 1.199             # kg/m^3, air density on the ground at the field
SCALE_HEIGHT_M = 8500.0   # m, how fast the air thins out going up

# drag number from the paper (eq 31). their quad was way lighter than mine
PAPER_XU = 0.24           # N per (m/s)


# air density at some height above take-off
def air_density(height_m):
    return RHO_0 * np.exp(-np.asarray(height_m, dtype=float) / SCALE_HEIGHT_M)


# px4 quaternion -> roll, pitch, yaw in deg
def quat_to_euler(qw, qx, qy, qz):
    roll = np.arctan2(2 * (qw * qx + qy * qz), 1 - 2 * (qx ** 2 + qy ** 2))
    pitch = np.arcsin(np.clip(2 * (qw * qy - qz * qx), -1.0, 1.0))
    yaw = np.arctan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy ** 2 + qz ** 2))
    return np.degrees(roll), np.degrees(pitch), np.degrees(yaw)


# which way the bottom of the drone points, in NED (3rd column of the rotation matrix)
def body_z_in_ned(qw, qx, qy, qz):
    r02 = 2 * (qx * qz + qw * qy)
    r12 = 2 * (qy * qz - qw * qx)
    r22 = 1 - 2 * (qx ** 2 + qy ** 2)
    return r02, r12, r22


# moving average first, then the derivative
def smoothed_derivative(t, x, window_s=1.0):
    t = np.asarray(t, dtype=float)
    x = np.asarray(x, dtype=float)
    dt = np.median(np.diff(t))
    n = max(1, int(round(window_s / dt)))
    kernel = np.ones(n) / n
    pad = n // 2
    xp = np.pad(x, (pad, n - 1 - pad), mode="edge")
    xs = np.convolve(xp, kernel, mode="valid")
    return np.gradient(xs, t)


# sideways push from the air per kg, m/s^2. returns north, east
# t in seconds (10 Hz), velocities from the ekf, quaternion has to line up with t
def specific_drag(t, vN, vE, vD, qw, qx, qy, qz, gravity=GRAVITY, accel_window_s=1.0):
    aN = smoothed_derivative(t, vN, accel_window_s)
    aE = smoothed_derivative(t, vE, accel_window_s)
    aD = smoothed_derivative(t, vD, accel_window_s)
    r02, r12, r22 = body_z_in_ned(qw, qx, qy, qz)
    lift = (gravity - aD) / r22
    return aN + lift * r02, aE + lift * r12


# the part of the wind that comes from drag, before multiplying by the gain
# linear = just k, quadratic = same direction as k but sqrt of the size
def drag_response(kN, kE, model="linear"):
    kN = np.asarray(kN, dtype=float)
    kE = np.asarray(kE, dtype=float)
    if model == "linear":
        return kN, kE
    if model == "quadratic":
        mag = np.hypot(kN, kE)
        scale = np.divide(1.0, np.sqrt(mag), out=np.zeros_like(mag), where=mag > 0)
        return kN * scale, kE * scale
    raise ValueError(f"Unknown drag model '{model}' (use 'linear' or 'quadratic')")


# drag number -> gain, where wind = velocity + gain * response
# param is Xu for linear, C_D for quadratic
def gain_from_drag_param(param, mass, model="linear", rho=RHO_0, ref_area=None):
    if model == "linear":
        return mass / param
    return np.sqrt(2.0 * mass / (rho * ref_area * param))


# same thing backwards
def drag_param_from_gain(gain, mass, model="linear", rho=RHO_0, ref_area=None):
    if model == "linear":
        return mass / gain
    return 2.0 * mass / (rho * ref_area * gain ** 2)


# wind north, east in m/s
def estimate_wind(vN, vE, respN, respE, gain):
    return np.asarray(vN) + gain * np.asarray(respN), np.asarray(vE) + gain * np.asarray(respE)


# direction the wind comes FROM, deg clockwise from north (thats how weather data does it)
def wind_from_direction(wN, wE):
    return (np.degrees(np.arctan2(-np.asarray(wE), -np.asarray(wN))) + 360.0) % 360.0


# finds the gain that makes the wind speeds match targets as close as possible
# mean_vel and mean_resp are one row (north, east) per flight, targets is one speed per flight
def fit_gain(mean_vel, mean_resp, targets):
    a = np.atleast_2d(np.asarray(mean_vel, dtype=float))
    b = np.atleast_2d(np.asarray(mean_resp, dtype=float))
    T = np.atleast_1d(np.asarray(targets, dtype=float))

    def cost(c):
        return np.sum((np.hypot(a[:, 0] + c * b[:, 0], a[:, 1] + c * b[:, 1]) - T) ** 2)

    # first guess pretends the drone isnt moving at all, then golden section search from there
    c0 = np.sum(np.hypot(b[:, 0], b[:, 1]) * T) / np.sum(np.hypot(b[:, 0], b[:, 1]) ** 2)
    lo, hi = 0.2 * c0, 5.0 * c0
    g = (np.sqrt(5) - 1) / 2
    x1, x2 = hi - g * (hi - lo), lo + g * (hi - lo)
    for _ in range(200):
        if cost(x1) < cost(x2):
            hi, x2 = x2, x1
            x1 = hi - g * (hi - lo)
        else:
            lo, x1 = x1, x2
            x2 = lo + g * (hi - lo)
    return 0.5 * (lo + hi)


# old one sample at a time version. only Instantaneous.py uses this, Master.py uses the stuff above

# body -> NED, angles in deg
def rotation_matrix(roll, pitch, yaw):
    r, p, y = np.radians([roll, pitch, yaw])
    Rx = np.array([[1, 0, 0], [0, np.cos(r), -np.sin(r)], [0, np.sin(r), np.cos(r)]])
    Ry = np.array([[np.cos(p), 0, np.sin(p)], [0, 1, 0], [-np.sin(p), 0, np.cos(p)]])
    Rz = np.array([[np.cos(y), -np.sin(y), 0], [np.sin(y), np.cos(y), 0], [0, 0, 1]])
    return Rz @ Ry @ Rx


def rotate_vector(vec, roll, pitch, yaw):
    return rotation_matrix(roll, pitch, yaw) @ vec


# ThO = thrust in newtons, negative = up like px4 does it
# uses the raw accelerometer so its really noisy
def compute_wind_velocity(VN, VE, VD, AccX, AccY, AccZ, Roll, Pitch, Yaw, ThO,
                          Xu=None, Yv=None, Zw=None, Mass=1.3, Gravity=GRAVITY):
    Xu = PAPER_XU if Xu is None else Xu
    Yv = PAPER_XU if Yv is None else Yv
    Zw = PAPER_XU if Zw is None else Zw
    R = rotation_matrix(Roll, Pitch, Yaw)
    # accelerometer reads thrust + drag, so take the thrust out
    F_drag_world = Mass * (R @ np.array([AccX, AccY, AccZ])) - R @ np.array([0.0, 0.0, ThO])
    return np.array([VN, VE, VD]) + F_drag_world / np.array([Xu, Yv, Zw])
