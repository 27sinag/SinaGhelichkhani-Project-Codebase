# wind sensing drone

Measures the wind using only a quadcopter's flight logs, no wind sensor on it. Wind pushes the drone, so it has to tilt to stay in place, and the tilt tells you how strong the wind is. Then it compares that to ERA5 weather data for the same time and height.

Flown in Santa Cruz on July 25, 2025. The logs are from a PX4 drone, downloaded with QGroundControl.

<img src="pictures/drone.webp" width="700" alt="wind sensing quadcopter with its controller">

## where things are

| File | What it is |
| --- | --- |
| [Master.py](Master.py) | main program, all the settings are at the top |
| [Master_classic.py](Master_classic.py) | same numbers, but plain graphs with one per file |
| [Calculate.py](Calculate.py) | the wind math |
| [flight_data.py](flight_data.py) | reads the logs and finds the hover |
| [era5DataExtract.py](era5DataExtract.py) | gets the ERA5 wind |
| [anemometer.py](anemometer.py) | reads the anemometer files |
| [plots.py](plots.py) | makes the figures |
| [download_era5_cds.py](download_era5_cds.py) | optional, downloads the official ERA5 file (needs an account) |
| [Parse.py](Parse.py), [Instantaneous.py](Instantaneous.py) | older scripts, set the file paths at the top before using them |
| [Drone](Drone), [Anemometer](Anemometer), [era5_cache](era5_cache) | the data |
| [Graphs](Graphs) | the results |
| [pictures](pictures) | the drone |

## the formula

I didn't come up with the wind formula. It's the dynamic particle model from González-Rocha et al. (2019), cited at the bottom. In a steady hover it comes down to:

```math
V_{wind} = V_{ground} + \frac{m}{X_u} \, k
```

- `V_ground` = how fast the drone is moving over the ground
- `m` = mass of the drone
- `Xu` = drag number. The paper got 0.24 N·s/m for their drone, mine is tuned to 0.204
- `k` = sideways push from the wind per kg, from the tilt and acceleration. Sitting still it's `g * tan(tilt)`

The code for it is in [Calculate.py](Calculate.py).

## how to use it

Needs Python 3.10 or newer. In this folder:

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python Master.py
```

It opens the figures and saves them to `Graphs`. Add `--no-show` to only save them. Run `Master_classic.py` the same way to get the graphs below.

## results

Wind during the 6 ft flight, with 2 second averages on top:

<img src="Graphs/classic_style/03_log_19_2s_average_overlay.png" width="700" alt="north, east and horizontal wind during log_19 with 2 second averages">

The same flight compared to ERA5. The averages match because this is the flight I tuned the drag number on:

<img src="Graphs/classic_style/04_log_19_wind_speed_vs_ERA5.png" width="700" alt="log_19 wind speed compared to ERA5">

Wind speed at different heights compared to ERA5, adjusted for height with the log wind profile:

<img src="Graphs/classic_style/07_all_flights_wind_profile.png" width="700" alt="wind speed at each flight height compared to the ERA5 profile">

Every flight compared to ERA5:

<img src="Graphs/classic_style/08_all_flights_speed_comparison.png" width="700" alt="drone and ERA5 wind speed for every flight">

| Flight | Height | Drone | ERA5 | Speed error |
| --- | --- | --- | --- | --- |
| log_19 (tuned on this one) | 6 ft | 4.10 m/s | 4.10 m/s | 0% |
| log_18 | 4.5 m | 3.71 m/s | 5.00 m/s | -26% |
| log_21 | 8.9 m | 4.59 m/s | 5.64 m/s | -19% |
| log_17 | 9.2 m | 4.74 m/s | 5.71 m/s | -17% |
| log_15 | 9.7 m | 5.12 m/s | 5.77 m/s | -11% |
| log_22 | 18.7 m | 4.74 m/s | 6.16 m/s | -23% |
| log_23 | 35.1 m | 5.00 m/s | 6.55 m/s | -24% |

- log_19 matches because the drag number was tuned on it. The other flights are the real test: they read about 20% low, and the direction is off by about 10°.
- The anemometer at 6 ft averaged 2.67 m/s over the whole session, lower than ERA5. Its clock was never set, so it can't be matched to one flight.
- The drone faced east the whole time. Next time, turn it around halfway through to check if the level is off.

## source

J. González-Rocha, C. A. Woolsey, C. Sultan and S. F. J. De Wekker, "Sensing Wind from Quadrotor Motion," *Journal of Guidance, Control, and Dynamics*, vol. 42, no. 4, pp. 836-852, 2019. [doi.org/10.2514/1.G003542](https://doi.org/10.2514/1.G003542)
