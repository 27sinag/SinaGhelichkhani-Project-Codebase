# wind sensing drone

Measures the wind using only a quadcopter's flight logs, no wind sensor on it. Wind pushes the drone, so it has to tilt to stay in place, and the tilt tells you how strong the wind is. Then it compares that to ERA5 weather data for the same time and height.

Flown in Santa Cruz on July 25, 2025. The logs are from a PX4 drone, downloaded with QGroundControl.

<img src="Graphs/Fig2_all_trials_vs_ERA5.png" width="800" alt="wind speed and direction from every flight compared to ERA5">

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

## how to use it

Needs Python 3.10 or newer. In this folder:

```bash
python3 -m venv .venv
.venv/bin/python -m pip install -r requirements.txt
.venv/bin/python Master.py
```

It opens the figures and saves them to `Graphs`. Add `--no-show` to only save them.

## results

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

The method is from *Sensing Wind from Quadrotor Motion* (González-Rocha et al., 2019).
