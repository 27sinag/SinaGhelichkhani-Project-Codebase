# optional: gets the official era5 file for the flight hours from copernicus (CDS)
# Master.py already works without it, it uses era5_cache/
#
# before running it:
#   1. make a free account at https://cds.climate.copernicus.eu and accept the era5 licence
#   2. put your key in ~/.cdsapirc (https://cds.climate.copernicus.eu/how-to-api)
#   3. .venv/bin/python -m pip install cdsapi
# Master.py picks up the new grib on its own after

import os

import cdsapi

from era5DataExtract import SITE_LAT, SITE_LON

HERE = os.path.dirname(os.path.abspath(__file__))
OUT = os.path.join(HERE, "SantaCruz_ERA5_flighttime.grib")

# flights were 23:39 to 00:25 UTC so it goes over midnight, thats why both days
# area is just one point, the field
cdsapi.Client().retrieve(
    "reanalysis-era5-single-levels",
    {
        "product_type": ["reanalysis"],
        "variable": ["10m_u_component_of_wind", "10m_v_component_of_wind",
                     "100m_u_component_of_wind", "100m_v_component_of_wind"],
        "year": ["2025"], "month": ["07"], "day": ["25", "26"],
        "time": ["00:00", "01:00", "22:00", "23:00"],
        "data_format": "grib",
        "area": [SITE_LAT, SITE_LON, SITE_LAT, SITE_LON],
    },
    OUT,
)
print("saved", OUT)
