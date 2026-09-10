from geographiclib.geodesic import Geodesic
import math


class CoordinateTransformer:
    def __init__(self, datum_lat, datum_lon, magnetic_declination_deg=0.0):

        self.datum_lat = datum_lat
        self.datum_lon = datum_lon
        self.magnetic_declination_deg = magnetic_declination_deg

        self.declination_rad = math.radians(self.magnetic_declination_deg)

        self.geod = Geodesic.WGS84

    def lat_lon_to_xy(self, lat, lon):

        # Inverse geodesic from datum to target
        g = self.geod.Inverse(self.datum_lat, self.datum_lon, lat, lon)

        distance = g['s12']       # meters
        azimuth_deg = g['azi1']   # degrees from north
        azimuth_rad = math.radians(azimuth_deg)

        # Convert polar → Cartesian (North-East frame)
        x = distance * math.sin(azimuth_rad)   # East
        y = distance * math.cos(azimuth_rad)   # North

        # Apply magnetic declination rotation
        cos_decl = math.cos(self.declination_rad)
        sin_decl = math.sin(self.declination_rad)

        x_rotated = x * cos_decl - y * sin_decl
        y_rotated = x * sin_decl + y * cos_decl

        return x_rotated, y_rotated