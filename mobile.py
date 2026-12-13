"""Independent Wi-Fi departure/return detection; no auto AP."""
from math import sin, cos, sqrt, asin, pi


def distance_m(a, b):
    rad = pi / 180
    dlat = (b[0]-a[0])*rad
    dlon = ((b[1]-a[1]+180)%360-180)*rad
    h = sin(dlat/2)**2 + cos(a[0]*rad)*cos(b[0]*rad)*sin(dlon/2)**2
    return 12742000*asin(sqrt(max(0,min(1,h))))


class Departure:
    def __init__(self, home=None, radius=100, confirmations=3):
        if home is not None and (len(home)!=2 or not -90<=home[0]<=90 or not -180<=home[1]<=180):
            raise ValueError('HOME_POSITION must be (latitude, longitude) or None')
        self.home, self.radius, self.confirmations = home, radius, confirmations
        self.reset()

    def reset(self):
        self.count = 0
        self.last = None
        self.distance = None

    def observe(self, connected, row):
        if connected:
            self.reset()
            if self.home is None and row is not None:
                self.home = (row['lat'], row['lng'])
            return False
        if row is None or self.home is None:
            self.reset()
            return False
        if row['time'] == self.last:
            return False
        self.last = row['time']
        self.distance = distance_m(self.home, (row['lat'],row['lng']))
        self.count = self.count+1 if self.distance>self.radius else 0
        return self.count>=self.confirmations

    def returned(self, row):
        if row is None or self.home is None:
            self.distance = None
            return False
        self.distance = distance_m(self.home, (row['lat'], row['lng']))
        return self.distance <= self.radius
