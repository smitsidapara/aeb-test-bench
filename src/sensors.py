"""What the system knows about the car ahead. A sensor returns one Measurement per cycle."""
from dataclasses import dataclass

import numpy as np

from src.kalman import DistanceFilter

MAX_COAST = 0.5  # s, how long the filter runs on without a measurement


@dataclass(frozen=True)
class Measurement:
    distance: float            # m
    closing: float             # m/s, positive when getting closer
    closing_std: float = 0.0   # m/s, how uncertain the closing speed is


class PerfectSensor:
    """The exact truth. The reference that a real sensor is compared with."""

    def measure(self, t, gap, closing):
        return Measurement(gap, closing)

    def lost(self, t):
        """The car ahead has left our lane."""
        return None


class CameraSensor:
    """The true distance times a real camera / LiDAR ratio, then Project 1's filter.

    `ratios` has one value per cycle, NaN where the camera did not see the car. It is
    played forwards, then backwards, and so on, which avoids a jump at the ends.
    All ones gives perfect distances, and shows what the filter alone costs.
    """

    def __init__(self, ratios):
        self.ratios = np.concatenate([ratios, ratios[-2:0:-1]])
        self.i = 0
        self.lost(0.0)

    def lost(self, t):
        self.filter = None
        self.last_time = self.last_seen = t
        return None

    def measure(self, t, gap, closing):
        distance = gap * self.ratios[self.i % len(self.ratios)]
        self.i += 1
        seen = not np.isnan(distance)

        if self.filter is None:
            if not seen:
                return None
            self.filter = DistanceFilter(distance)
        else:
            self.filter.predict(t - self.last_time)
            if seen:
                self.filter.update(distance)
        self.last_time = t
        if seen:
            self.last_seen = t
        elif t - self.last_seen > MAX_COAST + 1e-9:
            return self.lost(t)
        # Project 1's relative speed is negative when closing in.
        return Measurement(self.filter.distance, -self.filter.speed, self.filter.speed_std)
