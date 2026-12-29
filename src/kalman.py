"""DistanceFilter, copied unchanged from Project 1 (monocular-adas-perception, src/ttc.py).

Its ttc() is left out: here the trigger decides, with the same limits.
"""
import numpy as np


class DistanceFilter:
    """Constant-velocity Kalman filter with state [distance (m), relative speed (m/s)].

    Relative speed is the change of distance, so it is negative when closing in.
    """

    def __init__(self, distance, relative_noise=0.05, min_noise=0.3, accel_noise=2.0, start_speed_std=10.0):
        self.relative_noise = relative_noise  # measurement std as a fraction of distance
        self.min_noise = min_noise            # smallest measurement std (m)
        self.accel_noise = accel_noise        # unknown acceleration, std (m/s^2)
        self.x = np.array([distance, 0.0])
        # Speed is unknown at first: a large variance lets the first frames set it.
        self.P = np.diag([self._variance(distance), start_speed_std**2])

    def _variance(self, distance):
        return max(self.relative_noise * distance, self.min_noise) ** 2

    def predict(self, dt):
        """Move the state dt seconds ahead, assuming constant speed."""
        F = np.array([[1, dt], [0, 1]])
        effect = np.array([dt**2 / 2, dt])  # what a constant acceleration does to the state
        self.x = F @ self.x
        self.P = F @ self.P @ F.T + np.outer(effect, effect) * self.accel_noise**2

    def update(self, distance):
        """Correct the prediction with a measured distance."""
        # Predicted distance sets the noise, so one bad measurement can't change its own weight.
        variance = self._variance(max(self.x[0], 0))
        S = self.P[0, 0] + variance   # H = [1, 0], so H P H^T is P[0, 0]
        K = self.P[:, 0] / S
        self.x = self.x + K * (distance - self.x[0])
        self.P = self.P - np.outer(K, self.P[0, :])

    @property
    def distance(self):
        return float(self.x[0])

    @property
    def speed(self):
        return float(self.x[1])

    @property
    def speed_std(self):
        return float(np.sqrt(self.P[1, 1]))
