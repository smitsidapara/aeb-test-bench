"""Check the camera error model, the camera sensor and the statistics."""
import numpy as np
import pandas as pd
import pytest

from src.camera_errors import ratio_sequence
from src.sensors import CameraSensor
from src.stats import bootstrap_mean, wilson

NAN = np.nan


def track(frames, camera, lidar):
    return pd.DataFrame({"frame": frames, "camera_m": camera, "lidar_m": lidar})


def test_ratio_is_camera_over_lidar_and_a_missing_frame_is_a_missed_car():
    out = ratio_sequence(track([5, 6, 8], [11, 12, 13], [10, 10, 10]))
    np.testing.assert_allclose(out, [1.1, 1.2, NAN, 1.3])


def test_missing_lidar_is_an_unknown_error_not_a_missed_car():
    out = ratio_sequence(track([0, 1, 2], [10, 99, 12], [10, NAN, 10]))
    np.testing.assert_allclose(out, [1.0, 1.1, 1.2])


def test_long_reference_gap_splits_the_track():
    lidar = [10] * 3 + [NAN] * 6 + [20] * 4
    out = ratio_sequence(track(range(13), [10] * 13, lidar))
    np.testing.assert_allclose(out, [0.5] * 4)


def test_track_without_reference_is_empty():
    assert len(ratio_sequence(track([0, 1], [10, 10], [NAN, NAN]))) == 0


def approach(sensor, cycles, gap=60.0, closing=10.0):
    return [sensor.measure(i / 10, gap - closing * i / 10, closing) for i in range(cycles)]


def test_filter_finds_distance_and_closing_speed_with_the_right_sign():
    m = approach(CameraSensor(np.ones(30)), 30)[-1]
    assert m.distance == pytest.approx(60 - 29, abs=0.3)
    assert m.closing == pytest.approx(10, abs=0.3)


def test_constant_scale_error_cancels_in_ttc():
    m = approach(CameraSensor(np.full(30, 1.2)), 30)[-1]
    assert m.distance == pytest.approx(31 * 1.2, abs=0.5)
    assert m.distance / m.closing == pytest.approx(3.1, abs=0.1)


def test_short_gaps_are_bridged_and_long_ones_are_not():
    seen = [m is not None for m in approach(CameraSensor(np.array([1.0] * 10 + [NAN] * 8 + [1.0] * 5)), 23)]
    assert seen == [True] * 15 + [False] * 3 + [True] * 5


def test_ratios_play_forwards_then_backwards():
    sensor = CameraSensor(np.array([1.0, 2.0, 3.0]))
    assert [float(sensor.ratios[i % len(sensor.ratios)]) for i in range(6)] == [1, 2, 3, 2, 1, 2]


def test_wilson_interval():
    assert wilson(5, 10) == pytest.approx((0.237, 0.763), abs=0.001)
    low, high = wilson(0, 72)
    assert low == pytest.approx(0) and 0.04 < high < 0.06  # not zero width


def test_bootstrap_counts_tracks_not_runs():
    # Two kinds of track, 20 identical runs each: 1000 runs, but only 50 independent samples.
    runs = np.repeat([[0.0], [1.0]], 25, axis=0) * np.ones((50, 20))
    mean, low, high = bootstrap_mean(runs)
    assert mean == 0.5
    assert high - low == pytest.approx(2 * 1.96 * 0.5 / np.sqrt(50), rel=0.1)
