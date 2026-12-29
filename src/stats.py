"""Confidence intervals. One camera track is one independent sample."""
import numpy as np


def wilson(successes, n, z=1.96):
    """95% interval for a rate. Unlike the simple formula, it still works at 0% and 100%."""
    p = successes / n
    centre = (p + z**2 / (2 * n)) / (1 + z**2 / n)
    half = z * np.sqrt(p * (1 - p) / n + z**2 / (4 * n**2)) / (1 + z**2 / n)
    return max(centre - half, 0.0), min(centre + half, 1.0)


def bootstrap_mean(per_track, repeats=5000, seed=0):
    """Mean and 95% interval, drawing whole tracks (one row or value per track) again."""
    values = np.asarray(per_track, dtype=float)
    if values.ndim > 1:
        values = values.mean(axis=1)
    rng = np.random.default_rng(seed)
    means = values[rng.integers(0, len(values), (repeats, len(values)))].mean(axis=1)
    return values.mean(), *np.percentile(means, [2.5, 97.5])
