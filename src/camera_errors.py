"""Turn Project 1's tracks into sequences of camera / LiDAR ratios."""
from pathlib import Path

import numpy as np
import pandas as pd

VEHICLES = ["car", "truck", "bus"]
MIN_FRAMES = 30        # 3 s
MAX_REFERENCE_GAP = 5  # frames


def ratio_sequence(track):
    """One track as ratios per frame. NaN means the camera did not see the car.

    A frame with a camera distance but no LiDAR has an unknown error, so it is
    interpolated. At long gaps in the reference, the track is split and the longest
    part is returned.
    """
    track = track.sort_values("frame")
    ratio = (track.camera_m / track.lidar_m).to_numpy()
    frame = track.frame.to_numpy()
    seen = set(frame)
    known = ~np.isnan(ratio)
    ratio, frame = ratio[known], frame[known]
    if len(frame) == 0:
        return np.array([])

    # Frames between two references where the camera saw the car but LiDAR did not.
    unknown = [sum(f in seen for f in range(a + 1, b)) for a, b in zip(frame, frame[1:])]
    cuts = [i + 1 for i, n in enumerate(unknown) if n > MAX_REFERENCE_GAP]
    parts = np.split(np.arange(len(frame)), cuts)
    part = max(parts, key=lambda p: frame[p[-1]] - frame[p[0]])

    frames = np.arange(frame[part[0]], frame[part[-1]] + 1)
    out = np.interp(frames, frame[part], ratio[part])
    out[[f not in seen for f in frames]] = np.nan
    return out


def load_sequences(folder="data"):
    """{(drive, track id): ratios} for every vehicle track that is long enough."""
    sequences = {}
    for path in sorted(Path(folder).glob("tracks_*.csv")):
        table = pd.read_csv(path)
        table = table[table["class"].isin(VEHICLES)]
        for track_id, track in table.groupby("id"):
            ratios = ratio_sequence(track)
            if len(ratios) >= MIN_FRAMES:
                sequences[path.stem.removeprefix("tracks_"), track_id] = ratios
    return sequences
