"""How a run ended. Anything other than OK must be shown, never hidden."""

from __future__ import annotations

from enum import Enum

import numpy as np
from scipy.signal import find_peaks

from path_tracking_lab.paths import Array


class Status(str, Enum):
    OK = "ok"
    OSCILLATING = "oscillating"  # finished, but weaving without settling
    OFF_PATH = "off_path"  # drove past the end of the path, but not close to it
    TIMEOUT = "timeout"  # never reached the end of the path
    DIVERGED = "diverged"  # too far from the path, or a non-finite command


def is_oscillating(t: Array, error: Array, steering_time: float, min_swing: float = 0.1) -> bool:
    """Detect a weave in lateral error that is not dying out.

    An unstable loop does not always run away: saturation can hold it in a
    steady weave that a simple error threshold misses. This takes the turning
    points of the error and compares the last four swings, left-to-right and
    right-to-left. They count as a weave if each is at least `min_swing` metres
    and the last is at least 80% of the first.

    Bends also make the error rise and fall, but slowly. Only swings shorter
    than five times `steering_time` (tau + Td) count, and the weave must still be
    going at the end of the run. This is a rule of thumb,
    not a proof of instability.
    """
    peaks, _ = find_peaks(error, prominence=min_swing)
    dips, _ = find_peaks(-error, prominence=min_swing)
    turns = np.sort(np.concatenate([peaks, dips]))[-5:]
    longest = 5 * steering_time
    if len(turns) < 5 or np.diff(t[turns]).max() > longest or t[-1] - t[turns[-1]] > longest:
        return False
    swings = np.abs(np.diff(error[turns]))
    return bool(swings.min() >= min_swing and swings[-1] >= 0.8 * swings[0])
