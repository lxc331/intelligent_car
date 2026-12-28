"""Linear speed policy for desktop teleoperation and Nav2 (also uploaded)."""
import math


MIN_DRIVE_SPEED = .02
EXTRA_DRIVE_SPEEDS = (.20, .25, .30, .35)
MAX_DRIVE_SPEED = EXTRA_DRIVE_SPEEDS[-1]


def drive_presets(existing):
    """Keep user-defined shortcuts and append only missing high-speed ones."""
    return tuple(dict.fromkeys((*map(float, existing), *EXTRA_DRIVE_SPEEDS)))


def navigation_speed(value):
    speed = float(value)
    if not math.isfinite(speed) or not MIN_DRIVE_SPEED <= speed <= MAX_DRIVE_SPEED:
        raise ValueError(f'导航速度需在 {MIN_DRIVE_SPEED:.2f}–{MAX_DRIVE_SPEED:.2f} m/s')
    return speed
