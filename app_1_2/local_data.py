"""Seed independent runtime data from the existing laboratory application."""

from pathlib import Path
from shutil import copytree
from tempfile import TemporaryDirectory

DATA_DIR = Path(__file__).resolve().parent / "data"
SETTINGS_PATH = DATA_DIR / "settings.json"
MAPS_PATH = DATA_DIR / "savedMap"
KNOWN_HOSTS_PATH = DATA_DIR / "ssh_known_hosts"
OVERVIEW_PROJECT = "sandbox_track_20261102/sandbox.json"
EXPERIMENT_DIR = DATA_DIR.parents[1] / "app"


def seed_local_data(*, settings: bool, maps: bool, known_hosts: bool = False) -> None:
    """Copy initial data only when the backend has no independent copy."""
    DATA_DIR.mkdir(parents=True, exist_ok=True)
    files = []
    if settings:
        files.append((EXPERIMENT_DIR / "config" / "settings.json", SETTINGS_PATH))
    if known_hosts:
        files.append((EXPERIMENT_DIR / "config" / "ssh_known_hosts", KNOWN_HOSTS_PATH))
    for source, destination in files:
        if destination.exists() or not source.is_file():
            continue
        payload = source.read_bytes()
        try:
            handle = destination.open("xb")
        except FileExistsError:
            continue
        try:
            with handle:
                handle.write(payload)
        except OSError:
            destination.unlink(missing_ok=True)
            raise

    source_maps = EXPERIMENT_DIR / "savedMap"
    if maps and not MAPS_PATH.exists() and source_maps.is_dir():
        with TemporaryDirectory(dir=DATA_DIR, prefix="maps-") as work:
            staged = Path(work) / "savedMap"
            copytree(source_maps, staged)
            try:
                staged.rename(MAPS_PATH)
            except FileExistsError:
                pass
