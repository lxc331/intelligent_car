"""Keep the sandbox backend's local map copy in sync with ``app/savedMap``."""

from __future__ import annotations

import filecmp
import os
from pathlib import Path
from shutil import copy2, copytree
from tempfile import TemporaryDirectory

DATA_DIR = Path(__file__).resolve().parent / "data"
MAPS_PATH = DATA_DIR / "savedMap"
OVERVIEW_PROJECT = "sandbox_track_20261102/sandbox.json"
APP_DIR = DATA_DIR.parents[1] / "app"
APP_SAVED_MAP = APP_DIR / "savedMap"


def seed_local_data(*, maps: bool = True, source: Path | str | None = None) -> None:
    """Mirror ``app/savedMap`` into the sandbox data directory, replacing changed files only."""
    if not maps:
        return
    source_dir = Path(source) if source is not None else APP_SAVED_MAP
    if not source_dir.is_dir():
        return
    DATA_DIR.mkdir(parents=True, exist_ok=True)
    if not MAPS_PATH.exists():
        with TemporaryDirectory(dir=DATA_DIR, prefix="maps-") as work:
            staged = Path(work) / "savedMap"
            copytree(source_dir, staged)
            try:
                staged.rename(MAPS_PATH)
            except FileExistsError:
                pass
        return
    _sync_maps(source_dir, MAPS_PATH)


def _sync_maps(source: Path, destination: Path) -> None:
    for path in sorted(source.rglob("*")):
        if not path.is_file():
            continue
        target = destination / path.relative_to(source)
        if target.is_file() and filecmp.cmp(path, target, shallow=False):
            continue
        target.parent.mkdir(parents=True, exist_ok=True)
        with TemporaryDirectory(dir=str(target.parent), prefix="map-") as work:
            staged = Path(work) / path.name
            copy2(path, staged)
            os.replace(staged, target)
