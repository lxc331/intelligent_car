"""Seed runtime data from the existing laboratory application.

settings.json 与 ssh_known_hosts 只在后端还没有副本时复制一次，避免覆盖本机配置；
savedMap 则按文件内容与 ``app/savedMap`` 保持同步，这样仓库里的路网更新后大屏能直接用到最新版本。
"""

import filecmp
import os
from pathlib import Path
from shutil import copy2, copytree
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
    if maps and source_maps.is_dir():
        if not MAPS_PATH.exists():
            with TemporaryDirectory(dir=DATA_DIR, prefix="maps-") as work:
                staged = Path(work) / "savedMap"
                copytree(source_maps, staged)
                try:
                    staged.rename(MAPS_PATH)
                except FileExistsError:
                    pass
        else:
            _sync_maps(source_maps, MAPS_PATH)


def _sync_maps(source: Path, destination: Path) -> None:
    """把仓库里 app/savedMap 的内容镜像到后端地图目录，只替换有变化的文件。"""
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
