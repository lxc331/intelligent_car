"""Build a private, untracked deployment copy without touching public sources."""
import json
import re
import shutil
from pathlib import Path

root = Path(__file__).resolve().parent
private = root / ".local"
site = json.loads((private / "site.json").read_text())
keys = json.loads((root / "config/site.example.json").read_text())
for key in keys:
    pattern = r"[0-9]+" if key.startswith("SN") else r"[A-Za-z0-9_][A-Za-z0-9_.-]*"
    if not re.fullmatch(pattern, site.get(key, "")):
        raise SystemExit(f"请检查配置 {key}")
for field in ("SN", "HOST", "IP"):
    if site[field+"1"] == site[field+"2"]:
        raise SystemExit(f"两车 {field} 不能相同")
dest = private / "runtime"
dest.mkdir()
for name in ("robot", "interfaces", "console", "config", "maps", "routes"):
    shutil.copytree(root/name, dest/name, ignore=shutil.ignore_patterns("__pycache__", "*.pyc", ".local"))
for path in dest.rglob("*"):
    if path.suffix in (".py", ".sh"):
        data = path.read_text()
        path.write_text(re.sub(r"LOCAL_(\w+?)_HERE", lambda m: site[m[1]], data))
(dest / ".local").mkdir()
shutil.copyfile(private / "wheeltec-lab.ssh_config", dest / ".local/wheeltec-lab.ssh_config")
print(dest)
