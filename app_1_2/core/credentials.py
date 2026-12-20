"""Optional existing local credentials; never persisted by features or logged."""
from pathlib import Path
import re


def local_password():
    path = Path(__file__).resolve().parents[2] / "小车账号密码信息.txt"
    try:
        with open(path, encoding="utf-8-sig") as stream:
            match = re.search(r"密码\s*[：:]\s*([^\s（(]+)", stream.read())
        return match.group(1) if match else ""
    except OSError:
        return ""
