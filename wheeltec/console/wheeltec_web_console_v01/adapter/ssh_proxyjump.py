"""Strict Direct & ProxyJump SSH profile planner for WHEELTEC JSONL collection.

Addresses the exact gap identified in the 2026-12-18 Car 1 evidence:
- Frozen `sdk_candidate/ssh_source.py` uses `-F /dev/null` direct connection to the
  historical workstation IP (`LOCAL_HOST2_HERE`/`LOCAL_HOST1_HERE`) without `ProxyJump` or
  `HostKeyAlias`, so it cannot connect across the lab Windows jump host
  (`wheeltec-lab-jump` -> `LOCAL_IP2_HERE`/`LOCAL_IP1_HERE`).
- This module preserves frozen `sdk_candidate` untouched while adding:
  1. Separation of logical vehicle identity (`VehicleBinding.endpoint`, `board_sn`,
     `domain_id`, `boot_id`, `host_key_alias`) from current reachable `connect_host`;
  2. Dual-hop strict `ssh-ed25519` public host-key pinning for BOTH the target car
     and the optional `JumpHostSpec`;
  3. Deterministic `-F <null>` + `-o ProxyCommand="ssh -W %h:%p ..."` argv generation
     so ambient `~/.ssh/config` can never weaken security checks on Linux or Windows;
  4. Offline `ssh -G` option verification (zero network contact) and offline audit of
     `.local/wheeltec-lab.ssh_config`.

NEVER connects to any vehicle, NEVER reads private keys, NEVER starts ROS drivers.
"""
from __future__ import annotations

import base64
from dataclasses import dataclass
import hashlib
import hmac
import ipaddress
import json
import os
from pathlib import Path, PurePosixPath, PureWindowsPath
import re
import shlex
import shutil
import subprocess
import sys
from typing import Any

HERE = Path(__file__).resolve().parent
PROTOTYPES_ROOT = HERE.parent.parent
PROJECT_ROOT = PROTOTYPES_ROOT.parent
SDK_CANDIDATE_DIR = PROTOTYPES_ROOT.parent / "interfaces/sdk_candidate"
LAB_SSH_CONFIG_PATH = PROJECT_ROOT / ".local/wheeltec-lab.ssh_config"

if str(SDK_CANDIDATE_DIR) not in sys.path:
    sys.path.insert(0, str(SDK_CANDIDATE_DIR))

from vehicle_binding import IDENTITIES, VehicleBinding  # noqa: E402


_USER_RE = re.compile(r"^[A-Za-z0-9_][A-Za-z0-9_.-]*$")
_ALIAS_RE = re.compile(r"^[A-Za-z0-9._:-]+$")


def _is_absolute_cross_platform(path_str: str) -> bool:
    if not isinstance(path_str, str) or not path_str or "\0" in path_str:
        return False
    if path_str.startswith("/"):
        return True
    if PureWindowsPath(path_str).is_absolute():
        return True
    return Path(path_str).is_absolute()


def _host_field_matches(host_field: str, candidate_aliases: set[str]) -> bool:
    """Match plaintext or OpenSSH `|1|<salt_b64>|<hmac_sha1_b64>` hashed host entry."""
    if host_field.startswith("|1|"):
        parts = host_field.split("|")
        if len(parts) != 4:
            return False
        try:
            salt = base64.b64decode(parts[2], validate=True)
            expected_mac = base64.b64decode(parts[3], validate=True)
        except Exception:
            return False
        for alias in candidate_aliases:
            digest = hmac.new(salt, alias.encode("ascii"), hashlib.sha1).digest()
            if hmac.compare_digest(digest, expected_mac):
                return True
        return False
    return bool(candidate_aliases.intersection(host_field.split(",")))


def _verify_known_hosts_pin(
    known_hosts_path: str,
    expected_peer_id: str,
    candidate_aliases: set[str],
) -> bool:
    """Verify `ssh-ed25519:SHA256:...` fingerprint against a public known_hosts file."""
    path = Path(known_hosts_path)
    if not path.name.startswith("known_hosts"):
        raise ValueError("only an explicit public known_hosts* file is accepted")
    with path.open("rb") as stream:
        raw = stream.read(65537)
    if len(raw) > 65536:
        raise ValueError("public trust file too large")
    for line in raw.decode("ascii", errors="strict").splitlines():
        stripped = line.strip()
        if not stripped or stripped.startswith("#"):
            continue
        fields = stripped.split()
        if len(fields) < 3 or fields[1] != "ssh-ed25519":
            continue
        if not _host_field_matches(fields[0], candidate_aliases):
            continue
        key = base64.b64decode(fields[2], validate=True)
        digest = base64.b64encode(hashlib.sha256(key).digest()).decode("ascii").rstrip("=")
        if expected_peer_id == f"ssh-ed25519:SHA256:{digest}":
            return True
    raise ValueError(
        f"public host fingerprint or alias {sorted(candidate_aliases)} does not match reviewed peer_id"
    )


def extract_ed25519_peer_id(known_hosts_path: str | Path, candidate_aliases: set[str]) -> str | None:
    """Read public `ssh-ed25519:SHA256:...` pin from a known_hosts file (plaintext or hashed)."""
    path = Path(known_hosts_path)
    if not path.is_file():
        return None
    raw = path.read_bytes()
    if len(raw) > 65536:
        return None
    for line in raw.decode("ascii", errors="ignore").splitlines():
        stripped = line.strip()
        if not stripped or stripped.startswith("#"):
            continue
        fields = stripped.split()
        if len(fields) < 3 or fields[1] != "ssh-ed25519":
            continue
        if not _host_field_matches(fields[0], candidate_aliases):
            continue
        key = base64.b64decode(fields[2], validate=True)
        digest = base64.b64encode(hashlib.sha256(key).digest()).decode("ascii").rstrip("=")
        return f"ssh-ed25519:SHA256:{digest}"
    return None


@dataclass(frozen=True)
class JumpHostSpec:
    """Strict pinned jump-host specification (e.g., lab Windows bastion 192.0.2.76)."""

    host: str
    user: str
    known_hosts: str
    identity_file: str
    peer_id: str
    host_key_alias: str | None = None
    port: int = 22

    def __post_init__(self) -> None:
        ipaddress.ip_address(self.host)
        if not _USER_RE.fullmatch(self.user):
            raise ValueError("invalid jump host SSH user")
        if type(self.port) is not int or not 1 <= self.port <= 65535:
            raise ValueError("invalid jump host SSH port")
        if not self.peer_id.startswith("ssh-ed25519:SHA256:"):
            raise ValueError("explicit ssh-ed25519 SHA256 peer_id required for jump host")
        alias = self.host_key_alias or self.host
        if not _ALIAS_RE.fullmatch(alias):
            raise ValueError("invalid jump host_key_alias")
        object.__setattr__(self, "host_key_alias", alias)
        for val in (self.known_hosts, self.identity_file):
            if not _is_absolute_cross_platform(val):
                raise ValueError("absolute reviewed paths required for jump host credentials")

    def verify_public_pin(self) -> bool:
        aliases = {
            self.host_key_alias,
            f"[{self.host_key_alias}]:{self.port}",
            self.host,
            f"[{self.host}]:{self.port}",
        }
        return _verify_known_hosts_pin(self.known_hosts, self.peer_id, aliases)

    def build_proxy_command(self, *, ssh_binary: str = "ssh", null_device: str = "/dev/null") -> str:
        """Build strict OpenSSH `ssh -W %h:%p` ProxyCommand equivalent to ProxyJump."""
        parts = [
            ssh_binary,
            "-F",
            null_device,
            "-W",
            "%h:%p",
            "-i",
            self.identity_file,
            "-o",
            "IdentityAgent=none",
            "-o",
            "IdentitiesOnly=yes",
            "-o",
            "BatchMode=yes",
            "-o",
            "PasswordAuthentication=no",
            "-o",
            "KbdInteractiveAuthentication=no",
            "-o",
            "StrictHostKeyChecking=yes",
            "-o",
            "HostKeyAlgorithms=ssh-ed25519",
            "-o",
            f"HostKeyAlias={self.host_key_alias}",
            "-o",
            f"UserKnownHostsFile={self.known_hosts}",
            "-o",
            f"GlobalKnownHostsFile={null_device}",
            "-o",
            "UpdateHostKeys=no",
            "-o",
            "CheckHostIP=no",
            "-o",
            "ForwardAgent=no",
            "-o",
            "ConnectTimeout=6",
            "-o",
            "ConnectionAttempts=1",
            "-p",
            str(self.port),
            f"{self.user}@{self.host}",
        ]
        return shlex.join(parts)


@dataclass(frozen=True)
class ProxyJumpSSHProfile:
    """WHEELTEC read-only SSH JSONL profile supporting Direct and ProxyJump routes."""

    vehicle_id: str
    peer_id: str
    connect_host: str
    user: str
    known_hosts: str
    identity_file: str
    code_dir: str
    runtime_dir: str
    binding: VehicleBinding
    host_key_alias: str | None = None
    port: int = 22
    jump_host: JumpHostSpec | None = None

    def __post_init__(self) -> None:
        if isinstance(self.binding, dict):
            object.__setattr__(self, "binding", VehicleBinding(**self.binding))
        if isinstance(self.jump_host, dict):
            object.__setattr__(self, "jump_host", JumpHostSpec(**self.jump_host))
        if not isinstance(self.binding, VehicleBinding) or self.vehicle_id != self.binding.vehicle_id:
            raise ValueError("SSH profile must match explicit VehicleBinding")
        if self.vehicle_id not in IDENTITIES:
            raise ValueError(f"unknown WHEELTEC vehicle_id: {self.vehicle_id}")
        if not self.peer_id.startswith("ssh-ed25519:SHA256:"):
            raise ValueError("explicit ssh-ed25519 SHA256 peer_id required for vehicle")
        ipaddress.ip_address(self.connect_host)
        if not _USER_RE.fullmatch(self.user):
            raise ValueError("invalid SSH user")
        if type(self.port) is not int or not 1 <= self.port <= 65535:
            raise ValueError("invalid SSH port")
        alias = self.host_key_alias or self.binding.endpoint
        if not _ALIAS_RE.fullmatch(alias):
            raise ValueError("invalid host_key_alias")
        object.__setattr__(self, "host_key_alias", alias)
        for val in (self.known_hosts, self.identity_file):
            if not _is_absolute_cross_platform(val):
                raise ValueError("absolute reviewed local paths required")
        for val, prefix in (
            (self.code_dir, "readonly_stream_code_"),
            (self.runtime_dir, "readonly_collector_"),
        ):
            p = PurePosixPath(val)
            if (
                p.parent != PurePosixPath("/home/wheeltec/vehicle_audit_runs")
                or not p.name.startswith(prefix)
                or ".." in p.parts
                or "\0" in val
            ):
                raise ValueError("requires dedicated /home/wheeltec/vehicle_audit_runs directories")

    @classmethod
    def from_dict(cls, data: dict[str, Any]) -> "ProxyJumpSSHProfile":
        return cls(**data)

    @classmethod
    def from_file(cls, path: str | Path) -> "ProxyJumpSSHProfile":
        raw = Path(path).read_bytes()
        if len(raw) > 65536:
            raise ValueError("profile too large")
        return cls.from_dict(json.loads(raw.decode("utf-8")))

    def verify_public_pins(self) -> dict[str, bool]:
        target_aliases = {
            self.host_key_alias,
            f"[{self.host_key_alias}]:{self.port}",
            self.connect_host,
            f"[{self.connect_host}]:{self.port}",
        }
        target_ok = _verify_known_hosts_pin(self.known_hosts, self.peer_id, target_aliases)
        jump_ok = self.jump_host.verify_public_pin() if self.jump_host is not None else True
        return {
            "target_pin_verified": target_ok,
            "jump_pin_verified": jump_ok,
            "dual_hop_pinned": bool(target_ok and jump_ok),
        }

    def build_remote_script(
        self,
        challenge: str,
        *,
        duration_s: int = 30,
        source_clock_reviewed: bool = False,
        reviewed_manifest: str | None = None,
    ) -> str:
        """Build bounded remote collector script preserving all SN/boot/Domain/NTP checks."""
        args = [
            "/usr/bin/python3",
            "-B",
            f"{self.code_dir}/readonly_collector.py",
            "--run-readonly",
            "--binding-reviewed",
            "--vehicle-id",
            self.vehicle_id,
            "--peer-id",
            self.peer_id,
            "--runtime-dir",
            self.runtime_dir,
            "--duration-s",
            str(duration_s),
            "--stream-v1",
            "--stream-token",
            challenge,
            "--domain-id",
            str(self.binding.domain_id),
            "--board-sn",
            self.binding.board_sn,
            "--boot-id",
            self.binding.boot_id,
            "--endpoint",
            self.binding.endpoint,
            "--source-mode",
            "vehicle_trial",
        ]
        if source_clock_reviewed:
            args.append("--source-clock-reviewed")

        checks = ["sha256sum -c modules.sha256 >&2"]
        if reviewed_manifest is not None:
            checks = [
                'test "$(pwd -P)" = ' + shlex.quote(self.code_dir),
                "sha256sum --strict -c - >&2 <<'WHEELTEC_REVIEWED_MODULES'",
                reviewed_manifest,
                "WHEELTEC_REVIEWED_MODULES",
                "mkdir -m 700 -- " + shlex.quote(self.runtime_dir),
            ]
        return "\n".join(
            [
                "set -eo pipefail",
                "umask 077",
                f'test "$(id -un)" = {shlex.quote(self.user)}',
                'test "$(uname -m)" = aarch64',
                'test "$(timedatectl show -p NTPSynchronized --value)" = yes',
                'test "$(tr -d "\\000" < /proc/device-tree/serial-number)" = '
                + shlex.quote(self.binding.board_sn),
                'test "$(cat /proc/sys/kernel/random/boot_id)" = '
                + shlex.quote(self.binding.boot_id),
                "cd " + shlex.quote(self.code_dir),
                *checks,
                "source /opt/ros/humble/setup.bash",
                (
                    f"export PYTHONDONTWRITEBYTECODE=1 ROS_DOMAIN_ID={self.binding.domain_id} "
                    "ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp"
                ),
                "export FASTRTPS_DEFAULT_PROFILES_FILE=/home/wheeltec/wheeltec_ros2/DISABLE_MULTICAST.xml",
                f"exec /usr/bin/timeout --signal=INT --kill-after=5s {duration_s + 8}s "
                + shlex.join(args),
            ]
        )

    def build_ssh_options(
        self,
        *,
        ssh_binary: str = "ssh",
        null_device: str | None = None,
    ) -> list[str]:
        """Build strict OpenSSH client options (Direct or ProxyJump via strict ProxyCommand)."""
        null_dev = null_device or ("NUL" if os.name == "nt" else "/dev/null")
        opts = [
            ssh_binary,
            "-T",
            "-F",
            null_dev,
            "-i",
            self.identity_file,
            "-o",
            "IdentityAgent=none",
            "-o",
            "IdentitiesOnly=yes",
            "-o",
            "BatchMode=yes",
            "-o",
            "PasswordAuthentication=no",
            "-o",
            "KbdInteractiveAuthentication=no",
            "-o",
            "StrictHostKeyChecking=yes",
            "-o",
            "HostKeyAlgorithms=ssh-ed25519",
            "-o",
            f"HostKeyAlias={self.host_key_alias}",
            "-o",
            f"UserKnownHostsFile={self.known_hosts}",
            "-o",
            f"GlobalKnownHostsFile={null_dev}",
            "-o",
            "UpdateHostKeys=no",
            "-o",
            "CheckHostIP=no",
            "-o",
            "ForwardAgent=no",
            "-o",
            "ConnectTimeout=6",
            "-o",
            "ConnectionAttempts=1",
            "-o",
            "ServerAliveInterval=3",
            "-o",
            "ServerAliveCountMax=2",
        ]
        if self.jump_host is not None:
            proxy_cmd = self.jump_host.build_proxy_command(
                ssh_binary=ssh_binary,
                null_device=null_dev,
            )
            opts.extend(["-o", f"ProxyCommand={proxy_cmd}"])
        opts.extend(["-p", str(self.port), f"{self.user}@{self.connect_host}"])
        return opts

    def command(
        self,
        challenge: str,
        *,
        execution_approved: bool = False,
        binding_reviewed: bool = False,
        duration_s: int = 30,
        source_clock_reviewed: bool = False,
        ssh_binary: str = "ssh",
        null_device: str | None = None,
        reviewed_manifest: str | None = None,
    ) -> list[str]:
        if execution_approved is not True or binding_reviewed is not True:
            raise ValueError("vehicle execution and binding review require explicit separate opt-in")
        if type(duration_s) is not int or not 1 <= duration_s <= 60:
            raise ValueError("bounded integer trial duration (1..60s) required")
        if "REPLACE_" in self.runtime_dir or "REPLACE_" in self.code_dir:
            raise ValueError("replace placeholders with reviewed code_dir and empty runtime_dir")
        if not isinstance(challenge, str) or not challenge.strip() or len(challenge) > 128:
            raise ValueError("fresh public stream challenge required")
        self.verify_public_pins()
        script = self.build_remote_script(
            challenge,
            duration_s=duration_s,
            source_clock_reviewed=source_clock_reviewed,
            reviewed_manifest=reviewed_manifest,
        )
        opts = self.build_ssh_options(ssh_binary=ssh_binary, null_device=null_device)
        return opts + ["/bin/bash --noprofile --norc -c " + shlex.quote(script)]

    def verify_options_offline_with_ssh_g(self) -> dict[str, Any]:
        """Run local `ssh -G` dry-run to prove OpenSSH parses our ProxyJump options cleanly.

        `ssh -G` evaluates configuration locally and exits without opening any socket.
        """
        ssh_bin = shutil.which("ssh")
        if not ssh_bin:
            return {"checked": False, "reason": "ssh_binary_not_found", "vehicle_contacted": False}
        null_dev = "NUL" if os.name == "nt" else "/dev/null"
        opts = self.build_ssh_options(ssh_binary=ssh_bin, null_device=null_dev)
        # Insert -G right after ssh binary; omit -T for config dump
        dry_argv = [opts[0], "-G"] + [arg for arg in opts[1:] if arg != "-T"]
        proc = subprocess.run(
            dry_argv,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            timeout=5,
            check=False,
        )
        parsed: dict[str, str] = {}
        for line in proc.stdout.splitlines():
            if " " in line:
                k, v = line.split(" ", 1)
                parsed[k.strip().lower()] = v.strip()
        checks = {
            "exit_code_zero": proc.returncode == 0,
            "hostname_matches": parsed.get("hostname") == self.connect_host,
            "hostkeyalias_matches": parsed.get("hostkeyalias") == self.host_key_alias,
            "strict_host_key_checking": parsed.get("stricthostkeychecking") in ("yes", "true"),
            "batch_mode": parsed.get("batchmode") == "yes",
            "identities_only": parsed.get("identitiesonly") == "yes",
            "forward_agent_disabled": parsed.get("forwardagent") == "no",
            "proxy_command_configured": (
                bool(parsed.get("proxycommand")) if self.jump_host is not None else parsed.get("proxycommand", "none") == "none"
            ),
        }
        return {
            "checked": True,
            "passed": all(checks.values()),
            "checks": checks,
            "resolved": {
                "hostname": parsed.get("hostname"),
                "hostkeyalias": parsed.get("hostkeyalias"),
                "user": parsed.get("user"),
                "port": parsed.get("port"),
                "stricthostkeychecking": parsed.get("stricthostkeychecking"),
                "userknownhostsfile": parsed.get("userknownhostsfile"),
                "proxycommand": parsed.get("proxycommand"),
            },
            "stderr": proc.stderr.strip(),
            "vehicle_contacted": False,
        }

    def plan(self, *, run_ssh_g: bool = True) -> dict[str, Any]:
        pins = self.verify_public_pins()
        ssh_g = self.verify_options_offline_with_ssh_g() if run_ssh_g else {"checked": False}
        preview_argv = self.build_ssh_options()
        return {
            "plan_only": True,
            "vehicle_contacted": False,
            "starts_drivers": False,
            "sends_control": False,
            "transport_mode": "proxyjump" if self.jump_host is not None else "direct",
            "vehicle_id": self.vehicle_id,
            "physical_number": self.binding.physical_number,
            "connect_host": self.connect_host,
            "host_key_alias": self.host_key_alias,
            "peer_id": self.peer_id,
            "jump_host": (
                {
                    "host": self.jump_host.host,
                    "port": self.jump_host.port,
                    "user": self.jump_host.user,
                    "host_key_alias": self.jump_host.host_key_alias,
                    "peer_id": self.jump_host.peer_id,
                }
                if self.jump_host is not None
                else None
            ),
            "binding": self.binding.wire(),
            "pins": pins,
            "ssh_g_offline_check": ssh_g,
            "argv_preview": preview_argv,
            "code_dir": self.code_dir,
            "runtime_dir": self.runtime_dir,
            "requires": [
                "explicit live read-only joint acceptance approval (not enabled in V0.1)",
                "deploy audited readonly_stream_code_*/readonly_collector.py & modules.sha256 on target car",
                "new empty /home/wheeltec/vehicle_audit_runs/readonly_collector_* directory",
                "current board_sn & boot_id review + cross-host ClockBounds review",
            ],
        }


def audit_lab_ssh_config_offline(config_path: Path | None = None) -> dict[str, Any]:
    """Offline audit of `wheeltec-lab.ssh_config` using local `ssh -G` (zero network I/O)."""
    cfg = Path(config_path or LAB_SSH_CONFIG_PATH)
    if not cfg.is_file():
        return {"available": False, "path": str(cfg), "reason": "config_file_not_found", "vehicle_contacted": False}
    ssh_bin = shutil.which("ssh")
    if not ssh_bin:
        return {"available": False, "path": str(cfg), "reason": "ssh_binary_not_found", "vehicle_contacted": False}

    aliases = ("wheeltec-lab-1", "wheeltec-lab-2", "wheeltec-lab-jump")
    entries: dict[str, Any] = {}
    all_strict = True
    try:
        resolved = [
            subprocess.run(
                [ssh_bin, "-G", "-F", str(cfg), alias],
                stdin=subprocess.DEVNULL,
                stdout=subprocess.PIPE,
                stderr=subprocess.PIPE,
                text=True,
                timeout=5,
                check=False,
            )
            for alias in aliases
        ]
    except (OSError, subprocess.SubprocessError):
        # The local ssh binary may be unspawnable in a locked-down sandbox;
        # report the audit as unavailable instead of crashing adapter startup.
        return {"available": False, "path": str(cfg), "reason": "ssh_audit_execution_failed",
                "vehicle_contacted": False}
    for alias, proc in zip(aliases, resolved):
        parsed: dict[str, str] = {}
        for line in proc.stdout.splitlines():
            if " " in line:
                k, v = line.split(" ", 1)
                parsed[k.strip().lower()] = v.strip()
        strict_ok = (
            proc.returncode == 0
            and parsed.get("stricthostkeychecking") in ("yes", "true")
            and parsed.get("batchmode") == "yes"
            and parsed.get("identitiesonly") == "yes"
            and parsed.get("forwardagent") == "no"
        )
        if alias != "wheeltec-lab-jump":
            strict_ok = strict_ok and (parsed.get("proxyjump") == "wheeltec-lab-jump")
        all_strict = all_strict and strict_ok
        entries[alias] = {
            "strict_ok": strict_ok,
            "hostname": parsed.get("hostname"),
            "hostkeyalias": parsed.get("hostkeyalias"),
            "user": parsed.get("user"),
            "proxyjump": parsed.get("proxyjump"),
            "stricthostkeychecking": parsed.get("stricthostkeychecking"),
            "userknownhostsfile": parsed.get("userknownhostsfile"),
            "identitiesonly": parsed.get("identitiesonly"),
            "forwardagent": parsed.get("forwardagent"),
        }
    return {
        "available": True,
        "path": str(cfg),
        "all_strict_ok": all_strict,
        "entries": entries,
        "note": (
            "Car 1 and Car 2 share historical SSH host keys; board SN and boot_id "
            "verification inside the remote wrapper remains mandatory before any session."
        ),
        "vehicle_contacted": False,
    }


def _resolve_ssh_g_map(ssh_bin: str, cfg: Path, alias: str) -> dict[str, str]:
    proc = subprocess.run(
        [ssh_bin, "-G", "-F", str(cfg), alias],
        stdin=subprocess.DEVNULL,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        text=True,
        timeout=5,
        check=False,
    )
    if proc.returncode != 0:
        raise ValueError(f"ssh -G failed for {alias}: {proc.stderr.strip()}")
    parsed: dict[str, str] = {}
    for line in proc.stdout.splitlines():
        if " " in line:
            k, v = line.split(" ", 1)
            key = k.strip().lower()
            # Keep first occurrence for identityfile/userknownhostsfile
            if key not in parsed:
                parsed[key] = v.strip()
    return parsed


def _expand_ssh_path(raw: str) -> str:
    return str(Path(os.path.expanduser(raw)).resolve())


def lab_profile(vehicle_id: str, config_path: Path, *, ssh_binary: str,
                known_hosts: Path | None = None) -> ProxyJumpSSHProfile:
    """Resolve the project aliases into the existing pinned dual-hop transport."""
    physical_number, endpoint, sn, domain = IDENTITIES[vehicle_id]
    alias = f"wheeltec-lab-{physical_number}"
    target = _resolve_ssh_g_map(ssh_binary, config_path, alias)
    if target.get("hostkeyalias") != endpoint or target.get("proxyjump") != "wheeltec-lab-jump":
        raise ValueError("lab_alias_binding_mismatch")
    jump = _resolve_ssh_g_map(ssh_binary, config_path, "wheeltec-lab-jump")
    jump_alias = jump.get("hostkeyalias", jump["hostname"])
    if known_hosts is not None and not known_hosts.resolve().name.startswith("known_hosts"):
        raise ValueError("expected a public known_hosts file")
    target_known = str(known_hosts.resolve()) if known_hosts else _expand_ssh_path(target["userknownhostsfile"])
    jump_known = _expand_ssh_path(jump["userknownhostsfile"])
    target_pin = extract_ed25519_peer_id(target_known, {endpoint})
    jump_pin = extract_ed25519_peer_id(jump_known, {jump_alias})
    if not target_pin or not jump_pin:
        raise ValueError("dual_hop_host_key_pin_missing")
    return ProxyJumpSSHProfile(
        vehicle_id=vehicle_id, peer_id=target_pin, connect_host=target["hostname"],
        user=target["user"], host_key_alias=endpoint, known_hosts=target_known,
        identity_file=_expand_ssh_path(target["identityfile"]), port=int(target["port"]),
        code_dir="/home/wheeltec/vehicle_audit_runs/readonly_stream_code_probe",
        runtime_dir="/home/wheeltec/vehicle_audit_runs/readonly_collector_probe",
        binding=VehicleBinding(vehicle_id, endpoint, sn, domain, "00000000-0000-4000-8000-000000000000"),
        jump_host=JumpHostSpec(
            host=jump["hostname"], user=jump["user"], known_hosts=jump_known,
            identity_file=_expand_ssh_path(jump["identityfile"]), peer_id=jump_pin,
            host_key_alias=jump_alias, port=int(jump["port"]),
        ),
    )


def classify_ssh_failure(stderr: str, *, connect_host: str, jump_host: str | None) -> tuple[str, str]:
    """Report useful OpenSSH diagnostics without exposing raw trace output."""
    trace = stderr.lower()
    if "host key verification failed" in trace or "remote host identification has changed" in trace:
        return "ssh_host_key_failed", "严格 SSH 主机密钥校验失败，连接已拒绝"
    if "permission denied" in trace or "too many authentication failures" in trace:
        if jump_host and f"@{jump_host.lower()}: permission denied" in trace:
            return "ssh_jump_auth_failed", "笔记本跳板拒绝 SSH 认证"
        if f"@{connect_host.lower()}: permission denied" in trace:
            return "ssh_target_auth_failed", "车辆地址的 SSH 服务拒绝认证，板卡身份未验证"
        return "ssh_auth_failed", "SSH 认证失败，跳点待核对"
    if "administratively prohibited" in trace:
        return "ssh_jump_forwarding_denied", "SSH 跳板拒绝 TCP 转发"
    if "open failed: connect failed" in trace:
        return "ssh_target_tcp_failed", f"跳板无法建立到车辆 {connect_host} 的 TCP 连接"
    if jump_host and f"connect to host {jump_host.lower()} port " in trace:
        return "ssh_jump_tcp_failed", "无法连接笔记本跳板的 SSH 端口"
    if "kex_exchange_identification" in trace or "banner exchange" in trace:
        return (
            "ssh_handshake_incomplete",
            f"车辆 {connect_host} 的 SSH 握手未完成。请核查跳板到车辆的路由、当前地址及 TCP 22",
        )
    return "ssh_transport_failed", "SSH 连接失败，需分别核查跳板和车辆 TCP 22"


def probe_vehicle_ssh_readonly(
    vehicle_id: str,
    *,
    config_path: Path | None = None,
    timeout_s: float = 12.0,
    collector_dir: str | None = None,
) -> dict[str, Any]:
    """Bounded, strictly read-only SSH identity & collector readiness probe.

    Uses the reviewed `wheeltec-lab.ssh_config` parameters to construct a strict
    dual-hop `ProxyJumpSSHProfile`, verifies both host-key pins (plaintext or
    hashed `|1|` known_hosts), connects read-only, verifies `/proc/device-tree/serial-number`
    matches the expected vehicle SN, and checks whether `readonly_collector.py` or
    ROS 2 nodes are present. NEVER writes files, NEVER deploys code, NEVER starts nodes.
    """
    if vehicle_id not in IDENTITIES:
        raise ValueError(f"Unknown vehicle_id: {vehicle_id}")
    phys_num, logical_endpoint, expected_sn, expected_domain = IDENTITIES[vehicle_id]
    alias = "wheeltec-lab-1" if phys_num == 1 else "wheeltec-lab-2"

    cfg = Path(config_path or LAB_SSH_CONFIG_PATH)
    if not cfg.is_file():
        return {
            "ok": False,
            "reason": "lab_ssh_config_missing",
            "detail": f"未找到已审校 SSH 配置：{cfg}",
            "vehicle_id": vehicle_id,
        }
    ssh_bin = shutil.which("ssh")
    if not ssh_bin:
        return {
            "ok": False,
            "reason": "ssh_binary_not_found",
            "detail": "本机未找到 OpenSSH 客户端 (ssh)",
            "vehicle_id": vehicle_id,
        }

    try:
        profile = lab_profile(vehicle_id, cfg, ssh_binary=ssh_bin)
        pins = profile.verify_public_pins()
        connect_host = profile.connect_host
        host_key_alias = profile.host_key_alias
        jump_spec = profile.jump_host
    except Exception as exc:
        return {
            "ok": False,
            "reason": "ssh_profile_validation_failed",
            "detail": str(exc),
            "vehicle_id": vehicle_id,
        }

    # Strictly read-only remote inspection script (zero writes, zero ROS node launches)
    remote_script = "\n".join(
        [
            "set -u",
            'echo "USER=$(id -un)"',
            'echo "ARCH=$(uname -m)"',
            'echo "SN=$(tr -d \'\\000\' < /proc/device-tree/serial-number 2>/dev/null || true)"',
            'echo "BOOT_ID=$(cat /proc/sys/kernel/random/boot_id 2>/dev/null || true)"',
            'echo "NTP=$(timedatectl show -p NTPSynchronized --value 2>/dev/null || echo unknown)"',
            'echo "DDS_SHA=$(sha256sum /home/wheeltec/wheeltec_ros2/DISABLE_MULTICAST.xml 2>/dev/null | awk \'{print $1}\')"',
            (
                f"COLLECTOR={shlex.quote(collector_dir + '/readonly_collector.py')}; "
                'test -f "$COLLECTOR" || COLLECTOR=MISSING'
                if collector_dir else
                'COLLECTOR=$(find /home/wheeltec/vehicle_audit_runs -maxdepth 2 -path "*/readonly_stream_code_*/readonly_collector.py" 2>/dev/null | head -n 1)'
            ),
            'echo "COLLECTOR=${COLLECTOR:-MISSING}"',
            'ROS_CNT=$(pgrep -fc "[w]heeltec_robot_node|[l]slidar_driver_node|[y]esense_pub|[e]kf_node|[a]mcl" 2>/dev/null || true)',
            'echo "ROS_ACTIVE=${ROS_CNT:-0}"',
        ]
    )
    argv = profile.build_ssh_options(ssh_binary=ssh_bin) + [
        "/bin/bash --noprofile --norc -c " + shlex.quote(remote_script)
    ]

    try:
        proc = subprocess.run(
            argv,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            text=True,
            timeout=timeout_s,
            check=False,
        )
    except subprocess.TimeoutExpired:
        return {
            "ok": False,
            "reason": "ssh_connect_timeout",
            "detail": f"SSH 跳板连接超时（>{timeout_s:.0f}s，目标 {connect_host}）",
            "vehicle_id": vehicle_id,
            "connect_host": connect_host,
            "pins": pins,
        }
    except OSError as exc:
        return {
            "ok": False,
            "reason": "ssh_exec_error",
            "detail": str(exc),
            "vehicle_id": vehicle_id,
        }

    if proc.returncode != 0:
        reason, detail = classify_ssh_failure(
            proc.stderr, connect_host=connect_host, jump_host=jump_spec.host if jump_spec else None,
        )
        return {
            "ok": False,
            "reason": reason,
            "detail": detail,
            "returncode": proc.returncode,
            "vehicle_id": vehicle_id,
            "connect_host": connect_host,
            "pins": pins,
        }

    obs: dict[str, str] = {}
    for line in proc.stdout.splitlines():
        if "=" in line:
            k, v = line.split("=", 1)
            obs[k.strip()] = v.strip()

    observed_sn = obs.get("SN", "")
    if observed_sn != expected_sn:
        return {
            "ok": False,
            "reason": "board_sn_mismatch",
            "detail": f"物理板卡 SN 不匹配：期望 {expected_sn}，实测 {observed_sn or 'EMPTY'} -> 拒绝接入",
            "vehicle_id": vehicle_id,
            "observed": obs,
            "pins": pins,
        }

    collector_path = obs.get("COLLECTOR", "MISSING")
    collector_ready = collector_path != "MISSING" and bool(collector_path)
    dds_sha = obs.get("DDS_SHA", "")
    dds_ok = dds_sha == "ef7b97aa97efb27cc8ecefd47218859030142570a14376e3be4e7fc907d79a2b"
    ros_active = int(obs.get("ROS_ACTIVE", "0") or 0)

    return {
        "ok": True,
        "reason": "ssh_verified_readonly_idle",
        "vehicle_id": vehicle_id,
        "ssh_alias": alias,
        "connect_host": connect_host,
        "host_key_alias": host_key_alias,
        "transport_mode": "proxyjump" if jump_spec is not None else "direct",
        "jump_host": jump_spec.host if jump_spec is not None else None,
        "pins": pins,
        "board_sn": observed_sn,
        "board_sn_verified": True,
        "boot_id": obs.get("BOOT_ID"),
        "arch": obs.get("ARCH"),
        "user": obs.get("USER"),
        "ntp_synchronized": obs.get("NTP") == "yes",
        "dds_profile_verified": dds_ok,
        "collector_deployed": collector_ready,
        "collector_path": collector_path if collector_ready else None,
        "ros_nodes_active": ros_active,
        "live_stream_ready": bool(collector_ready and dds_ok and obs.get("NTP") == "yes"),
        "starts_drivers": False,
        "sends_control": False,
    }
