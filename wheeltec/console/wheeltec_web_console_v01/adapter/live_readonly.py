"""Prepare one reviewed Car 1 collector session through the lab SSH aliases."""
from __future__ import annotations

from dataclasses import dataclass, replace
import hashlib
import re
import shlex
import shutil
import subprocess
import time
from typing import Callable
from uuid import uuid4

from .ssh_proxyjump import (
    LAB_SSH_CONFIG_PATH,
    SDK_CANDIDATE_DIR,
    ProxyJumpSSHProfile,
    classify_ssh_failure,
    lab_profile,
)
from readonly_stream import ClockBounds


CAR1 = "wheeltec-02"
DURATION_S = 30
APPROVED_CODE_DIR = re.compile(r"/home/wheeltec/vehicle_audit_runs/readonly_stream_code_[A-Za-z0-9_-]+")
COLLECTOR_MODULES = (
    "readonly_collector.py", "readonly_state.py", "ros_probe.py", "message_mapper.py",
    "source_clock.py", "readonly_stream.py", "vehicle_binding.py",
)
CLOCK_MARGIN_NS = 50_000_000
MAX_CLOCK_PROBE_NS = 1_250_000_000
MAX_CLOCK_PROBE_ATTEMPTS = 3
CLOCK_PROBE_RETRY_DELAY_S = 0.12

_NON_RETRYABLE_SSH_REASONS = frozenset({
    "ssh_host_key_failed",
    "ssh_jump_auth_failed",
    "ssh_target_auth_failed",
    "ssh_auth_failed",
    "ssh_jump_forwarding_denied",
})


class LivePreflightError(ValueError):
    """Structured fail-closed preflight rejection preserving root-cause code & attempt count."""

    def __init__(
        self,
        code: str,
        detail: str,
        *,
        attempts: int = 1,
        last_rtt_ms: float | None = None,
    ) -> None:
        super().__init__(detail)
        self.code = code
        self.detail = detail
        self.attempts = attempts
        self.last_rtt_ms = last_rtt_ms


@dataclass(frozen=True)
class LiveCollector:
    profile: ProxyJumpSSHProfile
    clock_bounds: ClockBounds
    manifest: str
    ssh_binary: str
    probe_attempts: int = 1
    probe_rtt_ms: float | None = None

    def command(self, generation: str) -> list[str]:
        return self.profile.command(
            generation, execution_approved=True, binding_reviewed=True,
            duration_s=DURATION_S, source_clock_reviewed=True,
            ssh_binary=self.ssh_binary, reviewed_manifest=self.manifest,
        )


def _parse_preflight_kv(stdout_bytes: bytes) -> dict[str, str]:
    parsed: dict[str, str] = {}
    text = stdout_bytes.decode("ascii", errors="replace")
    for raw_line in text.splitlines():
        line = raw_line.strip()
        if "=" in line:
            k, v = line.split("=", 1)
            parsed[k.strip()] = v.strip()
    return parsed


def prepare_car1_collector(
    code_dir: str,
    *,
    max_attempts: int = MAX_CLOCK_PROBE_ATTEMPTS,
    run_cmd: Callable[..., subprocess.CompletedProcess[bytes]] = subprocess.run,
    sleep_fn: Callable[[float], None] = time.sleep,
    ssh_binary_override: str | None = None,
    profile_override: ProxyJumpSSHProfile | None = None,
) -> LiveCollector:
    if not APPROVED_CODE_DIR.fullmatch(code_dir):
        raise LivePreflightError("preflight_code_dir_unapproved", "采集器目录须位于已授权的车端独立审计路径")
    ssh_binary = ssh_binary_override or shutil.which("ssh")
    if not ssh_binary:
        raise LivePreflightError("ssh_binary_not_found", "本机未找到 OpenSSH 客户端")
    profile = profile_override or lab_profile(CAR1, LAB_SSH_CONFIG_PATH, ssh_binary=ssh_binary)
    profile.verify_public_pins()

    # Only this read-only identity/time probe runs before the collector. It opens no ROS context
    # and writes zero files. Reading `date +%s%N` last minimizes post-read teardown jitter.
    collector_file = shlex.quote(code_dir + "/readonly_collector.py")
    script = "\n".join([
        "set -u",
        'echo "SN=$(tr -d \'\\000\' </proc/device-tree/serial-number 2>/dev/null || true)"',
        'echo "NTP=$(timedatectl show -p NTPSynchronized --value 2>/dev/null || echo unknown)"',
        f'if test -f {collector_file}; then echo "COLLECTOR=ok"; else echo "COLLECTOR=missing"; fi',
        'echo "BOOT_ID=$(cat /proc/sys/kernel/random/boot_id 2>/dev/null || true)"',
        'echo "WALL_NS=$(date +%s%N 2>/dev/null || true)"',
    ])
    argv = profile.build_ssh_options(ssh_binary=ssh_binary) + [
        "/bin/bash --noprofile --norc -c " + shlex.quote(script),
    ]
    jump_host = profile.jump_host.host if profile.jump_host is not None else None
    attempts_cap = max(1, min(5, int(max_attempts)))

    last_code = "live_preflight_failed"
    last_detail = "实时入口预检失败"
    last_rtt_ms: float | None = None

    for attempt in range(1, attempts_cap + 1):
        before_mono, before_wall = time.monotonic_ns(), time.time_ns()
        try:
            result = run_cmd(
                argv,
                stdin=subprocess.DEVNULL,
                capture_output=True,
                timeout=12,
                check=False,
            )
        except subprocess.TimeoutExpired as exc:
            last_code = "ssh_connect_timeout"
            last_detail = f"实时入口 SSH 预检超时（第 {attempt}/{attempts_cap} 次，>12s）"
            if attempt < attempts_cap:
                sleep_fn(CLOCK_PROBE_RETRY_DELAY_S)
                continue
            raise LivePreflightError(last_code, last_detail, attempts=attempt) from exc
        after_wall, after_mono = time.time_ns(), time.monotonic_ns()
        mono_span = after_mono - before_mono
        wall_span = after_wall - before_wall
        last_rtt_ms = round(max(0, mono_span) / 1_000_000.0, 1)

        if result.returncode != 0:
            stderr_txt = (result.stderr or b"").decode("utf-8", errors="replace")
            ssh_code, ssh_detail = classify_ssh_failure(
                stderr_txt,
                connect_host=profile.connect_host,
                jump_host=jump_host,
            )
            last_code = ssh_code
            last_detail = f"{ssh_detail}（预检第 {attempt}/{attempts_cap} 次）"
            if ssh_code in _NON_RETRYABLE_SSH_REASONS or attempt >= attempts_cap:
                raise LivePreflightError(
                    last_code,
                    last_detail,
                    attempts=attempt,
                    last_rtt_ms=last_rtt_ms,
                )
            sleep_fn(CLOCK_PROBE_RETRY_DELAY_S)
            continue

        kv = _parse_preflight_kv(result.stdout or b"")
        observed_sn = kv.get("SN", "")
        if observed_sn != profile.binding.board_sn:
            raise LivePreflightError(
                "preflight_board_sn_mismatch",
                f"{profile.vehicle_id} 板卡 SN 不匹配（期望 {profile.binding.board_sn}，实测 {observed_sn or '空'}），已拒绝连接",
                attempts=attempt,
                last_rtt_ms=last_rtt_ms,
            )
        if kv.get("NTP") != "yes":
            raise LivePreflightError(
                "preflight_ntp_unsynchronized",
                f"车端 NTP 未同步（NTPSynchronized={kv.get('NTP') or 'unknown'}），已按门禁拒绝启动只读流",
                attempts=attempt,
                last_rtt_ms=last_rtt_ms,
            )
        if kv.get("COLLECTOR") != "ok":
            raise LivePreflightError(
                "preflight_collector_missing",
                f"车端未找到已授权只读采集器 {code_dir}/readonly_collector.py",
                attempts=attempt,
                last_rtt_ms=last_rtt_ms,
            )
        boot = kv.get("BOOT_ID", "")
        wall_raw = kv.get("WALL_NS", "")
        if not boot or not re.fullmatch(r"[0-9]{19}", wall_raw):
            raise LivePreflightError(
                "preflight_receipt_invalid",
                "车端时钟或 boot_id 预检回执格式无效",
                attempts=attempt,
                last_rtt_ms=last_rtt_ms,
            )

        if mono_span <= 0 or abs(mono_span - wall_span) > CLOCK_MARGIN_NS:
            last_code = "preflight_local_clock_jump"
            last_detail = (
                f"本机单调时钟与墙钟在预检期间发生跳变（差值 {abs(mono_span - wall_span) / 1e6:.1f} ms > 50 ms）"
            )
            if attempt < attempts_cap:
                sleep_fn(CLOCK_PROBE_RETRY_DELAY_S)
                continue
            raise LivePreflightError(last_code, last_detail, attempts=attempt, last_rtt_ms=last_rtt_ms)

        if mono_span > MAX_CLOCK_PROBE_NS:
            # Cold first dual-hop SSH ProxyJump handshake often exceeds 1.25s while warm retry is <0.6s.
            last_code = "preflight_clock_rtt_exceeded"
            last_detail = (
                f"双跳 SSH 时钟预检往返耗时 {last_rtt_ms:.0f} ms 超过 1250 ms 约束上界"
                f"（已重试 {attempt}/{attempts_cap} 次），请核查跳板与车端 Wi-Fi 延迟后重试"
            )
            if attempt < attempts_cap:
                sleep_fn(CLOCK_PROBE_RETRY_DELAY_S)
                continue
            raise LivePreflightError(last_code, last_detail, attempts=attempt, last_rtt_ms=last_rtt_ms)

        remote_wall = int(wall_raw)
        # The server read lies somewhere between these two local wall timestamps.
        # The margin is an explicit short-trial assumption, not a clock guarantee.
        bounds = ClockBounds(
            before_wall - remote_wall - CLOCK_MARGIN_NS,
            after_wall - remote_wall + CLOCK_MARGIN_NS,
            before_mono, after_mono + (DURATION_S + 15) * 1_000_000_000,
        )
        runtime_dir = f"/home/wheeltec/vehicle_audit_runs/readonly_collector_web_{uuid4().hex}"
        bound_profile = replace(
            profile,
            code_dir=code_dir,
            runtime_dir=runtime_dir,
            binding=replace(profile.binding, boot_id=boot),
        )
        manifest = "\n".join(
            f"{hashlib.sha256((SDK_CANDIDATE_DIR / name).read_bytes()).hexdigest()}  {name}"
            for name in COLLECTOR_MODULES
        )
        return LiveCollector(
            bound_profile,
            bounds,
            manifest,
            ssh_binary,
            probe_attempts=attempt,
            probe_rtt_ms=last_rtt_ms,
        )

    raise LivePreflightError(last_code, last_detail, attempts=attempts_cap, last_rtt_ms=last_rtt_ms)
