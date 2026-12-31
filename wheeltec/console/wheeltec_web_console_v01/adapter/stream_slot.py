"""Cross-platform pure-stdlib subprocess JSONL stream slot with HostStreamGate.

Replaces Qt QProcess/QTimer and POSIX-only os.killpg/selectors with pure Python
`subprocess.Popen` + daemon reader threads + watchdog thread so the exact same
implementation runs cleanly on Ubuntu Linux and Windows 10/11 without PySide6.

Directly reuses:
- `sdk_candidate/readonly_stream.py` (`HostStreamGate`, `ClockBounds`)
- `sdk_candidate/stream_receiver.py` (`BoundedLines`)
- `sdk_candidate/vehicle_binding.py` (`IDENTITIES`, `VehicleBinding`)
- `wheeltec_console_u2/core/mock_ssh_producer.py` (local mock JSONL producer)
"""
from __future__ import annotations

from copy import deepcopy
import json
from pathlib import Path
import subprocess
import sys
import threading
import time
from typing import Any, Callable

HERE = Path(__file__).resolve().parent
PROTOTYPES_ROOT = HERE.parent.parent
SDK_CANDIDATE_DIR = PROTOTYPES_ROOT.parent / "interfaces/sdk_candidate"
U2_CORE_DIR = PROTOTYPES_ROOT / "wheeltec_console_u2/core"

if str(SDK_CANDIDATE_DIR) in sys.path:
    sys.path.remove(str(SDK_CANDIDATE_DIR))
sys.path.insert(0, str(SDK_CANDIDATE_DIR))

from readonly_stream import ClockBounds, HostStreamGate  # noqa: E402
from readonly_state import number, vector  # noqa: E402
from stream_receiver import BoundedLines  # noqa: E402
from vehicle_binding import IDENTITIES, VehicleBinding  # noqa: E402

FIXTURE_BOOT_IDS = {
    "wheeltec-02": "11111111-2222-4333-8444-555555555501",
    "wheeltec-01": "11111111-2222-4333-8444-555555555502",
}

MOCK_PEER_IDS = {
    "wheeltec-02": "local-mock-peer:wheeltec-02:domain1",
    "wheeltec-01": "local-mock-peer:wheeltec-01:domain2",
}

MAX_STDERR_BYTES = 65536
FRAME_GAP_THRESHOLD_MS = 1650.0

_DIAG_DETAILS: dict[str, tuple[str, str, str]] = {
    # code -> (category, category_label, human_detail)
    "ok": ("ok", "正常", "数据在有效 TTL 内且身份/时钟校验通过"),
    "receiving": ("ok", "实时接收中", "JSONL 帧连续通过 HostStreamGate 门禁"),
    "awaiting_frame": ("sample_stale", "等待首帧", "SSH 子进程已启动，等待车端输出首条 JSONL 状态帧"),
    "connecting": ("sample_stale", "建链中", "正在启动只读采集管道"),
    "window_renewing": ("sample_stale", "采集窗续期中", "上一 30s 采集窗正常到期清值，正在自动续签新窗口"),
    # Clock preflight & cross-host bounds
    "live_preflight_failed": ("clock_preflight", "时钟/入口预检拒绝", "SSH 实时采集入口或短窗时钟偏差预检未通过"),
    "preflight_clock_rtt_exceeded": ("clock_preflight", "时钟预检 RTT 超界", "双跳 SSH 预检往返耗时 >1250ms，短窗时钟偏差无法紧致约束"),
    "preflight_ntp_unsynchronized": ("clock_preflight", "车端 NTP 未同步", "车端 NTPSynchronized!=yes，按安全门禁拒绝只读流"),
    "preflight_local_clock_jump": ("clock_preflight", "本机时钟跳变", "预检期间本机单调时钟与墙钟差值超过 50ms"),
    "preflight_receipt_invalid": ("clock_preflight", "预检回执无效", "车端 boot_id 或纳秒墙钟回执格式异常"),
    "clock_review_expired": ("clock_preflight", "时钟约束窗到期", "当前单调时间超出本次 ClockBounds 有效区间，已清值待续窗"),
    "snapshot_outside_clock_review": ("clock_preflight", "快照早于时钟审校窗", "帧采样时刻早于本次时钟约束起点，拒绝采信"),
    "frame_clock_inconsistent": ("clock_preflight", "跨机时钟不一致", "接收时间与车端发送墙钟超出 ClockBounds 下界，立即断流"),
    "sender_clock_review_required": ("clock_preflight", "车端时钟未审校", "车端 SourceClockGuard 未标记 reviewed=True"),
    "cross_host_clock_bounds_required": ("clock_preflight", "缺少跨机时钟边界", "HostStreamGate 未配置 ClockBounds"),
    "sender_clock_discontinuity": ("clock_preflight", "车端时钟跳变", "车端单调时钟与墙钟偏离超过 500ms 阈值"),
    "receiver_clock_discontinuity": ("clock_preflight", "工位时钟跳变", "工位单调时钟与墙钟偏离超过 500ms 阈值"),
    # Publisher discovery fluctuations
    "discovering": ("publisher_discovery", "发布者发现中", "ROS 2 DDS 图正在发现话题发布节点"),
    "publisher_missing": ("publisher_discovery", "发布者缺失", "未检测到目标话题的预期单发布节点（如底盘或 EKF 未运行）"),
    "multiple_publishers": ("publisher_discovery", "多发布者冲突", "同一话题存在多个发布者，拒绝歧义数据源"),
    "unexpected_publisher": ("publisher_discovery", "非预期发布节点", "发布节点名/命名空间/消息类型与冻结契约不符"),
    "invalid_publisher_gid": ("publisher_discovery", "发布者 GID 异常", "DDS endpoint GID 无效"),
    "graph_snapshot_expired": ("publisher_discovery", "DDS 图快照过期", "发布者拓扑快照超过 3.0s 未刷新，临时失效保护"),
    "graph_query_failed": ("publisher_discovery", "DDS 图查询失败", "查询 ROS 2 发布者拓扑异常"),
    "awaiting_observation": ("publisher_discovery", "等待新样本", "发布者刚就绪或 GID 切换，等待新观测帧到达"),
    "no_observation": ("publisher_discovery", "尚无观测样本", "会话启动后尚未收到该话题有效消息"),
    "awaiting_first_sample": ("publisher_discovery", "等待首帧样本", "通道刚就绪，等待首条 ROS 2 消息"),
    # Source timestamp / Header stamp issues
    "source_time_too_old": ("source_time", "源时间过旧", "消息 Header.stamp 距车端当前墙钟 >=2.0s，已按过期剔除"),
    "source_time_in_future": ("source_time", "源时间超前", "消息 Header.stamp 超前车端墙钟 >100ms，拒绝采信"),
    "source_time_not_advancing": ("source_time", "源时间停滞/倒退", "连续消息 Header.stamp 未严格递增，已清值保护"),
    "source_clock_unverified": ("source_time", "源时钟未核实", "里程计消息缺少已审校源时钟有效证明"),
    "source_clock_epoch_era": ("source_time", "源时间戳未授时", "Header.stamp 处于 2000 年前未授时纪元"),
    "invalid_source_time": ("source_time", "源时间戳非法", "Header.stamp 非法或为负数"),
    "wall_clock_discontinuity": ("source_time", "车端墙钟跳变", "运行期间车端墙钟相对单调时钟漂移 >=500ms"),
    "clock_validation_failed": ("source_time", "源时钟校验异常", "车端 SourceClockGuard 校验异常"),
    # Sample staleness & short-window gaps
    "sample_timeout_on_host": ("sample_stale", "工位端样本超期清值", "含跨机时钟上界的样本年龄 >=TTL (实车 2.0s)，已自动清零防陈旧"),
    "sample_timeout": ("sample_stale", "车端样本超期清值", "车端距离上次收到话题样本 >=2.0s，已自动清值"),
    "stream_silence_timeout": ("sample_stale", "数据流静默超时", "SSH 标准输出超过静默上限无新帧，已断流清值"),
    # Link / Identity / Scope
    "outside_live_scope": ("scope_boundary", "当前阶段未纳入", "M1-01 静止感知仅核原始 /odom 与电压，局部融合 /odom_combined 待 M1-02 另验"),
    "ekf_not_requested_in_window": ("scope_boundary", "该窗口未启 EKF", "历史静止感知窗口未请求启动 ekf_filter_node"),
    "not_sampled_in_window": ("scope_boundary", "该窗口未采集", "历史底盘电压短窗未包含该通道"),
    "manual_disconnect": ("link_identity", "手动断开清值", "操作员主动断开连接，全部遥测读数已清空"),
    "not_connected": ("link_identity", "未连接", "默认离线状态，未连接车辆"),
    "collector_stopped": ("link_identity", "单窗采集正常结束", "车端只读采集器到达时限干净退出并清空读数"),
    "invalid_stream_frame": ("link_identity", "帧契约/身份校验拒绝", "HostStreamGate 检测到板卡 SN、Domain、序号或 JSON 契约异常，立即断流清值"),
    "live_channel_source_invalid": ("link_identity", "话题/坐标系来源不符", "实时流话题名或坐标系偏离 /PowerVoltage 与 /odom 冻结契约，立即断流清值"),
    "preflight_board_sn_mismatch": ("link_identity", "板卡 SN 错车拦截", "远端板卡序列号与目标车辆绑定表不一致，严禁混车"),
    "preflight_collector_missing": ("link_identity", "采集器未部署", "车端独立审计目录缺少 readonly_collector.py"),
    "stderr_limit_exceeded": ("link_identity", "错误输出超限", "远端 stderr 超过 64KiB 上限，断流保护"),
}


def classify_stream_diagnostic(reason: str | None) -> dict[str, str]:
    """Classify a stream, channel, or preflight reason into an unambiguous diagnostic record."""
    code = str(reason or "unknown").strip() or "unknown"
    if code in _DIAG_DETAILS:
        cat, label, detail = _DIAG_DETAILS[code]
        return {"code": code, "category": cat, "category_label": label, "detail": detail}
    if code.startswith("eof_without_stop"):
        return {
            "code": code,
            "category": "link_identity",
            "category_label": "链路异常断开",
            "detail": f"远端流未发 collector_stopped 即中断 ({code})，已立即清值",
        }
    if code.startswith("ssh_"):
        return {
            "code": code,
            "category": "link_identity",
            "category_label": "SSH 链路/认证异常",
            "detail": f"SSH 跳板或目标车连接未就绪 ({code})",
        }
    if code in ("synthetic_preview", "historical_archive", "STAGE_PERCEPTION"):
        return {
            "code": code,
            "category": "ok",
            "category_label": "离线数据就绪",
            "detail": f"离线回放或模拟预览数据源 ({code})",
        }
    return {
        "code": code,
        "category": "link_identity",
        "category_label": "状态提示",
        "detail": f"状态码: {code}",
    }


def validate_live_channels(payload: dict[str, Any]) -> None:
    if payload["event"] != "state":
        return
    voltage = payload["voltage"]
    if voltage["status"] == "ok":
        data = voltage["data"]
        if data.get("source_topic") != "/PowerVoltage" or number(data["voltage_v"]) <= 0:
            raise ValueError("voltage_source_mismatch")
    raw = payload["raw"]
    if raw["status"] == "ok":
        data = raw["data"]
        pose, twist = data["pose"], data["twist"]
        if (data.get("source_topic"), pose.get("frame_id"), twist.get("frame_id")) != (
            "/odom", "odom_combined", "base_footprint",
        ):
            raise ValueError("odometry_source_mismatch")
        vector(pose["position_m"], 3)
        vector(pose["orientation_xyzw"], 4)
        vector(twist["linear_m_s"], 3)
        vector(twist["angular_rad_s"], 3)
    # M1-02: When ekf_filter_node is running in the same window, the filtered


    # channel carries /odom_combined from ekf_filter_node.  Validate its
    # contract without raising on publisher_missing (EKF not yet requested).
    filtered = payload["filtered"]
    if filtered["status"] == "ok":
        data = filtered["data"]
        pose, twist = data["pose"], data["twist"]
        if (data.get("source_topic"), pose.get("frame_id"), twist.get("frame_id")) != (
            "/odom_combined", "odom_combined", "base_footprint",
        ):
            raise ValueError("filtered_odometry_source_mismatch")
        vector(pose["position_m"], 3)
        vector(pose["orientation_xyzw"], 4)
        vector(twist["linear_m_s"], 3)
        vector(twist["angular_rad_s"], 3)


class CrossPlatformStreamSlot:
    """Thread-safe, fail-closed JSONL stream owner for one physical vehicle."""

    def __init__(
        self,
        vehicle_id: str,
        display_name: str,
        *,
        sample_ttl_s: float = 1.1,
        silence_ttl_s: float = 3.2,
        live_silence_ttl_s: float = 7.5,
        on_update: Callable[[], None] | None = None,
        on_log: Callable[[str, str, str], None] | None = None,
        on_window_complete: Callable[[str, str, bool], None] | None = None,
    ) -> None:
        if vehicle_id not in IDENTITIES:
            raise ValueError(f"Unknown vehicle_id: {vehicle_id}")
        self.vehicle_id = vehicle_id
        self.display_name = display_name
        self.physical_number, self.default_endpoint, self.board_sn, self.domain_id = IDENTITIES[vehicle_id]
        self._sample_ttl_s = sample_ttl_s
        self._silence_ttl_s = silence_ttl_s
        self._live_silence_ttl_s = live_silence_ttl_s
        self._on_update = on_update
        self._on_log = on_log
        self._on_window_complete = on_window_complete

        self._lock = threading.RLock()
        self._mode: str = "disconnected"  # "disconnected" | "local_mock" | "proxyjump_mock" | "live_ssh"
        self._scenario: str = "none"
        self._gate: HostStreamGate | None = None
        self._generation: str | None = None
        self._proc: subprocess.Popen[bytes] | None = None
        self._frames_accepted: int = 0
        self._stderr_bytes: int = 0
        self._last_disconnect_reason: str = "not_connected"
        self._sensors_ext: dict[str, Any] = {}
        self._collector_clock: dict[str, Any] | None = None
        self._channel_meta: dict[str, dict[str, Any]] = {}
        self._seen_active_epochs: dict[str, str] = {}
        self._stale_clear_count: int = 0
        self._gap_count: int = 0
        self._publisher_fluctuation_count: int = 0
        self._source_time_alert_count: int = 0
        self._last_frame_mono_ns: int | None = None
        self._last_frame_interval_ms: float | None = None
        self._max_frame_interval_ms: float | None = None
        self._last_stop_reason: str | None = None
        self._last_cleanup_complete: bool | None = None
        self._stop_watchdog = threading.Event()
        self._watchdog_thread: threading.Thread | None = None

    def _emit_log(self, level: str, category: str, message: str) -> None:
        if self._on_log is not None:
            self._on_log(level, category, message)

    def _notify(self) -> None:
        if self._on_update is not None:
            self._on_update()

    @property
    def mode(self) -> str:
        with self._lock:
            return self._mode

    def start_local_mock(
        self,
        *,
        scenario: str = "normal",
        simulate_proxyjump: bool = False,
        max_frames: int = 180,
        interval_s: float = 0.15,
    ) -> dict[str, Any]:
        """Launch local subprocess JSONL stream (Direct or simulated ProxyJump hop)."""
        if scenario not in ("normal", "sample_timeout", "abrupt_disconnect", "wrong_identity"):
            raise ValueError(f"Unsupported mock scenario: {scenario}")
        self.disconnect_and_clear(f"restarting_mock_{scenario}")

        peer_id = MOCK_PEER_IDS[self.vehicle_id]
        binding = VehicleBinding(
            vehicle_id=self.vehicle_id,
            endpoint=self.default_endpoint,
            board_sn=self.board_sn,
            domain_id=self.domain_id,
            boot_id=FIXTURE_BOOT_IDS[self.vehicle_id],
        )
        gate = HostStreamGate(
            self.vehicle_id,
            peer_id,
            sample_ttl_s=self._sample_ttl_s,
            silence_ttl_s=self._silence_ttl_s,
            binding=binding,
            source_mode="synthetic_local",
        )
        now_mono_ns = time.monotonic_ns()
        bounds = ClockBounds(
            offset_min_ns=-250_000_000,
            offset_max_ns=250_000_000,
            valid_from_mono_ns=max(0, now_mono_ns - 500_000_000),
            valid_until_mono_ns=now_mono_ns + 300 * 1_000_000_000,
        )
        generation = gate.open(peer_id=peer_id, binding_reviewed=True, clock_bounds=bounds)
        producer_script = str(U2_CORE_DIR / "mock_ssh_producer.py")
        producer_argv = [
            sys.executable,
            "-B",
            producer_script,
            "--vehicle-id",
            self.vehicle_id,
            "--peer-id",
            peer_id,
            "--stream-token",
            generation,
            "--scenario",
            scenario,
            "--max-frames",
            str(max_frames),
            "--interval-s",
            str(interval_s),
        ]

        if simulate_proxyjump:
            # Simulate a transparent ProxyJump stdio relay process forwarding stdout/stderr bytes
            relay_code = (
                "import subprocess, sys; "
                "p = subprocess.Popen(sys.argv[1:], stdin=subprocess.DEVNULL); "
                "sys.exit(p.wait())"
            )
            argv = [sys.executable, "-B", "-c", relay_code] + producer_argv
            mode = "proxyjump_mock"
        else:
            argv = producer_argv
            mode = "local_mock"

        self._launch_subprocess(
            argv=argv,
            gate=gate,
            generation=generation,
            mode=mode,
            scenario=scenario,
            preserve_session_counters=False,
        )
        hop_label = "模拟 ProxyJump 双跳通道" if simulate_proxyjump else "本地直连管道"
        self._emit_log(
            "info",
            "stream",
            f"{self.display_name} 启动 {hop_label} Mock JSONL 流 (scenario={scenario}, Domain {self.domain_id})",
        )
        return self.snapshot()

    def start_live(
        self,
        *,
        binding: VehicleBinding,
        peer_id: str,
        clock_bounds: ClockBounds,
        command: Callable[[str], list[str]],
        preserve_session_counters: bool = False,
    ) -> str:
        if binding.vehicle_id != self.vehicle_id:
            raise ValueError("采集器档案与当前车辆不匹配")
        self.disconnect_and_clear("window_renewing" if preserve_session_counters else "switching_to_live")
        gate = HostStreamGate(
            self.vehicle_id,
            peer_id,
            binding=binding,
            source_mode="vehicle_trial",
            sample_ttl_s=2.0,
            silence_ttl_s=self._live_silence_ttl_s,
        )
        generation = gate.open(peer_id=peer_id, binding_reviewed=True, clock_bounds=clock_bounds)
        self._launch_subprocess(
            argv=command(generation),
            gate=gate,
            generation=generation,
            mode="live_ssh",
            scenario="vehicle_trial",
            preserve_session_counters=preserve_session_counters,
        )
        return generation

    def _launch_subprocess(
        self,
        *,
        argv: list[str],
        gate: HostStreamGate,
        generation: str,
        mode: str,
        scenario: str,
        preserve_session_counters: bool = False,
    ) -> None:
        proc = subprocess.Popen(
            argv,
            stdin=subprocess.DEVNULL,
            stdout=subprocess.PIPE,
            stderr=subprocess.PIPE,
            shell=False,
            bufsize=0,
        )
        with self._lock:
            self._gate = gate
            self._generation = generation
            self._proc = proc
            self._mode = mode
            self._scenario = scenario
            self._frames_accepted = 0
            self._stderr_bytes = 0
            self._sensors_ext = {}
            self._collector_clock = None
            self._channel_meta = {}
            self._seen_active_epochs = {}
            self._last_frame_mono_ns = None
            self._last_frame_interval_ms = None
            self._last_stop_reason = None
            self._last_cleanup_complete = None
            if not preserve_session_counters:
                self._stale_clear_count = 0
                self._gap_count = 0
                self._publisher_fluctuation_count = 0
                self._source_time_alert_count = 0
                self._max_frame_interval_ms = None
            self._last_disconnect_reason = "connecting"
            self._stop_watchdog = threading.Event()
            stop_ev = self._stop_watchdog

        t_out = threading.Thread(
            target=self._stdout_reader,
            args=(proc, gate, generation),
            name=f"stream-out-{self.vehicle_id}",
            daemon=True,
        )
        t_err = threading.Thread(
            target=self._stderr_reader,
            args=(proc, generation),
            name=f"stream-err-{self.vehicle_id}",
            daemon=True,
        )
        t_wd = threading.Thread(
            target=self._watchdog_loop,
            args=(gate, generation, stop_ev),
            name=f"stream-wd-{self.vehicle_id}",
            daemon=True,
        )
        self._watchdog_thread = t_wd
        t_out.start()
        t_err.start()
        t_wd.start()
        self._notify()

    def _record_state_diagnostics_locked(self, payload: dict[str, Any], now_mono_ns: int) -> None:
        if self._last_frame_mono_ns is not None:
            dt_ms = max(0.0, (now_mono_ns - self._last_frame_mono_ns) / 1_000_000.0)
            self._last_frame_interval_ms = round(dt_ms, 1)
            if self._max_frame_interval_ms is None or dt_ms > self._max_frame_interval_ms:
                self._max_frame_interval_ms = round(dt_ms, 1)
            if dt_ms > FRAME_GAP_THRESHOLD_MS:
                self._gap_count += 1
        self._last_frame_mono_ns = now_mono_ns

        clk = payload.get("clock")
        if isinstance(clk, dict):
            self._collector_clock = {
                "validity": clk.get("validity"),
                "reason": clk.get("reason"),
                "review_claimed": clk.get("review_claimed"),
            }

        for ch_key in ("voltage", "raw", "filtered"):
            rec = payload.get(ch_key)
            if not isinstance(rec, dict):
                continue
            source_gate = rec.get("source_gate")
            rec_reason = rec.get("reason")
            rec_status = rec.get("status")
            epoch = rec.get("source_epoch")
            graph_age = rec.get("graph_age_ms")
            car_age = rec.get("age_ms")
            publisher_diagnostic = rec.get("publisher_diagnostic")
            self._channel_meta[ch_key] = {
                "collector_status": rec_status,
                "collector_reason": rec_reason,
                "source_gate": source_gate,
                "publisher_diagnostic": (deepcopy(publisher_diagnostic)
                                         if isinstance(publisher_diagnostic, dict) else None),
                "source_epoch": epoch,
                "graph_age_ms": round(float(graph_age), 1) if isinstance(graph_age, (int, float)) else None,
                "car_age_ms": round(float(car_age), 1) if isinstance(car_age, (int, float)) else None,
                "source_clock_valid": rec.get("source_clock_valid"),
                "source_time_ns": rec.get("source_time_ns"),
            }
            if ch_key in ("voltage", "raw"):
                if isinstance(epoch, str) and rec_status == "ok":
                    prev_ep = self._seen_active_epochs.get(ch_key)
                    if prev_ep is not None and prev_ep != epoch:
                        self._publisher_fluctuation_count += 1
                    self._seen_active_epochs[ch_key] = epoch
                elif source_gate in (
                    "publisher_missing",
                    "multiple_publishers",
                    "unexpected_publisher",
                    "graph_snapshot_expired",
                    "graph_query_failed",
                ) and ch_key in self._seen_active_epochs:
                    self._publisher_fluctuation_count += 1
            if ch_key in ("raw", "filtered") and rec_reason:
                if classify_stream_diagnostic(str(rec_reason))["category"] == "source_time":
                    self._source_time_alert_count += 1

    def _stdout_reader(self, proc: subprocess.Popen[bytes], gate: HostStreamGate, generation: str) -> None:
        decoder = BoundedLines()
        stdout = proc.stdout
        assert stdout is not None
        stop_seen = False
        stop_reason_val = "collector_stopped"
        cleanup_ok = False
        try:
            while True:
                chunk = stdout.read(4096)
                if not chunk:
                    break
                try:
                    lines = decoder.feed(chunk)
                except ValueError as exc:
                    self._emit_log(
                        "error",
                        "gate",
                        f"{self.display_name} 非法帧长度/UTF-8 ({exc}) -> 立即断流清值",
                    )
                    self.disconnect_and_clear(str(exc), expected_generation=generation)
                    return

                for line in lines:
                    with self._lock:
                        if self._generation != generation:
                            return
                        ok = gate.accept_line(line, generation=generation)
                        if ok and self._mode == "live_ssh":
                            try:
                                validate_live_channels(json.loads(line)["payload"])
                            except (KeyError, ValueError, TypeError, AttributeError):
                                gate.close(generation, "live_channel_source_invalid")
                                ok = False
                        if not ok:
                            reason = gate.view().get("reason") or "invalid_stream_frame"
                            self._sensors_ext = {}
                            self._last_disconnect_reason = reason
                    if not ok:
                        self._emit_log(
                            "warn",
                            "gate",
                            f"{self.display_name} 身份/契约校验拒绝异常帧 ({reason}) -> 立即断流清值",
                        )
                        self.disconnect_and_clear(reason, expected_generation=generation)
                        return

                    now_mono_ns = time.monotonic_ns()
                    with self._lock:
                        if self._generation != generation:
                            return
                        self._frames_accepted += 1
                        try:
                            payload = json.loads(line).get("payload", {})
                            ev = payload.get("event")
                            if ev == "state":
                                self._record_state_diagnostics_locked(payload, now_mono_ns)
                                if self._mode != "live_ssh":
                                    self._sensors_ext = dict(payload.get("u2_sensors") or {})
                            elif ev == "collector_stopped":
                                stop_seen = True
                                stop_reason_val = str(payload.get("stop_reason") or "duration_elapsed")
                                cleanup_ok = bool(payload.get("cleanup_complete", True))
                                self._last_stop_reason = stop_reason_val
                                self._last_cleanup_complete = cleanup_ok
                                self._sensors_ext = {}
                                self._last_disconnect_reason = "collector_stopped"
                        except ValueError:
                            self._sensors_ext = {}
                    if stop_seen:
                        self._emit_log(
                            "info",
                            "stream",
                            f"{self.display_name} 收到 collector_stopped (stop_reason={stop_reason_val}) -> 读数已按门禁规则清空",
                        )
                    self._notify()

            # EOF reached
            try:
                decoder.finish()
            except ValueError as exc:
                self._emit_log("warn", "gate", f"{self.display_name} 截断 JSONL 帧 ({exc}) -> 清值")
                self.disconnect_and_clear(str(exc), expected_generation=generation)
                return

            rc = proc.wait(timeout=1.0) if proc.poll() is None else proc.returncode
            closed_reason = None
            notify_window_done = False
            with self._lock:
                if self._generation != generation:
                    return
                is_live_mode = self._mode == "live_ssh"
                v = gate.view()
                if v["stream_open"]:
                    reason = "collector_stopped" if (stop_seen and rc == 0) else f"eof_without_stop(rc={rc})"
                    gate.close(generation, reason)
                    self._last_disconnect_reason = reason
                    self._sensors_ext = {}
                    self._stop_watchdog.set()
                    closed_reason = reason
                else:
                    if stop_seen and rc != 0:
                        reason = f"eof_without_stop(rc={rc})"
                        self._last_disconnect_reason = reason
                        closed_reason = reason
                    self._sensors_ext = {}
                    self._stop_watchdog.set()
                if is_live_mode and stop_seen and rc == 0:
                    notify_window_done = True
            if closed_reason:
                self._emit_log("warn", "stream", f"{self.display_name} 数据连接断开 ({closed_reason})")
            self._notify()
            if notify_window_done and self._on_window_complete is not None:
                self._on_window_complete(generation, stop_reason_val, cleanup_ok)
        except Exception as exc:
            self._emit_log("error", "stream", f"{self.display_name} 管道读取异常 ({type(exc).__name__}) -> 清值")
            self.disconnect_and_clear(f"reader_error:{type(exc).__name__}", expected_generation=generation)

    def _stderr_reader(self, proc: subprocess.Popen[bytes], generation: str) -> None:
        stderr = proc.stderr
        assert stderr is not None
        total = 0
        try:
            while True:
                chunk = stderr.read(4096)
                if not chunk:
                    break
                total += len(chunk)
                with self._lock:
                    if self._generation != generation:
                        return
                    self._stderr_bytes = total
                if total > MAX_STDERR_BYTES:
                    self._emit_log(
                        "error",
                        "gate",
                        f"{self.display_name} stderr 超过 64KiB 上限 -> 断流清值",
                    )
                    self.disconnect_and_clear("stderr_limit_exceeded", expected_generation=generation)
                    return
        except Exception:
            pass

    def _watchdog_loop(
        self,
        gate: HostStreamGate,
        generation: str,
        stop_ev: threading.Event,
    ) -> None:
        last_status_sig: tuple[Any, ...] | None = None
        prev_v_status: str | None = None
        prev_r_status: str | None = None
        while not stop_ev.wait(0.15):
            newly_stale = False
            with self._lock:
                if self._generation != generation:
                    return
                v = gate.view()
                ch = v["channels"]
                v_status = ch.get("voltage", {}).get("status")
                r_status = ch.get("raw", {}).get("status")
                sig = (v["stream_open"], v["reason"], v_status, r_status)
                if (v_status == "stale" and prev_v_status == "ok") or (
                    r_status == "stale" and prev_r_status == "ok"
                ):
                    self._stale_clear_count += 1
                    newly_stale = True
                prev_v_status = v_status
                prev_r_status = r_status
                if not v["stream_open"]:
                    self._sensors_ext = {}
                    self._last_disconnect_reason = v.get("reason") or "stream_closed"
                    closed_reason = self._last_disconnect_reason
                else:
                    closed_reason = None
            if closed_reason:
                if closed_reason != "collector_stopped":
                    self.disconnect_and_clear(closed_reason, expected_generation=generation)
                else:
                    self._notify()
                return
            if sig != last_status_sig:
                last_status_sig = sig
                if newly_stale or sig[2] == "stale":
                    self._emit_log(
                        "warn",
                        "gate",
                        f"{self.display_name} 样本超期 (sample_timeout_on_host) -> 读数已自动清空",
                    )
                self._notify()

    def disconnect_and_clear(
        self,
        reason: str = "manual_disconnect",
        *,
        expected_generation: str | None = None,
    ) -> None:
        """Immediately clear telemetry in HostStreamGate BEFORE terminating subprocess."""
        proc_to_stop: subprocess.Popen[bytes] | None = None
        with self._lock:
            if expected_generation is not None and self._generation != expected_generation:
                return
            self._stop_watchdog.set()
            if self._gate is not None and self._generation is not None:
                if self._gate.view()["stream_open"]:
                    self._gate.close(self._generation, reason)
            self._generation = None
            self._sensors_ext = {}
            self._last_disconnect_reason = reason
            if expected_generation is None:
                self._mode = "disconnected"
            proc_to_stop, self._proc = self._proc, None

        if proc_to_stop is not None:
            try:
                if proc_to_stop.poll() is None:
                    proc_to_stop.terminate()
                    try:
                        proc_to_stop.wait(timeout=0.4)
                    except subprocess.TimeoutExpired:
                        proc_to_stop.kill()
                        proc_to_stop.wait(timeout=0.4)
            except OSError:
                pass
            for pipe in (proc_to_stop.stdout, proc_to_stop.stderr):
                if pipe is not None:
                    try:
                        pipe.close()
                    except OSError:
                        pass
        self._notify()

    def snapshot(self) -> dict[str, Any]:
        """Return fail-closed telemetry snapshot; stale/disconnected channels return None."""
        with self._lock:
            if self._gate is None:
                link_diag = classify_stream_diagnostic(self._last_disconnect_reason)
                return {
                    "stream_mode": "disconnected",
                    "scenario": self._scenario,
                    "stream_open": False,
                    "vehicle_connected": False,
                    "session_id": None,
                    "generation": None,
                    "reason": self._last_disconnect_reason,
                    "frames_accepted": self._frames_accepted,
                    "voltage_v": None,
                    "voltage_age_ms": None,
                    "voltage_status": "unavailable",
                    "voltage_reason": self._last_disconnect_reason,
                    "raw_odom": None,
                    "raw_age_ms": None,
                    "raw_status": "unavailable",
                    "raw_reason": self._last_disconnect_reason,
                    "filtered_odom": None,
                    "filtered_age_ms": None,
                    "filtered_status": "unavailable",
                    "filtered_reason": self._last_disconnect_reason,
                    "imu_summary": "—（未连接/已清空）",
                    "lidar_summary": "—（未连接/已清空）",
                    "lidar_fault": self.vehicle_id == "wheeltec-01",
                    "diagnostics": {
                        "link": link_diag,
                        "collector_clock": None,
                        "channels": {},
                        "stale_clear_count": self._stale_clear_count,
                        "gap_count": self._gap_count,
                        "publisher_fluctuation_count": self._publisher_fluctuation_count,
                        "source_time_alert_count": self._source_time_alert_count,
                        "last_frame_interval_ms": None,
                        "max_frame_interval_ms": self._max_frame_interval_ms,
                        "last_stop_reason": self._last_stop_reason,
                        "last_cleanup_complete": self._last_cleanup_complete,
                    },
                }

            v = self._gate.view()
            open_now = bool(v["stream_open"])
            ch = v["channels"]
            v_ch = ch.get("voltage", {})
            r_ch = ch.get("raw", {})
            f_ch = ch.get("filtered", {})

            volt_val = (
                v_ch["data"]["voltage_v"]
                if (open_now and v_ch.get("status") == "ok" and v_ch.get("data"))
                else None
            )
            raw_data = (
                r_ch["data"]
                if (open_now and r_ch.get("status") == "ok" and r_ch.get("data"))
                else None
            )
            flt_data = (
                f_ch["data"]
                if (open_now and f_ch.get("status") == "ok" and f_ch.get("data"))
                else None
            )

            any_fresh = (volt_val is not None) or (raw_data is not None) or (flt_data is not None)
            if not open_now:
                imu_txt = f"—（流已关闭: {v['reason']}）"
                lidar_txt = f"—（流已关闭: {v['reason']}）"
                lidar_fault = self.vehicle_id == "wheeltec-01"
            elif not any_fresh and v_ch.get("status") == "stale":
                imu_txt = "—（样本超期 sample_timeout_on_host · 已清值）"
                lidar_txt = "—（样本超期 sample_timeout_on_host · 已清值）"
                lidar_fault = True
            else:
                imu_info = self._sensors_ext.get("imu")
                lidar_info = self._sensors_ext.get("lidar")
                imu_txt = imu_info["summary"] if imu_info else "未在当前 v1 基础流采样"
                if imu_info and imu_info.get("status") != "ok":
                    imu_txt = f"—（{imu_info.get('reason', 'unavailable')}）"
                if lidar_info:
                    lidar_txt = lidar_info["summary"]
                    lidar_fault = bool(lidar_info.get("fault", False))
                else:
                    lidar_txt = "未在当前 v1 基础流采样"
                    lidar_fault = self.vehicle_id == "wheeltec-01"

            eff_reason = v.get("reason") or self._last_disconnect_reason
            v_reason = v_ch.get("reason") or ("ok" if volt_val is not None else eff_reason)
            r_reason = r_ch.get("reason") or ("ok" if raw_data is not None else eff_reason)
            f_reason = f_ch.get("reason") or ("ok" if flt_data is not None else eff_reason)

            channels_diag: dict[str, Any] = {}
            for key, ch_reason in (("voltage", v_reason), ("raw", r_reason), ("filtered", f_reason)):
                meta = dict(self._channel_meta.get(key) or {})
                meta["classified"] = classify_stream_diagnostic(str(ch_reason))
                if meta.get("source_gate"):
                    meta["gate_classified"] = classify_stream_diagnostic(str(meta["source_gate"]))
                channels_diag[key] = meta

            return {
                "stream_mode": self._mode,
                "scenario": self._scenario,
                "stream_open": open_now,
                "vehicle_connected": self._mode == "live_ssh" and open_now and self._frames_accepted > 0,
                "session_id": v.get("session_id"),
                "generation": self._generation,
                "reason": eff_reason,
                "frames_accepted": self._frames_accepted,
                "voltage_v": volt_val,
                "voltage_age_ms": (
                    round(v_ch["age_upper_ms"])
                    if (volt_val is not None and v_ch.get("age_upper_ms") is not None)
                    else None
                ),
                "voltage_status": v_ch.get("status", "unavailable"),
                "voltage_reason": v_reason,
                "raw_odom": raw_data,
                "raw_age_ms": (
                    round(r_ch["age_upper_ms"])
                    if (raw_data is not None and r_ch.get("age_upper_ms") is not None)
                    else None
                ),
                "raw_status": r_ch.get("status", "unavailable"),
                "raw_reason": r_reason,
                "filtered_odom": flt_data,
                "filtered_age_ms": (
                    round(f_ch["age_upper_ms"])
                    if (flt_data is not None and f_ch.get("age_upper_ms") is not None)
                    else None
                ),
                "filtered_status": f_ch.get("status", "unavailable"),
                "filtered_reason": f_reason,
                "imu_summary": imu_txt,
                "lidar_summary": lidar_txt,
                "lidar_fault": lidar_fault,
                "diagnostics": {
                    "link": classify_stream_diagnostic(str(eff_reason)),
                    "collector_clock": dict(self._collector_clock) if self._collector_clock else None,
                    "channels": channels_diag,
                    "stale_clear_count": self._stale_clear_count,
                    "gap_count": self._gap_count,
                    "publisher_fluctuation_count": self._publisher_fluctuation_count,
                    "source_time_alert_count": self._source_time_alert_count,
                    "last_frame_interval_ms": self._last_frame_interval_ms if open_now else None,
                    "max_frame_interval_ms": self._max_frame_interval_ms,
                    "last_stop_reason": self._last_stop_reason,
                    "last_cleanup_complete": self._last_cleanup_complete,
                },
            }
