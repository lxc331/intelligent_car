"""Opt-in, bounded, local subscription TRIAL. No driver, control or network gateway.

CLI admission is pinned to the previously inspected vehicle environment. This
does not authenticate identity or grant permission to run on a physical car.
Import and --help never import ROS. Reports retain the experimental core mode.
"""
import argparse
from dataclasses import dataclass, field
from vehicle_binding import VehicleBinding
import hashlib
import json
import os
from pathlib import Path
import signal
import sys
import time
import uuid

from readonly_state import ReadOnlyVehicleState, number, text
from ros_probe import ProbeResources, inspect_target_compatibility, load_ros_bindings
from source_clock import SourceClockGuard


VEHICLE_PROFILE = "/home/wheeltec/wheeltec_ros2/DISABLE_MULTICAST.xml"
VEHICLE_PROFILE_SHA256 = "ef7b97aa97efb27cc8ecefd47218859030142570a14376e3be4e7fc907d79a2b"
# Keep the relay hold time below the 2 s host age budget. This does not
# change the ROS subscription rate or the timestamp of a repeated sample.
STREAM_OUTPUT_INTERVAL_S = 0.25
RUNTIME_PARENT = Path("/home/wheeltec/vehicle_audit_runs")


@dataclass(frozen=True)
class CollectorConfig:
    vehicle_id: str
    peer_id: str
    duration_s: float = 30.
    binding: VehicleBinding = field(kw_only=True)
    source_mode: str = field(kw_only=True)

    def __post_init__(self):
        text(self.vehicle_id)
        text(self.peer_id)
        if not isinstance(self.binding, VehicleBinding) or self.binding.vehicle_id != self.vehicle_id:
            raise ValueError('collector_vehicle_binding_mismatch')
        if self.source_mode not in ('vehicle_trial', 'synthetic_local'):
            raise ValueError('collector_source_mode_mismatch')
        duration = number(self.duration_s)
        if not 0 < duration <= 60:
            raise ValueError("trial duration must be positive and at most 60 seconds")


@dataclass(frozen=True)
class RuntimeSDK:
    context_factory: object
    initialize: object
    executor_factory: object
    probe_bindings: object
    domain_id: int


class StopRequest:
    def __init__(self):
        self.signal = None
        self.count = 0

    def handle(self, signum, frame):
        self.signal = signum
        self.count += 1  # One owner; no SDK calls or signal forwarding here.


def validate_environment(environment, compatibility, profile_bytes, *, domain_id):
    """Read-only admission facts, not identity/authentication or timing proof."""
    if not (compatibility["target_metadata_matches"] and compatibility["api_signature_checks_passed"]):
        raise ValueError("target_environment_or_api_not_verified")
    if type(domain_id) is not int or domain_id not in (1, 2):
        raise ValueError('explicit_vehicle_domain_required')
    expected = dict(ROS_DOMAIN_ID=str(domain_id), ROS_LOCALHOST_ONLY="1",
                    RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
                    FASTRTPS_DEFAULT_PROFILES_FILE=VEHICLE_PROFILE)
    if any(environment.get(key) != value for key, value in expected.items()):
        raise ValueError("vehicle_isolation_environment_differs")
    if environment.get("FASTDDS_DEFAULT_PROFILES_FILE", VEHICLE_PROFILE) != VEHICLE_PROFILE:
        raise ValueError("conflicting_fastdds_profile")
    for key in ("ROS_DISCOVERY_SERVER", "FASTDDS_ENVIRONMENT_FILE", "FASTDDS_BUILTIN_TRANSPORTS",
                "SKIP_DEFAULT_XML", "ROS_STATIC_PEERS"):
        if environment.get(key):
            raise ValueError("unexpected_discovery_override")
    if environment.get("ROS_AUTOMATIC_DISCOVERY_RANGE", "LOCALHOST") != "LOCALHOST":
        raise ValueError("unexpected_discovery_range")
    if hashlib.sha256(profile_bytes).hexdigest() != VEHICLE_PROFILE_SHA256:
        raise ValueError("vehicle_profile_digest_differs")


def validate_runtime_directory(value):
    path = Path(value)
    if (not path.is_absolute() or path.parent != RUNTIME_PARENT or
            not path.name.startswith("readonly_collector_") or path.resolve() != path or
            not path.is_dir() or any(path.iterdir())):
        raise ValueError("requires an existing empty unique readonly_collector_* directory")
    return path


def load_runtime_sdk(*, domain_id):
    """Load public SDK factories only; run_collector owns their eventual objects."""
    import rclpy
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.signals import SignalHandlerOptions

    def initialize(context):
        rclpy.init(args=[], context=context, domain_id=domain_id,
                   signal_handler_options=SignalHandlerOptions.NO)

    return RuntimeSDK(Context, initialize, SingleThreadedExecutor, load_ros_bindings(), domain_id)


def run_collector(config, sdk, *, clock_guard, stop, emit, monotonic=time.monotonic, frame=None):
    """Serialized owner of context/executor/resources; callers supply admission.

    Tests may inject fake SDKs or an explicitly isolated local mock environment.
    This function never starts publishers, subprocesses or hardware drivers.
    """
    context = executor = resources = None
    if type(sdk.domain_id) is not int or sdk.domain_id != config.binding.domain_id:
        raise ValueError('profile_context_domain_mismatch')
    initialized = False
    session = uuid.uuid4().hex
    report = dict(event="collector_stopped", mode="readonly_local_trial", session_id=session,
                  vehicle_id=config.vehicle_id, transport_connected=None,
                  identity_verification="caller_review_claim_only", data_plane_verified=False,
                  stop_reason="duration_elapsed", cleanup_errors=[])
    report.update(binding=config.binding.wire(), source_mode=config.source_mode)
    try:
        if stop.signal is not None:
            report["stop_reason"] = "signal_requested"
            return report
        state = ReadOnlyVehicleState(config.vehicle_id, config.peer_id, clock=monotonic)
        state.begin_session(vehicle_id=config.vehicle_id, peer_id=config.peer_id,
                            session_id=session, endpoint=config.binding.endpoint)
        context = sdk.context_factory()
        sdk.initialize(context)
        initialized = True
        executor = sdk.executor_factory(context=context)
        resources = ProbeResources(sdk.probe_bindings, state, collector_session_id=session,
                                   clock_guard=clock_guard)
        resources.start(context)
        executor.add_node(resources.node)
        start = monotonic()
        next_output = start
        while context.ok() and stop.signal is None:
            now = monotonic()
            if now - start >= config.duration_s:
                break
            if now >= next_output:
                mapper = resources.mapper
                def snapshot():
                    return dict(event="state", mode="readonly_local_trial", vehicle_id=config.vehicle_id,
                          session_id=session, transport_connected=None,
                          identity_verification="caller_review_claim_only",
                          binding=config.binding.wire(), source_mode=config.source_mode,
                          clock=clock_guard.poll(),
                          voltage=mapper.get_battery_status(config.vehicle_id),
                          raw=mapper.get_state(config.vehicle_id, source="raw_odometry"),
                          filtered=mapper.get_state(config.vehicle_id),
                          collector=mapper.get_connection_status(config.vehicle_id))
                emit(snapshot() if frame is None else frame(snapshot))
                next_output = now + STREAM_OUTPUT_INTERVAL_S
            now = monotonic()
            executor.spin_once(timeout_sec=max(0., min(.1, next_output - now,
                                                       start + config.duration_s - now)))
        if stop.signal is not None:
            report["stop_reason"] = "signal_requested"
        elif not context.ok():
            report["stop_reason"] = "context_closed"
    except KeyboardInterrupt:
        report["stop_reason"] = "keyboard_interrupt"
    except Exception as error:
        if initialized and not context.ok():
            report.update(stop_reason="context_closed", shutdown_exception_type=type(error).__name__)
        else:
            report.update(stop_reason="runtime_error", error_type=type(error).__name__)
    finally:
        # Independent cleanup stages: one failure must not skip the rest.
        report["executor_stopped"] = executor is None
        if executor is not None:
            try:
                report["executor_stopped"] = bool(executor.shutdown(timeout_sec=2.))
            except Exception as error:
                report["cleanup_errors"].append("executor:" + type(error).__name__)
            if resources is not None and resources.node is not None:
                try:
                    executor.remove_node(resources.node)
                except Exception as error:
                    report["cleanup_errors"].append("remove_node:" + type(error).__name__)
        report["resources_closed"] = resources is None
        if resources is not None:
            try:
                outcome = resources.close("collector_trial_stopped")
                report["resources_closed"] = outcome["cleanup_complete"]
                report["cleanup_errors"].extend(outcome["cleanup_errors"])
            except Exception as error:
                report["cleanup_errors"].append("resources:" + type(error).__name__)
        report["context_closed"] = context is None
        if context is not None:
            try:
                context.try_shutdown()
                report["context_closed"] = not context.ok()
            except Exception as error:
                report["cleanup_errors"].append("context:" + type(error).__name__)
        report["signal_count"] = stop.count
        report["cleanup_complete"] = bool(report["executor_stopped"] and report["resources_closed"] and
                                           report["context_closed"] and not report["cleanup_errors"])
    return report


def write_event(event):
    print(json.dumps(event, ensure_ascii=False, allow_nan=False), flush=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-readonly", action="store_true")
    parser.add_argument("--binding-reviewed", action="store_true")
    parser.add_argument("--vehicle-id")
    parser.add_argument("--peer-id")
    parser.add_argument('--domain-id', type=int, required=True)
    parser.add_argument('--board-sn', required=True)
    parser.add_argument('--boot-id', required=True)
    parser.add_argument('--endpoint', required=True)
    parser.add_argument('--source-mode', choices=('vehicle_trial',), required=True)
    parser.add_argument("--runtime-dir")
    parser.add_argument("--duration-s", type=float, default=30.)
    parser.add_argument("--source-clock-reviewed", action="store_true")
    parser.add_argument("--stream-v1", action="store_true",
                        help="opt-in trial envelopes; no network or identity verification")
    parser.add_argument("--stream-token", help="fresh public challenge from the reviewed host stream owner")
    args = parser.parse_args(argv)
    if args.stream_v1 != (args.stream_token is not None):
        parser.error("--stream-v1 and a fresh --stream-token must be selected together")
    if args.stream_token is not None and (not args.stream_token.strip() or len(args.stream_token) > 128):
        parser.error("stream token must be nonempty text of at most 128 characters")
    if not (args.run_readonly and args.binding_reviewed and args.vehicle_id and args.peer_id and args.runtime_dir):
        parser.error("explicit run, externally reviewed binding, IDs and a unique runtime directory required")
    try:
        binding = VehicleBinding(args.vehicle_id, args.endpoint, args.board_sn, args.domain_id, args.boot_id)
        binding.check_observed(Path('/proc/device-tree/serial-number').read_text(),
                               Path('/proc/sys/kernel/random/boot_id').read_text())
        config = CollectorConfig(args.vehicle_id, args.peer_id, args.duration_s,
                                 binding=binding, source_mode=args.source_mode)
        runtime = validate_runtime_directory(args.runtime_dir)
        compatibility = inspect_target_compatibility()
        # Only this fixed known public configuration is read, never arbitrary file arguments.
        validate_environment(os.environ, compatibility, Path(VEHICLE_PROFILE).read_bytes(), domain_id=binding.domain_id)
    except Exception as error:
        write_event(dict(event="admission_refused", dds_started=False, error_type=type(error).__name__,
                         reason=str(error),
                         mode="readonly_local_trial", target_runtime_verified=False))
        return 2
    # Only this process's log location changes, after explicit opt-in and admission.
    os.environ["ROS_LOG_DIR"] = str(runtime / "ros_logs")
    stop = StopRequest()
    previous = {}
    try:
        for signum in (signal.SIGINT, signal.SIGTERM):
            previous[signum] = signal.signal(signum, stop.handle)
        try:
            sdk = load_runtime_sdk(domain_id=binding.domain_id)
        except Exception as error:
            write_event(dict(event="sdk_load_failed", dds_started=False, error_type=type(error).__name__))
            return 1
        frame = None
        if args.stream_v1:
            from readonly_stream import StreamFramer
            frame = StreamFramer(config.peer_id, args.stream_token).frame
        report = run_collector(config, sdk, stop=stop, emit=write_event, frame=frame,
                               clock_guard=SourceClockGuard(reviewed=args.source_clock_reviewed))
        if frame is None:
            write_event(report)
        else:
            try:
                write_event(frame(lambda: report))
            except Exception as error:
                # The framer may already be latched invalid. Do not invent a
                # valid stop frame. The external owner must treat EOF as closed.
                print(json.dumps(dict(event="stream_output_failed", error_type=type(error).__name__,
                                      cleanup_complete=report["cleanup_complete"])), file=sys.stderr)
                return 1
        return 0 if report["cleanup_complete"] and report["stop_reason"] != "runtime_error" else 1
    finally:
        for signum, handler in previous.items():
            signal.signal(signum, handler)


if __name__ == "__main__":
    raise SystemExit(main())
