"""Real message/QoS bindings and an explicitly started, injected Node resource shell.

Importing this module does not import ROS or initialize anything. The CLI ONLY
inspects types or public API signatures. ProbeResources requires an initialized context;
it never initializes/shuts down that context or starts an executor/vehicle driver.
All mapper output remains offline_contract, not a deployed live interface.
"""
import argparse
from dataclasses import dataclass
import inspect
import json
import os
import platform
import sys
from typing import Callable

from message_mapper import MessageMapper, QosSpec


@dataclass(frozen=True)
class RosBindings:
    message_types: dict
    qos_factory: Callable
    node_factory: Callable
    steady_clock_factory: Callable


def load_ros_bindings():
    """Lazy public Humble/Jazzy APIs; no init(), Node(), or executor invocation."""
    from nav_msgs.msg import Odometry
    from std_msgs.msg import Float32
    from rclpy.clock import Clock, ClockType
    from rclpy.node import Node
    from rclpy.qos import (
        QoSDurabilityPolicy, QoSHistoryPolicy, QoSLivelinessPolicy, QoSProfile, QoSReliabilityPolicy,
    )

    def qos(spec):
        if spec != QosSpec():
            raise ValueError("only the verified readonly QoS specification is supported")
        return QoSProfile(history=QoSHistoryPolicy.KEEP_LAST, depth=1,
                          reliability=QoSReliabilityPolicy.BEST_EFFORT,
                          durability=QoSDurabilityPolicy.VOLATILE,
                          liveliness=QoSLivelinessPolicy.AUTOMATIC)

    return RosBindings(
        message_types={"std_msgs/msg/Float32": Float32, "nav_msgs/msg/Odometry": Odometry},
        qos_factory=qos, node_factory=Node,
        steady_clock_factory=lambda: Clock(clock_type=ClockType.STEADY_TIME))


def signature_supports(callback, required_names):
    """Observe explicit public parameters, not an assumption about **kwargs."""
    try:
        return set(required_names).issubset(inspect.signature(callback).parameters)
    except (TypeError, ValueError):
        return False


def inspect_target_compatibility():
    """Inspect SDK shapes and declared environment only, never initialize ROS.

    Matching these observations is NOT a runtime or vehicle identity certificate.
    Source clock, DDS configuration, device access and actual calls remain untested.
    """
    import rclpy
    from rclpy.clock import ClockType
    from rclpy.context import Context
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.node import Node
    from rclpy.signals import SignalHandlerOptions

    checks = {
        "node_constructor_keywords": signature_supports(
            Node, ("context", "use_global_arguments", "enable_rosout", "start_parameter_services")),
        "subscription_keywords": signature_supports(
            Node.create_subscription, ("msg_type", "topic", "callback", "qos_profile")),
        "timer_clock_keyword": signature_supports(Node.create_timer, ("clock",)),
        "executor_shutdown_timeout": signature_supports(
            SingleThreadedExecutor.shutdown, ("timeout_sec",)),
        "explicit_context_init": signature_supports(rclpy.init, ("context", "domain_id")),
        "signal_handler_selection": signature_supports(rclpy.init, ("signal_handler_options",)),
        "steady_clock_enum": hasattr(ClockType, "STEADY_TIME"),
        "no_default_signal_handler_enum": hasattr(SignalHandlerOptions, "NO"),
    }
    for owner_name, owner, names in (
        ("node", Node, ("get_publishers_info_by_topic", "destroy_subscription", "destroy_timer", "destroy_node")),
        ("context", Context, ("ok", "try_shutdown")),
        ("executor", SingleThreadedExecutor, ("add_node", "remove_node", "spin_once")),
    ):
        for name in names:
            checks[f"{owner_name}_{name}"] = callable(getattr(owner, name, None))
    observed = dict(ros_distro=os.environ.get("ROS_DISTRO"),
                    python_version=platform.python_version(),
                    python_major_minor=list(sys.version_info[:2]), architecture=platform.machine(),
                    rclpy_path=str(rclpy.__file__))
    target = dict(ros_distro="humble", python_major_minor=[3, 10], architecture="aarch64")
    metadata_matches = all(observed[key] == value for key, value in target.items())
    return dict(mode="compatibility_inspection_only", dds_started=False,
                runtime_entry_available=False, target=target, observed=observed,
                api_signature_checks=checks, api_signature_checks_passed=all(checks.values()),
                target_metadata_matches=metadata_matches, target_runtime_verified=False,
                blocked_reasons=(["target_metadata_differs"] if not metadata_matches else []) +
                (["required_public_api_not_observed"] if not all(checks.values()) else []),
                limitations=["metadata is not authentication", "API shapes are not runtime verification",
                             "no DDS, source-clock, device, driver or vehicle checks performed"])


class ProbeResources:
    """Own one Node/timer/mapper, but BORROW the caller's context and executor.

    start() is explicit, and the serialized caller must spin elsewhere. A failed
    start leaves this object accessible so cleanup failures can be retried.
    """

    def __init__(self, bindings, state, *, collector_session_id, clock_guard=None):
        self.bindings, self.state = bindings, state
        self.session_id = collector_session_id
        self.clock_guard = clock_guard
        self.node = self.mapper = self.timer = None
        self.closed = False

    def start(self, context):
        if self.closed or self.node is not None:
            raise RuntimeError("probe cannot be restarted")
        if context is None or not context.ok():
            raise ValueError("an already initialized caller-owned context is required")
        if self.state.get_identity()["session_id"] != self.session_id:
            raise ValueError("collector_session_mismatch")
        try:
            self.node = self.bindings.node_factory(
                "wheeltec_readonly_probe", context=context, use_global_arguments=False,
                enable_rosout=False, start_parameter_services=False)
            if self.node is None:
                raise RuntimeError("node_creation_returned_none")
            self.mapper = MessageMapper(self.state, collector_session_id=self.session_id,
                                        clock_guard=self.clock_guard)
            self.mapper.attach(self.node, message_types=self.bindings.message_types,
                               qos_factory=self.bindings.qos_factory)
            self.timer = self.node.create_timer(
                1.0, self.tick, clock=self.bindings.steady_clock_factory())
            if self.timer is None:
                raise RuntimeError("timer_creation_returned_none")
        except BaseException:
            self.close("initialization_failed")
            raise
        return self

    def tick(self):
        if self.closed or self.mapper is None:
            return dict(status="unavailable", reason="probe_not_running")
        heartbeat = self.mapper.heartbeat_collector()
        if heartbeat["status"] != "ok":
            return heartbeat  # Never auto-reconnect or renew a timed-out session.
        return self.mapper.refresh_graph()

    def close(self, reason="probe_stopped"):
        self.closed = True
        failures = []
        if self.timer is not None:
            try:
                if not self.node.destroy_timer(self.timer):
                    raise RuntimeError("timer_cleanup_returned_false")
                self.timer = None
            except Exception as error:
                failures.append("timer:" + type(error).__name__)
        mapper_done = True
        if self.mapper is not None:
            outcome = self.mapper.close(reason)
            mapper_done = outcome["cleanup_complete"]
            failures.extend("mapper:" + item for item in outcome["cleanup_errors"])
        # Keep the owned Node for retry if an owned child was not released.
        if self.node is not None and self.timer is None and mapper_done:
            try:
                self.node.destroy_node()
                self.node = None
            except Exception as error:
                failures.append("node:" + type(error).__name__)
        return dict(closed=True, cleanup_complete=self.node is None and not failures,
                    cleanup_errors=failures)


def main(argv=None):
    parser = argparse.ArgumentParser(description="Inspect ROS objects/API only; never starts DDS.")
    modes = parser.add_mutually_exclusive_group(required=True)
    modes.add_argument("--inspect-types", action="store_true", help="load SDK objects without ROS init")
    modes.add_argument("--inspect-compatibility", action="store_true", help="inspect target metadata/API, not runtime")
    args = parser.parse_args(argv)
    if args.inspect_compatibility:
        report = inspect_target_compatibility()
        print(json.dumps(report, ensure_ascii=False))
        return 0 if report["target_metadata_matches"] and report["api_signature_checks_passed"] else 2
    bindings = load_ros_bindings()
    profile = bindings.qos_factory(QosSpec())
    print(json.dumps(dict(mode="type_inspection_only", dds_started=False,
                          runtime_entry_available=False,
                          message_types=sorted(bindings.message_types),
                          qos=dict(depth=profile.depth, reliability=profile.reliability.name,
                                   durability=profile.durability.name, history=profile.history.name,
                                   liveliness=profile.liveliness.name))))
    return 0


if __name__ == "__main__":
    raise SystemExit(main())
