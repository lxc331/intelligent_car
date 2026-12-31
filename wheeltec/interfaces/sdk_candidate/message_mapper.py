"""Offline-only message/Graph mapping, with a borrowed, injected Node interface.

No ROS imports, Node construction, executor, context, transport, or entry point.
The same serialized owner must operate the core, mapper, and borrowed Node.
Graph attribution is a snapshot, NOT per-message authentication.
"""
from copy import deepcopy
from dataclasses import dataclass

from readonly_state import READABLE, number, text


@dataclass(frozen=True)
class QosSpec:
    reliability: str = "best_effort"
    durability: str = "volatile"
    history: str = "keep_last"
    depth: int = 1


@dataclass(frozen=True)
class SourceSpec:
    topic: str
    node_name: str
    message_type: str


SOURCES = {
    "voltage_readout": SourceSpec("/PowerVoltage", "wheeltec_robot", "std_msgs/msg/Float32"),
    "raw_odometry": SourceSpec("/odom", "wheeltec_robot", "nav_msgs/msg/Odometry"),
    "filtered_odometry": SourceSpec("/odom_combined", "ekf_filter_node", "nav_msgs/msg/Odometry"),
}

MAX_PUBLISHER_DIAGNOSTIC_ENDPOINTS = 8


def publisher_diagnostic(endpoints, spec):
    """Describe the graph snapshot without including endpoint GIDs.

    This is explanatory evidence only. ``publisher_gid`` remains the sole
    admission check and keeps its existing exact name/namespace/type rules.
    """
    expected = dict(node_name=spec.node_name, node_namespace="/",
                    message_type=spec.message_type)
    observed = []
    for info in endpoints[:MAX_PUBLISHER_DIAGNOSTIC_ENDPOINTS]:
        node_name = info.node_name
        node_namespace = info.node_namespace
        message_type = info.topic_type
        observed.append(dict(
            node_name=node_name,
            node_namespace=node_namespace,
            message_type=message_type,
            matches=dict(node_name=node_name == expected["node_name"],
                         node_namespace=node_namespace == expected["node_namespace"],
                         message_type=message_type == expected["message_type"]),
        ))
    endpoint_count = len(endpoints)
    return dict(topic=spec.topic, endpoint_count=endpoint_count, expected=expected,
                observed=observed,
                observed_truncated=endpoint_count > MAX_PUBLISHER_DIAGNOSTIC_ENDPOINTS)


def odometry_fields(message):
    """Copy ROS-shaped fields; numeric/quaternion validation belongs to the core."""
    stamp = message.header.stamp
    if (type(stamp.sec) is not int or stamp.sec < 0 or
            type(stamp.nanosec) is not int or not 0 <= stamp.nanosec < 10**9):
        raise ValueError("invalid ROS stamp components")
    pose, twist = message.pose.pose, message.twist.twist
    return dict(frame_id=message.header.frame_id, child_frame_id=message.child_frame_id,
                position_m=tuple(getattr(pose.position, axis) for axis in "xyz"),
                orientation_xyzw=tuple(getattr(pose.orientation, axis) for axis in "xyzw"),
                linear_m_s=tuple(getattr(twist.linear, axis) for axis in "xyz"),
                angular_rad_s=tuple(getattr(twist.angular, axis) for axis in "xyz"),
                source_time_ns=stamp.sec * 10**9 + stamp.nanosec)


def publisher_gid(endpoints, spec):
    """Return (GID, failure); an empty/multiple/wrong source never counts as ready."""
    if len(endpoints) != 1:
        return None, "publisher_missing" if not endpoints else "multiple_publishers"
    info = endpoints[0]
    if (info.node_name != spec.node_name or info.node_namespace != "/" or
            info.topic_type != spec.message_type):
        return None, "unexpected_publisher"
    gid = info.endpoint_gid
    if (not isinstance(gid, (list, tuple, bytes, bytearray)) or not gid or
            any(type(item) is not int or not 0 <= item <= 255 for item in gid) or not any(gid)):
        return None, "invalid_publisher_gid"
    return tuple(gid), None


class MessageMapper:
    """Owns only its registered subscriptions and this simulated collector session.

    The caller must already have bound the core session externally. No identity
    verification, reconnect, live mode, wall-clock validation, or timer is added.
    A clock_valid callable supplies an external tri-state judgment, UNKNOWN by default.
    """

    def __init__(self, state, *, collector_session_id, graph_ttl_s=3.0,
                 clock_valid=lambda: None, clock_guard=None):
        identity = state.get_identity()
        if (identity["mode"] != "offline_contract" or
                identity["session_id"] != text(collector_session_id)):
            raise ValueError("requires a bound offline collector session")
        self.state, self.vehicle_id = state, identity["vehicle_id"]
        self.session_id = collector_session_id
        self.graph_ttl_s = number(graph_ttl_s)
        if self.graph_ttl_s <= 0:
            raise ValueError("graph TTL must be positive")
        self.clock_valid = clock_valid
        self.clock_guard = clock_guard
        self._node = None
        self._subscriptions = []
        self._closed = False
        self._last_now = None
        self._sequence = dict.fromkeys(READABLE, 0)
        self._epoch_number = dict.fromkeys(READABLE, 0)
        self._epochs = {kind: f"{collector_session_id}:{kind}:0" for kind in READABLE}
        self._gids = dict.fromkeys(READABLE)
        self._checked_at = dict.fromkeys(READABLE)
        self._gate_reason = dict.fromkeys(READABLE, "discovering")
        self._publisher_diagnostics = dict.fromkeys(READABLE)
        self._last_stamp = {}

    def _now(self):
        now = number(self.state.clock())
        if now < 0 or (self._last_now is not None and now < self._last_now):
            raise ValueError("local monotonic clock regressed")
        self._last_now = now
        return now

    def _same_session(self):
        return self.state.get_identity()["session_id"] == self.session_id

    def _error(self, reason):
        return dict(schema_version="0.1", mode="offline_contract", vehicle_id=self.vehicle_id,
                    session_id=self.session_id, status="error", data=None, reason=reason,
                    connection_scope="simulated_collector", transport_connected=None)

    def _invalidate(self, kind, reason):
        return self.state.invalidate_source(kind, vehicle_id=self.vehicle_id,
                                            session_id=self.session_id, reason=reason,
                                            source_epoch=self._epochs[kind])

    def _set_gate(self, kind, reason, gid=None):
        changed_gid = gid is not None and gid != self._gids[kind]
        if reason != self._gate_reason[kind] or changed_gid:
            self._epoch_number[kind] += 1
            self._epochs[kind] = f"{self.session_id}:{kind}:{self._epoch_number[kind]}"
            self._invalidate(kind, reason or "awaiting_observation")
        if changed_gid:
            self._gids[kind] = gid
            self._last_stamp.pop(kind, None)
        self._gate_reason[kind] = reason

    def _expire_graph(self, kind):
        checked = self._checked_at[kind]
        if checked is not None and self._now() - checked >= self.graph_ttl_s:
            self._set_gate(kind, "graph_snapshot_expired")

    def attach(self, node, *, message_types, qos_factory):
        """Register three subscriptions on a BORROWED Node; never construct one."""
        if self._closed or self._node is not None:
            raise RuntimeError("mapper cannot be reattached")
        if not self._same_session():
            raise RuntimeError("collector_session_mismatch")
        # Validate dependencies before allocating any borrowed-node resources.
        types = {kind: message_types[SOURCES[kind].message_type] for kind in READABLE}
        self._node = node
        try:
            for kind in READABLE:
                spec = SOURCES[kind]
                subscription = node.create_subscription(
                    types[kind], spec.topic, self._callback(kind), qos_factory(QosSpec()))
                if subscription is None:
                    raise RuntimeError("subscription_creation_returned_none")
                self._subscriptions.append(subscription)
                if subscription.topic_name != spec.topic:
                    raise RuntimeError("unexpected_topic_remap")
            self.refresh_graph()
        except BaseException:
            self.close("initialization_failed")
            raise

    def refresh_graph(self):
        if self._closed or self._node is None:
            return self._error("mapper_not_attached")
        if not self._same_session():
            return self._error("collector_session_mismatch")
        for kind, spec in SOURCES.items():
            try:
                endpoints = self._node.get_publishers_info_by_topic(spec.topic)
                self._publisher_diagnostics[kind] = publisher_diagnostic(endpoints, spec)
                gid, reason = publisher_gid(endpoints, spec)
            except (AttributeError, TypeError, ValueError, RuntimeError):
                self._publisher_diagnostics[kind] = dict(
                    topic=spec.topic, endpoint_count=None,
                    expected=dict(node_name=spec.node_name, node_namespace="/",
                                  message_type=spec.message_type),
                    observed=[], observed_truncated=False,
                    query_error_type="graph_query_failed",
                )
                gid, reason = None, "graph_query_failed"
            self._checked_at[kind] = self._now()
            self._set_gate(kind, reason, gid)
        return self.get_capabilities(self.vehicle_id)

    def _callback(self, kind):
        def receive(message):
            return self._receive(kind, message)
        return receive

    def _receive(self, kind, message):
        if self._closed:
            return self._error("mapper_stopped")
        if not self._same_session():
            return self._error("collector_session_mismatch")
        self._sequence[kind] += 1  # Only the injected native callback advances this.
        self._expire_graph(kind)
        if self._gate_reason[kind]:
            return self._error(self._gate_reason[kind])
        identity = dict(vehicle_id=self.vehicle_id, session_id=self.session_id,
                        sequence=self._sequence[kind], source_epoch=self._epochs[kind])
        try:
            if kind == "voltage_readout":
                result = self.state.observe_voltage(message.data, **identity)
            else:
                fields = odometry_fields(message)
                stamp = fields["source_time_ns"]
                if kind in self._last_stamp and stamp <= self._last_stamp[kind]:
                    self._invalidate(kind, "source_time_not_advancing")
                    return self._error("source_time_not_advancing")
                try:
                    if self.clock_guard is None:
                        validity = self.clock_valid()
                    else:
                        verdict = self.clock_guard.check_stamp(stamp)
                        validity = verdict["validity"]
                        if validity is False:
                            self._invalidate(kind, verdict["reason"])
                            return self._error(verdict["reason"])
                except Exception:
                    self._invalidate(kind, "clock_validation_failed")
                    return self._error("clock_validation_failed")
                result = self.state.observe_odometry(source=kind, source_clock_valid=validity,
                                                      **fields, **identity)
                if result["status"] == "ok":
                    self._last_stamp[kind] = stamp
        except (AttributeError, TypeError, ValueError, OverflowError):
            self._invalidate(kind, "invalid_message")
            return self._error("invalid_message")
        if result["status"] != "ok":
            self._invalidate(kind, result["reason"])
        return result

    def heartbeat_collector(self):
        if self._closed:
            return self._error("mapper_stopped")
        return self.state.heartbeat(vehicle_id=self.vehicle_id, session_id=self.session_id)

    def _query(self, method, vehicle_id, *, kind=None, **options):
        if not self._same_session():
            return self._error("collector_session_mismatch")
        if self._node is None:
            return self._error("mapper_not_attached")
        if vehicle_id == self.vehicle_id:
            for source in ([kind] if kind in READABLE else READABLE):
                self._expire_graph(source)
            if self.clock_guard is not None and not self._closed:
                try:
                    verdict = self.clock_guard.poll()
                    reason = (verdict["reason"] or "source_clock_unverified") if verdict["validity"] is not True else None
                except Exception:
                    reason = "clock_validation_failed"
                if reason:
                    for source in ("raw_odometry", "filtered_odometry"):
                        self._invalidate(source, reason)
                else:
                    # Header age can expire before reception TTL: never relabel
                    # a delayed-but-recently-received cached sample as fresh.
                    for source in ("raw_odometry", "filtered_odometry"):
                        if source not in self._last_stamp:
                            continue
                        try:
                            decision = self.clock_guard.check_stamp(self._last_stamp[source])
                            source_reason = (decision["reason"] or "source_clock_unverified") if decision["validity"] is not True else None
                        except Exception:
                            source_reason = "clock_validation_failed"
                        if source_reason:
                            self._invalidate(source, source_reason)
        result = method(vehicle_id, **options)
        result.update(connection_scope="simulated_collector", transport_connected=None,
                      collector_session_id=self.session_id, provenance="graph_snapshot")
        if kind in READABLE:
            checked = self._checked_at[kind]
            result.update(graph_age_ms=None if checked is None else (self._now() - checked) * 1000,
                          source_epoch=self._epochs[kind], source_gate=self._gate_reason[kind])
            diagnostic = self._publisher_diagnostics[kind]
            if diagnostic is not None:
                result["publisher_diagnostic"] = deepcopy(diagnostic)
        return result

    def get_battery_status(self, vehicle_id):
        return self._query(self.state.get_battery_status, vehicle_id, kind="voltage_readout")

    def get_state(self, vehicle_id, *, source="filtered_odometry", frame="odom_combined"):
        return self._query(self.state.get_state, vehicle_id, kind=source, source=source, frame=frame)

    def get_capabilities(self, vehicle_id):
        return self._query(self.state.get_capabilities, vehicle_id)

    def get_connection_status(self, vehicle_id):
        result = self._query(self.state.get_connection_status, vehicle_id)
        if result["data"] is not None:
            result["data"]["collector_alive"] = (
                result["data"]["connected"] and self._node is not None and not self._closed)
        return result

    def close(self, reason="mapper_stopped"):
        """Retry only owned subscription cleanup; never destroy a borrowed Node/context."""
        text(reason)
        self._closed = True
        remaining, failures = [], []
        if self._same_session():
            try:
                for kind in READABLE:
                    self._invalidate(kind, reason)
            except Exception as error:
                failures.append(type(error).__name__)
            finally:
                self.state.disconnect(reason)
        for subscription in self._subscriptions:
            try:
                if not self._node.destroy_subscription(subscription):
                    raise RuntimeError("subscription_cleanup_returned_false")
            except Exception as error:
                remaining.append(subscription)
                failures.append(type(error).__name__)
        self._subscriptions = remaining
        return dict(closed=True, cleanup_complete=not remaining and not failures, cleanup_errors=failures)
