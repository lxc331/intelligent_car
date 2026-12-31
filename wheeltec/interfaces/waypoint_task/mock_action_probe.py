"""Opt-in, localhost-only NavigateToPose mock. Never starts Nav2 or hardware.

Run in a shell with the existing Jazzy installation sourced. This tests result
plumbing only: the mock does not plan, drive, publish cmd_vel, or simulate physics.
"""
from __future__ import annotations

import argparse
import json
import os
import platform
import tempfile
import threading
import time
from pathlib import Path
from uuid import UUID, uuid4

from task_state import TaskLedger


LOOPBACK_PROFILE = """<?xml version="1.0" encoding="UTF-8"?>
<profiles xmlns="http://www.eprosima.com/XMLSchemas/fastRTPS_Profiles">
  <transport_descriptors><transport_descriptor>
    <transport_id>waypoint_loopback</transport_id><type>UDPv4</type>
    <interfaceWhiteList><address>127.0.0.1</address></interfaceWhiteList>
  </transport_descriptor></transport_descriptors>
  <participant profile_name="waypoint_local_only" is_default_profile="true"><rtps>
    <userTransports><transport_id>waypoint_loopback</transport_id></userTransports>
    <useBuiltinTransports>false</useBuiltinTransports>
  </rtps></participant>
</profiles>
"""


def await_future(future, timeout=4.0):
    ready = threading.Event()
    future.add_done_callback(lambda _: ready.set())
    if not ready.wait(timeout):
        raise TimeoutError("local mock action future timed out")
    return future.result()


def probe(runtime):
    profile = runtime / "loopback.xml"
    profile.write_text(LOOPBACK_PROFILE, encoding="utf-8")
    os.environ.update(ROS_DOMAIN_ID="87", ROS_LOCALHOST_ONLY="1",
                      ROS_AUTOMATIC_DISCOVERY_RANGE="LOCALHOST", ROS_STATIC_PEERS="",
                      RMW_IMPLEMENTATION="rmw_fastrtps_cpp",
                      FASTRTPS_DEFAULT_PROFILES_FILE=str(profile),
                      FASTDDS_DEFAULT_PROFILES_FILE=str(profile),
                      ROS_LOG_DIR=str(runtime / "ros_logs"))
    os.environ.pop("ROS_DISCOVERY_SERVER", None)

    import rclpy
    from nav2_msgs.action import NavigateToPose
    from rclpy.action import ActionClient, ActionServer, CancelResponse, GoalResponse
    from rclpy.callback_groups import ReentrantCallbackGroup
    from rclpy.context import Context
    from rclpy.executors import MultiThreadedExecutor
    from rclpy.node import Node

    context = Context()
    rclpy.init(context=context)
    suffix = uuid4().hex[:12]
    action_name = f"/wheeltec_offline_{suffix}/navigate_to_pose"
    server_node = Node(f"offline_server_{suffix}", context=context)
    client_node = Node(f"offline_client_{suffix}", context=context)
    group = ReentrantCallbackGroup()

    def execute(handle):
        # x is only a deterministic mock case selector, never a real location.
        mode = int(handle.request.pose.pose.position.x)
        if mode == 0:
            handle.succeed()
        elif mode == 1:
            handle.abort()
        else:
            deadline = time.monotonic() + 3.0
            while not handle.is_cancel_requested and time.monotonic() < deadline:
                time.sleep(0.01)
            if handle.is_cancel_requested:
                handle.canceled()
            else:
                handle.abort()  # A missed cancel makes the assertion fail.
        return NavigateToPose.Result()

    server = ActionServer(server_node, NavigateToPose, action_name, execute,
                          callback_group=group,
                          goal_callback=lambda _: GoalResponse.ACCEPT,
                          cancel_callback=lambda _: CancelResponse.ACCEPT)
    client = ActionClient(client_node, NavigateToPose, action_name)
    executor = MultiThreadedExecutor(num_threads=4, context=context)
    executor.add_node(server_node)
    executor.add_node(client_node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    rows = []
    try:
        if not client.wait_for_server(timeout_sec=3.0):
            raise TimeoutError("unique local mock server not discovered")
        for mode, name, expected_status, expected_state in (
                (0, "success", 4, "succeeded"),
                (1, "abort", 6, "failed"),
                (2, "cancel", 5, "canceled")):
            goal = NavigateToPose.Goal()
            goal.pose.header.frame_id = "offline_test_frame"
            goal.pose.pose.position.x = float(mode)
            goal.pose.pose.orientation.w = 1.0
            handle = await_future(client.send_goal_async(goal))
            if not handle.accepted:
                raise AssertionError("mock unexpectedly rejected its own goal")
            identity = UUID(bytes=bytes(handle.goal_id.uuid)).hex
            ledger = TaskLedger(["mock_station"])
            ledger.bind_goal(identity)
            result_future = handle.get_result_async()
            if name == "cancel":
                cancel = await_future(handle.cancel_goal_async())
                if not any(bytes(item.goal_id.uuid) == bytes(handle.goal_id.uuid)
                           for item in cancel.goals_canceling):
                    raise AssertionError("mock cancel request was not accepted")
            result = await_future(result_future)
            ledger.observe(identity, result.status)
            ledger.observe(identity, result.status)  # Result delivered twice.
            snapshot = ledger.snapshot()
            passed = (result.status == expected_status and
                      snapshot["state"] == expected_state and
                      len(snapshot["completed"]) == (1 if name == "success" else 0) and
                      len(snapshot["failures"]) == (0 if name == "success" else 1))
            rows.append(dict(case=name, action_status=result.status,
                             ledger=snapshot, passed=passed))
            if not passed:
                raise AssertionError(f"local mock {name} contract failed")
    finally:
        executor.shutdown(timeout_sec=3.0)
        thread.join(timeout=3.0)
        client.destroy()
        server.destroy()
        client_node.destroy_node()
        server_node.destroy_node()
        context.shutdown()
    return dict(kind="JAZZY_LOCAL_MOCK_ACTION_ONLY", ros_distro=os.environ["ROS_DISTRO"],
                architecture=platform.machine(), python=platform.python_version(),
                domain=87, discovery="LOCALHOST", transport_interface="127.0.0.1",
                action_name=action_name, cases=rows, executor_stopped=not thread.is_alive(),
                nav2_started=False, hardware_started=False, cmd_vel_published=False,
                humble_arm64_verified=False)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--run-local-only", action="store_true", required=True)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    if os.environ.get("ROS_DISTRO") != "jazzy":
        parser.error("this probe is validated only with the existing Jazzy environment")
    if args.output.exists():
        parser.error("evidence already exists; use a new output name")
    with tempfile.TemporaryDirectory(prefix="wheeltec_waypoint_mock_") as runtime:
        result = probe(Path(runtime))
    args.output.parent.mkdir(parents=True, exist_ok=True)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, ensure_ascii=False, indent=2)
        stream.write("\n")
    print(f"Jazzy local mock: {len(result['cases'])}/3 passed; "
          f"executor_stopped={result['executor_stopped']}; evidence={args.output}")


if __name__ == "__main__":
    main()
