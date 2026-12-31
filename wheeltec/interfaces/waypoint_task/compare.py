"""Deterministic offline cases; optional exclusive JSON evidence output."""
from __future__ import annotations

import argparse
import json
import platform
import sys
from pathlib import Path

from vendor_harness import A, B, C, PINNED, cases, go2_result_branch, vendor_contract, vendor_run


def improved_run(case):
    from task_state import FailurePolicy, TaskLedger

    task = TaskLedger([f"p{i}" for i in range(case["points"])],
                      failure_policy=FailurePolicy.STOP)
    task.bind_goal(A)
    uuids = [A, B, C]
    for batch in case["batches"]:
        task.observe_snapshot(batch)
        # This is an explicit test caller emulating accepted GoalHandles.
        # The module itself never dispatches a goal.
        if task.state.value == "ready":
            task.bind_goal(uuids[task.cursor])
    return task.snapshot()


def improved_contract(case, result):
    name = case["name"]
    expected_cursor = {
        "success": 1, "duplicate_terminal": 1, "multiple_waypoints": 2,
        "last_waypoint": 2, "failure_consistency": 1, "old_goal_after_next": 1,
    }.get(name, 0)
    expected_state = {
        "canceled": "canceled", "aborted": "failed",
        "failure_consistency": "failed", "last_waypoint": "succeeded",
    }.get(name, "running")
    expected_failure = {"canceled": "CANCELED", "aborted": "ABORTED",
                        "failure_consistency": "ABORTED"}.get(name)
    return (result["cursor"] == expected_cursor and
            result["state"] == expected_state and
            result["completed"] == [f"p{i}" for i in range(expected_cursor)] and
            [row["status"] for row in result["failures"]] ==
            ([expected_failure] if expected_failure else []) and
            result["dispatched_goals"] == 0)


def generate(include_improved=False):
    rows = []
    for case in cases():
        actual = vendor_run(case)
        row = dict(case=case, original=actual,
                   original_contract_ok=vendor_contract(case, actual))
        if include_improved:
            row["improved"] = improved_run(case)
            row["improved_contract_ok"] = improved_contract(case, row["improved"])
        rows.append(row)
    return dict(kind="OFFLINE_AST_STUB_COMPARISON", python=sys.version.split()[0],
                platform=platform.platform(), vendor_sha256=PINNED,
                no_ros_nodes=True, no_network=True,
                cases=rows,
                go2_terminal_branch={s: go2_result_branch(s)
                                     for s in ("SUCCEEDED", "CANCELED", "FAILED")})


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--improved", action="store_true")
    parser.add_argument("--output", type=Path)
    args = parser.parse_args()
    result = generate(args.improved)
    text = json.dumps(result, ensure_ascii=False, indent=2) + "\n"
    if args.output:
        args.output.parent.mkdir(parents=True, exist_ok=True)
        with args.output.open("x", encoding="utf-8") as stream:
            stream.write(text)
        bad = sum(not row["original_contract_ok"] for row in result["cases"])
        print(f"evidence={args.output}; cases={len(result['cases'])}; vendor_contract_mismatches={bad}")
        if args.improved:
            bad_new = sum(not row["improved_contract_ok"] for row in result["cases"])
            print(f"improved_contract_mismatches={bad_new}")
    else:
        print(text, end="")


if __name__ == "__main__":
    main()
