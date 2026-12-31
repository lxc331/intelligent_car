"""Finite waypoint result ledger. No ROS imports, I/O, retries or goal dispatch.

One serialized owner must call this API. Bind the UUID from an accepted native
Action GoalHandle, then preferably pass its get_result_async().result().status.
Status snapshots are supported for observation but cannot prove result receipt.
"""
from __future__ import annotations

from enum import Enum, IntEnum
from uuid import UUID


class Status(IntEnum):
    UNKNOWN = 0
    ACCEPTED = 1
    EXECUTING = 2
    CANCELING = 3
    SUCCEEDED = 4
    CANCELED = 5
    ABORTED = 6


class TaskState(str, Enum):
    READY = "ready"
    RUNNING = "running"
    SUCCEEDED = "succeeded"
    CANCELED = "canceled"
    FAILED = "failed"
    COMPLETED_WITH_FAILURES = "completed_with_failures"


class FailurePolicy(str, Enum):
    STOP = "stop"
    SKIP_ABORTED = "skip_aborted"


def goal_uuid(value: str) -> str:
    """Require a nonzero UUID string; ROS byte arrays are converted by the caller."""
    if not isinstance(value, str):
        raise ValueError("goal UUID must be a string")
    result = UUID(value)
    if result.int == 0:
        raise ValueError("zero goal UUID is not an accepted goal identity")
    return result.hex


class TaskLedger:
    def __init__(self, waypoints, *, failure_policy=FailurePolicy.STOP):
        self.waypoints = tuple(waypoints)
        if (not self.waypoints or
                any(not isinstance(p, str) or not p for p in self.waypoints) or
                len(set(self.waypoints)) != len(self.waypoints)):
            raise ValueError("waypoint IDs must be nonempty, unique strings")
        self.failure_policy = FailurePolicy(failure_policy)
        self.state = TaskState.READY
        self.cursor = 0
        self.current_goal = None
        self.phase = Status.UNKNOWN
        self.completed = []
        self.failures = []
        self.events = []
        self._seen_goals = set()
        self._settled = False

    def _record(self, kind, **details):
        self.events.append(dict(sequence=len(self.events) + 1, kind=kind,
                                state=self.state.value, cursor=self.cursor,
                                goal_id=self.current_goal, **details))

    def bind_goal(self, value: str):
        """Explicit caller action after goal acceptance; never sends a ROS goal."""
        value = goal_uuid(value)
        if self.state != TaskState.READY:
            raise RuntimeError("task is not ready for another accepted goal")
        if value in self._seen_goals:
            raise ValueError("a new attempt requires a new UUID")
        self._seen_goals.add(value)
        self.current_goal = value
        self.phase = Status.ACCEPTED
        self._settled = False
        self.state = TaskState.RUNNING
        self._record("goal_bound", waypoint=self.waypoints[self.cursor])

    def observe(self, value: str, status: int) -> bool:
        """Consume one goal-specific status. True only for a new state change."""
        try:
            value = goal_uuid(value)
            if isinstance(status, bool) or not isinstance(status, int):
                raise ValueError("status must be an integer")
            status = Status(status)
        except (ValueError, TypeError, AttributeError):
            self._record("ignored_invalid_input")
            return False
        if value != self.current_goal:
            self._record("ignored_foreign_or_stale", observed_goal=value)
            return False
        if self._settled:
            self._record("ignored_settled_goal", status=status.name)
            return False
        if status == Status.UNKNOWN or status <= self.phase:
            self._record("ignored_duplicate_or_regressive", status=status.name)
            return False
        self.phase = status
        if status in (Status.ACCEPTED, Status.EXECUTING, Status.CANCELING):
            self._record("phase_changed", status=status.name)
            return True

        self._settled = True
        waypoint = self.waypoints[self.cursor]
        if status == Status.SUCCEEDED:
            self.completed.append(waypoint)
            self.cursor += 1
            self._next_or_finish()
        else:
            self.failures.append(dict(waypoint=waypoint, goal_id=value,
                                      status=status.name))
            if status == Status.CANCELED:
                self.state = TaskState.CANCELED
            elif self.failure_policy == FailurePolicy.SKIP_ABORTED:
                self.cursor += 1
                self._next_or_finish()
            else:
                self.state = TaskState.FAILED
        self._record("goal_finished", waypoint=waypoint, status=status.name)
        return True

    def _next_or_finish(self):
        if self.cursor < len(self.waypoints):
            self.state = TaskState.READY
        else:
            self.state = (TaskState.COMPLETED_WITH_FAILURES if self.failures
                          else TaskState.SUCCEEDED)

    def observe_snapshot(self, entries) -> bool:
        """Ignore array position. Conflicting statuses for this UUID are ambiguous.

        Historical GoalStatusArray is not a task queue. Prefer a goal-specific
        result future when integrating; this method never creates a goal binding.
        """
        matching = set()
        for value, status in entries:
            try:
                value = goal_uuid(value)
            except (ValueError, TypeError, AttributeError):
                continue
            if value == self.current_goal:
                if isinstance(status, bool) or not isinstance(status, int):
                    self._record("ignored_invalid_snapshot")
                    return False
                matching.add(status)
        if len(matching) != 1:
            self._record("ignored_ambiguous_snapshot" if matching
                         else "ignored_empty_or_unrelated_snapshot")
            return False
        return self.observe(self.current_goal, matching.pop())

    def snapshot(self):
        """JSON-friendly copy; event sequence does not rely on the vehicle clock."""
        return dict(state=self.state.value, cursor=self.cursor,
                    current_goal=self.current_goal, phase=self.phase.name,
                    failure_policy=self.failure_policy.value,
                    completed=list(self.completed),
                    failures=[dict(row) for row in self.failures],
                    events=[dict(row) for row in self.events],
                    dispatched_goals=0)
