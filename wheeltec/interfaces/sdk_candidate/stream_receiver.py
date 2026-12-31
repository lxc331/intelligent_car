"""Explicit, bounded POSIX child-pipe receiver. No SSH command, ROS or CLI default.

Caller supplies an authorized argv factory for a NEW producer after gate.open.
No shell, stdin, network listener, retry, driver or control dispatch is provided.
One serialized owner; observer/stop callbacks must return promptly and not mutate
the gate. Killing a local transport is NOT remote collector/hardware stop proof.
"""
from dataclasses import dataclass
import os
import selectors
import signal
import subprocess
import time

from readonly_state import number
from readonly_stream import MAX_LINE_BYTES


@dataclass(frozen=True)
class ReceiverLimits:
    max_run_s: float = 45.
    poll_s: float = .05
    exit_grace_s: float = .5
    terminate_grace_s: float = 1.
    max_stderr_bytes: int = 65536

    def __post_init__(self):
        for name, ceiling in (("max_run_s", 65.), ("poll_s", .25),
                              ("exit_grace_s", 2.), ("terminate_grace_s", 2.)):
            if not 0 < number(getattr(self, name)) <= ceiling:
                raise ValueError("invalid receiver timing limit")
        if type(self.max_stderr_bytes) is not int or not 0 < self.max_stderr_bytes <= 1024**2:
            raise ValueError("invalid stderr byte limit")


class BoundedLines:
    """Byte limit before decoding/JSON, strict UTF-8 and mandatory final newline."""

    def __init__(self):
        self.pending = b""

    def feed(self, chunk):
        # The receiver reads at most 4096 bytes per call. Never accumulate an
        # unbounded read()/readline() result from an untrusted producer.
        if not isinstance(chunk, bytes) or len(chunk) > 4096:
            raise ValueError("invalid_read_chunk")
        buffer = self.pending + chunk
        lines = []
        while b"\n" in buffer:
            raw, buffer = buffer.split(b"\n", 1)
            if len(raw) > MAX_LINE_BYTES:
                raise ValueError("stdout_line_too_long")
            lines.append(raw.decode("utf-8", errors="strict"))
        if len(buffer) > MAX_LINE_BYTES:
            raise ValueError("stdout_line_too_long")
        self.pending = buffer
        return lines

    def finish(self):
        if self.pending:
            raise ValueError("truncated_stdout_line")


def _finish_child(process, limits):
    """Only this newly spawned session/process group, never global pkill."""
    signals, errors = [], []
    try:
        process.wait(timeout=limits.exit_grace_s)
    except subprocess.TimeoutExpired:
        pass
    except (OSError, KeyboardInterrupt) as error:
        errors.append("initial_wait:" + type(error).__name__)
    for signum in (signal.SIGTERM, signal.SIGKILL):
        try:
            os.killpg(process.pid, 0)
        except ProcessLookupError:
            break
        except KeyboardInterrupt as error:
            errors.append("group_probe:" + type(error).__name__)
            continue
        except OSError as error:
            errors.append(type(error).__name__)
            break
        try:
            os.killpg(process.pid, signum)
            signals.append(signal.Signals(signum).name)
        except ProcessLookupError:
            break
        except KeyboardInterrupt as error:
            errors.append("group_signal:" + type(error).__name__)
            continue
        except OSError as error:
            errors.append(type(error).__name__)
            break
        try:
            process.wait(timeout=limits.terminate_grace_s)
        except subprocess.TimeoutExpired:
            continue
        except (OSError, KeyboardInterrupt) as error:
            errors.append("signal_wait:" + type(error).__name__)
        # Parent reaped; any still-alive descendant in the owned group gets
        # the next escalation. Escaped sessions/remote processes are not proven.
    if process.poll() is None:
        # A further Ctrl+C can interrupt the wait AFTER SIGKILL was sent. Retry
        # a bounded reap; never turn that interruption into a clean exit claim.
        for _ in range(2):
            try:
                process.wait(timeout=limits.terminate_grace_s)
                break
            except KeyboardInterrupt as error:
                errors.append("final_wait:" + type(error).__name__)
            except (OSError, subprocess.TimeoutExpired) as error:
                errors.append("final_wait:" + type(error).__name__)
                break
    for pipe in (process.stdout, process.stderr):
        if pipe is not None:
            try:
                pipe.close()
            except (OSError, KeyboardInterrupt) as error:
                errors.append("pipe_close:" + type(error).__name__)
    return dict(child_reaped=process.poll() is not None, returncode=process.returncode,
                local_signals=signals, cleanup_errors=errors)


def receive_process(command_factory, gate, *, peer_id, binding_reviewed=False,
                    clock_bounds=None, limits=None, on_view=None, stop_requested=None, on_line=None):
    """Explicit opt-in library entry. Factory receives a fresh PUBLIC challenge.

    A future SSH caller must separately pin identity, disallow prompts and bound
    remote runtime. This function never interprets argv or supplies credentials.
    stderr is drained and counted, not retained/output or mixed into JSONL.
    """
    limits = ReceiverLimits() if limits is None else limits
    if not isinstance(limits, ReceiverLimits) or not callable(command_factory):
        raise ValueError("receiver limits and argv factory required")
    if on_view is not None and not callable(on_view):
        raise ValueError("observer must be callable")
    if on_line is not None and not callable(on_line):
        raise ValueError("accepted-line observer must be callable")
    if stop_requested is not None and not callable(stop_requested):
        raise ValueError("stop callback must be callable")
    generation = gate.open(peer_id=peer_id, binding_reviewed=binding_reviewed, clock_bounds=clock_bounds)
    report = dict(mode="local_pipe_receiver_trial", reason="not_started", frames=0,
                  stderr_bytes=0, child_pid=None, child_reaped=True, returncode=None,
                  local_signals=[], cleanup_errors=[], collector_stop_seen=False,
                  remote_cleanup_verified=False, hardware_stop_verified=False)
    process = None
    selector = None
    decoder = BoundedLines()
    started = time.monotonic()
    stop_seen_at = None
    stdout_eof_at = None
    stderr_eof = False

    def observe():
        view = gate.view()
        if on_view is not None:
            on_view(view)
        return view

    try:
        observe()
        if stop_requested is not None and stop_requested():
            report["reason"] = "cancelled"
            return report
        selector = selectors.DefaultSelector()
        command = command_factory(generation)
        if (not isinstance(command, (tuple, list)) or not command or
                any(not isinstance(arg, str) or not arg or "\0" in arg for arg in command)):
            raise ValueError("requires a nonempty argv list, not a shell command")
        process = subprocess.Popen(command, stdin=subprocess.DEVNULL, stdout=subprocess.PIPE,
                                   stderr=subprocess.PIPE, shell=False, close_fds=True,
                                   start_new_session=True, bufsize=0)
        report["child_pid"] = process.pid
        for name, pipe in (("stdout", process.stdout), ("stderr", process.stderr)):
            os.set_blocking(pipe.fileno(), False)
            selector.register(pipe, selectors.EVENT_READ, name)
        while True:
            now = time.monotonic()
            if stop_requested is not None and stop_requested():
                report["reason"] = "cancelled"
                break
            if now - started >= limits.max_run_s:
                report["reason"] = "receiver_duration_elapsed"
                break
            if stdout_eof_at is not None and now - stdout_eof_at >= limits.exit_grace_s:
                report["reason"] = "stderr_drain_timeout"
                break
            if (stdout_eof_at is None and stop_seen_at is not None and
                    now - stop_seen_at >= limits.exit_grace_s):
                report["reason"] = "stop_without_eof"
                break
            view = observe()  # Includes idle periods, not just arrival callbacks.
            if (stdout_eof_at is None and not view["stream_open"] and
                    view["reason"] != "collector_stopped"):
                report["reason"] = view["reason"]
                break
            finished = False
            for key, _ in selector.select(timeout=limits.poll_s):
                try:
                    chunk = os.read(key.fileobj.fileno(), 4096)
                except BlockingIOError:
                    continue
                if not chunk:
                    selector.unregister(key.fileobj)
                    if key.data == "stdout":
                        decoder.finish()
                        report["reason"] = "collector_stopped" if report["collector_stop_seen"] else "eof_without_stop"
                        stdout_eof_at = time.monotonic()
                        if gate.view()["stream_open"]:
                            gate.close(generation, report["reason"])
                        observe()  # Clear values now, NOT after stderr/wait cleanup.
                    else:
                        stderr_eof = True
                    if stdout_eof_at is not None and stderr_eof:
                        finished = True
                        break
                    continue
                if key.data == "stderr":
                    report["stderr_bytes"] += len(chunk)
                    if report["stderr_bytes"] > limits.max_stderr_bytes:
                        report["reason"] = "stderr_limit_exceeded"
                        finished = True
                        break
                    continue
                if report["collector_stop_seen"]:
                    raise ValueError("stdout_after_stop")
                lines = decoder.feed(chunk)
                for index, line in enumerate(lines):
                    if not gate.accept_line(line, generation=generation):
                        report["reason"] = "invalid_stream_frame"
                        finished = True
                        break
                    report["frames"] += 1
                    if on_line is not None:
                        on_line(line)
                    view = observe()
                    if view["reason"] == "collector_stopped":
                        if index != len(lines) - 1 or decoder.pending:
                            raise ValueError("stdout_after_stop")
                        report["collector_stop_seen"] = True
                        stop_seen_at = time.monotonic()
                if finished:
                    break
            if finished:
                break
    except KeyboardInterrupt:
        report["reason"] = "keyboard_interrupt"
    except Exception as error:
        report.update(reason="receiver_error", error_type=type(error).__name__)
    finally:
        # Clear the data plane BEFORE waiting/signalling a potentially hung child.
        if gate.view()["stream_open"]:
            gate.close(generation, report["reason"])
        try:
            observe()
        except (Exception, KeyboardInterrupt) as error:
            report["observer_final_error"] = type(error).__name__
        if selector is not None:
            try:
                selector.close()
            except (OSError, KeyboardInterrupt) as error:
                report["cleanup_errors"].append("selector_close:" + type(error).__name__)
        if process is not None:
            cleanup = _finish_child(process, limits)
            report["cleanup_errors"].extend(cleanup.pop("cleanup_errors"))
            report.update(cleanup)
        if report["reason"] == "collector_stopped" and report["returncode"] != 0:
            report["reason"] = "child_exit_not_zero"
        report["clean_local_exit"] = bool(report["reason"] == "collector_stopped" and
                                           report["returncode"] == 0 and report["child_reaped"] and
                                           not report["local_signals"] and not report["cleanup_errors"] and
                                           "observer_final_error" not in report)
        report["final_view"] = gate.view()
    return report
