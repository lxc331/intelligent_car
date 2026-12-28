# -*- coding: utf-8 -*-
"""Background control and verification for the vendor color-tracking process.

The UI only reads cached state and never opens SSH or blocks on a remote
command. One service instance owns one vehicle's persistent SSH connection.
"""
import hashlib
import os
import queue
import re
import shlex
import socket
import threading
import time


PROCESS_PATH = "/home/ubuntu/ros2_ws/install/example/lib/example/color_track_pick"
PROCESS_PATTERN = "/home/ubuntu/ros2_ws/install/example/lib/example/[c]olor_track_pick"
LAUNCHER_PATTERN = "/opt/ros/humble/bin/ros2 launch example [c]olor_track_pick.launch.py"
RUNNER_PATTERN = "/opt/ros/humble/bin/ros2 run example [c]olor_track_pick"

STATUS_SCRIPT = r"""
pids=$(pgrep -f '%s') || [ "$?" -eq 1 ] || exit 2
if [ -n "$pids" ]; then
  printf 'RUNNING=%%s\n' "$(printf '%%s' "$pids" | tr '\n' ',')"
else
  printf 'STOPPED\n'
fi
""" % PROCESS_PATTERN

START_SCRIPT = r"""
if pgrep -f '%s' >/dev/null 2>&1; then
  printf 'ALREADY_RUNNING\n'
  exit 0
fi
: > /tmp/carapp_color_track_pick.log
nohup setsid ros2 run example color_track_pick \
  --ros-args -p debug:=false -p display:=false \
  >> /tmp/carapp_color_track_pick.log 2>&1 < /dev/null &
pid=$!
i=0
while [ $i -lt 40 ]; do
  if pgrep -f '%s' >/dev/null 2>&1; then
    printf 'STARTED=%%s\n' "$pid"
    exit 0
  fi
  sleep .25
  i=$((i + 1))
done
printf 'START_FAILED=%%s\n' "$pid"
exit 1
""" % (PROCESS_PATTERN, PROCESS_PATTERN)

STOP_SCRIPT = r"""
all_pids() {
  {
    pgrep -f '%s' || true
    pgrep -f '%s' || true
    pgrep -f '%s' || true
  } | sort -u | tr '\n' ' '
}
pids=$(all_pids)
if [ -n "$pids" ]; then
  for pid in $(all_pids); do
    kill -KILL "$pid" 2>/dev/null || true
  done
  sleep .5
fi
if [ -n "$(all_pids)" ]; then
  printf 'STOP_FAILED\n'
  exit 1
fi
printf 'STOPPED\n'
""" % (PROCESS_PATTERN, LAUNCHER_PATTERN, RUNNER_PATTERN)

_ANSI = re.compile(r"\x1b\[[0-?]*[ -/]*[@-~]")


class RemoteProcessError(RuntimeError):
    pass


def parse_process_status(output):
    """Return ``(running, pids)`` from the fixed status command output."""
    for raw in str(output or "").splitlines():
        line = _ANSI.sub("", raw).strip()
        if line == "STOPPED":
            return False, ()
        if line.startswith("RUNNING="):
            values = [item for item in line.split("=", 1)[1].split(",") if item]
            try:
                return bool(values), tuple(int(item) for item in values)
            except ValueError as exc:
                raise RemoteProcessError("无法解析原生态识别进程 PID") from exc
    raise RemoteProcessError("无法确认原生态识别进程状态")


def _container_command(script):
    # Status only needs procfs. Loading the ROS workspace on every poll is costly.
    if script == STATUS_SCRIPT:
        return shlex.join([
            "sudo", "-n", "docker", "exec", "-u", "ubuntu", "ClawPi",
            "sh", "-c", script,
        ])
    inner = (
        "source /home/ubuntu/.zshrc >/dev/null 2>&1; "
        "source /opt/ros/humble/setup.bash >/dev/null 2>&1; "
        "source /home/ubuntu/ros2_ws/install/setup.bash >/dev/null 2>&1; "
        "export ROS_LOCALHOST_ONLY=1 ROS_DOMAIN_ID=0; " + script
    )
    return shlex.join([
        "sudo", "-n", "docker", "exec", "-e", "ROS_LOCALHOST_ONLY=1",
        "-u", "ubuntu", "ClawPi", "zsh", "-lc", inner,
    ])


class SSHProcessConnection:
    """Small persistent SSH transport dedicated to process management."""

    def __init__(self, host, username, password="", port=22, profile_id="",
                 known_hosts=""):
        self.host = str(host)
        self.username = str(username)
        self.password = password or ""
        self.port = int(port)
        self.profile_id = str(profile_id or "")
        self.known_hosts = str(known_hosts or "")
        self.client = None

    @property
    def connected(self):
        client = self.client
        return bool(client is not None and client.get_transport()
                    and client.get_transport().is_active())

    def close(self):
        client, self.client = self.client, None
        if client is not None:
            try:
                client.close()
            except Exception:
                pass

    def connect(self):
        if self.connected:
            return
        self.close()
        import paramiko

        client = paramiko.SSHClient()
        client.load_system_host_keys()
        if self.known_hosts and os.path.isfile(self.known_hosts):
            client.load_host_keys(self.known_hosts)

        owner = self

        class RememberNewKey(paramiko.MissingHostKeyPolicy):
            def missing_host_key(self, ssh, hostname, key):
                fingerprint = hashlib.sha256(key.asbytes()).digest()
                import base64
                print("首次连接主机指纹 SHA256:%s" %
                      base64.b64encode(fingerprint).decode().rstrip("="))
                ssh.get_host_keys().add(hostname, key.get_name(), key)
                if owner.known_hosts:
                    os.makedirs(os.path.dirname(owner.known_hosts), exist_ok=True)
                    ssh.save_host_keys(owner.known_hosts)

        client.set_missing_host_key_policy(RememberNewKey())
        sock = socket.create_connection((self.host, self.port), timeout=8)
        alias = (self.profile_id + "@" if self.profile_id else "") + self.host
        try:
            client.connect(
                alias, port=self.port, sock=sock, username=self.username,
                password=self.password or None,
                look_for_keys=not bool(self.password),
                allow_agent=not bool(self.password), timeout=12,
                auth_timeout=20, banner_timeout=20,
            )
        except Exception:
            sock.close()
            client.close()
            raise
        client.get_transport().set_keepalive(10)
        self.client = client

    def run(self, script, timeout=15):
        self.connect()
        client = self.client
        if client is None:
            raise RemoteProcessError("SSH 未连接")
        _, stdout, stderr = client.exec_command(
            _container_command(script), timeout=timeout)
        stdout.channel.settimeout(timeout)
        out = stdout.read(256 * 1024).decode("utf-8", "replace")
        err = stderr.read(64 * 1024).decode("utf-8", "replace")
        status = stdout.channel.recv_exit_status()
        if status:
            raise RemoteProcessError(err.strip() or "车端命令失败，退出码 %d" % status)
        return out


class ColorTrackProcessService:
    """Own the request/verification loop for one vehicle."""

    REFRESH_INTERVAL = 10.0
    OPERATION_TIMEOUT = 40.0

    def __init__(self, host, username, password="", port=22, profile_id="",
                 known_hosts="", label="", log=None, connection_factory=None):
        self.label = label or profile_id or host
        self.log = log or (lambda text: None)
        self._connection_factory = connection_factory or (lambda: SSHProcessConnection(
            host, username, password=password, port=port, profile_id=profile_id,
            known_hosts=known_hosts))
        self._lock = threading.RLock()
        self._queue = queue.Queue()
        self._closed = threading.Event()
        self._last_refresh_request = 0.0
        self._state = {
            "known": False,
            "running": False,
            "busy": False,
            "pids": (),
            "error": "",
            "updated": 0.0,
        }
        self._operation_deadline = 0.0
        self._thread = threading.Thread(
            target=self._run, daemon=True,
            name="native-process:%s" % self.label)
        self._thread.start()

    def snapshot(self):
        with self._lock:
            if (self._state["busy"] and self._operation_deadline
                    and time.monotonic() > self._operation_deadline):
                self._state["busy"] = False
                self._state["error"] = "车端进程操作超时"
                self._operation_deadline = 0.0
            result = dict(self._state)
            result["pids"] = tuple(result.get("pids") or ())
            return result

    def request_refresh(self, *, interval=None):
        if self._closed.is_set():
            return False
        interval = self.REFRESH_INTERVAL if interval is None else max(0., interval)
        now = time.monotonic()
        with self._lock:
            if self._state["busy"]:
                return False
            if now - self._last_refresh_request < interval:
                return False
            self._last_refresh_request = now
        self._queue.put(("refresh", None))
        return True

    def request_toggle(self):
        if self._closed.is_set():
            return False
        with self._lock:
            if self._state["busy"]:
                return False
            self._state["busy"] = True
            self._state["error"] = ""
            self._operation_deadline = time.monotonic() + self.OPERATION_TIMEOUT
        self._queue.put(("toggle", None))
        return True

    def _update(self, **values):
        with self._lock:
            self._state.update(values)
            self._state["updated"] = time.monotonic()

    def _execute(self, script, timeout=15):
        connection = self._connection_factory()
        try:
            return connection.run(script, timeout=timeout)
        finally:
            connection.close()

    def _read(self):
        running, pids = parse_process_status(
            self._execute(STATUS_SCRIPT, timeout=12))
        self._update(known=True, running=running, pids=pids, error="")
        return running

    def _toggle(self):
        current = self._read()
        target = not current
        self.log("%s原生态识别+跟踪进程：正在%s" %
                 (self.label, "开启" if target else "关闭"))
        command_error = None
        try:
            self._execute(START_SCRIPT if target else STOP_SCRIPT, timeout=22)
        except Exception as exc:
            # Killing the process tree can close the SSH channel before its exit
            # status arrives. The real process state is the authoritative result.
            command_error = exc
        if self._read() != target:
            if command_error is not None:
                raise command_error
            raise RemoteProcessError(
                "命令已发送，但车端进程状态未变为%s" % ("开启" if target else "关闭"))
        self.log("%s原生态识别+跟踪进程已%s" %
                 (self.label, "开启" if target else "关闭"))

    def _run(self):
        while not self._closed.is_set():
            try:
                action, _ = self._queue.get(timeout=.5)
            except queue.Empty:
                continue
            if action == "close":
                return
            try:
                if action == "toggle":
                    self._toggle()
                else:
                    self._read()
            except Exception as exc:
                message = str(exc) or type(exc).__name__
                self._update(error=message)
                self.log("%s原生态识别+跟踪进程操作失败：%s" % (self.label, message))
            finally:
                if action == "toggle":
                    self._operation_deadline = 0.0
                    self._update(busy=False)

    def close(self):
        if self._closed.is_set():
            return
        self._closed.set()
        self._queue.put(("close", None))
        if self._thread.is_alive() and self._thread is not threading.current_thread():
            self._thread.join(timeout=1.5)


class NativeVisionProcessManager:
    """Per-vehicle manager used by the global top bar."""

    def __init__(self, *, username="pi", password="", port=22, known_hosts="",
                 log=None, connection_factory=None):
        self.username = username
        self.password = password
        self.port = int(port)
        self.known_hosts = known_hosts
        self.log = log or (lambda text: None)
        self._connection_factory = connection_factory
        self._lock = threading.Lock()
        self._services = {}

    def _service(self, vehicle_id, host, name=""):
        key = (vehicle_id, host)
        with self._lock:
            service = self._services.get(key)
            if service is None:
                factory = self._connection_factory
                service = ColorTrackProcessService(
                    host, self.username, password=self.password, port=self.port,
                    profile_id=vehicle_id, known_hosts=self.known_hosts,
                    label=name or vehicle_id or host, log=self.log,
                    connection_factory=factory)
                self._services[key] = service
            return service

    def snapshot(self, vehicle_id, host, name=""):
        if not host:
            return dict(known=False, running=False, busy=False, pids=(),
                        error="尚未连接车辆", updated=0.0)
        return self._service(vehicle_id, host, name).snapshot()

    def refresh(self, vehicle_id, host, name=""):
        if not host:
            return False
        return self._service(vehicle_id, host, name).request_refresh()

    def toggle(self, vehicle_id, host, name=""):
        if not host:
            return False
        return self._service(vehicle_id, host, name).request_toggle()

    def close(self):
        with self._lock:
            services = list(self._services.values())
            self._services.clear()
        for service in services:
            service.close()
