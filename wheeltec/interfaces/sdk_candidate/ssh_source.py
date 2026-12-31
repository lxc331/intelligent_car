"""Prepared WheelTec SSH argv, never executed by this module. No driver startup.

Endpoint is separate from vehicle identity. Only public known_hosts is read; the
private identity file is handed to OpenSSH, never opened or returned as content.
"""
import base64
from dataclasses import dataclass
from vehicle_binding import VehicleBinding
import hashlib
import ipaddress
import json
from pathlib import Path, PurePosixPath
import re
import shlex


@dataclass(frozen=True)
class SSHProfile:
    vehicle_id: str
    peer_id: str
    endpoint: str
    user: str
    known_hosts: str
    identity_file: str
    code_dir: str
    runtime_dir: str
    binding: VehicleBinding
    port: int = 22

    def __post_init__(self):
        if isinstance(self.binding, dict):
            object.__setattr__(self, 'binding', VehicleBinding(**self.binding))
        if not isinstance(self.binding, VehicleBinding) or (self.vehicle_id, self.endpoint) != (self.binding.vehicle_id, self.binding.endpoint):
            raise ValueError('SSH profile must match explicit vehicle binding')
        if not self.vehicle_id.strip() or not self.peer_id.startswith('ssh-ed25519:SHA256:'):
            raise ValueError('explicit vehicle and public peer binding required')
        ipaddress.ip_address(self.endpoint)  # No discovery, DNS guesses or fallback endpoints.
        if not re.fullmatch(r'[A-Za-z_][A-Za-z0-9_-]*', self.user):
            raise ValueError('invalid SSH user')
        if type(self.port) is not int or not 1 <= self.port <= 65535:
            raise ValueError('invalid SSH port')
        for value in (self.known_hosts, self.identity_file):
            if not Path(value).is_absolute() or '\0' in value:
                raise ValueError('absolute reviewed local paths required')
        for value, prefix in ((self.code_dir, 'readonly_stream_code_'), (self.runtime_dir, 'readonly_collector_')):
            path = PurePosixPath(value)
            if (path.parent != PurePosixPath('/home/wheeltec/vehicle_audit_runs') or
                    not path.name.startswith(prefix) or '..' in path.parts or '\0' in value):
                raise ValueError('requires dedicated vehicle audit directories')

    @classmethod
    def from_file(cls, path):
        with Path(path).open('rb') as stream:
            raw = stream.read(65537)
        if len(raw) > 65536:
            raise ValueError('profile too large')
        return cls(**json.loads(raw))

    def verify_public_pin(self):
        path = Path(self.known_hosts)
        if path.name != 'known_hosts':
            raise ValueError('only an explicit public known_hosts file is accepted')
        with path.open('rb') as stream:
            raw = stream.read(65537)
        if len(raw) > 65536:
            raise ValueError('public trust file too large')
        aliases = {self.endpoint, f'[{self.endpoint}]:{self.port}'}
        for line in raw.decode('ascii').splitlines():
            fields = line.split()
            if len(fields) != 3 or fields[1] != 'ssh-ed25519' or not aliases.intersection(fields[0].split(',')):
                continue
            key = base64.b64decode(fields[2], validate=True)
            digest = base64.b64encode(hashlib.sha256(key).digest()).decode().rstrip('=')
            if self.peer_id == 'ssh-ed25519:SHA256:' + digest:
                return True
        raise ValueError('public host fingerprint or endpoint does not match reviewed identity')

    def command(self, challenge, *, execution_approved=False, binding_reviewed=False,
                duration_s=30, source_clock_reviewed=False):
        if execution_approved is not True or binding_reviewed is not True:
            raise ValueError('vehicle execution and binding review require explicit separate opt-in')
        if type(duration_s) is not int or not 1 <= duration_s <= 60:
            raise ValueError('bounded integer trial duration required')
        if 'REPLACE_' in self.runtime_dir or 'REPLACE_' in self.code_dir:
            raise ValueError('replace the example with a reviewed code directory and a NEW empty runtime directory')
        if not isinstance(challenge, str) or not challenge.strip() or len(challenge) > 128:
            raise ValueError('fresh public stream challenge required')
        self.verify_public_pin()
        args = ['/usr/bin/python3', '-B', self.code_dir + '/readonly_collector.py', '--run-readonly',
                '--binding-reviewed', '--vehicle-id', self.vehicle_id, '--peer-id', self.peer_id,
                '--runtime-dir', self.runtime_dir, '--duration-s', str(duration_s),
                '--stream-v1', '--stream-token', challenge]
        args += ['--domain-id', str(self.binding.domain_id), '--board-sn', self.binding.board_sn,
                 '--boot-id', self.binding.boot_id, '--endpoint', self.endpoint,
                 '--source-mode', 'vehicle_trial']
        if source_clock_reviewed is True:
            args.append('--source-clock-reviewed')
        script = '\n'.join([
            'set -eo pipefail', 'umask 077',
            f'test "$(id -un)" = {shlex.quote(self.user)}',
            'test "$(uname -m)" = aarch64',
            'test "$(timedatectl show -p NTPSynchronized --value)" = yes',
            'test "$(tr -d "\\000" < /proc/device-tree/serial-number)" = ' + shlex.quote(self.binding.board_sn),
            'test "$(cat /proc/sys/kernel/random/boot_id)" = ' + shlex.quote(self.binding.boot_id),
            'cd ' + shlex.quote(self.code_dir),
            'sha256sum -c modules.sha256 >&2',
            'source /opt/ros/humble/setup.bash',
            f'export PYTHONDONTWRITEBYTECODE=1 ROS_DOMAIN_ID={self.binding.domain_id} ROS_LOCALHOST_ONLY=1 RMW_IMPLEMENTATION=rmw_fastrtps_cpp',
            'export FASTRTPS_DEFAULT_PROFILES_FILE=/home/wheeltec/wheeltec_ros2/DISABLE_MULTICAST.xml',
            f'exec /usr/bin/timeout --signal=INT --kill-after=5s {duration_s + 8}s ' + shlex.join(args)])
        return ['ssh', '-T', '-F', '/dev/null', '-i', self.identity_file,
                '-o', 'IdentityAgent=none', '-o', 'IdentitiesOnly=yes', '-o', 'BatchMode=yes',
                '-o', 'PasswordAuthentication=no', '-o', 'KbdInteractiveAuthentication=no',
                '-o', 'StrictHostKeyChecking=yes', '-o', 'HostKeyAlgorithms=ssh-ed25519',
                '-o', 'UserKnownHostsFile=' + self.known_hosts, '-o', 'GlobalKnownHostsFile=/dev/null',
                '-o', 'ConnectTimeout=6', '-o', 'ServerAliveInterval=3', '-o', 'ServerAliveCountMax=2',
                '-p', str(self.port), self.user + '@' + self.endpoint,
                '/bin/bash --noprofile --norc -c ' + shlex.quote(script)]

    def plan(self):
        return dict(plan_only=True, vehicle_id=self.vehicle_id, endpoint=self.endpoint, peer_id=self.peer_id,
                    binding=self.binding.wire(),
                    public_pin_verified=self.verify_public_pin(), vehicle_contacted=False,
                    code_dir=self.code_dir, runtime_dir=self.runtime_dir,
                    requires=['new empty runtime directory', 'current site and occupancy check',
                              'explicit execution approval', 'external binding review',
                              'source clock review and cross-host bounds for live numeric availability'],
                    starts_drivers=False, sends_control=False)
