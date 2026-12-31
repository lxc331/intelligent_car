"""Read one Windows XInput report per request over the existing SSH jump host."""
import os
import select
import struct
import subprocess
import threading
import time

from .ssh_proxyjump import LAB_SSH_CONFIG_PATH


# The PowerShell session accepts only our fixed commands. No HTTP arguments
# are passed to it. Read all four slots and reject ambiguous device selection.
INIT = b"""Add-Type -Name Pad -Namespace Wheel -MemberDefinition '[System.Runtime.InteropServices.DllImport("xinput1_4.dll")] public static extern uint XInputGetState(uint id, [System.Runtime.InteropServices.Out] byte[] data);'
function Read-WheelPad { $data = New-Object byte[] 16; $found = @(); foreach ($i in 0..3) { if ([Wheel.Pad]::XInputGetState($i,$data) -eq 0) { $found += [BitConverter]::ToString($data) } }; if ($found.Count -eq 1) { $found[0] } else { 'none' } }
"""


class XInput:
    def __init__(self):
        self.lock = threading.Lock()
        self.process = None

    def _close(self):
        proc, self.process = self.process, None
        if proc:
            proc.stdin.close()
            proc.stdout.close()
            if proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=0.5)
                except subprocess.TimeoutExpired:
                    proc.kill()
                    proc.wait()

    def close(self):
        with self.lock:
            self._close()

    def sample(self):
        if not self.lock.acquire(blocking=False):
            return None
        try:
            start = time.monotonic()
            if self.process is None:
                self.process = subprocess.Popen(
                    ["ssh", "-T", "-F", str(LAB_SSH_CONFIG_PATH), "-o", "BatchMode=yes",
                     "-o", "StrictHostKeyChecking=yes", "-o", "ConnectTimeout=5", "wheeltec-lab-jump",
                     "powershell.exe -NoProfile -NonInteractive -Command -"],
                    stdin=subprocess.PIPE, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, bufsize=0)
                self.process.stdin.write(INIT)
                timeout = 12
            else:
                timeout = 0.25
            proc = self.process
            proc.stdin.write(b"Read-WheelPad\n")
            line = b""
            while b"\n" not in line:
                remaining = timeout - (time.monotonic() - start)
                if remaining <= 0 or not select.select([proc.stdout], [], [], remaining)[0]:
                    raise TimeoutError
                chunk = os.read(proc.stdout.fileno(), 128)
                if not chunk or len(line) + len(chunk) > 128:
                    raise ValueError
                line += chunk
            if line.strip() == b"none" or time.monotonic() - start > 0.25:
                return None
            raw = bytes.fromhex(line.decode("ascii").replace("-", ""))
            _, buttons, lt, rt, x, _, _, _ = struct.unpack("<IHBBhhhh", raw)
            return dict(lb=bool(buttons & 0x100), rb=bool(buttons & 0x200), a=bool(buttons & 0x1000), b=bool(buttons & 0x2000),
                        lt=lt / 255, rt=rt / 255, x=x / (32768 if x < 0 else 32767))
        except (OSError, ValueError, struct.error):
            self._close()
            return None
        finally:
            self.lock.release()
