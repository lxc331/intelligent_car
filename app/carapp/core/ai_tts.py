# -*- coding: utf-8 -*-
"""上位机本机语音播报：用 Windows 自带 SAPI 朗读文字。

不依赖车端 TTS 节点，也不引入第三方 Python 包；只在上位机（本机）扬声器
出声。常驻一个 PowerShell 子进程，逐行朗读，``stop()`` 直接终止进程打断。
进程创建可注入，方便离线验证；本模块不导入 Tk、不碰 ROS。
"""
import base64
import re
import shutil
import subprocess
import sys
import threading

MAX_SPEECH_CHARS = 300
CREATE_NO_WINDOW = getattr(subprocess, "CREATE_NO_WINDOW", 0)

# 优先选中文语音（如 Microsoft Huihui Desktop），没有就用系统默认；逐行读 stdin。
_PS_SCRIPT = (
    "$ErrorActionPreference='Stop';"
    "Add-Type -AssemblyName System.Speech;"
    "[Console]::InputEncoding=[System.Text.Encoding]::UTF8;"
    "$s=New-Object System.Speech.Synthesis.SpeechSynthesizer;"
    "try{"
    "$v=$s.GetInstalledVoices()|Where-Object{$_.Enabled -and $_.VoiceInfo.Culture.Name -like 'zh*'}"
    "|Select-Object -First 1;"
    "if($v){$s.SelectVoice($v.VoiceInfo.Name)}"
    "}catch{};"
    "$s.Rate=1;"
    "while($true){"
    "$line=[Console]::In.ReadLine();"
    "if($null -eq $line){break};"
    "if($line.Trim().Length -gt 0){$s.Speak($line)}"
    "}"
)

_MARKUP = re.compile(r"\*\*|__|`+|^#{1,6}\s*|^[-*+]\s+|^>\s*", re.MULTILINE)


def clean_speech_text(text, limit=MAX_SPEECH_CHARS):
    """把 AI 回复整理成适合朗读的文本：去 Markdown 符号、压空白、限长。"""
    if not isinstance(text, str):
        return ""
    text = " ".join(_MARKUP.sub("", text).split())
    if len(text) > limit:
        text = text[:limit].rstrip()
    return text


def _powershell_command():
    encoded = base64.b64encode(_PS_SCRIPT.encode("utf-16-le")).decode("ascii")
    return ["powershell", "-NoProfile", "-NonInteractive", "-WindowStyle", "Hidden",
            "-EncodedCommand", encoded]


def _default_popen(command):
    return subprocess.Popen(command, stdin=subprocess.PIPE, stdout=subprocess.DEVNULL,
                            stderr=subprocess.DEVNULL, creationflags=CREATE_NO_WINDOW)


class LocalSpeech:
    """本机播报：懒启动常驻 PowerShell 进程，逐行朗读；stop() 终止进程即打断。"""

    def __init__(self, *, platform=None, which=None, popen=None):
        self._platform = sys.platform if platform is None else platform
        self._which = which or shutil.which
        self._popen = popen or _default_popen
        self._lock = threading.Lock()
        self._proc = None
        self._closed = False

    def supported(self):
        """当前系统是否支持本机播报（目前只支持 Windows 自带 SAPI）。"""
        return self._platform.startswith("win") and bool(self._which("powershell"))

    def speak(self, text):
        """朗读一段文字；返回实际朗读的文本，空文本/不支持/失败时返回空串。"""
        spoken = clean_speech_text(text)
        if not spoken or not self.supported():
            return ""
        with self._lock:
            if self._closed:
                return ""
            try:
                proc = self._proc
                if proc is None or proc.poll() is not None:
                    self._proc = proc = self._popen(_powershell_command())
                proc.stdin.write((spoken + "\n").encode("utf-8"))
                proc.stdin.flush()
            except (OSError, ValueError, AttributeError):
                self._kill_locked()
                return ""
        return spoken

    def stop(self):
        """立即停止当前播报并结束朗读进程；下次 speak() 会自动重启。"""
        with self._lock:
            self._kill_locked()

    def close(self):
        """页面/程序关闭：停止并禁止后续再启动进程。"""
        with self._lock:
            self._closed = True
            self._kill_locked()

    def _kill_locked(self):
        proc, self._proc = self._proc, None
        if proc is None:
            return
        try:
            proc.terminate()
        except (OSError, AttributeError):
            pass
        try:
            proc.stdin.close()
        except (OSError, ValueError, AttributeError):
            pass
