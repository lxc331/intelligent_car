# -*- coding: utf-8 -*-
"""本机语音播报：文本清理、常驻进程复用、打断与关闭（不真的启动 PowerShell）。"""
import unittest

from carapp.core import ai_tts
from carapp.core.ai_tts import LocalSpeech, clean_speech_text


class FakeStdin:
    def __init__(self, proc):
        self.proc = proc
        self.writes = []
        self.closed = False

    def write(self, data):
        if self.closed:
            raise ValueError("write to closed file")
        self.writes.append(data)

    def flush(self):
        pass

    def close(self):
        self.closed = True


class FakeProc:
    def __init__(self, fail=False):
        self.returncode = None
        self.terminated = False
        self.fail = fail
        self.stdin = FakeStdin(self)

    def poll(self):
        return self.returncode

    def terminate(self):
        self.terminated = True
        self.returncode = 1


def make_speech(procs=None, platform="win32", which=lambda name: "C:/powershell.exe"):
    created = []
    procs = procs if procs is not None else []

    def popen(command):
        if procs:
            proc = procs.pop(0)
        else:
            proc = FakeProc()
        proc.command = command
        created.append(proc)
        return proc

    speech = LocalSpeech(platform=platform, which=which, popen=popen)
    return speech, created


class CleanTextTests(unittest.TestCase):
    def test_markdown_and_whitespace_are_stripped(self):
        self.assertEqual(clean_speech_text("**前方** 有 一棵树\n- 没有危险"),
                         "前方 有 一棵树 没有危险")
        self.assertEqual(clean_speech_text("`OK`"), "OK")

    def test_long_text_is_cut_and_non_text_is_ignored(self):
        self.assertEqual(len(clean_speech_text("字" * 500)), ai_tts.MAX_SPEECH_CHARS)
        for value in (None, 42, "", "   \n  "):
            with self.subTest(value=value):
                self.assertEqual(clean_speech_text(value), "")


class LocalSpeechTests(unittest.TestCase):
    def test_speak_starts_one_process_and_reuses_it(self):
        speech, created = make_speech()
        self.assertEqual(speech.speak("前方安全"), "前方安全")
        self.assertEqual(speech.speak("**再看一眼**"), "再看一眼")
        self.assertEqual(len(created), 1, "常驻进程应被复用")
        self.assertEqual(created[0].stdin.writes,
                         ["前方安全\n".encode("utf-8"), "再看一眼\n".encode("utf-8")])
        self.assertIn("-EncodedCommand", created[0].command)
        self.assertFalse(created[0].terminated)

    def test_stop_terminates_and_next_speak_restarts(self):
        speech, created = make_speech()
        speech.speak("第一句")
        speech.stop()
        self.assertTrue(created[0].terminated)
        self.assertTrue(created[0].stdin.closed)
        speech.speak("第二句")
        self.assertEqual(len(created), 2, "打断后下次应重新起进程")
        speech.stop()

    def test_dead_process_is_restarted(self):
        speech, created = make_speech()
        speech.speak("第一句")
        created[0].returncode = 1
        speech.speak("第二句")
        self.assertEqual(len(created), 2)

    def test_blank_text_or_unsupported_platform_never_spawns(self):
        speech, created = make_speech(platform="linux")
        self.assertFalse(speech.supported())
        self.assertEqual(speech.speak("前方安全"), "")
        self.assertEqual(created, [])
        speech2, created2 = make_speech(which=lambda name: None)
        self.assertEqual(speech2.speak("前方安全"), "")
        self.assertEqual(created2, [])
        speech3, created3 = make_speech()
        self.assertEqual(speech3.speak("   "), "")
        self.assertEqual(created3, [])

    def test_closed_speech_never_spawns_again(self):
        speech, created = make_speech()
        speech.speak("第一句")
        speech.close()
        self.assertTrue(created[0].terminated)
        self.assertEqual(speech.speak("第二句"), "")
        self.assertEqual(len(created), 1)

    def test_spawn_or_write_failure_is_swallowed(self):
        def broken(command):
            raise OSError("no powershell")
        speech = LocalSpeech(platform="win32", which=lambda name: "powershell",
                             popen=broken)
        self.assertEqual(speech.speak("前方安全"), "")
        speech, created = make_speech()
        speech.speak("第一句")
        created[0].stdin.closed = True          # 模拟管道已关闭
        self.assertEqual(speech.speak("第二句"), "")
        self.assertTrue(created[0].terminated)


if __name__ == "__main__":
    unittest.main()
