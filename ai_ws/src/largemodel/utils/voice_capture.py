"""Utterance buffering and cancellable cloud subprocesses; no ROS dependency."""
from collections import deque
import math
import queue
import struct
import subprocess
import sys
import threading
import time


def frame_rms(frame):
    """16-bit little-endian mono PCM frame energy."""
    count = len(frame) // 2
    if not count:
        return 0.
    samples = struct.unpack(f'<{count}h', frame[:count*2])
    return math.sqrt(sum(sample*sample for sample in samples)/count)


class UtteranceBuffer:
    """Collect one utterance.

    WebRTC VAD alone marks plenty of room noise as speech, so a frame must
    also clear an energy floor and the onset must stay voiced long enough to
    start an utterance.  The recorder stays open while that gate rejects
    noise, and the pre-roll keeps the syllables from before the trigger.
    """

    def __init__(self, frame_ms, pre_roll_ms=300, silence_ms=750,
                 onset_ms=0, rms_threshold=0.):
        self.before = deque(maxlen=max(1, int(pre_roll_ms / frame_ms)))
        self.silence_frames = max(1, int(silence_ms / frame_ms))
        self.onset_frames = max(1, int(math.ceil(onset_ms / frame_ms)))
        self.rms_threshold = float(rms_threshold)
        self.frames = []
        self.onset = 0
        self.silent = 0
        self.speaking = False
        self.ended = False

    def _voiced(self, frame, is_speech):
        return bool(is_speech) and frame_rms(frame) >= self.rms_threshold

    def feed(self, frame, is_speech):
        voiced = self._voiced(frame, is_speech)
        if not self.speaking:
            if not voiced:
                self.before.append(frame)
                self.onset = 0
                return False
            self.onset += 1
            if self.onset < self.onset_frames:
                self.before.append(frame)
                return False
            self.frames.extend(self.before)
            self.frames.append(frame)
            self.before.clear()
            self.speaking = True
            self.silent = 0
            return False
        self.frames.append(frame)
        self.silent = 0 if voiced else self.silent + 1
        self.ended = self.silent >= self.silence_frames
        return self.ended

    def pcm(self):
        frames = self.frames[:-self.silent] if self.ended else self.frames
        return b''.join(frames)


class WarmAsrWorker:
    """Keep the cloud ASR SDK warm from wake-up until the command is spoken.

    Each one-shot recognition spends roughly two seconds importing dashscope
    and starting Python; starting the process at the wake word hides that
    behind the user's speech.  A new wake kills the previous worker, so a
    cancelled request can never publish late.
    """

    RESULT_PREFIX = 'RESULT '

    def __init__(self, language, stop_event, timeout_s, command=None):
        self.stop_event = stop_event
        self.timeout_s = timeout_s
        self.lines = queue.Queue()
        self.proc = None
        self.error = None
        self.command = command or [
            sys.executable, '-m', 'utils.asr_worker', '--server', language]
        try:
            self.proc = subprocess.Popen(
                self.command, stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                stderr=subprocess.DEVNULL, text=True, bufsize=1)
        except OSError as exc:
            self.error = exc
            return
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        try:
            for line in self.proc.stdout:
                if line.startswith(self.RESULT_PREFIX):
                    self.lines.put(line[len(self.RESULT_PREFIX):].strip())
        except Exception:
            pass
        finally:
            self.lines.put(None)

    def recognize(self, audio_path):
        if self.proc is None or self.proc.poll() is not None:
            raise RuntimeError('warm ASR worker unavailable')
        try:
            self.proc.stdin.write(audio_path + '\n')
            self.proc.stdin.flush()
        except (BrokenPipeError, OSError) as exc:
            raise RuntimeError('warm ASR worker unavailable') from exc
        deadline = time.monotonic() + self.timeout_s
        while not self.stop_event.is_set():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError('online speech recognition timed out')
            try:
                line = self.lines.get(timeout=min(.1, remaining))
            except queue.Empty:
                continue
            if line is None:
                raise RuntimeError('warm ASR worker exited')
            return line
        return None

    def close(self):
        proc, self.proc = self.proc, None
        if proc is None:
            return
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=.5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=1.)
        for stream in (proc.stdin, proc.stdout):
            try:
                if stream:
                    stream.close()
            except Exception:
                pass


def run_cancellable(command, stop_event, timeout_s):
    """A hung cloud request cannot hold the next wake or outlive its deadline."""
    proc = subprocess.Popen(command, stdout=subprocess.PIPE,
                            stderr=subprocess.PIPE, text=True)
    deadline = time.monotonic() + timeout_s
    try:
        while not stop_event.is_set():
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                raise TimeoutError('online speech recognition timed out')
            try:
                stdout, stderr = proc.communicate(timeout=min(.1, remaining))
            except subprocess.TimeoutExpired:
                continue
            if proc.returncode:
                detail = (stderr or '').strip().splitlines()
                raise RuntimeError('speech recognition worker failed: ' +
                                   (detail[-1][:200] if detail else 'no stderr'))
            return stdout
        return None
    finally:
        if proc.poll() is None:
            proc.terminate()
            try:
                proc.wait(timeout=.5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait(timeout=1)
        if proc.stdout:
            proc.stdout.close()
        if proc.stderr:
            proc.stderr.close()
