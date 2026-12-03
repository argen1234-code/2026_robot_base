import queue
import struct
import subprocess
import sys
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import patch

from utils.voice_capture import UtteranceBuffer, WarmAsrWorker, run_cancellable
from utils.mic_serial import kws_mic


class VoiceCaptureTests(unittest.TestCase):
    def test_quiet_leading_syllables_are_retained_and_only_trailing_silence_trimmed(self):
        recording = UtteranceBuffer(30, pre_roll_ms=90, silence_ms=90)
        for frame in (b'noise', b'quiet_kai', b'quiet_qi'):
            self.assertFalse(recording.feed(frame, False))
        self.assertFalse(recording.feed(b'follow_mode', True))
        self.assertFalse(recording.feed(b'gap', False))
        self.assertFalse(recording.feed(b'last_word', True))
        for _ in range(3):
            ended = recording.feed(b'trailing', False)
        self.assertTrue(ended)
        self.assertEqual(recording.pcm(), b'noisequiet_kaiquiet_qifollow_modegaplast_word')

    def test_recording_cap_does_not_trim_real_speech(self):
        recording = UtteranceBuffer(30)
        for _ in range(200):
            recording.feed(b'word', True)
        self.assertEqual(recording.pcm(), b'word'*200)

    def test_vad_positives_below_the_energy_floor_never_open_an_utterance(self):
        # The C-Media mic with AGC on produced exactly this: VAD said speech
        # for every 30 ms noise frame, cloud ASR returned garbage, and each
        # utterance ran to the 6 s cap.
        ambient = struct.pack('<480h', *([120]*480))
        recording = UtteranceBuffer(30, pre_roll_ms=300, silence_ms=750,
                                    onset_ms=120, rms_threshold=600.)
        for _ in range(200):
            self.assertFalse(recording.feed(ambient, True))
        self.assertFalse(recording.speaking)
        self.assertEqual(recording.pcm(), b'')

    def test_short_noise_blip_does_not_open_but_sustained_speech_does(self):
        loud = struct.pack('<480h', *([3000]*480))
        recording = UtteranceBuffer(30, pre_roll_ms=300, silence_ms=750,
                                    onset_ms=120, rms_threshold=600.)
        for _ in range(3):
            self.assertFalse(recording.feed(loud, True))
        self.assertFalse(recording.speaking)
        self.assertFalse(recording.feed(struct.pack('<480h', *([100]*480)), True))
        self.assertFalse(recording.speaking)
        for _ in range(4):
            recording.feed(loud, True)
        self.assertTrue(recording.speaking)
        # The onset frames must survive into the utterance, not just pre-roll.
        self.assertGreaterEqual(len(recording.pcm()), 4*960)

    def test_warm_asr_worker_matches_one_result_per_request(self):
        code = ("import sys\n"
                "print('READY', flush=True)\n"
                "for line in sys.stdin:\n"
                "    print('RESULT [\"ok\", \"' + line.strip() + '\"]', flush=True)\n")
        worker = WarmAsrWorker('zh', threading.Event(), 5.,
                               command=[sys.executable, '-u', '-c', code])
        try:
            self.assertEqual(worker.recognize('/tmp/one.wav'),
                             '["ok", "/tmp/one.wav"]')
        finally:
            worker.close()

    def test_cancelled_warm_worker_stops_without_waiting_for_the_cloud(self):
        stop = threading.Event()
        code = ("import sys, time\n"
                "print('READY', flush=True)\n"
                "time.sleep(30)\n")
        worker = WarmAsrWorker('zh', stop, 10.,
                               command=[sys.executable, '-u', '-c', code])
        timer = threading.Timer(.2, stop.set)
        timer.start()
        started = time.monotonic()
        try:
            self.assertIsNone(worker.recognize('/tmp/one.wav'))
            self.assertLess(time.monotonic()-started, 2.)
        finally:
            timer.join()
            worker.close()

    def test_cloud_timeout_terminates_the_child(self):
        started = time.monotonic()
        children = []
        popen = subprocess.Popen
        def spawn(*args, **kwargs):
            child = popen(*args, **kwargs)
            children.append(child)
            return child
        with patch('utils.voice_capture.subprocess.Popen', side_effect=spawn):
            with self.assertRaises(TimeoutError):
                run_cancellable([sys.executable, '-c', 'import time; time.sleep(30)'], threading.Event(), .3)
        self.assertLess(time.monotonic()-started, 2.)
        self.assertIsNotNone(children[0].poll())

    def test_new_wake_cancels_a_stalled_cloud_request(self):
        stop = threading.Event()
        timer = threading.Timer(.2, stop.set)
        timer.start()
        try:
            started = time.monotonic()
            result = run_cancellable([sys.executable, '-c', 'import time; time.sleep(30)'], stop, 10.)
            self.assertIsNone(result)
            self.assertLess(time.monotonic()-started, 2.)
        finally:
            timer.join()

    def test_serial_parser_resynchronizes_after_noise_and_partial_frames(self):
        requests = queue.Queue()
        mic = kws_mic('fake', requests)
        chunks = [b'\xaa', b'\x55\x77\x00', b'noise\xaa\x55\x01',
                  b'\x00\xfb\xaa\x55\x06\x00\xfb']
        def read(size):
            if chunks:
                return chunks.pop(0)
            mic.running = False
            return b''
        mic.ser = SimpleNamespace(is_open=True, in_waiting=1, read=read)
        mic.running = True
        mic.receive_data()
        self.assertEqual(requests.qsize(), 2)


if __name__ == '__main__':
    unittest.main()
