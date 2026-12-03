import os
import subprocess
import sys
import tempfile
import threading
import time
import unittest
from types import SimpleNamespace
from unittest.mock import Mock, patch

from largemodel.asr import ASRNode


class AsrSessionTests(unittest.TestCase):
    def test_old_cloud_result_after_new_wake_cannot_publish_a_motion_command(self):
        old_event, new_event = threading.Event(), threading.Event()
        converting, finish = threading.Event(), threading.Event()
        published = []
        def convert(path, event, worker=None):
            converting.set()
            finish.wait(2.)
            return '开启跟随模式'
        node = SimpleNamespace(capture_lock=threading.Lock(), session_lock=threading.Lock(),
            stop_event=old_event, listen_for_speech=lambda event,path: True,
            ASR_conversion=convert, asr_pub_result=published.append,
            regional_setting='China', use_oline_asr=False, language='zh',
            asr_timeout_s=10., get_logger=lambda: Mock(), _play_prompt=Mock(),
            error_response='error')
        worker = threading.Thread(target=ASRNode._kws_handler_impl, args=(node,old_event))
        worker.start()
        self.assertTrue(converting.wait(1.))
        with node.session_lock:
            old_event.set()
            node.stop_event = new_event
        finish.set()
        worker.join(2.)
        self.assertFalse(worker.is_alive())
        self.assertEqual(published, [])

    def test_mic_pipe_stall_can_be_cancelled_without_waiting_for_an_audio_frame(self):
        event = threading.Event()
        node = SimpleNamespace(frame_duration_ms=30, pre_roll_ms=300,
            silence_duration_ms=750, min_speech_ms=120,
            speech_rms_threshold=600., max_record_seconds=6., sample_rate=16000,
            mic_alsa_device='fake', get_logger=lambda: Mock(), ready_prompt=Mock(),
            vad=SimpleNamespace(is_speech=lambda frame,rate: False))
        popen = subprocess.Popen
        children = []
        def spawn(*args, **kwargs):
            child = popen([sys.executable, '-c',
                'import sys,time; sys.stdout.buffer.write(bytes(960)); sys.stdout.buffer.flush(); time.sleep(30)'], **kwargs)
            children.append(child)
            return child
        timer = threading.Timer(.3, event.set)
        fd,path = tempfile.mkstemp(suffix='.wav')
        os.close(fd)
        started = time.monotonic()
        try:
            timer.start()
            with patch('largemodel.asr.subprocess.Popen', side_effect=spawn):
                self.assertFalse(ASRNode.listen_for_speech(node, event, path))
            self.assertLess(time.monotonic()-started, 2.)
            self.assertIsNotNone(children[0].poll())
        finally:
            timer.join()
            os.unlink(path)


if __name__ == '__main__':
    unittest.main()
