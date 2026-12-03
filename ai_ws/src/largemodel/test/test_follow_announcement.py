import json
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock, patch

from utils.follow_announcement import FollowAnnouncement, maximum_volume


class FollowAnnouncementTests(unittest.TestCase):
    def fake_pactl(self, *args):
        self.commands.append(args)
        if args[0] == 'get-default-sink':
            return 'usb_speaker'
        if args[0] == 'get-sink-volume':
            self.reads += 1
            if self.reads == 1:
                return 'Volume: front-left: 33405 / 51%, front-right: 32000 / 49%'
            return 'Volume: front-left: 65536 / 100%, front-right: 65536 / 100%'
        if args[0] == 'get-sink-mute':
            return 'Mute: yes'
        return ''

    def test_exact_stereo_volume_and_mute_restored_after_playback_error(self):
        self.commands, self.reads = [], 0
        with patch('utils.follow_announcement.pactl', side_effect=self.fake_pactl):
            with self.assertRaisesRegex(RuntimeError, 'speaker error'):
                with maximum_volume(Mock()):
                    raise RuntimeError('speaker error')
        self.assertIn(('set-sink-volume', 'usb_speaker', '100%'), self.commands)
        self.assertEqual(self.commands[-2:], [
            ('set-sink-volume', 'usb_speaker', '33405', '32000'),
            ('set-sink-mute', 'usb_speaker', '1')])

    def test_restore_mute_still_attempted_if_volume_restore_fails(self):
        self.commands, self.reads = [], 0
        def fail_restore(*args):
            result = self.fake_pactl(*args)
            if args == ('set-sink-volume', 'usb_speaker', '33405', '32000'):
                raise RuntimeError('restore error')
            return result
        logger = Mock()
        with patch('utils.follow_announcement.pactl', side_effect=fail_restore), \
                patch('utils.follow_announcement.time.sleep'):
            with maximum_volume(logger):
                pass
        self.assertIn(('set-sink-mute', 'usb_speaker', '1'), self.commands)
        logger.error.assert_called_once()

    def test_usb_reconnect_during_restore_is_retried_on_the_same_sink(self):
        self.commands, self.reads = [], 0
        attempts = []
        def reconnect(*args):
            result = self.fake_pactl(*args)
            if args[0] == 'set-sink-volume' and args[-1] == '32000':
                attempts.append(args)
                if len(attempts) < 3:
                    raise RuntimeError('No such entity')
            return result
        logger = Mock()
        with patch('utils.follow_announcement.pactl', side_effect=reconnect), \
                patch('utils.follow_announcement.time.sleep'):
            with maximum_volume(logger):
                pass
        self.assertEqual(len(attempts), 3)
        self.assertTrue(all(args[1] == 'usb_speaker' for args in attempts))
        logger.error.assert_not_called()

    def test_rapid_stop_supersedes_waiting_start_and_duplicate_is_ignored(self):
        audio_lock = threading.Lock()
        audio_lock.acquire()
        player = FollowAnnouncement(tempfile.gettempdir(), Mock(), audio_lock)
        played, done = [], threading.Event()
        def play(revision, text):
            played.append(text)
            done.set()
        player._play = play
        try:
            for invalid in ['{}', 'null', '[]', '{', '{"text": "wrong", "event_id":"0"}']:
                self.assertFalse(player.submit(invalid))
            event = json.dumps(dict(text='开启跟随', event_id='1'))
            before = time.monotonic()
            self.assertTrue(player.submit(event))
            self.assertLess(time.monotonic()-before, .2)
            self.assertFalse(player.submit(event))
            self.assertTrue(player.submit(json.dumps(dict(text='停止跟随', event_id='2'))))
        finally:
            audio_lock.release()
        self.assertTrue(done.wait(2.))
        player.close()
        self.assertEqual(played, ['停止跟随'])

    def test_playback_error_does_not_disable_next_announcement(self):
        player = FollowAnnouncement(tempfile.gettempdir(), Mock(), threading.Lock())
        failed, done = threading.Event(), threading.Event()
        def play(revision, text):
            if text == '开启跟随':
                failed.set()
                raise RuntimeError('missing file')
            done.set()
        player._play = play
        player.submit(json.dumps(dict(text='开启跟随', event_id='1')))
        self.assertTrue(failed.wait(2.))
        player.submit(json.dumps(dict(text='停止跟随', event_id='2')))
        self.assertTrue(done.wait(2.))
        player.close()
