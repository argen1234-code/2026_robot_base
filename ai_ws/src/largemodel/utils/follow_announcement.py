"""Cached follow feedback; ROS callbacks never wait for audio or cloud TTS."""
from collections import deque
from contextlib import contextmanager
import json
import os
from pathlib import Path
import re
import subprocess
import threading
import time

import pygame


def pactl(*args):
    return subprocess.run(
        ['pactl', *args], check=True, capture_output=True, text=True,
        timeout=2., env=dict(os.environ, LC_ALL='C')).stdout.strip()


def channel_volumes(output):
    values = re.findall(r':\s*(\d+)\s*/', output)
    if not values:
        raise RuntimeError('Cannot read speaker channel volumes')
    return values


@contextmanager
def maximum_volume(logger):
    """Restore the same sink, exact channel levels and mute state, even on error."""
    sink = pactl('get-default-sink')
    levels = channel_volumes(pactl('get-sink-volume', sink))
    mute = pactl('get-sink-mute', sink).split()[-1]
    if mute not in ('yes', 'no'):
        raise RuntimeError('Cannot read speaker mute state')
    try:
        pactl('set-sink-volume', sink, '100%')
        pactl('set-sink-mute', sink, '0')
        actual = channel_volumes(pactl('get-sink-volume', sink))
        if any(int(value) != 65536 for value in actual):
            raise RuntimeError('Speaker did not reach 100% volume')
        logger.info('Follow announcement volume verified: 100%')
        yield
    finally:
        # The same USB speaker can briefly vanish during hotplug. Retry only
        # that sink, without changing the volume of a different default device.
        pending = [('set-sink-volume', sink, *levels),
                   ('set-sink-mute', sink, '1' if mute == 'yes' else '0')]
        errors = []
        for attempt in range(30):
            failed, errors = [], []
            for args in pending:
                try:
                    pactl(*args)
                except Exception as exc:
                    failed.append(args)
                    errors.append(str(exc))
            pending = failed
            if not pending:
                break
            if attempt < 29:
                time.sleep(.2)
        if pending:
            logger.error('Follow announcement volume restore failed: '+'; '.join(errors))
        else:
            logger.info('Follow announcement speaker volume restored')


class FollowAnnouncement:
    FILES = {'开启跟随': 'follow_start.wav', '停止跟随': 'follow_stop.wav'}

    def __init__(self, directory, logger, audio_lock, enabled=True):
        self.directory, self.logger = Path(directory), logger
        self.audio_lock, self.enabled = audio_lock, enabled
        self._lock = threading.Lock()
        self._seen = deque(maxlen=64)
        self._revision, self._pending, self._worker = 0, None, None
        self._closed = False

    def submit(self, raw):
        try:
            event = json.loads(raw)
            text, event_id = event['text'], event['event_id']
            if text not in self.FILES or not isinstance(event_id, str) or not event_id:
                return False
        except (ValueError, TypeError, KeyError):
            return False
        with self._lock:
            if not self.enabled or self._closed or event_id in self._seen:
                return False
            self._seen.append(event_id)
            self._revision += 1
            # A stop supersedes an obsolete start, including during playback.
            self._pending = (self._revision, text)
            if self._worker is None:
                self._worker = threading.Thread(target=self._run, daemon=True)
                self._worker.start()
        return True

    def _current(self, revision):
        with self._lock:
            return not self._closed and revision == self._revision

    def _run(self):
        while True:
            with self._lock:
                if self._pending is None or self._closed:
                    self._worker = None
                    return
                revision, text = self._pending
                self._pending = None
            try:
                with self.audio_lock:
                    if self._current(revision):
                        self._play(revision, text)
            except Exception as exc:
                self.logger.error('Follow announcement failed: '+str(exc))

    def _play(self, revision, text):
        sound = pygame.mixer.Sound(str(self.directory/self.FILES[text]))
        sound.set_volume(1.)
        # Stop normal music before speaking this short, deterministic feedback.
        pygame.mixer.music.stop()
        channel = pygame.mixer.find_channel(force=True)
        if channel is None:
            raise RuntimeError('No speaker channel available')
        with maximum_volume(self.logger):
            if not self._current(revision):
                return
            channel.set_volume(1.)
            channel.play(sound)
            self.logger.info('Follow announcement playing: '+text)
            try:
                deadline = time.monotonic()+sound.get_length()+2.
                while channel.get_busy() and self._current(revision):
                    if time.monotonic() > deadline:
                        raise RuntimeError('Announcement playback timed out')
                    time.sleep(.02)
            finally:
                channel.stop()
            self.logger.info('Follow announcement finished: '+text)

    def close(self):
        with self._lock:
            self._closed, self._pending = True, None
            worker = self._worker
        if worker is not None:
            worker.join(timeout=8.)
