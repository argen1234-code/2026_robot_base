import math
import struct
import sys
import unittest
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / 'scripts'))
from chassis_protocol import (speed_frame, parse_telemetry, TelemetryStream,
                              service_frame, SERVICE_HANDOFF_ACK)


class ChassisProtocolTest(unittest.TestCase):
    @staticmethod
    def telemetry(version, epoch=0, active=False):
        counters = [0, 5, 1, 2] + ([epoch, int(active)] if version == 3 else [])
        frame = struct.pack('<BBBBBHI19f'+'I'*len(counters),
                            0xcc, 0x55, version, 12, 3, 23, 99,
                            *[float(i)/10 for i in range(19)], *counters)
        checksum = 0
        for byte in frame[2:]:
            checksum ^= byte
        return frame+bytes([checksum])

    def test_v3_handoff_and_old_v2_stream_with_noise_and_partial_frames(self):
        old, manual = self.telemetry(2), self.telemetry(3, 31, True)
        self.assertEqual((len(old), len(manual)), (104, 112))
        stream = TelemetryStream()
        self.assertEqual(stream.feed(b'noise'+old[:61]), [])
        frames = stream.feed(old[61:]+manual[:101])
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0]['bluetooth_epoch'], 0)
        self.assertAlmostEqual(frames[0]['req_right'], 1.8)
        frames = stream.feed(manual[101:])
        self.assertEqual(frames[0]['bluetooth_epoch'], 31)
        self.assertTrue(frames[0]['bluetooth_active'])
        self.assertEqual(service_frame(SERVICE_HANDOFF_ACK), b'\xbb\x55\x03\x03')

    def test_bad_v3_checksum_is_rejected_and_stream_recovers(self):
        good = self.telemetry(3, 2)
        bad = good[:-1]+bytes([good[-1]^1])
        with self.assertRaises(ValueError):
            parse_telemetry(bad)
        frames = TelemetryStream().feed(bad+good)
        self.assertEqual(len(frames), 1)
        self.assertEqual(frames[0]['bluetooth_epoch'], 2)

    def test_frame_matches_firmware_layout_and_forward_sign(self):
        frame = speed_frame(0.12, 0.2)
        self.assertEqual(len(frame), 12)
        self.assertEqual(frame[:3], b'\xaa\x55\x03')
        vx, wz = struct.unpack('<ff', frame[3:11])
        self.assertAlmostEqual(vx, -0.12)
        self.assertAlmostEqual(wz, 0.2)
        checksum = 0
        for value in frame[2:11]:
            checksum ^= value
        self.assertEqual(frame[11], checksum)

    def test_clamps_and_zero(self):
        vx, wz = struct.unpack('<ff', speed_frame(1.0, -1.0)[3:11])
        self.assertAlmostEqual(vx, -0.2)
        self.assertAlmostEqual(wz, -0.45)
        self.assertEqual(struct.unpack('<ff', speed_frame(0.0, 0.0)[3:11]), (0.0, 0.0))

    def test_rejects_reverse_and_non_finite(self):
        with self.assertRaises(ValueError):
            speed_frame(-0.01, 0.0)
        with self.assertRaises(ValueError):
            speed_frame(math.nan, 0.0)

    def test_wechat_mode_allows_reverse(self):
        frame = speed_frame(-0.1, -0.2, mode=2)
        self.assertEqual(frame[2], 2)
        vx, wz = struct.unpack('<ff', frame[3:11])
        self.assertAlmostEqual(vx, 0.1)
        self.assertAlmostEqual(wz, -0.2)


if __name__ == '__main__':
    unittest.main()
