import math
import pathlib
import struct
import unittest

import bridge


def frame(raw):
    # Split a single packet across buffers as a TCP connection can.
    class Reader:
        def __init__(self):
            self.pos = 0

        def recv(self, n):
            start = self.pos
            self.pos += min(n, 307)
            return raw[start:self.pos]
    return bridge.read_frame(Reader())


class BridgeTests(unittest.TestCase):
    def test_channels(self):
        for mask in (1, 2, 3):
            raw = bridge.HEADER.pack(20, mask, *([0.0]*14))
            if mask & 1:
                raw += bytes(bridge.RGB_BYTES)
            if mask & 2:
                raw += bridge.GRID.pack(*([100.0]*256))
            ms, poses, rgb, ranges = frame(raw)
            self.assertEqual(ms, 20)
            self.assertEqual(rgb is not None, bool(mask & 1))
            self.assertEqual(ranges is not None, bool(mask & 2))
            with self.assertRaises(EOFError):
                frame(raw[:-1])
        with self.assertRaises(ValueError):
            frame(bytes(64))

    def test_optical_xyz(self):
        points = list(struct.iter_unpack('<fff', bridge.cloud_bytes([100.0]*255+[math.nan])))
        self.assertAlmostEqual(math.hypot(*points[0]), 0.1)
        self.assertLess(points[0][0], 0)
        self.assertLess(points[0][1], 0)
        self.assertGreater(points[0][2], 0)
        self.assertTrue(all(map(math.isnan, points[-1])))

    def test_recording(self):
        root = pathlib.Path(__file__).parent/'build'
        if not (root/'frames/000.bin').exists():
            self.skipTest('Run Godot with --capture first')
        times = [int(row.split()[0]) for row in (root/'run.txt').read_text().splitlines()]
        centers = []
        for i, t in enumerate(times):
            ms, poses, rgb, ranges = frame((root/f'frames/{i:03}.bin').read_bytes())
            self.assertEqual(ms, t)
            self.assertAlmostEqual(math.dist(poses[:3], poses[7:10]), math.sqrt(149), places=4)
            self.assertEqual(len(rgb), 57600)
            self.assertEqual(len(ranges), 256)
            self.assertTrue(all(5 <= r <= 600 or math.isnan(r) for r in ranges))
            centers.append(ranges[119])
        self.assertGreater(centers[0], centers[-1] + 100)
        self.assertLess(centers[-1], 60)


if __name__ == '__main__':
    unittest.main()
