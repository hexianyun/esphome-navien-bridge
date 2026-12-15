"""Offline checks on the recorded D0 signal, independent of firmware admission."""
from bisect import bisect_right
from collections import Counter
from pathlib import Path
import tempfile
import unittest
import zipfile

from export_sr import read_runs

CAPTURES = Path(__file__).parent / "captures"
AUX = (0x983FF, 0xBF39A, 0xAB300)
# pair count, zero-based first +1 positions, first aux value
EXPECTED = {1: (20, 1, 0, 0xAB300), 2: (250, 3, 2, 0xAB300),
            3: (249, 0, 5, 0xAB300), 124: (653, 2, 3, 0x983FF)}


def delta(frame):
    data = frame & 255
    return ((frame >> 12) - (frame >> 16) - (data >> 4) - (data & 15)) % 16


def pairs(path):
    times, levels, durations = [], [], []
    end = 0
    for line in path.read_text().splitlines():
        if line.startswith("#"):
            continue
        v, d = map(int, line.split())
        if v not in (0, 1) or d <= 0 or levels[-1:] == [v]:
            raise ValueError(f"Malformed run at {end} us")
        times.append(end)
        levels.append(v)
        durations.append(d)
        end += d

    def grid(start):
        result = 0
        for i in range(20):
            sample = start + 2000 + (i + 0.5) * 219.5
            result = 2 * result + 1 - levels[bisect_right(times, sample) - 1]
        return result

    # Suppress short spikes only when locating sync. Decode the original levels.
    clean = []
    for t, v, d in zip(times, levels, durations):
        if clean and (d <= 5 or v == clean[-1][1]):
            clean[-1][2] += d
        else:
            clean.append([t, v, d])
    sync = [t for i, (t, v, d) in enumerate(clean[:-1])
            if v == 0 and 900 <= d <= 1100 and d + clean[i+1][2] > 1500
            and t + 6400 < end]
    for first, second in zip(sync, sync[1:]):
        if 6200 <= second - first <= 7000:
            yield first, grid(first), grid(second)


class CaptureTests(unittest.TestCase):
    def test_export_order_and_boundary(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "test.sr"
            with zipfile.ZipFile(path, "w") as z:
                z.writestr("metadata", "[device 1]\ncapturefile=logic-1\n"
                           "samplerate=1 MHz\nunitsize=1\nprobe1=D0\n")
                for i in (1, 10, 2, 3, 4, 5, 6, 7, 8, 9):
                    z.writestr(f"logic-1-{i}", bytes([0xfe if i == 10 else 0xff]))
            self.assertEqual(list(read_runs(path)), [(1, 9), (0, 1)])

    def test_missing_block(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "gap.sr"
            with zipfile.ZipFile(path, "w") as z:
                z.writestr("metadata", "[device 1]\ncapturefile=logic-1\n"
                           "samplerate=1 MHz\nunitsize=1\nprobe1=D0\n")
                z.writestr("logic-1-2", b"\x01")
            with self.assertRaisesRegex(ValueError, "Missing"):
                list(read_runs(path))

    def test_recorded_cycles(self):
        total = Counter()
        for n, (count, phase4, phase7, first_aux) in EXPECTED.items():
            with self.subTest(capture=n):
                rows = list(pairs(CAPTURES / f"capture-{n}.runs"))
                self.assertEqual(len(rows), count)
                for i, (t, a, b) in enumerate(rows):
                    where = f"{n}.sr pair {i+1}, {t} us"
                    if i:
                        self.assertTrue(190000 < t-rows[i-1][0] < 210000, where)
                    self.assertEqual(((a >> 8) & 15, (b >> 8) & 15), (3, 3), where)
                    self.assertEqual(delta(a), int(i % 4 == phase4), where)
                    self.assertEqual(delta(b), int(i % 7 == phase7), where)
                    if delta(b):
                        step = (i - phase7) // 7
                        self.assertEqual(b, AUX[(AUX.index(first_aux)+step) % 3], where)
                    else:
                        self.assertNotIn(b, AUX, where)
                    total["pairs"] += 1
                    total["first"] += delta(a)
                    total["second"] += delta(b)
                    if a >> 16 == 0:
                        total["water"] += 1
                        total["water_plus"] += delta(a)
        self.assertEqual(dict(total), dict(pairs=1172, first=293, second=167,
                                           water=686, water_plus=68))


if __name__ == "__main__":
    unittest.main()
