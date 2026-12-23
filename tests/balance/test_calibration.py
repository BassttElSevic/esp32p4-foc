"""One-sided tilt, encoder wrap and direction checks with synthetic bench logs."""
import math
from pathlib import Path
import sys
import tempfile
import unittest

sys.path.insert(0, str(Path(__file__).resolve().parents[2] / "tools"))
import balance


class Calibration(unittest.TestCase):
    def test_board_reference(self):
        # During the steady 20–61 s interval, the original filter reported
        # a median of -145.5 mdeg relative to its then-current TRIM.
        command = balance.stand_command("e8:f6:0a:e8:1c:31",hold=True)
        self.assertTrue(command.startswith("HOLD "))
        values = list(map(float,command.split()[1:]))
        self.assertEqual(len(values),11)
        axis, up = values[2:5], values[5:8]
        old = balance.unit([0.9994,-0.0115,-0.0319])
        pitch = math.atan2(balance.dot(axis,balance.cross(up,old)),
                           balance.dot(up,old)-balance.dot(axis,old)*balance.dot(axis,up))
        self.assertAlmostEqual(math.degrees(pitch),-0.1455,places=4)
        with self.assertRaises(ValueError):
            balance.stand_command("00:00:00:00:00:00")

    def log(self, directory, reason, samples):
        file = Path(directory) / "bench.log"
        with file.open("w", encoding="ascii") as stream:
            print("STATIC id=70 a=9.81,0,0 bias=0,0,0", file=stream)
            print(f"OFF {reason} EN=0,0 samples={len(samples)}", file=stream)
            for row in samples:
                print("D", *row, sep=",", file=stream)
            print("DONE", file=stream)
        return file

    def test_single_tilt(self):
        for direction in (1, -1):
            samples = []
            for i in range(180):
                t = i * 0.02
                p = direction * 0.14 * min(1, max(0, t-0.5))
                rate = direction * 0.14 if 0.5 <= t < 1.5 else 0
                raw = round(p * 4096 / math.tau)
                samples.append([i*20000, (4090+raw)%4096, (10-raw)%4096,
                                9.81*math.cos(p), 0, -9.81*math.sin(p),
                                0, -rate, 0, 0, 0, 0, 0, 0, 0])
            with tempfile.TemporaryDirectory() as directory:
                result = balance.mounting(self.log(directory, "passive", samples))
                self.assertAlmostEqual(result[1], -1)
                for row in samples:
                    row[2] = 10
                with self.assertRaises(ValueError):
                    balance.mounting(self.log(directory, "passive", samples))

    def test_sweep(self):
        rows = []
        for i in range(800):
            t = i * 0.005
            phase = math.tau * max(0, min(1, (t-0.6)/1.4, (3.6-t)/1.4))
            counts = [round((phase-z)*s*4096/(7*math.tau)) % 4096
                      for z, s in ((0.1, -1), (1.1, 1))]
            rows.append([i*5000, *counts, 9.81, 0, 0, 0, 0, 0, phase, 0, 0, 0, 0, 0])
        with tempfile.TemporaryDirectory() as directory:
            result = balance.align(self.log(directory, "timer", rows))
            for actual, expected in zip(result, (0.1, 1.1)):
                self.assertAlmostEqual(actual, expected, places=3)
            for row in rows:
                row[1] = 0
            with self.assertRaises(ValueError):
                balance.align(self.log(directory, "timer", rows))


if __name__ == "__main__":
    unittest.main()
