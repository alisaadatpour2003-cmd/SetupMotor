import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from offline.analyze import ROOT, calibrate, gait, report, sync


class OfflineTests(unittest.TestCase):
    def fixture(self, content):
        folder = TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        path = Path(folder.name) / "fixture"
        path.write_text(content, encoding="utf-8")
        return path

    def test_gait(self):
        data = gait(ROOT / "testsetupData2_1ms.csv")
        self.assertEqual(data["samples"], 1001)
        self.assertAlmostEqual(data["mean_step_ms"], 1)
        self.assertEqual(data["angle_rad"], [-0.18, 0.18])

    def test_calibration(self):
        result = report(ROOT)["calibration"]
        self.assertAlmostEqual(result["slope_nm_per_v"], 10.51785714)
        self.assertAlmostEqual(result["bias_nm"], -26.29464286)
        self.assertAlmostEqual(result["rmse_nm"], 0.14124086)

    def test_sync(self):
        self.assertEqual(report(ROOT)["sync"],
                         dict(frames=25, rate_hz=1000, max_deviation_ms=0))

    def test_irregular_intervals(self):
        path = self.fixture("1 0 DT 0080 Tx 0\n2 1 DT 0080 Tx 0\n3 3 DT 0080 Tx 0")
        self.assertAlmostEqual(sync(path)["max_deviation_ms"], 0.5)

    def test_duplicate_time(self):
        header = (ROOT / "testsetupData2_1ms.csv").read_text().splitlines()[0]
        with self.assertRaisesRegex(ValueError, "increase"):
            gait(self.fixture(header + "\n0,0,1,1,1,1\n0,1,2,2,2,2"))

    def test_constant_voltage(self):
        with self.assertRaisesRegex(ValueError, "distinct"):
            calibrate(self.fixture("voltage_v,torque_nm\n1,2\n1,3"))

    def test_nonfinite_data(self):
        with self.assertRaisesRegex(ValueError, "non-finite"):
            calibrate(self.fixture("voltage_v,torque_nm\n1,2\n2,nan"))

    def test_truncated_frame(self):
        with self.assertRaisesRegex(ValueError, "Invalid"):
            sync(self.fixture("1 0 DT 0080 Tx 8 00"))
