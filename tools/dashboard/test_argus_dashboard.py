import math
import unittest

import matplotlib

matplotlib.use("Agg")

import argus_dashboard as dashboard


class ValidityTests(unittest.TestCase):
    def setUp(self):
        self.tel = dashboard.Telemetry(60)
        self.view = dashboard.Dashboard(self.tel, 60, None)
        self.addCleanup(dashboard.plt.close, self.view.fig)

    def record(self, kind, timestamp, fields):
        self.tel.feed(",".join(map(str, [kind, timestamp, *fields])))

    def test_coil_current_uses_full_record_mask(self):
        self.record("ADCS", 5, [0] * 27)
        self.record("EPS", 5, [0] * 43)
        self.tel.feed("EPS_VALIDITY,5,0x000")
        self.record("EPS_WARNING", 6, [0] * 10)
        self.tel.feed("EPS_WARNING_VALIDITY,6,0x010")
        self.view.update(0)
        label = self.view.coil_tiles[0][1]
        self.assertEqual(label.get_text(), "current n/a")

        self.record("EPS", 10, [0] * 43)
        self.tel.feed("EPS_VALIDITY,10,0x010")
        self.record("EPS_WARNING", 11, [0] * 10)
        self.tel.feed("EPS_WARNING_VALIDITY,11,0x000")
        self.view.update(1)
        self.assertEqual(label.get_text(), "0 mA")

    def test_eps_rejects_missing_and_mismatched_masks(self):
        self.record("EPS", 5, [0] * 43)
        self.tel.feed("EPS_VALIDITY,5,0x801")
        self.record("EPS_WARNING", 5, [1] + [0] * 9)
        self.tel.feed("EPS_WARNING_VALIDITY,5,0x001")
        self.record("EPS", 10, [0] * 43)
        self.record("EPS_WARNING", 10, [1] + [0] * 9)
        self.tel.feed("EPS_VALIDITY,5,0x801")
        self.tel.feed("EPS_WARNING_VALIDITY,5,0x001")
        self.view.update(0)
        self.assertEqual(self.view.b_soc.get_text(), "--")
        self.assertEqual(self.view.rail_text[0].get_text().strip(), "no data")

        self.tel.feed("EPS_VALIDITY,10,0x801")
        self.view.update(1)
        self.assertEqual(self.view.b_soc.get_text(), "0%")
        self.assertNotIn("OVER LIMIT", self.view.rail_text[0].get_text())
        self.tel.feed("EPS_WARNING_VALIDITY,10,0x001")
        self.view.update(2)
        self.assertIn("OVER LIMIT", self.view.rail_text[0].get_text())

    def test_adcs_leaves_gap_until_matching_mask(self):
        self.record("ADCS", 5, [0] * 27)
        self.tel.feed("ADCS_VALIDITY,5,0x007")
        self.record("ADCS", 6, [0] * 27)
        self.tel.feed("ADCS_VALIDITY,5,0x007")
        self.view.update(0)
        self.assertTrue(math.isnan(self.tel.gyro[-1][0]))
        self.assertTrue(math.isnan(self.tel.mag[-1][0]))
        self.assertEqual(self.view.light_text[0].get_text(), "no\ndata")

        self.record("ADCS", 7, [0] * 27)
        self.tel.feed("ADCS_VALIDITY,7,0x005")
        self.view.update(1)
        self.assertEqual(list(self.tel.t), [5, 6, 7])
        self.assertTrue(math.isnan(self.tel.gyro[1][0]))
        self.assertEqual(self.tel.gyro[-1], [0.0] * 3)
        self.assertTrue(math.isnan(self.tel.mag[-1][0]))
        self.assertEqual(self.view.light_text[0].get_text(), "0")
