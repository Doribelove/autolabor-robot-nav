#!/usr/bin/env python3
import unittest

from autolabor_coverage.cleaning_statistics import CleaningStatistics
from autolabor_coverage.coverage_geometry import GridMap, Point, rasterize_swept_cells


class CleaningStatisticsTest(unittest.TestCase):
    def test_repeated_sweep_uses_unique_area_and_total_elapsed_time(self):
        grid = GridMap(100, 100, 0.1, 0.0, 0.0, [0] * 10000)
        region = [Point(0, 0), Point(10, 0), Point(10, 10), Point(0, 10)]
        cells = rasterize_swept_cells(grid, region, Point(2, 5), Point(8, 5), .65)
        area = len(cells) * grid.resolution ** 2
        cells.update(rasterize_swept_cells(grid, region, Point(8, 5), Point(2, 5), .65))
        self.assertAlmostEqual(area, len(cells) * grid.resolution ** 2)
        metrics = CleaningStatistics(100, .65, "test")
        first = metrics.snapshot(area, 160)
        after_pause = metrics.snapshot(area, 220)
        self.assertAlmostEqual(area * 60, first["efficiency_m2_per_hour"])
        self.assertAlmostEqual(first["efficiency_m2_per_hour"] / 2,
                               after_pause["efficiency_m2_per_hour"])

    def test_finish_survives_progress_cleanup_and_idle_time(self):
        metrics = CleaningStatistics(10, .65, "finished-plan")
        metrics.finish(6.5, 70)
        result = metrics.snapshot(0, 1070)
        self.assertEqual(6.5, result["area_m2"])
        self.assertEqual(60, result["elapsed_sec"])
        self.assertEqual(390, result["efficiency_m2_per_hour"])
        self.assertTrue(result["finished"])
        metrics.finish(0, 2070)
        self.assertEqual(result, metrics.snapshot(0, 3070))

    def test_zero_time_and_independent_next_region(self):
        metrics = CleaningStatistics(20, .65)
        self.assertEqual(0, metrics.snapshot(0, 20)["efficiency_m2_per_hour"])
        metrics.finish(10, 80)
        next_region = CleaningStatistics(100, .65)
        self.assertEqual(0, next_region.snapshot(0, 101)["area_m2"])
        self.assertFalse(next_region.snapshot(0, 101)["finished"])


if __name__ == "__main__":
    unittest.main()
