"""Unit and integration tests for CCPP algorithms, sensors, hole detection, and maps."""

from __future__ import annotations

import unittest

from ccpp.acm import ACMPlanner
from ccpp.baselines import BAStarPlanner, STCPlanner
from ccpp.grid import CellState, EAST, GridMap
from ccpp.hole_detection import detect_hole
from ccpp.maps import get_all_maps, get_map
from ccpp.sensors import has_line_of_sight, sense_environment
from ccpp.theta_star import multi_target_theta_star


class TestSensorsAndThetaStar(unittest.TestCase):
    def test_los_occlusion_blocks_behind_obstacle(self) -> None:
        grid = [[0] * 7 for _ in range(7)]
        grid[3][3] = 1  # Obstacle between (3, 1) and (3, 5)
        self.assertTrue(has_line_of_sight(grid, (3, 1), (3, 3)))
        self.assertFalse(has_line_of_sight(grid, (3, 1), (3, 5)))

    def test_multi_target_theta_star_any_angle(self) -> None:
        known = [
            [2, 2, 2, 2, 0],
            [2, 2, 2, 2, 2],
            [2, 2, 2, 2, 2],
        ]
        path = multi_target_theta_star(known, (2, 0), {(0, 4)})
        self.assertIsNotNone(path)
        assert path is not None
        # Any-angle LOS from (2, 0) to (0, 4) should shortcut directly
        self.assertEqual(path[0], (2, 0))
        self.assertEqual(path[-1], (0, 4))
        self.assertEqual(len(path), 2)


class TestHoleDetection(unittest.TestCase):
    def test_detects_bounded_pocket(self) -> None:
        # 7x7 map with a 2x2 pocket on the right of heading EAST
        known = [
            [1, 1, 1, 1, 1, 1, 1],
            [1, 2, 2, 0, 0, 0, 1],
            [1, 2, 0, 0, 1, 0, 1],
            [1, 1, 0, 0, 1, 0, 1],
            [1, 1, 1, 1, 1, 1, 1],
        ]
        res = detect_hole(known, pos=(1, 2), heading=EAST, planned_turn=None, radius=5)
        self.assertIsNotNone(res)
        assert res is not None
        seed, hole_cells = res
        self.assertEqual(seed, (2, 2))
        self.assertEqual(set(hole_cells), {(2, 2), (2, 3), (3, 2), (3, 3)})


class TestCoverageCompleteness(unittest.TestCase):
    def test_all_24_maps_exist_and_are_40x40(self) -> None:
        maps = get_all_maps()
        self.assertEqual(len(maps), 24)
        for name, m in maps.items():
            self.assertEqual(m.rows, 40, f"{name} rows != 40")
            self.assertEqual(m.cols, 40, f"{name} cols != 40")
            self.assertTrue(m.is_free(*m.start), f"{name} start is not free")

    def test_planners_achieve_full_coverage_on_e1_to_e4(self) -> None:
        planners = [
            ACMPlanner(sensor_mode="LOS", sensor_radius=5),
            ACMPlanner(sensor_mode="OFS", sensor_radius=5),
            BAStarPlanner(sensor_mode="LOS", sensor_radius=5),
            STCPlanner(sensor_mode="LOS", sensor_radius=5),
        ]
        for map_name in ("E1", "E2", "E3", "E4"):
            env = get_map(map_name)
            for planner in planners:
                res = planner.run(env)
                self.assertAlmostEqual(
                    res.coverage_ratio,
                    1.0,
                    places=5,
                    msg=f"{planner.name} failed 100% coverage on {map_name}: {res.covered_count}/{res.total_reachable}",
                )

    def test_acm_variants_on_g_suite(self) -> None:
        maps = get_all_maps()
        for name, env in maps.items():
            if not name.startswith("G"):
                continue
            for mode in ("LOS", "OFS"):
                res = ACMPlanner(sensor_mode=mode, sensor_radius=5).run(env)
                self.assertAlmostEqual(
                    res.coverage_ratio,
                    1.0,
                    places=5,
                    msg=f"ACM-{mode} failed 100% coverage on {name}",
                )


if __name__ == "__main__":
    unittest.main()
