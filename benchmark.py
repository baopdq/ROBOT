"""CLI benchmark runner comparing ACM-LOS, ACM-OFS, BA*, and STC on E1–E4 & G1–G4."""

from __future__ import annotations

import argparse
from typing import List

from ccpp.acm import ACMPlanner
from ccpp.baselines import BAStarPlanner, STCPlanner
from ccpp.grid import SimulationResult
from ccpp.maps import get_all_maps


def run_benchmark(suite: str = "E", radius: int = 5) -> List[SimulationResult]:
    all_maps = get_all_maps()
    if suite.upper() == "E":
        selected = [m for k, m in all_maps.items() if k.startswith("E")]
    elif suite.upper() == "G":
        selected = [m for k, m in all_maps.items() if k.startswith("G")]
    else:
        selected = list(all_maps.values())

    planners = [
        ACMPlanner(sensor_mode="LOS", sensor_radius=radius),
        ACMPlanner(sensor_mode="OFS", sensor_radius=radius),
        BAStarPlanner(sensor_mode="LOS", sensor_radius=radius),
        STCPlanner(sensor_mode="LOS", sensor_radius=radius),
    ]

    results: List[SimulationResult] = []
    header = f"{'Map':<7} | {'Algorithm':<9} | {'Cov %':>6} | {'L(P)':>8} | {'Turns':>6} | {'BT':>4} | {'Holes':>5} | {'Time(ms)':>8}"
    print(header)
    print("-" * len(header))

    for env in selected:
        for planner in planners:
            res = planner.run(env)
            results.append(res)
            print(
                f"{res.map_name:<7} | {res.algorithm:<9} | "
                f"{res.coverage_ratio * 100:>5.1f}% | {res.path_length:>8.2f} | "
                f"{res.turns:>6} | {res.backtrackings:>4} | {res.holes_detected:>5} | "
                f"{res.elapsed_ms:>8.2f}"
            )
    return results


def main() -> None:
    parser = argparse.ArgumentParser(description="Run CCPP Benchmark (ACM-LOS, ACM-OFS, BA*, STC)")
    parser.add_argument("--suite", choices=["E", "G", "all"], default="E", help="Map suite to run")
    parser.add_argument("--radius", type=int, default=5, help="Local sensor radius rho")
    args = parser.parse_args()
    run_benchmark(suite=args.suite, radius=args.radius)


if __name__ == "__main__":
    main()
