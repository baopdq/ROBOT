# Online Complete Coverage Path Planning (CCPP) — ACM Simulator

A Python + Web Visual Simulator project implementing **Adaptive Coverage Motion (ACM)** and its sensor variants (**ACM-LOS**, **ACM-OFS**) for **Online Complete Coverage Path Planning (CCPP)** in unknown static 2D grid environments, along with **BA\*** and **STC** baselines.

Based on the research specifications in *NCKH - Gemini Notebook*:
- **ACM (Adaptive Coverage Motion)**: Adaptive straight-line coverage length evaluation ($\ell_t(d)$) and direction maintenance.
- **Sensor Models**:
  - **ACM-LOS**: Finite-range ($\rho$) line-of-sight sensor with obstacle occlusion.
  - **ACM-OFS**: Finite-range ($\rho$) occlusion-free sensor.
- **Hole Detection & Prioritized Local Coverage**: 4-configuration local trigger, raycast gate $\Gamma_t$, and bounded local BFS verification to cover enclosed holes/pockets immediately.
- **Global Backtracking**: Backtracking pair tracking and **Multi-target Theta\*** any-angle shortest path planning over known/covered cells.
- **Baselines**: **BA\*** (Boustrophedon Motions + A\* backtracking) and **STC** (Spanning Tree Coverage).
- **Benchmark Maps**: `E1`–`E4` (40×40 typical environments) and `G1`–`G4` (20 benchmark environments, 5 maps per group).

> Xem hướng dẫn chi tiết nguyên lý từng thuật toán và cách vận hành theo từng trường hợp tại [HUONG_DAN_THUAT_TOAN.md](HUONG_DAN_THUAT_TOAN.md).

## Project Structure

```text
ROBOT/
├── ccpp/
│   ├── __init__.py
│   ├── grid.py             # 2D occupancy grid, robot state, metrics
│   ├── sensors.py          # LOS (with occlusion) & OFS (occlusion-free) sensors
│   ├── theta_star.py       # Multi-target Theta* & A* pathfinders
│   ├── hole_detection.py   # Hole detection (raycast gate + local BFS)
│   ├── acm.py              # ACM-LOS & ACM-OFS planner
│   ├── baselines.py        # BA* and STC baseline planners
│   └── maps.py             # E1–E4 and G1–G4 (20 maps) generators
├── web/
│   ├── index.html          # Interactive Web Visual Simulator UI
│   ├── styles.css          # Dark research dashboard styling
│   └── app.js              # Canvas renderer, playback, benchmark comparison
├── tests/
│   └── test_ccpp.py        # Unit & coverage completeness tests
├── benchmark.py            # CLI benchmark runner for E1–E4 and G1–G4
├── server.py               # Zero-dependency Python HTTP + JSON API server
└── README.md
```

## Quick Start

### 1. Run Unit Tests
```powershell
python -m unittest discover -s tests -v
```

### 2. Run CLI Benchmark
```powershell
python benchmark.py --suite E
python benchmark.py --suite G
```

### 3. Launch Web Visual Simulator
```powershell
python server.py --port 8080
```
Then open `http://localhost:8080` in your browser.
