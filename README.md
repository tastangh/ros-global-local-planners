# ROS Global & Local Planners (Coverage + Pure Pursuit)

![C++17](https://img.shields.io/badge/Language-C%2B%2B17%20(-Wall%20-Werror)-00599C)
![ROS](https://img.shields.io/badge/ROS-move__base%20Plugins-005A9C)
![CI](https://github.com/tastangh/ros-global-local-planners/actions/workflows/ci.yml/badge.svg)
![License](https://img.shields.io/badge/License-Unlicensed-lightgrey)

Custom ROS `move_base` global and local navigation planner plugins (`ros/blm6191_coverage_planner/`, `ros/blm6191_pure_pursuit_planner/`) paired with a standalone, zero-ROS C++17 library (`include/planners/planners.hpp`, `src/planners.cpp`) implementing Boustrophedon lawnmower coverage path generation and Pure Pursuit curvature control (`kappa = 2 * y_local / L_d^2`) with closed-loop unicycle verification.

## Visual Proof

### Global Boustrophedon Coverage Path vs. Closed-Loop Pure Pursuit Tracking (`4m x 3m`)
![Coverage and Pure Pursuit](docs/assets/coverage-and-pure-pursuit.png)

## System Architecture

```mermaid
flowchart LR
    A["Arena Bounds<br/>4.0m x 3.0m, spacing=0.75m"] --> B["BoustrophedonCoveragePlanner<br/>135 Global Waypoints"]
    B --> C["PurePursuitController<br/>Lookahead L_d=0.45m, Curvature Control"]
    C --> D["Unicycle Kinematics / ROS move_base<br/>(v, omega) Commands"]
    D --> E["Closed-Loop Verification<br/>CTE & Goal Convergence"]
```

## Repository Structure

```text
.
├── .github/workflows/ci.yml
├── docs/assets/
│   └── coverage-and-pure-pursuit.png
├── include/planners/
│   └── planners.hpp
├── ros/
│   ├── blm6191_coverage_planner/        # ROS1 nav_core::BaseGlobalPlanner plugin
│   └── blm6191_pure_pursuit_planner/    # ROS1 nav_core::BaseLocalPlanner plugin
├── src/
│   ├── demo_main.cpp
│   └── planners.cpp
├── tests/
│   └── test_planners.cpp
├── Makefile
└── README.md
```

## Quick Start

```bash
# Build standalone C++17 planners and run unit tests (no ROS required)
make all
make test

# Run closed-loop coverage + Pure Pursuit simulation
./build/planner_demo | tail -n 10

# Clean build artifacts
make clean
```

## Verified Results & Benchmarks

Closed-loop execution of `./build/planner_demo` (`4.0 m x 3.0 m` coverage grid, `0.75 m` lane spacing, `L_d = 0.45 m`, `v_max = 0.5 m/s`, `dt = 0.05 s`):

| Metric | Measured Result |
| :--- | :---: |
| Generated Global Waypoints | `135` |
| Steps to Goal (`tol = 0.15 m`) | `868` (`43.4 s`) |
| Mean Cross-Track Error (CTE) | **`0.0726 m`** (`7.3 cm`) |
| Peak CTE (at 180° lane-reversal turns) | `0.3816 m` |

## Limitations

- **Unicycle Kinematic Model in Standalone Demo:** The standalone C++17 simulation assumes obstacle-free unicycle kinematics; obstacle inflation and costmap checking are handled by the ROS1 `costmap_2d` plugin wrappers under `ros/`.

## License

No `LICENSE` file is currently present in this repository. All rights remain with the author unless an open-source license is added.
