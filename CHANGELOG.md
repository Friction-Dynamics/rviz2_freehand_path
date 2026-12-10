# Changelog

All notable changes to `rviz_freehand_path` are documented in this file.

## [0.2.0] - 2026-12-09

### Added
- Fast C++17 `freehand_path_follower` node (`rclcpp` + `rclcpp_action`) supporting `navigate_through_poses` and `follow_path` modes.
- Universal `launch/freehand_navigation.launch.py` with `namespace`, `use_sim_time`, `path_topic`, `mode`, `waypoint_spacing`, `controller_id`, and `goal_checker_id` arguments.
- **`FreehandPanel` (`rviz_common::Panel`):** RViz2 control panel with **`FollowPath`** (default) / **`PlanThroughWaypoints`** mode switching (auto-synced with `freehand_path_follower` on startup), live mission status (`freehand_path/status`), remaining distance, elapsed time, waypoint spacing (`0.20–2.00 m`), **Cancel Goal**, and **Recent Paths** replay.
- **Rolling-Window `FollowPath` + Local Costmap Detour + Recovery:** Feeds `FollowPath` in `1.8 m` monotonic forward slices (preventing backward shortcuts on circular/loop paths), detours around `local_costmap/costmap` obstacles (`cost >= 95` within `3.0 m`) via `compute_path_to_pose` before rejoining the drawn curve, detects detour oscillations, and runs `ClearCostmaps` + `BackUp (0.35 m)` → `Wait (2 s)` recovery with `NavigateThroughPoses` fallback if exhausted.
- Dynamic runtime parameter callbacks in `freehand_path_follower` (C++ and Python), including `plan_through_waypoints` alias support.
- Interactive 3D final stop-orientation arrow (`rviz_rendering::Arrow`) after mouse release, persisting in RViz2 until Nav2 goal completion (`action_msgs/msg/GoalStatusArray`).
- Live 3D preview styling: Deep Purple (`#6B2177`) path ribbon (`0.06 m` default width), Golden (`#D4A055`) start/end markers, and Copper (`#C4714F`) stop-orientation arrow.
- Chaikin spline smoothing (`Smooth Path`, `Smooth Iterations`) and configurable `Topic`, `Sample Spacing`, `Line Width`, and `Preview Color` properties.
- Custom SVG toolbar icon (`icons/classes/FreehandPathTool.svg`).
- `ARCHITECTURE.md`, `CONTRIBUTING.md`, `CHANGELOG.md`, and expanded `README.md`.

### Fixed
- Resolved multi-robot namespace mismatch by using relative `"freehand_path"` defaults across `FreehandPathTool`, `freehand_path_follower.cpp`, and `scripts/freehand_path_follower.py`.
- Defaulted `controller_id` and `goal_checker_id` to `""` in C++ `freehand_path_follower` for out-of-the-box compatibility across Nav2 workspaces.

## [0.1.0] - Initial Release
- Initial `rviz_common::Tool` plugin prototype (`FreehandPathTool`) and Python `freehand_path_follower.py` bridge.
