# rviz_freehand_path <img src="media/tool_icon.png" alt="FreehandPathTool Icon" width="42" align="absmiddle"/>

[![License](https://img.shields.io/badge/License-Apache_2.0-blue.svg)](LICENSE)
[![ROS 2](https://img.shields.io/badge/ROS_2-Humble%20%7C%20Iron%20%7C%20Jazzy-22314E.svg)](https://docs.ros.org/)
[![C++17](https://img.shields.io/badge/C%2B%2B-17-00599C.svg)]()

An open-source **RViz2 Tool Plugin**, **Control Panel (`FreehandPanel`)**, and **Nav2 Bridge** for drawing smooth freehand trajectories directly on the 2D occupancy grid / costmap and driving a mobile robot along them.

Instead of clicking single destinations one by one, left-click and drag across the RViz2 costmap view to sketch your exact route, aim the final stop-orientation arrow, and let Nav2 execute it.

---

## Key Features

<table>
<tr>
<td valign="top">

- **Interactive Costmap Drawing (`FreehandPathTool`, shortcut `f`):**
  - Left-click and drag across the RViz2 costmap/map to sketch a custom route, **release** to aim the final stop-orientation arrow, and **left-click** to start moving (right-click cancels anytime).
  - The drawn path and stop-orientation arrow stay visible until Nav2 finishes the goal.
- **Chaikin Spline Smoothing & Tangent Orientation:**
  - Distance-based point sampling (`0.08 m`) and configurable Chaikin corner-cutting smoothing (`2` passes) with automatic tangent yaw along the curve and your chosen stop yaw at the final pose.
- **`FollowPath` Mode *(Default)*:**
  - Tracks your exact smoothed curve using a **monotonic `1.8 m` rolling window**, preventing circular and U-shaped loops from shortcutting backwards.
  - Scans `local_costmap/costmap` up to **`3.0 m`** ahead (`cost >= 95`); when blocked, detours locally via `compute_path_to_pose` and splices back onto your drawn path.
  - Includes oscillation detection, **`ClearCostmaps` + `BackUp` (`0.35 m`) → `Wait` (`2 s`)** recovery, and automatic `NavigateThroughPoses` fallback if densely blocked.
- **`PlanThroughWaypoints` Mode:**
  - Downsamples your drawing into ordered waypoints (`0.20–2.00 m`, default `0.35 m`) and lets Nav2's global planner and Behavior Tree handle full-map routing and recoveries.
- **RViz2 Control Panel (`FreehandPanel`):**
  - Auto-syncs with `freehand_path_follower` on startup and shows live state (`freehand_path/status`), remaining distance, and elapsed time.
  - Switch modes or adjust `Waypoint Spacing` live without restarting Nav2, plus **Cancel Goal**, **Replay Selected**, and **Recent Paths** (last 5 paths).
- **Universal & Multi-Robot Ready:**
  - Fast C++ `rclcpp` + `rclcpp_action` bridge with empty `controller_id` / `goal_checker_id` defaults and relative topic/action names for any single- or multi-robot Nav2 stack.

</td>
<td width="350" valign="top" align="center">
  <img src="media/Freehand_panel.png" alt="FreehandPanel RViz2 Control Panel" width="330"/>
  <br/>
  <sub><b><code>FreehandPanel</code></b> — Live mission telemetry, mode switching, and path replay</sub>
  <br/><br/>
  <div align="left">

  **Quick Controls**
  - **`f`** — Activate Freehand Tool
  - **Left-drag** — Draw path on costmap
  - **Release + move** — Aim stop arrow
  - **Left-click** — Publish & navigate
  - **Right-click** — Cancel anytime

  </div>
</td>
</tr>
</table>

---

## Demo & Screenshots

<p align="center">
  <img src="media/Freehand_path.png" alt="Freehand Path & Control Panel in RViz2" width="860"/>
  <br/>
  <sub><b>RViz2 Overview:</b> Freehand costmap trajectory with final stop-orientation arrow and docked <code>FreehandPanel</code></sub>
</p>

### Mode Comparison Demos

<table>
<tr>
<th width="50%"><code>FollowPath</code> <em>(Default — Strict Curve + Local Detour)</em></th>
<th width="50%"><code>PlanThroughWaypoints</code> <em>(Global Planner)</em></th>
</tr>
<tr>
<td valign="top">

https://github.com/user-attachments/assets/f6fa085b-bae9-463f-a66b-41c03ebeb2ed

- Tracks your exact drawn curve with a `1.8 m` rolling window, `3.0 m` local costmap detour, and `BackUp → Wait` recovery.
- [Download MP4](media/follow_path.mp4)

</td>
<td valign="top">

https://github.com/user-attachments/assets/07cba6e8-27e8-479b-b6b1-fa7ad2b87241

- Routes through sampled waypoints via Nav2's global planner (`SmacPlanner2D`) and Behavior Tree recoveries.
- [Download MP4](media/navigate_to_pose.mp4)

</td>
</tr>
</table>

---

## Architecture Overview

```text
[RViz2 Costmap View] ──(Left-click & drag, release to aim arrow)──▶ [FreehandPathTool (C++ plugin)]
                                                                       ├─ Distance sampling (0.08 m)
                                                                       ├─ Chaikin smoothing + tangent yaw
                                                                       └─ Publishes nav_msgs/msg/Path (`freehand_path`)
                                                                                     │
                                                                                     ▼
[FreehandPanel (RViz2 Panel)] ◀──(Status / Params / Replay)──▶ [freehand_path_follower (C++ node)]
                                                                  ├─ FollowPath (default: 1.8 m Rolling Window,
                                                                  │  3.0 m local_costmap detour + BackUp/Wait recovery)
                                                                  └─ PlanThroughWaypoints (Global Planner)
                                                                                     │
                                                                                     ▼
                                                                               [Nav2 Stack]
```

For full mathematical and implementation details, see [ARCHITECTURE.md](ARCHITECTURE.md).

---

## Requirements

- **ROS 2:** Humble, Iron, or Jazzy
- **Dependencies:** `rclcpp`, `rclcpp_action`, `action_msgs`, `std_msgs`, `rviz_common`, `rviz_rendering`, `pluginlib`, `nav_msgs`, `nav2_msgs`, `geometry_msgs`, `tf2_ros`, `tf2_geometry_msgs`, `Qt5::Widgets`
- **Runtime:** A working Nav2 stack (`bt_navigator` for `PlanThroughWaypoints`, `controller_server` + `planner_server` + `local_costmap` for `FollowPath`)

---

## Installation & Build

Clone or copy `rviz_freehand_path` into your ROS 2 workspace `src/` folder and build with `colcon`:

```bash
cd ~/your_ws/src
git clone https://github.com/Friction-Dynamics/rviz2_freehand_path.git rviz_freehand_path
cd ~/your_ws
source /opt/ros/$ROS_DISTRO/setup.bash
rosdep install --from-paths src --ignore-src -r -y
colcon build --packages-select rviz_freehand_path --symlink-install
source install/setup.bash
```

---

## Quick Start

### 1. Launch the Nav2 Bridge

Start your robot (or simulation) and Nav2 stack, then launch `freehand_path_follower`:

```bash
ros2 launch rviz_freehand_path freehand_navigation.launch.py
```

Common launch overrides:

```bash
# Start in PlanThroughWaypoints mode (global planner) in simulation
ros2 launch rviz_freehand_path freehand_navigation.launch.py \
  mode:=navigate_through_poses \
  use_sim_time:=true

# Multi-robot namespaced deployment
ros2 launch rviz_freehand_path freehand_navigation.launch.py \
  namespace:=robot1 \
  waypoint_spacing:=0.40
```

### 2. Enable the Tool & Panel in RViz2

1. Launch RViz2 (with `--ros-args -r __ns:=/robot1` if using a namespace).
2. Click **`+`** on the top RViz2 toolbar → select **`rviz_freehand_path/FreehandPathTool`** (or press **`f`**).
3. Open the control panel: **Panels → Add New Panel → `rviz_freehand_path` → `FreehandPanel` → OK**.
4. *(Recommended)* Add a **Path** display subscribed to `/freehand_path` (or `/<namespace>/freehand_path`) to keep the published trajectory visible after release.
5. **Left-click and drag** across the costmap to draw your route, **release** to aim the final stop-orientation arrow, and **left-click** to start navigating (**right-click** cancels).

### 3. Integrating into Your Own Launch File

Add `rviz_freehand_path` as an `<exec_depend>` in your navigation package's `package.xml`, and include the node in your launch file:

```python
from launch_ros.actions import Node

freehand_follower = Node(
    package='rviz_freehand_path',
    executable='freehand_path_follower',
    name='freehand_path_follower',
    output='screen',
    parameters=[{
        'use_sim_time': use_sim_time,
        'path_topic': 'freehand_path',
        'mode': 'follow_path',
        'waypoint_spacing': 0.35,
    }],
)
```

---

## Choosing Between the Two Modes

| Mode in `FreehandPanel` | Underlying Parameter | How It Works | Best For |
|---|---|---|---|
| **`FollowPath`** *(default)* | `follow_path` | Sends your exact smoothed curve (`~0.08 m` dense poses) directly to `controller_server` in `1.8 m` rolling forward windows. If a local costmap obstacle (`cost >= 95`) blocks the path within `3.0 m` ahead, it detours around it via `compute_path_to_pose` and rejoins your drawn curve (with `BackUp`/`Wait` recovery & planner fallback if wedged). | Exact curve tracking, tight lanes, circular/U-shaped loops |
| **`PlanThroughWaypoints`** | `navigate_through_poses` (or `plan_through_waypoints`) | Downsamples your line into waypoints (`0.35 m` apart, min `0.20 m`) and lets Nav2's global planner build a full costmap-aware path through them with Behavior Tree recoveries. | Rough corridor routes, full Nav2 global replanning |

---

## Configuration Reference

### `FreehandPathTool` (RViz2 Tool Properties)

| Property | Default | Description |
|---|---|---|
| `Topic` | `freehand_path` | Output `nav_msgs/msg/Path` topic (relative to namespace). |
| `Sample Spacing` | `0.08 m` | Minimum distance between sampled points (`0.02 – 0.50 m`). |
| `Smooth Path` / `Smooth Iterations` | `true` / `2` | Chaikin corner-cutting smoothing passes (`0 – 3`). |
| `Line Width` / `Preview Color` | `0.06 m` / `#6B2177` | Live 3D preview ribbon width and RGB color. |

### `freehand_path_follower` (ROS 2 Parameters)

| Parameter | Default | Description |
|---|---|---|
| `path_topic` | `"freehand_path"` | Input `nav_msgs/msg/Path` topic. |
| `mode` | `"follow_path"` | `"follow_path"`, `"navigate_through_poses"`, or `"plan_through_waypoints"`. |
| `waypoint_spacing` | `0.35 m` | Waypoint spacing in `PlanThroughWaypoints` mode (min `0.20 m`). |
| `controller_id` / `goal_checker_id` | `""` / `""` | Optional Nav2 plugin IDs (`""` = Nav2 defaults). |
| `follow_avoid_obstacles` | `true` | Enable `local_costmap/costmap` detouring in `FollowPath` mode. |
| `lookahead_check_dist` | `3.0 m` | Forward obstacle lookahead distance in `FollowPath` mode. |

<details>
<summary>Advanced <code>FollowPath</code> Detour &amp; Recovery Parameters</summary>

| Parameter | Default | Description |
|---|---|---|
| `costmap_topic` | `"local_costmap/costmap"` | Local costmap `OccupancyGrid` topic. |
| `robot_base_frame` | `"base_link"` | Robot base TF frame. |
| `obstacle_cost_threshold` | `95` | Costmap threshold (`0–100`) triggering a detour. |
| `reroute_cooldown_s` | `3.0 s` | Cooldown between consecutive local detours. |
| `follow_window_length` / `follow_advance_dist` | `1.8 m` / `0.65 m` | Rolling `FollowPath` window length and advance threshold. |
| `follow_enable_recovery` / `max_recovery_attempts` | `true` / `2` | `ClearCostmaps` + `BackUp (0.35 m)` → `Wait (2 s)` recovery. |
| `follow_fallback_to_planner` | `true` | Fall back to `NavigateThroughPoses` if recoveries exhaust. |

</details>

*(Legacy Python node `scripts/freehand_path_follower.py` is also installed; prefer the C++ `freehand_path_follower` binary.)*

---

## Package Structure & Docs

- **Code:** `src/` (`freehand_path_tool.cpp`, `freehand_panel.cpp`, `freehand_path_follower.cpp`), `include/rviz_freehand_path/freehand_panel.hpp`, `launch/freehand_navigation.launch.py`, `scripts/freehand_path_follower.py`
- **Assets:** `icons/classes/FreehandPathTool.svg`, `media/` (`tool_icon.png`, `Freehand_panel.png`, `Freehand_path.png`, `follow_path.mp4`, `navigate_to_pose.mp4`)
- **Docs:** [ARCHITECTURE.md](ARCHITECTURE.md) · [LICENSE](LICENSE) (Apache-2.0)
