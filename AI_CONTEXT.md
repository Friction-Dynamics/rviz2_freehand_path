# `rviz_freehand_path` — Complete AI Handoff & Technical Context

> **Purpose of this file:** Give any AI model or engineer complete, self-contained context of the `rviz_freehand_path` ROS 2 package—its architecture, exact classes, ROS 2 topics/actions/services/parameters, state machines, design decisions, workspace integration, and build/test commands—without needing to read the whole conversation history.

---

## 1. Package Identity & Locations

- **Package Name:** `rviz_freehand_path` (version `0.2.0`, `ament_cmake`, C++17, `Apache-2.0`)
- **ROS 2 Distros:** Humble / Iron / Jazzy (built and verified on **ROS 2 Jazzy**)
- **Primary Workspace Copy:** `/home/sachin/Amr_ws/src/rviz_freehand_path`
- **Standalone Public Copy:** `/home/sachin/rviz_freehand_path`
- **GitHub Branch (inside MOTION repo):** `origin/Rviz2_freeehand-tool` (`git@github.com:Friction-Dynamics/MOTION.git`)
- **Target Robot:** Friction Dynamics **MOTION AMR** (Raspberry Pi 5 at `rpi@192.168.0.196`, ROS 2 Jazzy, Nav2 with `SmacPlanner2D` + `VectorPursuitController`), also tested in Gazebo **TurtleBot3** simulation (`nav2_bringup tb3_simulation_launch.py`).

---

## 2. File & Symbol Map

```text
rviz_freehand_path/
├── CMakeLists.txt                              # Builds shared lib `rviz_freehand_path` (Qt5 AUTOMOC) + exe `freehand_path_follower`
├── package.xml                                 # Dependencies: action_msgs, geometry_msgs, nav2_msgs, nav_msgs, pluginlib, rclcpp, rclcpp_action, rviz_common, rviz_rendering, tf2_geometry_msgs, tf2_ros
├── plugin_description.xml                      # Exports `rviz_freehand_path/FreehandPathTool` (Tool) & `rviz_freehand_path/FreehandPanel` (Panel)
├── LICENSE                                     # Apache-2.0
├── README.md / ARCHITECTURE.md / CONTRIBUTING.md / CHANGELOG.md / AI_CONTEXT.md
├── include/rviz_freehand_path/
│   └── freehand_panel.hpp                      # FreehandPanel class declaration (Q_OBJECT)
├── src/
│   ├── freehand_path_tool.cpp                  # RViz2 Tool plugin: FreehandPathTool
│   ├── freehand_panel.cpp                      # RViz2 Panel plugin: FreehandPanel
│   └── freehand_path_follower.cpp              # C++ Nav2 bridge node: FreehandPathFollower
├── scripts/
│   └── freehand_path_follower.py               # Legacy Python follower (kept for backwards compatibility; use C++ binary in production)
├── launch/
│   └── freehand_navigation.launch.py           # Standalone launch for freehand_path_follower
├── icons/classes/
│   └── FreehandPathTool.svg                    # Toolbar icon (`package://rviz_freehand_path/icons/classes/FreehandPathTool.svg`)
└── media/
    ├── Freehand_path.png                       # RViz2 screenshot
    ├── navigate_to_pose.mp4                    # PlanThroughWaypoints demo
    └── follow_path.mp4                         # FollowPath demo
```

---

## 3. System Architecture & Data Flow

```text
[RViz2 Costmap / Map View]
   │  (Left-click & drag → release → aim Copper arrow → left-click)
   ▼
[FreehandPathTool (rviz_common::Tool)]
   ├─ XY-plane (Z=0) projection + distance sampling (`Sample Spacing`, 0.08 m)
   ├─ Chaikin corner-cutting smoothing (`Smooth Iterations`, 2 passes)
   ├─ Live 3D Ogre preview (BillboardLine + Start/End Spheres + Arrow)
   └─ Publishes `nav_msgs/msg/Path` on relative topic `freehand_path`
         │
         ├──▶ [FreehandPanel (rviz_common::Panel)]
         │       ├─ Reads/sets `mode` & `waypoint_spacing` on `freehand_path_follower`
         │       ├─ Monitors `_action/status` & `_action/feedback`
         │       └─ Cancel Goal, Replay Selected, Recent Paths (max 5)
         │
         ▼
[FreehandPathFollower (C++ rclcpp::Node)]
   ├─ Mode 1: `PlanThroughWaypoints` (`navigate_through_poses` / `plan_through_waypoints`)
   │     └─ Downsamples poses (`0.35 m`) → `nav2_msgs/action/NavigateThroughPoses`
   │
   └─ Mode 2: `FollowPath` (`follow_path`)
         ├─ Monotonic `1.8 m` rolling window → `nav2_msgs/action/FollowPath`
         ├─ Local costmap monitor (`local_costmap/costmap`, `cost >= 90` within `2.0 m`)
         │     └─ `compute_path_to_pose` detour → splices back onto drawn path
         └─ Recovery escalation (`ClearEntireCostmap` + `Wait` → `BackUp` → `Spin`)
```

### Namespace Rule (Critical)
All topics, actions, and parameter-client target node names are **relative** (no leading `/`):
- `freehand_path`
- `local_costmap/costmap`
- `follow_path`, `navigate_through_poses`, `compute_path_to_pose`
- `backup`, `spin`, `wait`
- `local_costmap/clear_entirely_local_costmap`, `global_costmap/clear_entirely_global_costmap`
- `freehand_path_follower`

This ensures single-robot setups resolve to `/...` while multi-robot namespaced setups (`__ns:=/robot1`) resolve cleanly to `/robot1/...`.

---

## 4. Component Details

### 4.1 `FreehandPathTool` (`src/freehand_path_tool.cpp`)
- **Shortcut key:** `'f'` | **Pluginlib name:** `rviz_freehand_path/FreehandPathTool`
- **Three-state interaction (`DrawState`):**
  1. `IDLE`: Left-click starts `DRAWING` (clears any previous persistent preview/arrow).
  2. `DRAWING`: Dragging projects cursor onto XY plane (`Z = 0`) via `ViewportProjectionFinder::getViewportPointProjectionOnXYPlane()`, sampling points `>= Sample Spacing` (`0.08 m`). Left-release runs Chaikin smoothing (if `< 2` points, aborts back to `IDLE`), otherwise transitions to `SETTING_ORIENTATION`.
  3. `SETTING_ORIENTATION`: Keeps the smoothed path visible and spawns `end_arrow_` (`rviz_rendering::Arrow`) at `final_pts_.back()`, initialized to the ending segment tangent. Moving the mouse aims `final_yaw_` in real time. Left-click publishes `nav_msgs/msg/Path` (with `final_yaw_` on the last pose) and returns to `IDLE` **while keeping the ribbon, spheres, and arrow visible** until `navigate_through_poses/_action/status` or `follow_path/_action/status` (`action_msgs/msg/GoalStatusArray`) reports completion (or user right-clicks / starts a new path).
  - Switching RViz2 tools (`deactivate()`) while `state_ == IDLE` does **not** hide the active goal arrow.
- **3D Preview Color Palette:**
  - Path ribbon (`Preview Color`): **Deep Purple** `#6B2177` (`107, 33, 119`), `Line Width = 0.06 m`
  - Start & End sphere markers: **Golden** `#D4A055` (`0.83, 0.63, 0.33`)
  - Final orientation arrow (`end_arrow_`): **Copper** `#C4714F` (`0.77, 0.44, 0.31`)
- **RViz2 Tool Properties:**
  - `Topic` (`"freehand_path"`), `Sample Spacing` (`0.08`, range `0.02–0.50`), `Smooth Path` (`true`), `Smooth Iterations` (`2`, range `0–3`), `Line Width` (`0.06`, range `0.01–0.25`), `Preview Color` (`107, 33, 119`).
  - *(Note: `Navigation Mode` was intentionally removed from `FreehandPathTool` so mode selection lives in one place: `FreehandPanel`.)*

### 4.2 `FreehandPanel` (`include/rviz_freehand_path/freehand_panel.hpp`, `src/freehand_panel.cpp`)
- **Pluginlib name:** `rviz_freehand_path/FreehandPanel` (`rviz_common::Panel`, Qt5 `Q_OBJECT`).
- **Startup Parameter Sync (`syncFromFollower()`):**
  - Uses `rclcpp::AsyncParametersClient` to query `mode` and `waypoint_spacing` from `freehand_path_follower` on init (and retries on `200 ms` `onUiTick()` until the node is ready). Uses `QSignalBlocker` so UI sync doesn't trigger parameter writes back.
- **Mode Dropdown (`mode_combo_`):**
  - Displays **`FollowPath`** (default, data `"follow_path"`) and **`PlanThroughWaypoints`** (data `"navigate_through_poses"`).
  - Changing it immediately updates `mode` on `freehand_path_follower` (takes effect on the next path or replay).
- **Other Controls & Telemetry:**
  - `Waypoint Spacing` (`QDoubleSpinBox`, `0.20–2.00 m`, default `0.35 m`).
  - Live `State` (`IDLE`, `ACCEPTED`, `NAVIGATING`, `DETOURING`, `RECOVERING`, `CANCELING`, `SUCCEEDED`, `CANCELED`, `ABORTED`) from `freehand_path/status`, `Remaining` (`m`), `Elapsed` (`s`), `Active Path` (`N poses (X.XX m)`).
  - `Cancel Goal` (cancels both `navigate_through_poses` and `follow_path`), `Replay Selected`, `Recent Paths` (stores last 5 paths), `Clear History`.

### 4.3 `FreehandPathFollower` (`src/freehand_path_follower.cpp`)
- **Why rolling-window `FollowPath` exists:**
  - If a user draws a circular or U-shaped loop whose end is near/behind the robot, sending the whole loop to Nav2's `FollowPath` causes `MPPI`/`DWB`/`VectorPursuitController` (`max_robot_pose_search_dist` / `prune_distance`) to match the return leg and reverse straight to the end.
  - Solution: `dispatchFollowWindow()` sends monotonic forward slices of **`1.8 m`** (`follow_window_length`). `onMonitorTick()` (`150 ms`) advances `progress_idx_` monotonically inside `[progress_idx_..window_end_idx_]` and preemptively dispatches the next slice when the robot is within **`0.65 m`** (`follow_advance_dist`) of `window_end_idx_`.
- **Local Costmap Obstacle Detour (`FollowPath` mode):**
  - Subscribes to `local_costmap/costmap` (`nav_msgs/msg/OccupancyGrid`, best-effort QoS) and transforms poses into `costmap_frame` via `tf2_ros::Buffer`.
  - Scans ahead along `full_path_` up to `lookahead_check_dist` (`3.0 m`). If any cell has cost **`>= 95`** (`obstacle_cost_threshold`), finds the first clear pose (`cost < 25`, `>= 0.75 m` past the obstacle), calls `compute_path_to_pose` from the robot's current pose, splices `[detour + remaining drawn tail]` (preserving the user's final stop orientation), and resumes rolling-window `FollowPath`.
  - Protected by `reroute_cooldown_s` (`3.0 s`), `follow_goal_seq_` / `follow_goal_pending_`, oscillation detection (`stuck_detour_count_ >= 2` with `< 0.35 m` progress), and `path_gen_` generation ID to drop stale async callbacks.
- **Recovery Escalation (`FollowPath` mode):**
  - Enabled by `follow_enable_recovery` (`true`), `max_recovery_attempts` (`2`), `follow_fallback_to_planner` (`true`).
  - On `FollowPath` abort (when detouring didn't resolve it) or `compute_path_to_pose` failure: clears `local_costmap` + `global_costmap` and escalates:
    1. Attempt 1: `BackUp` (`-0.35 m` at `0.15 m/s`)
    2. Attempt 2: `Wait` (`2 s`)
  - If all `max_recovery_attempts` are exhausted, hands remaining poses `[progress_idx_..end]` to `NavigateThroughPoses` (`follow_fallback_to_planner`) instead of aborting. Resets `recovery_attempt_ = 0` and `stuck_detour_count_ = 0` on window success or new path.
- **All Parameters:**
  - `path_topic` (`"freehand_path"`), `mode` (`"follow_path"` — accepts `"navigate_through_poses"` / `"plan_through_waypoints"`), `controller_id` (`""`), `goal_checker_id` (`""`), `waypoint_spacing` (`0.35`, min `0.20`), `follow_avoid_obstacles` (`true`), `costmap_topic` (`"local_costmap/costmap"`), `robot_base_frame` (`"base_link"`), `obstacle_cost_threshold` (`95`), `lookahead_check_dist` (`3.0`), `reroute_cooldown_s` (`3.0`), `follow_window_length` (`1.8`), `follow_advance_dist` (`0.65`), `follow_enable_recovery` (`true`), `max_recovery_attempts` (`2`), `follow_fallback_to_planner` (`true`).

---

## 5. Workspace Integration (`Amr_ws`)

- **`src/navigation/launch/navigation.launch.py`:** Launches `package='rviz_freehand_path', executable='freehand_path_follower'` (C++ binary) with `mode: freehand_mode` (default `'navigate_through_poses'`).
- **`src/navigation/rviz/nav2.rviz`:** Includes `rviz_freehand_path/FreehandPathTool` in the toolbar and a `Path` display on `/freehand_path` (`Color: 107; 33; 119`, `Line Width: 0.04`).
- **`src/motion_web_hmi/motion_web_hmi/freehand_manager.py`:** Mirrors the Chaikin smoothing and `/freehand_path` publishing for the browser/mobile Web HMI.

---

## 6. Build, Sync & Test Commands

### Build on Laptop or Pi
```bash
source /opt/ros/jazzy/setup.bash
cd ~/Amr_ws
colcon build --packages-select rviz_freehand_path --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
```

### Sync & Build to Raspberry Pi (`rpi@192.168.0.196`)
```bash
rsync -avzc --exclude='__pycache__' --exclude='*.pyc' --exclude='media' \
  ~/Amr_ws/src/rviz_freehand_path/ rpi@192.168.0.196:~/Amr_ws/src/rviz_freehand_path/
ssh rpi@192.168.0.196 \
  "source /opt/ros/jazzy/setup.bash && cd ~/Amr_ws && colcon build --packages-select rviz_freehand_path --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release"
```

### Test in Gazebo TurtleBot3 Simulation (Laptop)
```bash
# Terminal 1
source /opt/ros/jazzy/setup.bash && source ~/Amr_ws/install/setup.bash
ros2 launch nav2_bringup tb3_simulation_launch.py headless:=False slam:=True

# Terminal 2
source /opt/ros/jazzy/setup.bash && source ~/Amr_ws/install/setup.bash
ros2 launch rviz_freehand_path freehand_navigation.launch.py use_sim_time:=true
```
