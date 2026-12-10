# Architecture & Technical Design

This document describes the internal architecture, coordinate handling, smoothing pipeline, and Nav2 action lifecycle of `rviz_freehand_path`.

---

## 1. System Components

`rviz_freehand_path` is split into three components communicating over standard ROS 2 topics, actions, and parameters:

1. **`FreehandPathTool` (`src/freehand_path_tool.cpp`)** — A `pluginlib`-exported `rviz_common::Tool` running inside RViz2.
2. **`FreehandPanel` (`src/freehand_panel.cpp`)** — A `pluginlib`-exported `rviz_common::Panel` providing live Nav2 task status, distance/time feedback, goal cancellation, startup-synced mode/spacing tuning (`PlanThroughWaypoints` / `FollowPath`), and recent path replay.
3. **`FreehandPathFollower` (`src/freehand_path_follower.cpp`)** — A standalone `rclcpp::Node` acting as an action client to Nav2 with dynamic parameter callbacks, rolling-window `FollowPath` dispatch, and local costmap obstacle detouring.

Because the interface between them is a standard `nav_msgs/msg/Path`, `freehand_path_follower` can also accept paths from external tools (such as web HMIs or mobile interfaces) as long as they publish to `path_topic`.

---

## 2. RViz2 Tool Pipeline (`FreehandPathTool`)

### 2.1 Viewport-to-World Projection
On `leftDown()` and `left()` mouse events, `samplePoint()` projects screen pixel coordinates `(event.x, event.y)` onto the horizontal `Z = 0` plane using:

```cpp
projection_finder_->getViewportPointProjectionOnXYPlane(
  event.panel->getRenderWindow(), event.x, event.y);
```

- If the ray misses the plane (`projection.first == false`), the sample is ignored.
- New points are appended to `raw_points_` only if the 2D Euclidean distance from the last point is `>= spacing_prop_` (default `0.08 m`).

### 2.2 Chaikin Corner-Cutting Smoothing
When `Smooth Path` is enabled, `smoothChaikin(pts, iterations)` refines the polyline while keeping `pts.front()` and `pts.back()` fixed:

For each consecutive segment $(P_0, P_1)$:
$$Q = 0.75\,P_0 + 0.25\,P_1$$
$$R = 0.25\,P_0 + 0.75\,P_1$$

With `pts.size() < 3`, the points are returned unchanged. Running 2 passes produces a smooth $C^1$-like curve without overshooting control points.

### 2.3 Live 3D Rendering & Interactive Final Orientation
`FreehandPathTool` uses a three-state interaction model (`IDLE → DRAWING → SETTING_ORIENTATION → IDLE`):

1. **`DRAWING`:** `updatePreview()` renders:
   - `preview_line_` (`rviz_rendering::BillboardLine`, default width `0.06 m`, Deep Purple `#6B2177`) at `z = 0.03 m`
   - `start_marker_` & `end_marker_` (`rviz_rendering::Shape::Sphere`, Golden `#D4A055`) at `z = 0.04 m`
2. **`SETTING_ORIENTATION`:** On `leftUp()`, the smoothed path remains visible and `end_arrow_` (`rviz_rendering::Arrow`, Copper `#C4714F`) appears at the final waypoint (`z = 0.05 m`), initialized to the ending segment tangent. Moving the mouse aims `final_yaw_` in real time.
3. **Publish & Goal Tracking:** On `leftDown()`, `publishPath()` publishes `nav_msgs/msg/Path` stamped with `context_->getFixedFrame()` and `node->now()`, keeping the preview and arrow visible until `navigate_through_poses/_action/status` or `follow_path/_action/status` (`action_msgs/msg/GoalStatusArray`) reports completion, or until the user right-clicks or starts a new stroke.

### 2.4 Tangent Orientation Calculation
For each pose $i \in [0, n-1]$:
- If $i + 1 < n$: $\text{yaw} = \text{atan2}(y_{i+1} - y_i,\; x_{i+1} - x_i)$
- For the final pose ($i = n - 1$): reuses the heading of the last segment $(P_{n-2} \to P_{n-1})$
- Quaternion: $q_x = 0,\; q_y = 0,\; q_z = \sin(\text{yaw}/2),\; q_w = \cos(\text{yaw}/2)$

---

## 3. Nav2 Bridge Pipeline (`FreehandPathFollower`)

### 3.1 Topic & Namespace Resolution
Both `FreehandPathTool` (`freehand_path`) and `FreehandPathFollower` (`path_topic = "freehand_path"`, action clients `"follow_path"` and `"navigate_through_poses"`) use **relative** names without a leading `/`.
- Un-namespaced: resolves to `/freehand_path`, `/follow_path`, `/navigate_through_poses`.
- Namespaced (`__ns:=/robot1`): resolves to `/robot1/freehand_path`, `/robot1/follow_path`, `/robot1/navigate_through_poses`.

### 3.2 Path Reception & Preemption
When `onPath()` receives a `nav_msgs/msg/Path` with `poses.size() >= 2`:
1. Calls `cancelActiveGoals()` to asynchronously cancel any in-flight `FollowPath` or `NavigateThroughPoses` goal.
2. Recomputes tangent orientations (`assignTangentOrientations`), while preserving a caller-supplied final pose orientation when the incoming path already carries orientations.
3. Dispatches according to `mode`:
   - **`PlanThroughWaypoints` (`navigate_through_poses` / `plan_through_waypoints`):** Downsamples `oriented` via `downsamplePoses(..., waypoint_spacing_)` (preserving first and last poses) and sends `NavigateThroughPoses::Goal` to `navigate_through_poses`.
   - **`FollowPath` (`follow_path`, default):** Sends `full_path_` in monotonic forward rolling windows (`follow_window_length = 1.8 m`, advancing at `follow_advance_dist = 0.65 m`) so circular/U-shaped paths never shortcut backwards. Every `150 ms`, `onMonitorTick()` checks `local_costmap/costmap` up to `lookahead_check_dist` (`3.0 m`) ahead; if any cell is `>= obstacle_cost_threshold` (`95`), it plans a local detour via `compute_path_to_pose` to the next clear pose (`cost < 25`, `>= 0.75 m` beyond the obstacle) and splices it back onto the remaining drawn curve. Includes oscillation detection (`stuck_detour_count_ >= 2` with `< 0.35 m` progress), `ClearEntireCostmap` + `BackUp (0.35 m)` → `Wait (2 s)` recovery, and optional `NavigateThroughPoses` fallback (`follow_fallback_to_planner = true`). Publishes overall mission state on `freehand_path/status` (`std_msgs/msg/String`).

---

## 4. Known Limitations

- **Flat Ground Assumption:** `FreehandPathTool` projects onto the `Z = 0` plane in the RViz2 `Fixed Frame`. Multi-level 3D maps with non-zero floor heights are not projected onto sloped/elevated surfaces.
- **Local Costmap Detour vs Global Replanning:** In `PlanThroughWaypoints` mode, Nav2's global/local planners route around obstacles continuously. In `FollowPath` mode, `controller_server` sticks strictly to your drawn curve unless an obstacle (`cost >= 95`) enters the `3.0 m` lookahead window inside `local_costmap/costmap`, in which case a local detour is spliced back onto the path.
- **Async Cancellation Timing:** `onPath()` issues `async_cancel_goal()` and immediately sends the replacement goal; under heavy load, rapid back-to-back strokes depend on Nav2's action server preemption handling.
