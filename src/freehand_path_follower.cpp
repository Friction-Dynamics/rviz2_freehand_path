#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav2_msgs/action/back_up.hpp>
#include <nav2_msgs/action/compute_path_to_pose.hpp>
#include <nav2_msgs/action/follow_path.hpp>
#include <nav2_msgs/action/navigate_through_poses.hpp>
#include <nav2_msgs/action/spin.hpp>
#include <nav2_msgs/action/wait.hpp>
#include <nav2_msgs/srv/clear_entire_costmap.hpp>
#include <nav_msgs/msg/occupancy_grid.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <std_msgs/msg/string.hpp>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

namespace rviz_freehand_path
{

class FreehandPathFollower : public rclcpp::Node
{
public:
  using FollowPath = nav2_msgs::action::FollowPath;
  using NavigateThroughPoses = nav2_msgs::action::NavigateThroughPoses;
  using ComputePathToPose = nav2_msgs::action::ComputePathToPose;
  using BackUp = nav2_msgs::action::BackUp;
  using Spin = nav2_msgs::action::Spin;
  using Wait = nav2_msgs::action::Wait;
  using ClearEntireCostmap = nav2_msgs::srv::ClearEntireCostmap;
  using FollowGoalHandle = rclcpp_action::ClientGoalHandle<FollowPath>;
  using NavThroughGoalHandle = rclcpp_action::ClientGoalHandle<NavigateThroughPoses>;

  FreehandPathFollower()
  : Node("freehand_path_follower")
  {
    path_topic_ = this->declare_parameter<std::string>("path_topic", "freehand_path");
    mode_ = this->declare_parameter<std::string>("mode", "follow_path");
    controller_id_ = this->declare_parameter<std::string>("controller_id", "");
    goal_checker_id_ = this->declare_parameter<std::string>("goal_checker_id", "");
    waypoint_spacing_ = this->declare_parameter<double>("waypoint_spacing", 0.35);

    // Local obstacle avoidance & rolling-window settings for follow_path mode
    follow_avoid_obstacles_ = this->declare_parameter<bool>("follow_avoid_obstacles", true);
    costmap_topic_ = this->declare_parameter<std::string>("costmap_topic", "local_costmap/costmap");
    robot_base_frame_ = this->declare_parameter<std::string>("robot_base_frame", "base_link");
    obstacle_cost_threshold_ = this->declare_parameter<int>("obstacle_cost_threshold", 95);
    lookahead_check_dist_ = this->declare_parameter<double>("lookahead_check_dist", 3.0);
    reroute_cooldown_s_ = this->declare_parameter<double>("reroute_cooldown_s", 3.0);
    follow_window_length_ = this->declare_parameter<double>("follow_window_length", 1.8);
    follow_advance_dist_ = this->declare_parameter<double>("follow_advance_dist", 0.65);
    follow_enable_recovery_ = this->declare_parameter<bool>("follow_enable_recovery", true);
    max_recovery_attempts_ = this->declare_parameter<int>("max_recovery_attempts", 2);
    follow_fallback_to_planner_ = this->declare_parameter<bool>("follow_fallback_to_planner", true);

    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    follow_client_ = rclcpp_action::create_client<FollowPath>(this, "follow_path");
    nav_through_client_ = rclcpp_action::create_client<NavigateThroughPoses>(
      this, "navigate_through_poses");
    compute_path_client_ = rclcpp_action::create_client<ComputePathToPose>(
      this, "compute_path_to_pose");
    backup_client_ = rclcpp_action::create_client<BackUp>(this, "backup");
    spin_client_ = rclcpp_action::create_client<Spin>(this, "spin");
    wait_client_ = rclcpp_action::create_client<Wait>(this, "wait");
    clear_local_costmap_client_ = this->create_client<ClearEntireCostmap>(
      "local_costmap/clear_entirely_local_costmap");
    clear_global_costmap_client_ = this->create_client<ClearEntireCostmap>(
      "global_costmap/clear_entirely_global_costmap");

    path_sub_ = this->create_subscription<nav_msgs::msg::Path>(
      path_topic_, 10,
      std::bind(&FreehandPathFollower::onPath, this, std::placeholders::_1));
    status_pub_ = this->create_publisher<std_msgs::msg::String>("freehand_path/status", 10);

    costmap_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
      costmap_topic_, rclcpp::QoS(1).best_effort(),
      [this](const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
        latest_costmap_ = msg;
      });

    monitor_timer_ = this->create_wall_timer(
      std::chrono::milliseconds(150),
      std::bind(&FreehandPathFollower::onMonitorTick, this));

    param_cb_handle_ = this->add_on_set_parameters_callback(
      [this](const std::vector<rclcpp::Parameter> & params) {
        rcl_interfaces::msg::SetParametersResult res;
        res.successful = true;
        for (const auto & p : params) {
          if (p.get_name() == "mode") {
            const auto val = p.as_string();
            if (val == "navigate_through_poses" || val == "plan_through_waypoints" ||
                val == "follow_path")
            {
              mode_ = (val == "plan_through_waypoints") ? "navigate_through_poses" : val;
              RCLCPP_INFO(this->get_logger(), "Switched mode to '%s'", mode_.c_str());
            } else {
              res.successful = false;
              res.reason =
                "mode must be 'navigate_through_poses', 'plan_through_waypoints', or 'follow_path'";
            }
          } else if (p.get_name() == "waypoint_spacing") {
            const double ws = p.as_double();
            if (ws >= 0.20) {
              waypoint_spacing_ = ws;
            } else {
              res.successful = false;
              res.reason = "waypoint_spacing must be >= 0.20 m";
            }
          } else if (p.get_name() == "follow_avoid_obstacles") {
            follow_avoid_obstacles_ = p.as_bool();
          } else if (p.get_name() == "obstacle_cost_threshold") {
            obstacle_cost_threshold_ = p.as_int();
          } else if (p.get_name() == "lookahead_check_dist") {
            lookahead_check_dist_ = p.as_double();
          } else if (p.get_name() == "follow_enable_recovery") {
            follow_enable_recovery_ = p.as_bool();
          }
        }
        return res;
      });

    RCLCPP_INFO(
      this->get_logger(),
      "FreehandPathFollower ready (topic='%s', mode='%s', waypoint_spacing=%.2f m, "
      "follow_window=%.2f m)",
      path_topic_.c_str(), mode_.c_str(), waypoint_spacing_, follow_window_length_);
  }

private:
  void onPath(const nav_msgs::msg::Path::SharedPtr msg)
  {
    if (msg->poses.size() < 2) {
      RCLCPP_WARN(this->get_logger(), "Ignoring path with fewer than 2 poses.");
      return;
    }

    ++path_gen_;
    ++follow_goal_seq_;
    rerouting_ = false;
    recovering_ = false;
    follow_goal_pending_ = false;
    recovery_attempt_ = 0;
    stuck_detour_count_ = 0;
    has_last_detour_pos_ = false;
    follow_active_ = false;
    cancelActiveGoals();

    auto oriented = assignTangentOrientations(msg->poses);
    if (mode_ == "follow_path") {
      full_path_.header = msg->header;
      full_path_.poses = oriented;
      progress_idx_ = 0;
      window_end_idx_ = 0;
      follow_active_ = true;
      publishStatus("NAVIGATING");
      dispatchFollowWindow(progress_idx_);
    } else {
      full_path_.poses.clear();
      sendNavigateThroughPoses(oriented);
    }
  }

  void publishStatus(const std::string & state)
  {
    if (!status_pub_) {
      return;
    }
    std_msgs::msg::String msg;
    msg.data = state;
    status_pub_->publish(msg);
  }

  void cancelActiveGoals()
  {
    if (active_follow_goal_) {
      follow_client_->async_cancel_goal(active_follow_goal_);
      active_follow_goal_.reset();
    }
    if (active_nav_through_goal_) {
      nav_through_client_->async_cancel_goal(active_nav_through_goal_);
      active_nav_through_goal_.reset();
    }
    if (recovering_) {
      if (wait_client_->action_server_is_ready()) {
        wait_client_->async_cancel_all_goals();
      }
      if (backup_client_->action_server_is_ready()) {
        backup_client_->async_cancel_all_goals();
      }
      if (spin_client_->action_server_is_ready()) {
        spin_client_->async_cancel_all_goals();
      }
    }
  }

  static std::vector<geometry_msgs::msg::PoseStamped> assignTangentOrientations(
    const std::vector<geometry_msgs::msg::PoseStamped> & src)
  {
    std::vector<geometry_msgs::msg::PoseStamped> out = src;
    const size_t n = out.size();
    bool has_orientations = false;
    for (const auto & p : src) {
      if (std::abs(p.pose.orientation.z) > 1e-4 || std::abs(p.pose.orientation.w - 1.0) > 1e-4) {
        has_orientations = true;
        break;
      }
    }
    for (size_t i = 0; i < n; ++i) {
      if (has_orientations && i + 1 == n) {
        continue;
      }
      double dx = 0.0;
      double dy = 0.0;
      if (i + 1 < n) {
        dx = out[i + 1].pose.position.x - out[i].pose.position.x;
        dy = out[i + 1].pose.position.y - out[i].pose.position.y;
      } else if (n >= 2) {
        dx = out[i].pose.position.x - out[i - 1].pose.position.x;
        dy = out[i].pose.position.y - out[i - 1].pose.position.y;
      }
      const double yaw = (std::abs(dx) > 1e-6 || std::abs(dy) > 1e-6) ? std::atan2(dy, dx) : 0.0;
      out[i].pose.orientation.x = 0.0;
      out[i].pose.orientation.y = 0.0;
      out[i].pose.orientation.z = std::sin(yaw * 0.5);
      out[i].pose.orientation.w = std::cos(yaw * 0.5);
    }
    return out;
  }

  static std::vector<geometry_msgs::msg::PoseStamped> downsamplePoses(
    const std::vector<geometry_msgs::msg::PoseStamped> & src, double spacing)
  {
    if (src.size() <= 2 || spacing <= 0.0) {
      return src;
    }
    std::vector<geometry_msgs::msg::PoseStamped> kept;
    kept.reserve(src.size());
    kept.push_back(src.front());
    for (size_t i = 1; i + 1 < src.size(); ++i) {
      const double dx = src[i].pose.position.x - kept.back().pose.position.x;
      const double dy = src[i].pose.position.y - kept.back().pose.position.y;
      if (std::hypot(dx, dy) >= spacing) {
        kept.push_back(src[i]);
      }
    }
    kept.push_back(src.back());
    return kept;
  }

  int sampleCostAt(double x, double y) const
  {
    if (!latest_costmap_) {
      return 0;
    }
    const auto & info = latest_costmap_->info;
    if (info.resolution <= 0.0f) {
      return 0;
    }
    const int mx = static_cast<int>(std::floor((x - info.origin.position.x) / info.resolution));
    const int my = static_cast<int>(std::floor((y - info.origin.position.y) / info.resolution));
    if (mx < 0 || my < 0 ||
        mx >= static_cast<int>(info.width) ||
        my >= static_cast<int>(info.height))
    {
      return 0;
    }
    const int8_t val = latest_costmap_->data[static_cast<size_t>(my) * info.width + mx];
    return val < 0 ? 0 : static_cast<int>(val);
  }

  size_t computeWindowEnd(size_t start_idx) const
  {
    size_t end_idx = start_idx + 1;
    double accum = 0.0;
    for (size_t i = start_idx + 1; i < full_path_.poses.size(); ++i) {
      const auto & p0 = full_path_.poses[i - 1].pose.position;
      const auto & p1 = full_path_.poses[i].pose.position;
      accum += std::hypot(p1.x - p0.x, p1.y - p0.y);
      end_idx = i;
      if (accum >= follow_window_length_) {
        break;
      }
    }
    return end_idx;
  }

  void dispatchFollowWindow(size_t start_idx)
  {
    if (full_path_.poses.size() < 2 || start_idx + 1 >= full_path_.poses.size()) {
      follow_active_ = false;
      publishStatus("SUCCEEDED");
      return;
    }

    const size_t end_idx = computeWindowEnd(start_idx);
    window_end_idx_ = end_idx;
    nav_msgs::msg::Path slice;
    slice.header = full_path_.header;
    slice.header.stamp = this->now();
    slice.poses.assign(
      full_path_.poses.begin() + static_cast<std::ptrdiff_t>(start_idx),
      full_path_.poses.begin() + static_cast<std::ptrdiff_t>(end_idx + 1));

    RCLCPP_INFO(
      this->get_logger(),
      "Dispatching follow_path window [%zu..%zu / %zu].",
      start_idx, end_idx, full_path_.poses.size() - 1);
    sendFollowPath(slice, path_gen_, end_idx == full_path_.poses.size() - 1);
  }

  void onMonitorTick()
  {
    if (mode_ != "follow_path" || !follow_active_ || rerouting_ || recovering_ ||
        full_path_.poses.size() < 2)
    {
      return;
    }

    const std::string & path_frame = full_path_.header.frame_id;
    if (path_frame.empty()) {
      return;
    }

    geometry_msgs::msg::TransformStamped tf_robot;
    try {
      tf_robot = tf_buffer_->lookupTransform(path_frame, robot_base_frame_, tf2::TimePointZero);
    } catch (const tf2::TransformException &) {
      return;
    }

    const double rx = tf_robot.transform.translation.x;
    const double ry = tf_robot.transform.translation.y;

    // 1. Advance progress_idx_ monotonically along the current active window only
    const size_t search_end = std::min(window_end_idx_, full_path_.poses.size() - 1);
    double best_d2 = std::numeric_limits<double>::max();
    size_t best_idx = progress_idx_;
    for (size_t i = progress_idx_; i <= search_end; ++i) {
      const double dx = full_path_.poses[i].pose.position.x - rx;
      const double dy = full_path_.poses[i].pose.position.y - ry;
      const double d2 = dx * dx + dy * dy;
      if (d2 < best_d2) {
        best_d2 = d2;
        best_idx = i;
      }
    }
    progress_idx_ = best_idx;

    // 2. Check for local obstacles ahead on full_path_
    if (follow_avoid_obstacles_ && latest_costmap_) {
      const auto now = std::chrono::steady_clock::now();
      const double since_last = std::chrono::duration<double>(now - last_reroute_time_).count();
      if (since_last >= reroute_cooldown_s_ && checkAndDetourObstacles()) {
        return;
      }
    }

    // 3. Seamlessly advance rolling window before reaching window_end_idx_
    if (!follow_goal_pending_ && window_end_idx_ + 1 < full_path_.poses.size()) {
      const auto & w_end = full_path_.poses[window_end_idx_].pose.position;
      const double dist_to_win_end = std::hypot(w_end.x - rx, w_end.y - ry);
      if (dist_to_win_end <= follow_advance_dist_) {
        const size_t next_end = computeWindowEnd(progress_idx_);
        if (next_end > window_end_idx_) {
          dispatchFollowWindow(progress_idx_);
        }
      }
    }
  }

  bool checkAndDetourObstacles()
  {
    const std::string & path_frame = full_path_.header.frame_id;
    const std::string & costmap_frame = latest_costmap_->header.frame_id;
    if (costmap_frame.empty()) {
      return false;
    }

    geometry_msgs::msg::TransformStamped tf_path_to_costmap;
    if (path_frame != costmap_frame) {
      try {
        tf_path_to_costmap = tf_buffer_->lookupTransform(
          costmap_frame, path_frame, tf2::TimePointZero);
      } catch (const tf2::TransformException &) {
        return false;
      }
    }

    auto costOfPose = [&](const geometry_msgs::msg::PoseStamped & p) -> int {
      if (path_frame == costmap_frame) {
        return sampleCostAt(p.pose.position.x, p.pose.position.y);
      }
      geometry_msgs::msg::PoseStamped p_cm;
      tf2::doTransform(p, p_cm, tf_path_to_costmap);
      return sampleCostAt(p_cm.pose.position.x, p_cm.pose.position.y);
    };

    double accum_dist = 0.0;
    bool blocked = false;
    size_t blocked_idx = progress_idx_;
    for (size_t i = progress_idx_ + 1; i < full_path_.poses.size(); ++i) {
      const auto & prev = full_path_.poses[i - 1].pose.position;
      const auto & cur = full_path_.poses[i].pose.position;
      accum_dist += std::hypot(cur.x - prev.x, cur.y - prev.y);
      if (accum_dist > lookahead_check_dist_) {
        break;
      }
      if (costOfPose(full_path_.poses[i]) >= obstacle_cost_threshold_) {
        blocked = true;
        blocked_idx = i;
        break;
      }
    }

    if (!blocked) {
      return false;
    }

    size_t rejoin_idx = full_path_.poses.size() - 1;
    double past_dist = 0.0;
    for (size_t j = blocked_idx + 1; j < full_path_.poses.size(); ++j) {
      const auto & p_prev = full_path_.poses[j - 1].pose.position;
      const auto & p_cur = full_path_.poses[j].pose.position;
      past_dist += std::hypot(p_cur.x - p_prev.x, p_cur.y - p_prev.y);
      if (past_dist >= 0.75 && costOfPose(full_path_.poses[j]) < 25) {
        rejoin_idx = j;
        break;
      }
    }

    rerouteAroundObstacle(rejoin_idx);
    return true;
  }

  void rerouteAroundObstacle(size_t rejoin_idx)
  {
    // Break oscillation loops: if we keep detouring from the same spot (< 0.35 m progress),
    // escalate to physical recovery (BackUp / Spin) instead of replanning in place.
    try {
      const auto tf_now = tf_buffer_->lookupTransform(
        full_path_.header.frame_id, robot_base_frame_, tf2::TimePointZero);
      const double rx = tf_now.transform.translation.x;
      const double ry = tf_now.transform.translation.y;
      if (has_last_detour_pos_ &&
          std::hypot(rx - last_detour_x_, ry - last_detour_y_) < 0.35)
      {
        ++stuck_detour_count_;
      } else {
        stuck_detour_count_ = 0;
      }
      last_detour_x_ = rx;
      last_detour_y_ = ry;
      has_last_detour_pos_ = true;

      if (stuck_detour_count_ >= 2) {
        RCLCPP_WARN(
          this->get_logger(),
          "Detected detour oscillation (<0.35 m progress); escalating to recovery.");
        stuck_detour_count_ = 0;
        cancelActiveGoals();
        triggerRecovery(path_gen_);
        return;
      }
    } catch (const tf2::TransformException &) {
    }

    if (!compute_path_client_->action_server_is_ready()) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 3000,
        "Obstacle detected on follow_path, but compute_path_to_pose action is unavailable.");
      return;
    }

    rerouting_ = true;
    publishStatus("DETOURING");
    last_reroute_time_ = std::chrono::steady_clock::now();
    const uint64_t req_gen = ++path_gen_;

    RCLCPP_INFO(
      this->get_logger(),
      "Obstacle ahead on follow_path — computing local detour to waypoint %zu/%zu.",
      rejoin_idx, full_path_.poses.size() - 1);

    cancelActiveGoals();

    ComputePathToPose::Goal plan_goal;
    plan_goal.goal = full_path_.poses[rejoin_idx];
    plan_goal.use_start = false;

    auto opts = rclcpp_action::Client<ComputePathToPose>::SendGoalOptions();
    opts.result_callback =
      [this, rejoin_idx, req_gen](
        const rclcpp_action::ClientGoalHandle<ComputePathToPose>::WrappedResult & res) {
        rerouting_ = false;
        if (req_gen != path_gen_) {
          return;
        }
        if (res.code != rclcpp_action::ResultCode::SUCCEEDED ||
            !res.result || res.result->path.poses.size() < 2)
        {
          RCLCPP_WARN(
            this->get_logger(),
            "Local detour planning failed; triggering FollowPath recovery.");
          triggerRecovery(req_gen);
          return;
        }

        // Splice detour with the remaining clear drawn path
        nav_msgs::msg::Path spliced;
        spliced.header = res.result->path.header;
        spliced.poses = res.result->path.poses;
        for (size_t k = rejoin_idx + 1; k < full_path_.poses.size(); ++k) {
          spliced.poses.push_back(full_path_.poses[k]);
        }

        const size_t detour_len = res.result->path.poses.size();
        for (size_t i = 0; i < detour_len && i + 1 < spliced.poses.size(); ++i) {
          const double dx = spliced.poses[i + 1].pose.position.x - spliced.poses[i].pose.position.x;
          const double dy = spliced.poses[i + 1].pose.position.y - spliced.poses[i].pose.position.y;
          if (std::abs(dx) > 1e-6 || std::abs(dy) > 1e-6) {
            const double yaw = std::atan2(dy, dx);
            spliced.poses[i].pose.orientation.x = 0.0;
            spliced.poses[i].pose.orientation.y = 0.0;
            spliced.poses[i].pose.orientation.z = std::sin(yaw * 0.5);
            spliced.poses[i].pose.orientation.w = std::cos(yaw * 0.5);
          }
        }

        full_path_ = spliced;
        progress_idx_ = 0;
        window_end_idx_ = 0;
        follow_active_ = true;
        publishStatus("NAVIGATING");
        dispatchFollowWindow(0);
      };

    compute_path_client_->async_send_goal(plan_goal, opts);
  }

  void sendFollowPath(
    const nav_msgs::msg::Path & path_msg,
    uint64_t expected_gen,
    bool is_final_window)
  {
    if (!follow_client_->action_server_is_ready()) {
      RCLCPP_ERROR(this->get_logger(), "Nav2 follow_path action server not ready.");
      follow_active_ = false;
      publishStatus("ABORTED");
      return;
    }
    const uint64_t seq = ++follow_goal_seq_;
    follow_goal_pending_ = true;

    FollowPath::Goal goal;
    goal.path = path_msg;
    goal.controller_id = controller_id_;
    goal.goal_checker_id = goal_checker_id_;

    auto opts = rclcpp_action::Client<FollowPath>::SendGoalOptions();
    opts.goal_response_callback =
      [this, expected_gen, seq](const FollowGoalHandle::SharedPtr & handle) {
        if (seq == follow_goal_seq_) {
          follow_goal_pending_ = false;
        }
        if (expected_gen != path_gen_ || seq != follow_goal_seq_) {
          if (handle) {
            follow_client_->async_cancel_goal(handle);
          }
          return;
        }
        if (!handle) {
          RCLCPP_WARN(this->get_logger(), "follow_path goal rejected by Nav2.");
          return;
        }
        active_follow_goal_ = handle;
      };
    opts.result_callback =
      [this, expected_gen, seq, is_final_window](const FollowGoalHandle::WrappedResult & result) {
        if (expected_gen != path_gen_ || seq != follow_goal_seq_) {
          return;
        }
        active_follow_goal_.reset();
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
          recovery_attempt_ = 0;
          stuck_detour_count_ = 0;
          if (!is_final_window && window_end_idx_ + 1 < full_path_.poses.size()) {
            dispatchFollowWindow(progress_idx_);
          } else {
            follow_active_ = false;
            publishStatus("SUCCEEDED");
            RCLCPP_INFO(this->get_logger(), "follow_path completed.");
          }
        } else if (result.code == rclcpp_action::ResultCode::ABORTED && !rerouting_ && !recovering_) {
          if (follow_avoid_obstacles_ && checkAndDetourObstacles()) {
            return;
          }
          triggerRecovery(expected_gen);
        } else if (result.code == rclcpp_action::ResultCode::CANCELED) {
          follow_active_ = false;
          publishStatus("CANCELED");
        } else if (result.code != rclcpp_action::ResultCode::CANCELED) {
          follow_active_ = false;
          publishStatus("ABORTED");
        }
      };

    follow_client_->async_send_goal(goal, opts);
  }

  void clearCostmaps()
  {
    auto req = std::make_shared<ClearEntireCostmap::Request>();
    if (clear_local_costmap_client_->service_is_ready()) {
      clear_local_costmap_client_->async_send_request(req);
    }
    if (clear_global_costmap_client_->service_is_ready()) {
      clear_global_costmap_client_->async_send_request(req);
    }
  }

  void finishRecoveryStep(uint64_t expected_gen)
  {
    recovering_ = false;
    if (expected_gen != path_gen_ || !follow_active_) {
      return;
    }
    if (follow_avoid_obstacles_ && checkAndDetourObstacles()) {
      return;
    }
    dispatchFollowWindow(progress_idx_);
  }

  void triggerRecovery(uint64_t expected_gen)
  {
    if (!follow_enable_recovery_ || expected_gen != path_gen_ || recovering_) {
      follow_active_ = false;
      return;
    }
    if (recovery_attempt_ >= max_recovery_attempts_) {
      follow_active_ = false;
      if (follow_fallback_to_planner_ &&
          progress_idx_ + 1 < full_path_.poses.size() &&
          nav_through_client_->action_server_is_ready())
      {
        RCLCPP_WARN(
          this->get_logger(),
          "FollowPath exhausted %d recoveries; handing remaining %zu poses to Nav2 planner.",
          max_recovery_attempts_, full_path_.poses.size() - progress_idx_);
        std::vector<geometry_msgs::msg::PoseStamped> remaining(
          full_path_.poses.begin() + static_cast<std::ptrdiff_t>(progress_idx_),
          full_path_.poses.end());
        sendNavigateThroughPoses(remaining);
        return;
      }
      RCLCPP_ERROR(
        this->get_logger(),
        "FollowPath exhausted %d recovery attempts; aborting path.",
        max_recovery_attempts_);
      publishStatus("ABORTED");
      return;
    }

    ++recovery_attempt_;
    recovering_ = true;
    publishStatus("RECOVERING");
    clearCostmaps();

    if (recovery_attempt_ == 1 && backup_client_->action_server_is_ready()) {
      RCLCPP_WARN(
        this->get_logger(),
        "FollowPath recovery 1/%d: clearing costmaps + BackUp (0.35 m)...",
        max_recovery_attempts_);
      BackUp::Goal g;
      g.target.x = -0.35;
      g.speed = 0.15f;
      g.time_allowance.sec = 6;
      auto opts = rclcpp_action::Client<BackUp>::SendGoalOptions();
      opts.result_callback =
        [this, expected_gen](const rclcpp_action::ClientGoalHandle<BackUp>::WrappedResult &) {
          finishRecoveryStep(expected_gen);
        };
      backup_client_->async_send_goal(g, opts);
      return;
    }

    if (recovery_attempt_ == 2 && wait_client_->action_server_is_ready()) {
      RCLCPP_WARN(
        this->get_logger(),
        "FollowPath recovery 2/%d: clearing costmaps + Wait (2s)...",
        max_recovery_attempts_);
      Wait::Goal g;
      g.time.sec = 2;
      auto opts = rclcpp_action::Client<Wait>::SendGoalOptions();
      opts.result_callback =
        [this, expected_gen](const rclcpp_action::ClientGoalHandle<Wait>::WrappedResult &) {
          finishRecoveryStep(expected_gen);
        };
      wait_client_->async_send_goal(g, opts);
      return;
    }

    if (spin_client_->action_server_is_ready()) {
      RCLCPP_WARN(
        this->get_logger(),
        "FollowPath recovery %d/%d: clearing costmaps + Spin (45 deg)...",
        recovery_attempt_, max_recovery_attempts_);
      Spin::Goal g;
      g.target_yaw = 0.785f;
      g.time_allowance.sec = 10;
      auto opts = rclcpp_action::Client<Spin>::SendGoalOptions();
      opts.result_callback =
        [this, expected_gen](const rclcpp_action::ClientGoalHandle<Spin>::WrappedResult &) {
          finishRecoveryStep(expected_gen);
        };
      spin_client_->async_send_goal(g, opts);
      return;
    }

    RCLCPP_WARN(
      this->get_logger(),
      "FollowPath recovery %d/%d: no behavior_server action ready; retrying after costmap clear.",
      recovery_attempt_, max_recovery_attempts_);
    finishRecoveryStep(expected_gen);
  }

  void sendNavigateThroughPoses(
    const std::vector<geometry_msgs::msg::PoseStamped> & oriented)
  {
    if (!nav_through_client_->action_server_is_ready()) {
      RCLCPP_ERROR(this->get_logger(), "Nav2 navigate_through_poses action server not ready.");
      return;
    }
    auto waypoints = downsamplePoses(oriented, waypoint_spacing_);
    NavigateThroughPoses::Goal goal;
    goal.poses = waypoints;

    auto opts = rclcpp_action::Client<NavigateThroughPoses>::SendGoalOptions();
    opts.goal_response_callback =
      [this](const NavThroughGoalHandle::SharedPtr & handle) {
        if (!handle) {
          RCLCPP_WARN(this->get_logger(), "navigate_through_poses goal rejected by Nav2.");
          return;
        }
        active_nav_through_goal_ = handle;
        publishStatus("NAVIGATING");
        RCLCPP_INFO(this->get_logger(), "navigate_through_poses goal accepted.");
      };
    opts.result_callback =
      [this](const NavThroughGoalHandle::WrappedResult & result) {
        active_nav_through_goal_.reset();
        if (result.code == rclcpp_action::ResultCode::SUCCEEDED) {
          publishStatus("SUCCEEDED");
        } else if (result.code == rclcpp_action::ResultCode::CANCELED) {
          publishStatus("CANCELED");
        } else {
          publishStatus("ABORTED");
        }
        RCLCPP_INFO(
          this->get_logger(), "navigate_through_poses finished (code=%d).",
          static_cast<int>(result.code));
      };

    RCLCPP_INFO(
      this->get_logger(), "Dispatching navigate_through_poses (%zu waypoints).",
      waypoints.size());
    nav_through_client_->async_send_goal(goal, opts);
  }

  std::string path_topic_;
  std::string mode_;
  std::string controller_id_;
  std::string goal_checker_id_;
  double waypoint_spacing_{0.35};

  bool follow_avoid_obstacles_{true};
  std::string costmap_topic_;
  std::string robot_base_frame_;
  int obstacle_cost_threshold_{95};
  double lookahead_check_dist_{3.0};
  double reroute_cooldown_s_{3.0};
  double follow_window_length_{1.8};
  double follow_advance_dist_{0.65};
  bool follow_enable_recovery_{true};
  int max_recovery_attempts_{2};
  bool follow_fallback_to_planner_{true};

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Publisher<std_msgs::msg::String>::SharedPtr status_pub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr costmap_sub_;
  rclcpp::TimerBase::SharedPtr monitor_timer_;

  rclcpp_action::Client<FollowPath>::SharedPtr follow_client_;
  rclcpp_action::Client<NavigateThroughPoses>::SharedPtr nav_through_client_;
  rclcpp_action::Client<ComputePathToPose>::SharedPtr compute_path_client_;
  rclcpp_action::Client<BackUp>::SharedPtr backup_client_;
  rclcpp_action::Client<Spin>::SharedPtr spin_client_;
  rclcpp_action::Client<Wait>::SharedPtr wait_client_;
  rclcpp::Client<ClearEntireCostmap>::SharedPtr clear_local_costmap_client_;
  rclcpp::Client<ClearEntireCostmap>::SharedPtr clear_global_costmap_client_;

  FollowGoalHandle::SharedPtr active_follow_goal_;
  NavThroughGoalHandle::SharedPtr active_nav_through_goal_;
  rclcpp::node_interfaces::OnSetParametersCallbackHandle::SharedPtr param_cb_handle_;

  nav_msgs::msg::OccupancyGrid::SharedPtr latest_costmap_;
  nav_msgs::msg::Path full_path_;
  size_t progress_idx_{0};
  size_t window_end_idx_{0};
  bool follow_active_{false};
  std::chrono::steady_clock::time_point last_reroute_time_{};
  bool rerouting_{false};
  bool recovering_{false};
  bool follow_goal_pending_{false};
  int recovery_attempt_{0};
  int stuck_detour_count_{0};
  double last_detour_x_{0.0};
  double last_detour_y_{0.0};
  bool has_last_detour_pos_{false};
  uint64_t path_gen_{0};
  uint64_t follow_goal_seq_{0};
};

}  // namespace rviz_freehand_path

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<rviz_freehand_path::FreehandPathFollower>());
  rclcpp::shutdown();
  return 0;
}
