#include "rviz_freehand_path/freehand_panel.hpp"

#include <cmath>
#include <iomanip>
#include <sstream>

#include <QFormLayout>
#include <QGroupBox>
#include <QHBoxLayout>
#include <QSignalBlocker>
#include <QVBoxLayout>
#include <pluginlib/class_list_macros.hpp>
#include <rviz_common/display_context.hpp>

namespace rviz_freehand_path
{

FreehandPanel::FreehandPanel(QWidget * parent)
: rviz_common::Panel(parent)
{
  auto * root = new QVBoxLayout(this);
  root->setContentsMargins(8, 8, 8, 8);
  root->setSpacing(8);

  auto * title = new QLabel("FREEHAND NAVIGATION");
  title->setStyleSheet(
    "font-weight: 700; font-size: 13px; color: #D4A055; "
    "padding: 4px 6px; border-bottom: 2px solid #6B2177;");
  root->addWidget(title);

  // --- Live Task Status ---
  auto * status_box = new QGroupBox("Task Status");
  auto * status_form = new QFormLayout(status_box);
  status_form->setSpacing(4);

  status_label_ = new QLabel("IDLE");
  status_label_->setStyleSheet("font-weight: 700; color: #D4A055;");
  distance_label_ = new QLabel("--");
  time_label_ = new QLabel("--");
  path_info_label_ = new QLabel("No path yet");

  status_form->addRow("State:", status_label_);
  status_form->addRow("Remaining:", distance_label_);
  status_form->addRow("Elapsed:", time_label_);
  status_form->addRow("Active Path:", path_info_label_);
  root->addWidget(status_box);

  // --- Bridge Parameters ---
  auto * cfg_box = new QGroupBox("Execution Settings");
  auto * cfg_form = new QFormLayout(cfg_box);
  cfg_form->setSpacing(6);

  mode_combo_ = new QComboBox();
  mode_combo_->addItem("FollowPath", "follow_path");
  mode_combo_->addItem("PlanThroughWaypoints", "navigate_through_poses");

  spacing_spin_ = new QDoubleSpinBox();
  spacing_spin_->setRange(0.20, 2.00);
  spacing_spin_->setSingleStep(0.05);
  spacing_spin_->setValue(0.35);
  spacing_spin_->setSuffix(" m");

  cfg_form->addRow("Mode:", mode_combo_);
  cfg_form->addRow("Waypoint Spacing:", spacing_spin_);
  root->addWidget(cfg_box);

  // --- Action Buttons ---
  auto * btn_row = new QHBoxLayout();
  cancel_btn_ = new QPushButton("Cancel Goal");
  cancel_btn_->setStyleSheet(
    "background-color: #991B1B; color: #FFFFFF; font-weight: 600; padding: 6px;");
  replay_btn_ = new QPushButton("Replay Selected");
  replay_btn_->setStyleSheet(
    "background-color: #6B2177; color: #FFFFFF; font-weight: 600; padding: 6px;");
  btn_row->addWidget(cancel_btn_);
  btn_row->addWidget(replay_btn_);
  root->addLayout(btn_row);

  // --- Recent Paths ---
  auto * hist_box = new QGroupBox("Recent Paths");
  auto * hist_layout = new QVBoxLayout(hist_box);
  history_list_ = new QListWidget();
  history_list_->setMaximumHeight(110);
  clear_btn_ = new QPushButton("Clear History");
  hist_layout->addWidget(history_list_);
  hist_layout->addWidget(clear_btn_);
  root->addWidget(hist_box);

  root->addStretch(1);

  connect(mode_combo_, QOverload<int>::of(&QComboBox::currentIndexChanged),
    this, &FreehandPanel::onModeChanged);
  connect(spacing_spin_, QOverload<double>::of(&QDoubleSpinBox::valueChanged),
    this, &FreehandPanel::onSpacingChanged);
  connect(cancel_btn_, &QPushButton::clicked, this, &FreehandPanel::onCancelClicked);
  connect(replay_btn_, &QPushButton::clicked, this, &FreehandPanel::onReplayClicked);
  connect(clear_btn_, &QPushButton::clicked, this, &FreehandPanel::onClearHistoryClicked);

  ui_timer_ = new QTimer(this);
  connect(ui_timer_, &QTimer::timeout, this, &FreehandPanel::onUiTick);
  ui_timer_->start(200);
}

void FreehandPanel::onInitialize()
{
  setupRos();
}

void FreehandPanel::setupRos()
{
  auto ros_abs = getDisplayContext()->getRosNodeAbstraction().lock();
  if (!ros_abs) {
    return;
  }
  node_ = ros_abs->get_raw_node();

  path_pub_ = node_->create_publisher<nav_msgs::msg::Path>("freehand_path", 10);
  path_sub_ = node_->create_subscription<nav_msgs::msg::Path>(
    "freehand_path", 10,
    [this](const nav_msgs::msg::Path::SharedPtr msg) { onPathReceived(msg); });
  follower_status_sub_ = node_->create_subscription<std_msgs::msg::String>(
    "freehand_path/status", 10,
    [this](const std_msgs::msg::String::SharedPtr msg) { onFollowerStatus(msg); });

  auto status_cb = [this](const action_msgs::msg::GoalStatusArray::SharedPtr msg) {
    onActionStatus(msg);
  };
  nav_through_status_sub_ = node_->create_subscription<action_msgs::msg::GoalStatusArray>(
    "navigate_through_poses/_action/status", 10, status_cb);
  follow_status_sub_ = node_->create_subscription<action_msgs::msg::GoalStatusArray>(
    "follow_path/_action/status", 10, status_cb);
  feedback_sub_ = node_->create_subscription<NavigateThroughPoses::Impl::FeedbackMessage>(
    "navigate_through_poses/_action/feedback", 10,
    [this](const NavigateThroughPoses::Impl::FeedbackMessage::SharedPtr msg) {
      onNavThroughFeedback(msg);
    });

  nav_through_client_ = rclcpp_action::create_client<NavigateThroughPoses>(
    node_, "navigate_through_poses");
  follow_client_ = rclcpp_action::create_client<FollowPath>(node_, "follow_path");
  param_client_ = std::make_shared<rclcpp::AsyncParametersClient>(
    node_, "freehand_path_follower");
  syncFromFollower();
}

void FreehandPanel::syncFromFollower()
{
  if (synced_from_follower_ || !param_client_ || !param_client_->service_is_ready()) {
    return;
  }
  synced_from_follower_ = true;
  param_client_->get_parameters(
    {"mode", "waypoint_spacing"},
    [this](std::shared_future<std::vector<rclcpp::Parameter>> future) {
      try {
        const auto params = future.get();
        QMetaObject::invokeMethod(this, [this, params]() {
          for (const auto & p : params) {
            if (p.get_name() == "mode") {
              QString m = QString::fromStdString(p.as_string());
              if (m == "plan_through_waypoints") {
                m = "navigate_through_poses";
              }
              const int idx = mode_combo_->findData(m);
              if (idx >= 0) {
                QSignalBlocker blocker(mode_combo_);
                mode_combo_->setCurrentIndex(idx);
              }
            } else if (p.get_name() == "waypoint_spacing") {
              QSignalBlocker blocker(spacing_spin_);
              spacing_spin_->setValue(p.as_double());
            }
          }
        }, Qt::QueuedConnection);
      } catch (const std::exception &) {
        synced_from_follower_ = false;
      }
    });
}

void FreehandPanel::onPathReceived(const nav_msgs::msg::Path::SharedPtr msg)
{
  if (msg->poses.size() < 2) {
    return;
  }
  path_history_.push_front(*msg);
  while (path_history_.size() > 5) {
    path_history_.pop_back();
  }

  const double len = computePathLength(*msg);
  std::ostringstream info;
  info << std::fixed << std::setprecision(2)
       << msg->poses.size() << " poses (" << len << " m)";

  const QString qinfo = QString::fromStdString(info.str());
  QMetaObject::invokeMethod(this, [this, qinfo]() {
    path_info_label_->setText(qinfo);
    history_list_->clear();
    for (size_t i = 0; i < path_history_.size(); ++i) {
      const double plen = computePathLength(path_history_[i]);
      std::ostringstream row;
      row << "#" << (i + 1) << " — " << std::fixed << std::setprecision(2)
          << plen << " m (" << path_history_[i].poses.size() << " poses)";
      history_list_->addItem(QString::fromStdString(row.str()));
    }
    history_list_->setCurrentRow(0);
  }, Qt::QueuedConnection);
}

void FreehandPanel::onFollowerStatus(const std_msgs::msg::String::SharedPtr msg)
{
  has_follower_status_ = true;
  const std::string & s = msg->data;
  const bool active = (s == "NAVIGATING" || s == "DETOURING" || s == "RECOVERING");
  if (active && !goal_active_) {
    goal_start_time_ = std::chrono::steady_clock::now();
    distance_remaining_ = -1.0;
  }
  goal_active_ = active;
  current_status_ = s;
}

void FreehandPanel::onActionStatus(const action_msgs::msg::GoalStatusArray::SharedPtr msg)
{
  if (has_follower_status_ || msg->status_list.empty()) {
    return;
  }
  const auto & latest = msg->status_list.back();
  std::string next_state = "IDLE";
  bool active = false;
  switch (latest.status) {
    case action_msgs::msg::GoalStatus::STATUS_ACCEPTED:
      next_state = "ACCEPTED";
      active = true;
      break;
    case action_msgs::msg::GoalStatus::STATUS_EXECUTING:
      next_state = "NAVIGATING";
      active = true;
      break;
    case action_msgs::msg::GoalStatus::STATUS_CANCELING:
      next_state = "CANCELING";
      active = true;
      break;
    case action_msgs::msg::GoalStatus::STATUS_SUCCEEDED:
      next_state = "SUCCEEDED";
      break;
    case action_msgs::msg::GoalStatus::STATUS_CANCELED:
      next_state = "CANCELED";
      break;
    case action_msgs::msg::GoalStatus::STATUS_ABORTED:
      next_state = "ABORTED";
      break;
    default:
      next_state = "IDLE";
      break;
  }
  if (active && !goal_active_) {
    goal_start_time_ = std::chrono::steady_clock::now();
    distance_remaining_ = -1.0;
  }
  goal_active_ = active;
  current_status_ = next_state;
}

void FreehandPanel::onNavThroughFeedback(
  const NavigateThroughPoses::Impl::FeedbackMessage::SharedPtr msg)
{
  distance_remaining_ = msg->feedback.distance_remaining;
  elapsed_sec_ =
    msg->feedback.navigation_time.sec + msg->feedback.navigation_time.nanosec * 1e-9;
}

void FreehandPanel::onUiTick()
{
  if (!synced_from_follower_) {
    syncFromFollower();
  }
  status_label_->setText(QString::fromStdString(current_status_));
  if (current_status_ == "NAVIGATING" || current_status_ == "ACCEPTED" ||
      current_status_ == "DETOURING")
  {
    status_label_->setStyleSheet("font-weight: 700; color: #22C55E;");
  } else if (current_status_ == "RECOVERING") {
    status_label_->setStyleSheet("font-weight: 700; color: #F59E0B;");
  } else if (current_status_ == "ABORTED" || current_status_ == "CANCELED") {
    status_label_->setStyleSheet("font-weight: 700; color: #EF4444;");
  } else {
    status_label_->setStyleSheet("font-weight: 700; color: #D4A055;");
  }

  if (distance_remaining_ >= 0.0 && goal_active_) {
    distance_label_->setText(QString("%1 m").arg(distance_remaining_, 0, 'f', 2));
  } else {
    distance_label_->setText("--");
  }

  if (goal_active_) {
    const double sec = (elapsed_sec_ >= 0.0)
      ? elapsed_sec_
      : std::chrono::duration<double>(
          std::chrono::steady_clock::now() - goal_start_time_).count();
    time_label_->setText(QString("%1 s").arg(sec, 0, 'f', 1));
  } else {
    time_label_->setText("--");
  }
}

void FreehandPanel::onModeChanged(int index)
{
  if (!param_client_ || !param_client_->service_is_ready()) {
    return;
  }
  const std::string mode = mode_combo_->itemData(index).toString().toStdString();
  param_client_->set_parameters({rclcpp::Parameter("mode", mode)});
}

void FreehandPanel::onSpacingChanged(double value)
{
  if (!param_client_ || !param_client_->service_is_ready()) {
    return;
  }
  param_client_->set_parameters({rclcpp::Parameter("waypoint_spacing", value)});
}

void FreehandPanel::onCancelClicked()
{
  if (nav_through_client_ && nav_through_client_->action_server_is_ready()) {
    nav_through_client_->async_cancel_all_goals();
  }
  if (follow_client_ && follow_client_->action_server_is_ready()) {
    follow_client_->async_cancel_all_goals();
  }
}

void FreehandPanel::onReplayClicked()
{
  if (!path_pub_ || !node_ || path_history_.empty()) {
    return;
  }
  int row = history_list_->currentRow();
  if (row < 0 || static_cast<size_t>(row) >= path_history_.size()) {
    row = 0;
  }
  auto path = path_history_[static_cast<size_t>(row)];
  path.header.stamp = node_->now();
  for (auto & p : path.poses) {
    p.header.stamp = path.header.stamp;
  }
  path_pub_->publish(path);
}

void FreehandPanel::onClearHistoryClicked()
{
  path_history_.clear();
  history_list_->clear();
  path_info_label_->setText("No path yet");
}

double FreehandPanel::computePathLength(const nav_msgs::msg::Path & path)
{
  double len = 0.0;
  for (size_t i = 1; i < path.poses.size(); ++i) {
    const double dx = path.poses[i].pose.position.x - path.poses[i - 1].pose.position.x;
    const double dy = path.poses[i].pose.position.y - path.poses[i - 1].pose.position.y;
    len += std::hypot(dx, dy);
  }
  return len;
}

}  // namespace rviz_freehand_path

PLUGINLIB_EXPORT_CLASS(rviz_freehand_path::FreehandPanel, rviz_common::Panel)
