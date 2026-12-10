#ifndef RVIZ_FREEHAND_PATH__FREEHAND_PANEL_HPP_
#define RVIZ_FREEHAND_PATH__FREEHAND_PANEL_HPP_

#include <chrono>
#include <deque>
#include <memory>
#include <string>

#include <QComboBox>
#include <QDoubleSpinBox>
#include <QLabel>
#include <QListWidget>
#include <QPushButton>
#include <QTimer>
#include <action_msgs/msg/goal_status_array.hpp>
#include <nav2_msgs/action/follow_path.hpp>
#include <nav2_msgs/action/navigate_through_poses.hpp>
#include <nav_msgs/msg/path.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_action/rclcpp_action.hpp>
#include <rviz_common/panel.hpp>
#include <std_msgs/msg/string.hpp>

namespace rviz_freehand_path
{

class FreehandPanel : public rviz_common::Panel
{
  Q_OBJECT

public:
  explicit FreehandPanel(QWidget * parent = nullptr);
  ~FreehandPanel() override = default;

  void onInitialize() override;

private Q_SLOTS:
  void onModeChanged(int index);
  void onSpacingChanged(double value);
  void onCancelClicked();
  void onReplayClicked();
  void onClearHistoryClicked();
  void onUiTick();

private:
  using FollowPath = nav2_msgs::action::FollowPath;
  using NavigateThroughPoses = nav2_msgs::action::NavigateThroughPoses;

  void setupRos();
  void syncFromFollower();
  void onPathReceived(const nav_msgs::msg::Path::SharedPtr msg);
  void onFollowerStatus(const std_msgs::msg::String::SharedPtr msg);
  void onActionStatus(const action_msgs::msg::GoalStatusArray::SharedPtr msg);
  void onNavThroughFeedback(const NavigateThroughPoses::Impl::FeedbackMessage::SharedPtr msg);
  static double computePathLength(const nav_msgs::msg::Path & path);

  QLabel * status_label_{nullptr};
  QLabel * distance_label_{nullptr};
  QLabel * time_label_{nullptr};
  QLabel * path_info_label_{nullptr};
  QComboBox * mode_combo_{nullptr};
  QDoubleSpinBox * spacing_spin_{nullptr};
  QPushButton * cancel_btn_{nullptr};
  QPushButton * replay_btn_{nullptr};
  QPushButton * clear_btn_{nullptr};
  QListWidget * history_list_{nullptr};
  QTimer * ui_timer_{nullptr};

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Subscription<nav_msgs::msg::Path>::SharedPtr path_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr follower_status_sub_;
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr nav_through_status_sub_;
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr follow_status_sub_;
  rclcpp::Subscription<NavigateThroughPoses::Impl::FeedbackMessage>::SharedPtr feedback_sub_;
  rclcpp_action::Client<NavigateThroughPoses>::SharedPtr nav_through_client_;
  rclcpp_action::Client<FollowPath>::SharedPtr follow_client_;
  rclcpp::AsyncParametersClient::SharedPtr param_client_;

  std::deque<nav_msgs::msg::Path> path_history_;
  std::string current_status_{"IDLE"};
  double distance_remaining_{-1.0};
  double elapsed_sec_{-1.0};
  std::chrono::steady_clock::time_point goal_start_time_;
  bool goal_active_{false};
  bool synced_from_follower_{false};
  bool has_follower_status_{false};
};

}  // namespace rviz_freehand_path

#endif  // RVIZ_FREEHAND_PATH__FREEHAND_PANEL_HPP_
