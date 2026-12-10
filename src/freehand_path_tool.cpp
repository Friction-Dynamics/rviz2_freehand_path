#include <cmath>
#include <cmath>
#include <memory>
#include <sstream>
#include <iomanip>
#include <vector>

#include <OgreSceneNode.h>
#include <QColor>
#include <action_msgs/msg/goal_status.hpp>
#include <action_msgs/msg/goal_status_array.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <nav_msgs/msg/path.hpp>
#include <std_msgs/msg/string.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rviz_common/display_context.hpp>
#include <rviz_common/load_resource.hpp>
#include <rviz_common/properties/bool_property.hpp>
#include <rviz_common/properties/color_property.hpp>
#include <rviz_common/properties/float_property.hpp>
#include <rviz_common/properties/int_property.hpp>
#include <rviz_common/properties/string_property.hpp>
#include <rviz_common/render_panel.hpp>
#include <rviz_common/tool.hpp>
#include <rviz_common/viewport_mouse_event.hpp>
#include <rviz_rendering/objects/arrow.hpp>
#include <rviz_rendering/objects/billboard_line.hpp>
#include <rviz_rendering/objects/shape.hpp>
#include <rviz_rendering/viewport_projection_finder.hpp>

namespace rviz_freehand_path
{

class FreehandPathTool : public rviz_common::Tool
{
public:
  FreehandPathTool()
  {
    shortcut_key_ = 'f';
    topic_prop_ = new rviz_common::properties::StringProperty(
      "Topic", "freehand_path", "Topic to publish nav_msgs/Path (relative to namespace).",
      getPropertyContainer());

    spacing_prop_ = new rviz_common::properties::FloatProperty(
      "Sample Spacing", 0.08f, "Minimum distance (m) between sampled points.",
      getPropertyContainer());
    spacing_prop_->setMin(0.02f);
    spacing_prop_->setMax(0.50f);

    smooth_prop_ = new rviz_common::properties::BoolProperty(
      "Smooth Path", true, "Apply Chaikin spline smoothing to drawn trajectory.",
      getPropertyContainer());

    smooth_iters_prop_ = new rviz_common::properties::IntProperty(
      "Smooth Iterations", 2, "Chaikin smoothing passes (0-3).",
      getPropertyContainer());
    smooth_iters_prop_->setMin(0);
    smooth_iters_prop_->setMax(3);

    line_width_prop_ = new rviz_common::properties::FloatProperty(
      "Line Width", 0.06f, "Width (m) of the live 3D preview ribbon.",
      getPropertyContainer());
    line_width_prop_->setMin(0.01f);
    line_width_prop_->setMax(0.25f);

    color_prop_ = new rviz_common::properties::ColorProperty(
      "Preview Color", QColor(107, 33, 119), "Color of the live 3D path preview (Deep Purple #6B2177).",
      getPropertyContainer());
  }

  ~FreehandPathTool() override = default;

  void onInitialize() override
  {
    updateTopic();
    QObject::connect(
      topic_prop_, &rviz_common::properties::Property::changed,
      [this]() { updateTopic(); });
    projection_finder_ = std::make_shared<rviz_rendering::ViewportProjectionFinder>();

    setName("Freehand Path");
    setIcon(rviz_common::loadPixmap("package://rviz_freehand_path/icons/classes/FreehandPathTool.svg"));

    auto * sm = context_->getSceneManager();
    preview_line_ = std::make_unique<rviz_rendering::BillboardLine>(sm);
    start_marker_ = std::make_unique<rviz_rendering::Shape>(rviz_rendering::Shape::Sphere, sm);
    end_marker_ = std::make_unique<rviz_rendering::Shape>(rviz_rendering::Shape::Sphere, sm);

    start_marker_->setScale(Ogre::Vector3(0.14f, 0.14f, 0.14f));
    start_marker_->setColor(0.83f, 0.63f, 0.33f, 0.95f);  // Golden #D4A055
    start_marker_->getRootNode()->setVisible(false);

    end_marker_->setScale(Ogre::Vector3(0.14f, 0.14f, 0.14f));
    end_marker_->setColor(0.83f, 0.63f, 0.33f, 0.95f);    // Golden #D4A055
    end_marker_->getRootNode()->setVisible(false);

    end_arrow_ = std::make_unique<rviz_rendering::Arrow>(sm, nullptr, 0.35f, 0.05f, 0.14f, 0.12f);
    end_arrow_->setColor(0.77f, 0.44f, 0.31f, 0.95f);     // Copper #C4714F
    end_arrow_->getSceneNode()->setVisible(false);
  }

  void activate() override
  {
    setStatus("Freehand Path: Left-click & drag to draw | Release to set final orientation");
  }

  void deactivate() override
  {
    if (state_ != DrawState::IDLE) {
      clearPreview();
      state_ = DrawState::IDLE;
      raw_points_.clear();
      final_pts_.clear();
    }
  }

  int processMouseEvent(rviz_common::ViewportMouseEvent & event) override
  {
    // Right-click cancels current drawing, orientation selection, or clears active goal arrow
    if (event.rightDown()) {
      if (state_ != DrawState::IDLE || goal_active_) {
        state_ = DrawState::IDLE;
        goal_active_ = false;
        saw_executing_ = false;
        raw_points_.clear();
        final_pts_.clear();
        clearPreview();
        setStatus("Freehand Path canceled");
        return Render;
      }
    }

    if (state_ == DrawState::SETTING_ORIENTATION) {
      if (event.leftDown()) {
        goal_active_ = true;
        saw_executing_ = false;
        publishPath(final_pts_, final_yaw_);
        const double deg = final_yaw_ * 180.0 / M_PI;
        std::ostringstream oss;
        oss << std::fixed << std::setprecision(2)
            << "Navigating freehand path (" << computeLength(final_pts_)
            << " m, " << final_pts_.size() << " poses, stop yaw "
            << std::setprecision(1) << deg << " deg)";
        setStatus(QString::fromStdString(oss.str()));
        // Keep preview & end arrow visible until robot reaches the goal
        final_pts_.clear();
        state_ = DrawState::IDLE;
        return Render;
      }

      auto projection = projection_finder_->getViewportPointProjectionOnXYPlane(
        event.panel->getRenderWindow(), event.x, event.y);
      if (projection.first && !final_pts_.empty()) {
        const double dx = projection.second.x - final_pts_.back().x;
        const double dy = projection.second.y - final_pts_.back().y;
        if (std::hypot(dx, dy) > 0.02) {
          final_yaw_ = std::atan2(dy, dx);
          updateEndArrow(final_pts_.back(), final_yaw_);
          std::ostringstream oss;
          oss << std::fixed << std::setprecision(1)
              << "Final stop orientation: " << (final_yaw_ * 180.0 / M_PI)
              << " deg — Left-click to publish & navigate | Right-click to cancel";
          setStatus(QString::fromStdString(oss.str()));
        }
      }
      return Render;
    }

    if (state_ == DrawState::IDLE && event.leftDown()) {
      goal_active_ = false;
      saw_executing_ = false;
      raw_points_.clear();
      final_pts_.clear();
      clearPreview();
      state_ = DrawState::DRAWING;
      samplePoint(event);
      updatePreview();
      return Render;
    }

    if (state_ == DrawState::DRAWING && event.left()) {
      if (samplePoint(event)) {
        updatePreview();
      }
      return Render;
    }

    if (state_ == DrawState::DRAWING && event.leftUp()) {
      samplePoint(event);
      final_pts_ = smooth_prop_->getBool()
        ? smoothChaikin(raw_points_, smooth_iters_prop_->getInt())
        : raw_points_;
      raw_points_.clear();

      if (final_pts_.size() < 2) {
        clearPreview();
        final_pts_.clear();
        state_ = DrawState::IDLE;
        setStatus("Path too short — click and drag across the map");
        return Render;
      }

      const auto & prev = final_pts_[final_pts_.size() - 2];
      const auto & last = final_pts_.back();
      final_yaw_ = std::atan2(last.y - prev.y, last.x - prev.x);
      state_ = DrawState::SETTING_ORIENTATION;

      renderPreviewPoints(final_pts_);
      updateEndArrow(last, final_yaw_);
      std::ostringstream oss;
      oss << std::fixed << std::setprecision(1)
          << "Final stop orientation: " << (final_yaw_ * 180.0 / M_PI)
          << " deg — Move mouse to aim, Left-click to publish | Right-click to cancel";
      setStatus(QString::fromStdString(oss.str()));
      return Render;
    }

    return Render;
  }

private:
  bool samplePoint(rviz_common::ViewportMouseEvent & event)
  {
    auto projection = projection_finder_->getViewportPointProjectionOnXYPlane(
      event.panel->getRenderWindow(), event.x, event.y);
    if (!projection.first) {
      return false;
    }
    const Ogre::Vector3 pt(projection.second.x, projection.second.y, 0.0f);
    const float min_dist = spacing_prop_->getFloat();
    if (raw_points_.empty() ||
      std::hypot(pt.x - raw_points_.back().x, pt.y - raw_points_.back().y) >= min_dist)
    {
      raw_points_.push_back(pt);
      return true;
    }
    return false;
  }

  static std::vector<Ogre::Vector3> smoothChaikin(
    const std::vector<Ogre::Vector3> & pts, int iterations)
  {
    if (pts.size() < 3) {
      return pts;
    }
    std::vector<Ogre::Vector3> cur = pts;
    for (int it = 0; it < iterations; ++it) {
      std::vector<Ogre::Vector3> next;
      next.reserve(cur.size() * 2);
      next.push_back(cur.front());
      for (size_t i = 0; i + 1 < cur.size(); ++i) {
        const auto & p0 = cur[i];
        const auto & p1 = cur[i + 1];
        next.push_back(0.75f * p0 + 0.25f * p1);
        next.push_back(0.25f * p0 + 0.75f * p1);
      }
      next.push_back(cur.back());
      cur = std::move(next);
    }
    return cur;
  }

  static double computeLength(const std::vector<Ogre::Vector3> & pts)
  {
    double len = 0.0;
    for (size_t i = 1; i < pts.size(); ++i) {
      len += std::hypot(pts[i].x - pts[i - 1].x, pts[i].y - pts[i - 1].y);
    }
    return len;
  }

  void updatePreview()
  {
    if (raw_points_.empty()) {
      return;
    }
    auto pts = smooth_prop_->getBool()
      ? smoothChaikin(raw_points_, smooth_iters_prop_->getInt())
      : raw_points_;
    renderPreviewPoints(pts);

    std::ostringstream oss;
    oss << std::fixed << std::setprecision(2)
        << "Drawing path: " << computeLength(pts) << " m (" << pts.size()
        << " pts) — Release to choose final orientation | Right-click to cancel";
    setStatus(QString::fromStdString(oss.str()));
  }

  void renderPreviewPoints(const std::vector<Ogre::Vector3> & pts)
  {
    const QColor c = color_prop_->getColor();
    preview_line_->clear();
    preview_line_->setLineWidth(line_width_prop_->getFloat());
    preview_line_->setColor(c.redF(), c.greenF(), c.blueF(), 0.95f);
    preview_line_->setMaxPointsPerLine(static_cast<uint32_t>(pts.size() + 1));
    preview_line_->setNumLines(1);
    for (const auto & p : pts) {
      preview_line_->addPoint(Ogre::Vector3(p.x, p.y, 0.03f));
    }

    start_marker_->setPosition(Ogre::Vector3(pts.front().x, pts.front().y, 0.04f));
    start_marker_->getRootNode()->setVisible(true);

    end_marker_->setPosition(Ogre::Vector3(pts.back().x, pts.back().y, 0.04f));
    end_marker_->getRootNode()->setVisible(true);
  }

  void updateEndArrow(const Ogre::Vector3 & pos, double yaw)
  {
    end_arrow_->setPosition(Ogre::Vector3(pos.x, pos.y, 0.05f));
    end_arrow_->setDirection(Ogre::Vector3(
      static_cast<float>(std::cos(yaw)),
      static_cast<float>(std::sin(yaw)),
      0.0f));
    end_arrow_->getSceneNode()->setVisible(true);
  }

  void clearPreview()
  {
    if (preview_line_) {
      preview_line_->clear();
    }
    if (start_marker_) {
      start_marker_->getRootNode()->setVisible(false);
    }
    if (end_marker_) {
      end_marker_->getRootNode()->setVisible(false);
    }
    if (end_arrow_) {
      end_arrow_->getSceneNode()->setVisible(false);
    }
  }

  void publishPath(const std::vector<Ogre::Vector3> & pts, double final_yaw)
  {
    auto node = context_->getRosNodeAbstraction().lock()->get_raw_node();
    nav_msgs::msg::Path path;
    path.header.frame_id = context_->getFixedFrame().toStdString();
    path.header.stamp = node->now();
    path.poses.reserve(pts.size());

    for (size_t i = 0; i < pts.size(); ++i) {
      geometry_msgs::msg::PoseStamped pose;
      pose.header = path.header;
      pose.pose.position.x = pts[i].x;
      pose.pose.position.y = pts[i].y;
      pose.pose.position.z = 0.0;

      double yaw = final_yaw;
      if (i + 1 < pts.size()) {
        yaw = std::atan2(pts[i + 1].y - pts[i].y, pts[i + 1].x - pts[i].x);
      }
      pose.pose.orientation.z = std::sin(yaw * 0.5);
      pose.pose.orientation.w = std::cos(yaw * 0.5);
      path.poses.push_back(pose);
    }
    path_pub_->publish(path);
  }

  void updateTopic()
  {
    auto node = context_->getRosNodeAbstraction().lock()->get_raw_node();
    const std::string topic = topic_prop_->getStdString();
    path_pub_ = node->create_publisher<nav_msgs::msg::Path>(
      topic.empty() ? "freehand_path" : topic, 10);

    auto status_cb = [this](const action_msgs::msg::GoalStatusArray::SharedPtr msg) {
      onActionStatus(msg);
    };
    nav_through_status_sub_ = node->create_subscription<action_msgs::msg::GoalStatusArray>(
      "navigate_through_poses/_action/status", 10, status_cb);
    follow_status_sub_ = node->create_subscription<action_msgs::msg::GoalStatusArray>(
      "follow_path/_action/status", 10, status_cb);
    follower_status_sub_ = node->create_subscription<std_msgs::msg::String>(
      "freehand_path/status", 10,
      [this](const std_msgs::msg::String::SharedPtr msg) { onFollowerStatus(msg); });
  }

  void onFollowerStatus(const std_msgs::msg::String::SharedPtr msg)
  {
    has_follower_status_ = true;
    if (!goal_active_ || state_ != DrawState::IDLE) {
      return;
    }
    const std::string & s = msg->data;
    if (s == "SUCCEEDED" || s == "CANCELED" || s == "ABORTED") {
      goal_active_ = false;
      saw_executing_ = false;
      clearPreview();
      setStatus(QString::fromStdString("Freehand Path: " + s));
    }
  }

  void onActionStatus(const action_msgs::msg::GoalStatusArray::SharedPtr msg)
  {
    if (has_follower_status_ || !goal_active_ || state_ != DrawState::IDLE) {
      return;
    }
    bool any_active = false;
    for (const auto & st : msg->status_list) {
      if (st.status == action_msgs::msg::GoalStatus::STATUS_ACCEPTED ||
          st.status == action_msgs::msg::GoalStatus::STATUS_EXECUTING ||
          st.status == action_msgs::msg::GoalStatus::STATUS_CANCELING)
      {
        any_active = true;
        saw_executing_ = true;
        break;
      }
    }
    if (saw_executing_ && !any_active) {
      goal_active_ = false;
      saw_executing_ = false;
      clearPreview();
      setStatus("Freehand Path: Goal reached");
    }
  }

  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr path_pub_;
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr nav_through_status_sub_;
  rclcpp::Subscription<action_msgs::msg::GoalStatusArray>::SharedPtr follow_status_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr follower_status_sub_;
  std::shared_ptr<rviz_rendering::ViewportProjectionFinder> projection_finder_;
  std::unique_ptr<rviz_rendering::BillboardLine> preview_line_;
  std::unique_ptr<rviz_rendering::Shape> start_marker_;
  enum class DrawState { IDLE, DRAWING, SETTING_ORIENTATION };

  std::unique_ptr<rviz_rendering::Shape> end_marker_;
  std::unique_ptr<rviz_rendering::Arrow> end_arrow_;

  rviz_common::properties::StringProperty * topic_prop_;
  rviz_common::properties::FloatProperty * spacing_prop_;
  rviz_common::properties::BoolProperty * smooth_prop_;
  rviz_common::properties::IntProperty * smooth_iters_prop_;
  rviz_common::properties::FloatProperty * line_width_prop_;
  rviz_common::properties::ColorProperty * color_prop_;

  std::vector<Ogre::Vector3> raw_points_;
  std::vector<Ogre::Vector3> final_pts_;
  DrawState state_ = DrawState::IDLE;
  double final_yaw_ = 0.0;
  bool goal_active_ = false;
  bool saw_executing_ = false;
  bool has_follower_status_ = false;
};

}  // namespace rviz_freehand_path

PLUGINLIB_EXPORT_CLASS(rviz_freehand_path::FreehandPathTool, rviz_common::Tool)
