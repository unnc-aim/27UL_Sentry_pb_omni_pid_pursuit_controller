// Copyright 2026 RMSim contributors
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

// Adapted for the existing ROS 2 Humble navigation stack.

// A separate Nav2 plugin, leaving the existing OmniPidPursuitController intact.
#include <mutex>

#include "nav2_core/controller.hpp"
#include "nav2_core/exceptions.hpp"
#include "nav2_util/node_utils.hpp"
#include "pb_omni_pid_pursuit_controller/predictive.hpp"
#include "pluginlib/class_list_macros.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace pb_omni_pid_pursuit_controller
{
class PredictivePursuit : public nav2_core::Controller
{
public:
  void configure(
    const rclcpp_lifecycle::LifecycleNode::WeakPtr & parent, std::string name,
    std::shared_ptr<tf2_ros::Buffer> tf,
    std::shared_ptr<nav2_costmap_2d::Costmap2DROS> costmap) override
  {
    auto node = parent.lock();
    if (!node || !tf || !costmap) {
      throw nav2_core::PlannerException("Missing controller context");
    }
    tf_ = tf;
    map_ = costmap;
    clock_ = node->get_clock();
    auto read = [&](const std::string & key, auto & value) {
      const auto param = name + "." + key;
      nav2_util::declare_parameter_if_not_declared(node, param, rclcpp::ParameterValue(value));
      node->get_parameter(param, value);
    };
    read("v_linear_max", limits_.speed);
    read("linear_acceleration", limits_.acceleration);
    read("tracking_deceleration", limits_.deceleration);
    read("path_lateral_acceleration", limits_.lateral);
    read("linear_jerk", limits_.jerk);
    read("collision_reaction_time", limits_.reaction);
    read("footprint_radius", limits_.radius);
    read("velocity_frame", velocity_frame_);
    read("transform_tolerance", tolerance_);
    double hz = 20.;
    node->get_parameter("controller_frequency", hz);
    if (
      !limits_.valid() || velocity_frame_.empty() || !std::isfinite(tolerance_) ||
      tolerance_ < 0. || !std::isfinite(hz) || hz <= 0.) {
      throw nav2_core::PlannerException("Invalid predictive controller configuration");
    }
    period_ = 1. / hz;
    speed_cap_ = limits_.speed;
    reset();
  }

  void cleanup() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    tf_.reset();
    map_.reset();
    path_ = nav_msgs::msg::Path{};
    reset();
  }
  void activate() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    reset();
  }
  void deactivate() override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    reset();
  }

  void setPlan(const nav_msgs::msg::Path & path) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    // A replan should not reset the velocity ramp.
    path_ = path;
    progress_ = 0.;
  }
  void setSpeedLimit(const double & speed, const bool & percentage) override
  {
    std::lock_guard<std::mutex> lock(mutex_);
    speed_cap_ =
      speed == 0.
        ? limits_.speed
        : std::clamp(percentage ? speed * limits_.speed / 100. : speed, 0., limits_.speed);
    if (!std::isfinite(speed)) {
      speed_cap_ = 0.;
    }
  }

  geometry_msgs::msg::TwistStamped computeVelocityCommands(
    const geometry_msgs::msg::PoseStamped & pose, const geometry_msgs::msg::Twist & velocity,
    nav2_core::GoalChecker * /*goal_checker*/) override
  {
    using namespace predictive;
    std::lock_guard<std::mutex> lock(mutex_);
    const auto now = clock_->now();
    geometry_msgs::msg::TwistStamped out;
    out.header.stamp = now;
    out.header.frame_id = map_->getBaseFrameID();
    const auto stamp = rclcpp::Time(pose.header.stamp, now.get_clock_type());
    const double age = (now - stamp).seconds();
    const double dt = last_ ? (now.nanoseconds() - last_) * 1.e-9 : period_;
    if (
      stamp.nanoseconds() <= 0 || age < -.05 || age >= .25 || !(dt > 0. && dt <= .25) ||
      path_.poses.empty() || path_.header.frame_id.empty() || pose.header.frame_id.empty() ||
      !std::isfinite(velocity.angular.z) || !map_->isCurrent()) {
      reset();
      return out;
    }
    const auto frame = map_->getGlobalFrameID();
    auto transform = [&](const std::string & source) {
      if (source == frame) {
        return tf2::Transform::getIdentity();
      }
      const auto t =
        tf_->lookupTransform(frame, source, stamp, rclcpp::Duration::from_seconds(tolerance_));
      tf2::Transform tr;
      tf2::fromMsg(t.transform, tr);
      return tr;
    };
    try {
      const auto pose_tf = transform(pose.header.frame_id);
      const auto plan_tf = transform(path_.header.frame_id);
      const auto sensor_tf = transform(velocity_frame_);
      const double sensor_yaw = tf2::getYaw(sensor_tf.getRotation());
      const double nav_yaw =
        tf2::getYaw(pose_tf.getRotation()) + tf2::getYaw(pose.pose.orientation);
      const auto pt = pose_tf * tf2::Vector3(pose.pose.position.x, pose.pose.position.y, 0.);
      const Vector position{pt.x(), pt.y()};
      if (
        !std::isfinite(nav_yaw) || !std::isfinite(sensor_yaw) ||
        !std::isfinite(position.length())) {
        reset();
        return out;
      }
      const auto measured = rotate({velocity.linear.x, velocity.linear.y}, sensor_yaw);
      Route route;
      for (const auto & wp : path_.poses) {
        if (!wp.header.frame_id.empty() && wp.header.frame_id != path_.header.frame_id) {
          reset();
          return out;
        }
        const auto p = plan_tf * tf2::Vector3(wp.pose.position.x, wp.pose.position.y, 0.);
        if (!std::isfinite(p.x()) || !std::isfinite(p.y())) {
          reset();
          return out;
        }
        route.append({p.x(), p.y()});
      }
      if (route.p.size() == 1) {
        const auto only = route.p.front();
        route = Route{};
        route.append(position);
        route.append(only);
        progress_ = 0.;
      }
      Limits c = limits_;
      c.speed = speed_cap_;
      c.reaction += std::max(0., age);
      const auto footprint = map_->getRobotFootprint();
      if (footprint.size() < 3) {
        reset();
        return out;
      }
      for (const auto & p : footprint) {
        const double r = std::hypot(p.x, p.y);
        if (!std::isfinite(r)) {
          reset();
          return out;
        }
        c.radius = std::max(c.radius, r);
      }
      auto grid = map_->getCostmap();
      std::unique_lock<nav2_costmap_2d::Costmap2D::mutex_t> grid_lock(*grid->getMutex());
      last_ = now.nanoseconds();
      if (choose(*grid, route, position, measured, c, dt, progress_, state_)) {
        // gimbal_yaw_fake is aligned with odom. The existing velocity adapter
        // alone is responsible for converting these axes to the robot frame.
        const auto v = rotate(state_.command, -nav_yaw);
        out.twist.linear.x = v.x;
        out.twist.linear.y = v.y;
      }
    } catch (const tf2::TransformException &) {
      reset();
    }
    return out;
  }

private:
  void reset()
  {
    state_ = {};
    last_ = 0;
    progress_ = 0.;
  }
  std::mutex mutex_;
  predictive::Limits limits_;
  predictive::State state_;
  double speed_cap_ = 0., progress_ = 0., period_ = 0.05, tolerance_ = 0.1;
  int64_t last_ = 0;
  std::string velocity_frame_;
  nav_msgs::msg::Path path_;
  std::shared_ptr<tf2_ros::Buffer> tf_;
  std::shared_ptr<nav2_costmap_2d::Costmap2DROS> map_;
  rclcpp::Clock::SharedPtr clock_;
};
}  // namespace pb_omni_pid_pursuit_controller
PLUGINLIB_EXPORT_CLASS(pb_omni_pid_pursuit_controller::PredictivePursuit, nav2_core::Controller)
