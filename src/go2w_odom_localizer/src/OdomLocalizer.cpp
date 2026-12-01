// Copyright 2026 AURORAS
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

#include "go2w_odom_localizer/OdomLocalizer.hpp"

#include <cmath>
#include <string>

#include "easynav_common/Parameters.hpp"
#include "easynav_common/RTTFBuffer.hpp"
#include "easynav_localizer/LocalizerNode.hpp"
#include "tf2/utils.hpp"
#include "tf2_geometry_msgs/tf2_geometry_msgs.hpp"

namespace go2w_odom_localizer
{

namespace
{

// Planar pose (x, y, yaw) of a 3-D pose: base_footprint, like the odom -> base_footprint TF
tf2::Transform planar(const geometry_msgs::msg::Pose & pose)
{
  tf2::Quaternion q;
  tf2::fromMsg(pose.orientation, q);
  tf2::Quaternion yaw_only;
  yaw_only.setRPY(0.0, 0.0, tf2::getYaw(q));
  return tf2::Transform(yaw_only, tf2::Vector3(pose.position.x, pose.position.y, 0.0));
}

}  // namespace

void OdomLocalizer::on_initialize()
{
  auto node = get_node();
  const std::string & plugin = get_plugin_name();

  easynav::declare_parameter_if_absent<std::string>(*node, plugin + ".odom_topic", "odom");
  easynav::declare_parameter_if_absent<double>(*node, plugin + ".map_to_odom.x", 0.0);
  easynav::declare_parameter_if_absent<double>(*node, plugin + ".map_to_odom.y", 0.0);
  easynav::declare_parameter_if_absent<double>(*node, plugin + ".map_to_odom.yaw", 0.0);
  std::string odom_topic;
  double x, y, yaw;
  node->get_parameter(plugin + ".odom_topic", odom_topic);
  node->get_parameter(plugin + ".map_to_odom.x", x);
  node->get_parameter(plugin + ".map_to_odom.y", y);
  node->get_parameter(plugin + ".map_to_odom.yaw", yaw);
  tf2::Quaternion q;
  q.setRPY(0.0, 0.0, yaw);
  map_to_odom_ = tf2::Transform(q, tf2::Vector3(x, y, 0.0));

  tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*node);
  robot_pose_pub_ = node->create_publisher<nav_msgs::msg::Odometry>(
    std::string(node->get_node_base_interface()->get_fully_qualified_name()) + "/" + plugin +
    "/robot_pose", 10);

  // Same callback group as the RT loop, as the EasyNav AMCL localizers do
  auto localizer_node = std::dynamic_pointer_cast<easynav::LocalizerNode>(node);
  rclcpp::SubscriptionOptions options;
  options.callback_group = localizer_node ? localizer_node->get_real_time_cbg() :
    node->get_node_base_interface()->get_default_callback_group();
  odom_sub_ = node->create_subscription<nav_msgs::msg::Odometry>(
    odom_topic, rclcpp::SensorDataQoS().reliable(),
    std::bind(&OdomLocalizer::odom_callback, this, std::placeholders::_1), options);
  init_pose_sub_ = node->create_subscription<geometry_msgs::msg::PoseWithCovarianceStamped>(
    "initialpose", 10,
    std::bind(&OdomLocalizer::init_pose_callback, this, std::placeholders::_1));

  RCLCPP_INFO(
    node->get_logger(), "OdomLocalizer: robot_pose = %s, map->odom (%.2f, %.2f, %.1f deg)",
    odom_sub_->get_topic_name(), x, y, yaw * 180.0 / M_PI);
}

void OdomLocalizer::odom_callback(nav_msgs::msg::Odometry::UniquePtr msg)
{
  std::lock_guard<std::mutex> lock(mutex_);
  last_odom_ = std::move(*msg);
  new_odom_ = true;
}

void OdomLocalizer::init_pose_callback(
  geometry_msgs::msg::PoseWithCovarianceStamped::UniquePtr msg)
{
  const auto & tf_info = easynav::RTTFBuffer::getInstance()->get_tf_info();
  if (!msg->header.frame_id.empty() && msg->header.frame_id != tf_info.map_frame) {
    RCLCPP_WARN(
      get_node()->get_logger(), "OdomLocalizer: initialpose in '%s', expected '%s': ignored",
      msg->header.frame_id.c_str(), tf_info.map_frame.c_str());
    return;
  }
  std::lock_guard<std::mutex> lock(mutex_);
  if (!last_odom_) {
    RCLCPP_WARN(get_node()->get_logger(), "OdomLocalizer: initialpose before any odometry: ignored");
    return;
  }
  // The robot is at that pose in map now: map->odom = map->robot * (odom->robot)^-1
  map_to_odom_ = planar(msg->pose.pose) * planar(last_odom_->pose.pose).inverse();
  new_odom_ = true;
  RCLCPP_INFO(
    get_node()->get_logger(), "OdomLocalizer: initialpose (%.2f, %.2f) -> map->odom (%.2f, %.2f, %.1f deg)",
    msg->pose.pose.position.x, msg->pose.pose.position.y, map_to_odom_.getOrigin().x(),
    map_to_odom_.getOrigin().y(), tf2::getYaw(map_to_odom_.getRotation()) * 180.0 / M_PI);
}

void OdomLocalizer::update_rt(easynav::NavState & nav_state)
{
  nav_msgs::msg::Odometry odom;
  tf2::Transform map_to_odom;
  {
    std::lock_guard<std::mutex> lock(mutex_);
    if (!last_odom_ || !new_odom_) {
      return;  // robot_pose stays the last one until a new odometry arrives
    }
    odom = *last_odom_;
    map_to_odom = map_to_odom_;
    new_odom_ = false;
  }

  const auto & tf_info = easynav::RTTFBuffer::getInstance()->get_tf_info();
  const tf2::Transform map_to_robot = map_to_odom * planar(odom.pose.pose);

  // Same stamp as the odometry, so map->odom * odom->base_footprint is consistent at that time.
  // twist stays in the robot frame, as in nav_msgs/Odometry
  nav_msgs::msg::Odometry robot_pose;
  robot_pose.header.stamp = odom.header.stamp;
  robot_pose.header.frame_id = tf_info.map_frame;
  robot_pose.child_frame_id = tf_info.robot_footprint_frame;
  tf2::toMsg(map_to_robot, robot_pose.pose.pose);
  robot_pose.pose.covariance = odom.pose.covariance;
  robot_pose.twist = odom.twist;
  nav_state.set("robot_pose", robot_pose);
  robot_pose_pub_->publish(robot_pose);

  publish_map_to_odom(map_to_odom, odom.header.stamp);
}

void OdomLocalizer::update([[maybe_unused]] easynav::NavState & nav_state)
{
}

void OdomLocalizer::publish_map_to_odom(
  const tf2::Transform & map_to_odom, const builtin_interfaces::msg::Time & stamp)
{
  const auto & tf_info = easynav::RTTFBuffer::getInstance()->get_tf_info();
  geometry_msgs::msg::TransformStamped tf_msg;
  tf_msg.header.stamp = stamp;
  tf_msg.header.frame_id = tf_info.map_frame;
  tf_msg.child_frame_id = tf_info.odom_frame;
  tf_msg.transform = tf2::toMsg(map_to_odom);
  easynav::RTTFBuffer::getInstance()->setTransform(tf_msg, "easynav", false);
  tf_broadcaster_->sendTransform(tf_msg);
}

}  // namespace go2w_odom_localizer

#include <pluginlib/class_list_macros.hpp>
PLUGINLIB_EXPORT_CLASS(go2w_odom_localizer::OdomLocalizer, easynav::LocalizerMethodBase)
