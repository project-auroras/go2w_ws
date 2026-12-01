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

#ifndef GO2W_ODOM_LOCALIZER__ODOMLOCALIZER_HPP_
#define GO2W_ODOM_LOCALIZER__ODOMLOCALIZER_HPP_

#include <memory>
#include <mutex>
#include <optional>

#include "easynav_core/LocalizerMethodBase.hpp"
#include "geometry_msgs/msg/pose_with_covariance_stamped.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "tf2/LinearMath/Transform.hpp"
#include "tf2_ros/transform_broadcaster.hpp"

namespace go2w_odom_localizer
{

/// EasyNav localizer for a robot whose odometry is its whole localization (FAST-LIO on the Go2-W).
/// robot_pose = map->odom * planar odometry pose, map->odom fixed. No filter: no lag and no drift
/// of its own (the FusionLocalizer, fed only with /odom twist, lagged ~0.17 s in turns).
///
/// Parameters (under the plugin name):
///   odom_topic          nav_msgs/Odometry input, default "odom"
///   map_to_odom.{x,y,yaw}  fixed map->odom, default identity (map = where odometry started)
/// /initialpose (frame map) moves map->odom so that the robot is at that pose now.
/// robot_pose is also published on /<node>/<plugin>/robot_pose.
class OdomLocalizer : public easynav::LocalizerMethodBase
{
public:
  OdomLocalizer() = default;
  ~OdomLocalizer() override = default;

  void on_initialize() override;
  void update_rt(easynav::NavState & nav_state) override;
  void update(easynav::NavState & nav_state) override;

private:
  void odom_callback(nav_msgs::msg::Odometry::UniquePtr msg);
  void init_pose_callback(geometry_msgs::msg::PoseWithCovarianceStamped::UniquePtr msg);
  void publish_map_to_odom(
    const tf2::Transform & map_to_odom, const builtin_interfaces::msg::Time & stamp);

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<geometry_msgs::msg::PoseWithCovarianceStamped>::SharedPtr init_pose_sub_;
  rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr robot_pose_pub_;  // for RViz / bags
  std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;

  std::mutex mutex_;
  tf2::Transform map_to_odom_{tf2::Transform::getIdentity()};
  std::optional<nav_msgs::msg::Odometry> last_odom_;   // newest /odom
  bool new_odom_{false};                               // not yet turned into robot_pose
};

}  // namespace go2w_odom_localizer

#endif  // GO2W_ODOM_LOCALIZER__ODOMLOCALIZER_HPP_
