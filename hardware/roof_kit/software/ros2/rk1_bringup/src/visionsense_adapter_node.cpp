// SPDX-License-Identifier: Apache-2.0
// Two topics of the kit in the form that the existing node bev expects. All other topics fit with a remapping.
//
// bev adds angular_velocity.z * dt to a heading that grows clockwise (node_bev.cpp, imu_callback). In the kit z points up, so a
// right turn is negative and the map would turn the wrong way. The copy is in a frame with z down.
// bev takes twist.linear.x as the speed over ground. The kit gives the velocity to the east there.
#include <cmath>
#include <memory>
#include <string>

#include <geometry_msgs/msg/twist_stamped.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp_components/register_node_macro.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <tf2_ros/static_transform_broadcaster.h>

namespace rk1_bringup
{

using geometry_msgs::msg::TwistStamped;
using sensor_msgs::msg::Imu;

class VisionsenseAdapterNode : public rclcpp::Node
{
public:
  explicit VisionsenseAdapterNode(const rclcpp::NodeOptions & options)
  : Node("visionsense_adapter", options), broadcaster_(this)
  {
    const auto parent = declare_parameter("imu_frame", std::string("imu_link"));
    frame_ = parent + "_frd";
    geometry_msgs::msg::TransformStamped t;
    t.header.stamp = now();
    t.header.frame_id = parent;
    t.child_frame_id = frame_;
    t.transform.rotation.x = 1.0;       // half a turn about x
    t.transform.rotation.w = 0.0;
    broadcaster_.sendTransform(t);

    imu_pub_ = create_publisher<Imu>("visionsense/imu", 10);
    velocity_pub_ = create_publisher<TwistStamped>("visionsense/velocity", 10);
    imu_sub_ = create_subscription<Imu>(
      "nav/imu/data_raw", 50, [this](Imu::UniquePtr m) {
        m->header.frame_id = frame_;
        for (auto * v : {&m->angular_velocity, &m->linear_acceleration}) {
          v->y = -v->y;
          v->z = -v->z;
        }
        // The variances have only a diagonal and stay the same.
        imu_pub_->publish(std::move(m));
      });
    velocity_sub_ = create_subscription<TwistStamped>(
      "nav/velocity", 10, [this](TwistStamped::UniquePtr m) {
        auto & v = m->twist.linear;
        v.x = std::hypot(v.x, v.y);
        v.y = v.z = 0.0;
        velocity_pub_->publish(std::move(m));
      });
  }

private:
  std::string frame_;
  tf2_ros::StaticTransformBroadcaster broadcaster_;
  rclcpp::Publisher<Imu>::SharedPtr imu_pub_;
  rclcpp::Publisher<TwistStamped>::SharedPtr velocity_pub_;
  rclcpp::Subscription<Imu>::SharedPtr imu_sub_;
  rclcpp::Subscription<TwistStamped>::SharedPtr velocity_sub_;
};

}  // namespace rk1_bringup

RCLCPP_COMPONENTS_REGISTER_NODE(rk1_bringup::VisionsenseAdapterNode)
