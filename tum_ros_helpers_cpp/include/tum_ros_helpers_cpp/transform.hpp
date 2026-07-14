// Copyright 2025 Maximilian Leitenstern
#pragma once
#include <tf2_ros/buffer.h>

#include <eigen3/Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
#include <string>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
namespace tam::ros
{
/**
 * @brief Wait for a static transform to be available in the buffer.
 * @param node_ptr Pointer to the node.
 * @param buffer Pointer to the tf2 buffer.
 * @param target The target frame.
 * @param source The source frame.
 * @param poll_interval_ms Sleep slice between buffer checks so shutdown can interrupt the wait.
 * @return The transform between the target and source frames.
 * @note Blocks until the transform is available; throws if rclcpp is shut down first.
 *       Requires a tf2_ros::TransformListener to be spinning (either via the node's executor
 *       or constructed with spin_thread=true).
 */
inline geometry_msgs::msg::TransformStamped wait_static_transform(
  rclcpp::Node * node_ptr, tf2_ros::Buffer * buffer, const std::string & target,
  const std::string & source, int poll_interval_ms = 200)
{
  const auto poll = std::chrono::milliseconds(poll_interval_ms);
  std::string err;
  while (rclcpp::ok()) {
    if (buffer->canTransform(target, source, tf2::TimePointZero, &err)) {
      RCLCPP_INFO(
        node_ptr->get_logger(), "Transform %s -> %s available", source.c_str(), target.c_str());
      return buffer->lookupTransform(target, source, tf2::TimePointZero);
    }
    RCLCPP_INFO(node_ptr->get_logger(), "Transform not yet available: %s", err.c_str());
    err.clear();
    rclcpp::sleep_for(poll);
  }
  throw std::runtime_error("Shutdown during wait_static_transform!");
}
/**
 * @brief transform tf2 transform to Eigen Isometry transform
 *        Eigen::Isometry is the same as Eigen::Affine but with the assumption that
 *        the linear part (left top 3x3 matrix) is a rotation. This is used to speed
 *        up several computations
 *
 * @param[in] transform          - geometry_msgs::msg::TransformStamped:
 *                                 input transform
 * @param[out]                   - Eigen::Isometry3f
 *                                 transformation matrix in Eigen format
 */
inline Eigen::Isometry3f transform2eigen(const geometry_msgs::msg::TransformStamped & transform)
{
  Eigen::Isometry3f iso = Eigen::Isometry3f::Identity();
  const auto & t = transform.transform;
  iso.translate(Eigen::Vector3f{t.translation.x, t.translation.y, t.translation.z});
  iso.rotate(Eigen::Quaternionf{t.rotation.w, t.rotation.x, t.rotation.y, t.rotation.z});
  return iso;
}
}  // namespace tam::ros
