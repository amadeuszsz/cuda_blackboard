// Copyright 2026 Tier IV, Inc.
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

#ifndef CUDA_BLACKBOARD__CUDA_BLACKBOARD_SUBSCRIBER_HPP_
#define CUDA_BLACKBOARD__CUDA_BLACKBOARD_SUBSCRIBER_HPP_

#include <negotiated/negotiated_subscription.hpp>
#include <rclcpp/rclcpp.hpp>

#include <std_msgs/msg/u_int64.hpp>

#include <memory>

namespace cuda_blackboard
{

/// @brief Subscriber for CUDA-accelerated messages with automatic type negotiation
/// @tparam T CUDA message type (e.g., CudaImage, CudaPointCloud2)
///
/// CudaBlackboardSubscriber provides a ROS-like interface for receiving GPU-resident data.
/// It uses type negotiation to enable zero-copy communication with cuda_blackboard publishers
/// in the same process, while also accepting messages from traditional ROS publishers
/// through automatic type conversion.
///
/// Usage example:
/// @code
/// auto callback = [](std::shared_ptr<const CudaImage> msg) {
///   void* gpu_ptr = msg->data.get();
///   // Process data on GPU...
/// };
/// auto sub = std::make_shared<CudaBlackboardSubscriber<CudaImage>>(node, "image_raw", callback);
/// @endcode
template <typename T>
class CudaBlackboardSubscriber
{
public:
  /// @brief Construct a subscriber (deprecated constructor with add_compatible_sub parameter)
  /// @param node Reference to the ROS node
  /// @param topic_name Topic to subscribe to
  /// @param add_compatible_sub Ignored parameter (kept for API compatibility)
  /// @param callback Function to call when a message is received
  /// @deprecated Use the constructor without add_compatible_sub parameter
  [[deprecated]] CudaBlackboardSubscriber(
    rclcpp::Node & node, const std::string & topic_name, bool add_compatible_sub,
    std::function<void(std::shared_ptr<const T>)> callback);

  /// @brief Construct a subscriber
  /// @param node Reference to the ROS node
  /// @param topic_name Topic to subscribe to
  /// @param callback Function to call when a message is received
  CudaBlackboardSubscriber(
    rclcpp::Node & node, const std::string & topic_name,
    std::function<void(std::shared_ptr<const T>)> callback);

private:
  /// @brief Internal callback for blackboard instance ID messages
  void instanceIdCallback(const std_msgs::msg::UInt64 & instance_id_msg);

  /// @brief Internal callback for compatible ROS messages
  void compatibleCallback(const std::shared_ptr<const typename T::ros_type> & ros_msg_ptr);

  std::function<void(std::shared_ptr<const T> cuda_msg)> callback_{};

  rclcpp::Node & node_;
  std::shared_ptr<negotiated::NegotiatedSubscription> negotiated_sub_;
  typename rclcpp::Subscription<typename T::ros_type>::SharedPtr compatible_sub_;
};

}  // namespace cuda_blackboard

#endif  // CUDA_BLACKBOARD__CUDA_BLACKBOARD_SUBSCRIBER_HPP_
