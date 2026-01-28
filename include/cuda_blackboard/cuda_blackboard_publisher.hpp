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

#ifndef CUDA_BLACKBOARD__CUDA_BLACKBOARD_PUBLISHER_HPP_
#define CUDA_BLACKBOARD__CUDA_BLACKBOARD_PUBLISHER_HPP_

#include "cuda_blackboard/negotiated_types.hpp"

#include <negotiated/negotiated_publisher.hpp>
#include <rclcpp/rclcpp.hpp>

#include <memory>
#include <string>
#include <utility>

namespace cuda_blackboard
{

/// @brief Publisher for CUDA-accelerated messages with automatic type negotiation
/// @tparam T CUDA message type (e.g., CudaImage, CudaPointCloud2)
///
/// CudaBlackboardPublisher provides a ROS-like interface for publishing GPU-resident data.
/// It uses type negotiation to enable zero-copy communication with other cuda_blackboard
/// subscribers in the same process, while maintaining compatibility with traditional
/// ROS subscribers through automatic type conversion.
///
/// Usage example:
/// @code
/// auto pub = std::make_shared<CudaBlackboardPublisher<CudaImage>>(node, "image_raw");
/// auto cuda_image = std::make_unique<CudaImage>(ros_image);
/// pub->publish(std::move(cuda_image));
/// @endcode
template <typename T>
class CudaBlackboardPublisher
{
public:
  /// @brief Construct a new publisher
  /// @param node Reference to the ROS node
  /// @param topic_name Base topic name (creates topic_name and topic_name/cuda)
  CudaBlackboardPublisher(rclcpp::Node & node, const std::string & topic_name);

  /// @brief Publish a CUDA message
  /// @param msg Unique pointer to the message (ownership is transferred)
  void publish(std::unique_ptr<const T> msg);

  /// @brief Get the number of inter-process subscribers
  /// @return Count of subscribers across processes
  std::size_t get_subscription_count() const;

  /// @brief Get the number of intra-process subscribers
  /// @return Count of subscribers in the same process
  std::size_t get_intra_process_subscription_count() const;

private:
  rclcpp::Node & node_;
  std::shared_ptr<negotiated::NegotiatedPublisher> negotiated_pub_;
  typename rclcpp::Publisher<typename T::ros_type>::SharedPtr compatible_pub_;
};

}  // namespace cuda_blackboard

#endif  // CUDA_BLACKBOARD__CUDA_BLACKBOARD_PUBLISHER_HPP_
