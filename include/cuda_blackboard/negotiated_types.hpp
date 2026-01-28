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

#ifndef CUDA_BLACKBOARD__NEGOTIATED_TYPES_HPP_
#define CUDA_BLACKBOARD__NEGOTIATED_TYPES_HPP_

#include "cuda_blackboard/cuda_image.hpp"
#include "cuda_blackboard/cuda_pointcloud2.hpp"

#include <std_msgs/msg/u_int64.hpp>

#include <string>

namespace cuda_blackboard
{

/// @brief Type negotiation metadata for cuda_blackboard types
/// @tparam T The CUDA or ROS message type
///
/// This template struct provides the negotiation metadata required by the
/// negotiated ROS package. Each specialization defines:
/// - MsgT: The actual message type to use for transmission
/// - supported_type_name: A unique string identifier for the negotiation
///
/// For CUDA types (CudaImage, CudaPointCloud2), the MsgT is UInt64 since
/// only an instance ID is transmitted through ROS. For ROS types, the
/// MsgT is the corresponding CUDA type to enable type adaptation.
template <typename T>
struct NegotiationStruct
{
  using MsgT = T;

  static_assert(
    std::is_same_v<T, int> || std::is_same_v<T, double>,
    "NegotiationStruct can only be instantiated with CudaImage or CudaPointcloud2.");

  static const inline std::string supported_type_name = "";
};

/// @brief Specialization for CudaImage negotiation
template <>
struct NegotiationStruct<CudaImage>
{
  using MsgT = std_msgs::msg::UInt64;  ///< Only instance ID is transmitted
  static const inline std::string supported_type_name =
    "_cuda_image";  ///< Hidden topic suffix for negotiation
};

/// @brief Specialization for CudaPointCloud2 negotiation
template <>
struct NegotiationStruct<CudaPointCloud2>
{
  using MsgT = std_msgs::msg::UInt64;  ///< Only instance ID is transmitted
  static const inline std::string supported_type_name =
    "_cuda_pointcloud";  ///< Hidden topic suffix for negotiation
};

/// @brief Specialization for ROS Image negotiation (enables type adaptation)
template <>
struct NegotiationStruct<sensor_msgs::msg::Image>
{
  using MsgT = CudaImage;  ///< Use CudaImage for type adaptation
  static const inline std::string supported_type_name = "ros_image";
};

/// @brief Specialization for ROS PointCloud2 negotiation (enables type adaptation)
template <>
struct NegotiationStruct<sensor_msgs::msg::PointCloud2>
{
  using MsgT = CudaPointCloud2;  ///< Use CudaPointCloud2 for type adaptation
  static const inline std::string supported_type_name = "ros_pointcloud";
};

}  // namespace cuda_blackboard

#endif  // CUDA_BLACKBOARD__NEGOTIATED_TYPES_HPP_
