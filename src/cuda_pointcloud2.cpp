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

#include "cuda_blackboard/cuda_pointcloud2.hpp"

#include <rclcpp/rclcpp.hpp>

#include <cuda_runtime_api.h>

#include <cstdint>

namespace cuda_blackboard
{

CudaPointCloud2::CudaPointCloud2() = default;

CudaPointCloud2::CudaPointCloud2(CudaPointCloud2 && pointcloud) noexcept
{
  header = pointcloud.header;
  fields = pointcloud.fields;
  height = pointcloud.height;
  width = pointcloud.width;
  row_step = pointcloud.row_step;
  point_step = pointcloud.point_step;
  is_dense = pointcloud.is_dense;
  is_bigendian = pointcloud.is_bigendian;
  data = std::move(pointcloud.data);
}

CudaPointCloud2 & CudaPointCloud2::operator=(CudaPointCloud2 && other) noexcept
{
  if (this != &other) {
    header = other.header;
    fields = other.fields;
    height = other.height;
    width = other.width;
    row_step = other.row_step;
    point_step = other.point_step;
    is_dense = other.is_dense;
    is_bigendian = other.is_bigendian;
    data = std::move(other.data);
  }

  return *this;
}

CudaPointCloud2::CudaPointCloud2(const CudaPointCloud2 & pointcloud)
: sensor_msgs::msg::PointCloud2(pointcloud)
{
  RCLCPP_WARN(
    rclcpp::get_logger("CudaPointCloud2"),
    "CudaPointCloud2 copy constructor called. This should be avoided and is most likely a design "
    "error.");

  const std::size_t data_size =
    pointcloud.height * pointcloud.width * pointcloud.point_step * sizeof(uint8_t);
  data = make_unique<std::uint8_t[]>(data_size);
  cudaMemcpy(data.get(), pointcloud.data.get(), data_size, cudaMemcpyDeviceToDevice);
}

CudaPointCloud2::CudaPointCloud2(const sensor_msgs::msg::PointCloud2 & source)
{
  header = source.header;
  fields = source.fields;
  height = source.height;
  width = source.width;
  row_step = source.row_step;
  point_step = source.point_step;
  is_dense = source.is_dense;
  is_bigendian = source.is_bigendian;

  const std::size_t data_size = source.height * source.width * source.point_step * sizeof(uint8_t);
  data = make_unique<std::uint8_t[]>(data_size);
  cudaMemcpy(data.get(), source.data.data(), data_size, cudaMemcpyHostToDevice);
}

CudaPointCloud2::~CudaPointCloud2() = default;

}  // namespace cuda_blackboard
