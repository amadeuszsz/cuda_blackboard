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

#include "cuda_blackboard/cuda_image.hpp"

#include <rclcpp/rclcpp.hpp>

#include <cuda_runtime_api.h>

#include <cstdint>

namespace cuda_blackboard
{

CudaImage::CudaImage(const CudaImage & image) : sensor_msgs::msg::Image(image)
{
  RCLCPP_WARN(
    rclcpp::get_logger("CudaImage"),
    "CudaImage copy constructor called. This should be avoided and is most likely a design error.");

  const std::size_t data_size = image.height * image.step * sizeof(uint8_t);
  data = make_unique<std::uint8_t[]>(data_size);
  cudaMemcpy(data.get(), image.data.get(), data_size, cudaMemcpyDeviceToDevice);
}

CudaImage::CudaImage(const sensor_msgs::msg::Image & source)
{
  header = source.header;
  encoding = source.encoding;
  height = source.height;
  width = source.width;
  step = source.step;
  is_bigendian = source.is_bigendian;

  const std::size_t data_size = source.height * source.step * sizeof(uint8_t);
  data = make_unique<std::uint8_t[]>(data_size);
  cudaMemcpy(data.get(), source.data.data(), data_size, cudaMemcpyHostToDevice);
}

CudaImage::~CudaImage() = default;

}  // namespace cuda_blackboard
