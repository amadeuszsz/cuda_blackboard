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

#include <cuda_runtime.h>
#include <gtest/gtest.h>

#include <cstring>
#include <vector>

namespace cuda_blackboard
{
namespace test
{

class CudaPointCloud2Test : public ::testing::Test
{
protected:
  void SetUp() override {}
  void TearDown() override {}

  sensor_msgs::msg::PointCloud2 createTestPointCloud(uint32_t width, uint32_t height)
  {
    sensor_msgs::msg::PointCloud2 pc;
    pc.header.frame_id = "test_frame";
    pc.height = height;
    pc.width = width;
    pc.is_bigendian = false;
    pc.point_step = 16;
    pc.row_step = pc.point_step * width;
    pc.is_dense = true;

    sensor_msgs::msg::PointField field_x;
    field_x.name = "x";
    field_x.offset = 0;
    field_x.datatype = sensor_msgs::msg::PointField::FLOAT32;
    field_x.count = 1;
    pc.fields.push_back(field_x);

    const std::size_t data_size = height * width * pc.point_step;
    pc.data.resize(data_size);

    for (std::size_t i = 0; i < data_size; ++i) {
      pc.data[i] = static_cast<uint8_t>(i % 256);
    }

    return pc;
  }
};

TEST_F(CudaPointCloud2Test, DefaultConstructor)
{
  CudaPointCloud2 cuda_pc;
  EXPECT_EQ(cuda_pc.height, 0u);
  EXPECT_EQ(cuda_pc.width, 0u);
  EXPECT_EQ(cuda_pc.data.get(), nullptr);
}

TEST_F(CudaPointCloud2Test, ConstructFromRosPointCloud)
{
  const uint32_t width = 1000;
  const uint32_t height = 1;
  auto ros_pc = createTestPointCloud(width, height);

  CudaPointCloud2 cuda_pc(ros_pc);

  EXPECT_EQ(cuda_pc.header.frame_id, ros_pc.header.frame_id);
  EXPECT_EQ(cuda_pc.height, height);
  EXPECT_EQ(cuda_pc.width, width);
  EXPECT_NE(cuda_pc.data.get(), nullptr);
}

TEST_F(CudaPointCloud2Test, GetDevicePtr)
{
  const uint32_t width = 100;
  const uint32_t height = 1;
  auto ros_pc = createTestPointCloud(width, height);

  CudaPointCloud2 cuda_pc(ros_pc);

  void * ptr = cuda_pc.get_device_ptr();
  EXPECT_NE(ptr, nullptr);
  EXPECT_EQ(ptr, cuda_pc.data.get());
}

TEST_F(CudaPointCloud2Test, CopyToHost)
{
  const uint32_t width = 100;
  const uint32_t height = 1;
  auto ros_pc = createTestPointCloud(width, height);

  CudaPointCloud2 cuda_pc(ros_pc);

  std::vector<uint8_t> result(ros_pc.data.size());
  cudaMemcpy(result.data(), cuda_pc.data.get(), result.size(), cudaMemcpyDeviceToHost);

  EXPECT_EQ(result, ros_pc.data);
}

TEST_F(CudaPointCloud2Test, MoveConstructor)
{
  const uint32_t width = 100;
  const uint32_t height = 1;
  auto ros_pc = createTestPointCloud(width, height);

  CudaPointCloud2 original(ros_pc);
  void * original_ptr = original.data.get();

  CudaPointCloud2 moved(std::move(original));

  EXPECT_EQ(moved.data.get(), original_ptr);
  EXPECT_EQ(original.data.get(), nullptr);
}

}  // namespace test
}  // namespace cuda_blackboard
