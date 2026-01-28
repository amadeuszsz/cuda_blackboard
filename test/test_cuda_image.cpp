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

#include <cuda_runtime.h>
#include <gtest/gtest.h>

#include <cstring>
#include <vector>

namespace cuda_blackboard
{
namespace test
{

class CudaImageTest : public ::testing::Test
{
protected:
  void SetUp() override {}
  void TearDown() override {}

  sensor_msgs::msg::Image createTestRosImage(uint32_t width, uint32_t height)
  {
    sensor_msgs::msg::Image img;
    img.header.frame_id = "test_frame";
    img.height = height;
    img.width = width;
    img.encoding = "rgb8";
    img.is_bigendian = false;
    img.step = width * 3;  // 3 bytes per pixel for RGB8

    const std::size_t data_size = height * img.step;
    img.data.resize(data_size);

    // Fill with test pattern
    for (std::size_t i = 0; i < data_size; ++i) {
      img.data[i] = static_cast<uint8_t>(i % 256);
    }

    return img;
  }
};

TEST_F(CudaImageTest, DefaultConstructor)
{
  CudaImage cuda_image;

  EXPECT_EQ(cuda_image.height, 0u);
  EXPECT_EQ(cuda_image.width, 0u);
  EXPECT_EQ(cuda_image.data.get(), nullptr);
}

TEST_F(CudaImageTest, ConstructFromRosImage)
{
  const uint32_t width = 640;
  const uint32_t height = 480;
  auto ros_image = createTestRosImage(width, height);

  CudaImage cuda_image(ros_image);

  EXPECT_EQ(cuda_image.header.frame_id, ros_image.header.frame_id);
  EXPECT_EQ(cuda_image.height, height);
  EXPECT_EQ(cuda_image.width, width);
  EXPECT_EQ(cuda_image.encoding, ros_image.encoding);
  EXPECT_EQ(cuda_image.step, ros_image.step);
  EXPECT_EQ(cuda_image.is_bigendian, ros_image.is_bigendian);

  // Verify data was allocated on GPU
  EXPECT_NE(cuda_image.data.get(), nullptr);
}

TEST_F(CudaImageTest, GetDevicePtr)
{
  const uint32_t width = 100;
  const uint32_t height = 100;
  auto ros_image = createTestRosImage(width, height);

  CudaImage cuda_image(ros_image);

  void * ptr = cuda_image.get_device_ptr();
  EXPECT_NE(ptr, nullptr);
  EXPECT_EQ(ptr, cuda_image.data.get());
}

TEST_F(CudaImageTest, GetDataSize)
{
  const uint32_t width = 100;
  const uint32_t height = 100;
  auto ros_image = createTestRosImage(width, height);

  CudaImage cuda_image(ros_image);

  std::size_t expected_size = height * ros_image.step;
  EXPECT_EQ(cuda_image.get_data_size(), expected_size);
}

TEST_F(CudaImageTest, CopyToHost)
{
  const uint32_t width = 100;
  const uint32_t height = 100;
  auto ros_image = createTestRosImage(width, height);

  CudaImage cuda_image(ros_image);

  // Copy back to host using cudaMemcpy and verify
  std::vector<uint8_t> result(ros_image.data.size());
  cudaMemcpy(result.data(), cuda_image.data.get(), result.size(), cudaMemcpyDeviceToHost);

  EXPECT_EQ(result, ros_image.data);
}

TEST_F(CudaImageTest, MoveConstructor)
{
  const uint32_t width = 100;
  const uint32_t height = 100;
  auto ros_image = createTestRosImage(width, height);

  CudaImage original(ros_image);
  void * original_ptr = original.data.get();

  CudaImage moved(std::move(original));

  EXPECT_EQ(moved.data.get(), original_ptr);
  EXPECT_EQ(moved.height, height);
  EXPECT_EQ(moved.width, width);

  // Original should have null data after move
  EXPECT_EQ(original.data.get(), nullptr);
}

TEST_F(CudaImageTest, MoveAssignment)
{
  const uint32_t width1 = 100;
  const uint32_t height1 = 100;
  const uint32_t width2 = 200;
  const uint32_t height2 = 200;

  CudaImage cuda_image1(createTestRosImage(width1, height1));
  CudaImage cuda_image2(createTestRosImage(width2, height2));

  void * ptr2 = cuda_image2.data.get();

  cuda_image1 = std::move(cuda_image2);

  EXPECT_EQ(cuda_image1.data.get(), ptr2);
  EXPECT_EQ(cuda_image1.height, height2);
  EXPECT_EQ(cuda_image1.width, width2);
  EXPECT_EQ(cuda_image2.data.get(), nullptr);
}

TEST_F(CudaImageTest, LargeImage)
{
  // Test with a full HD image
  const uint32_t width = 1920;
  const uint32_t height = 1080;
  auto ros_image = createTestRosImage(width, height);

  CudaImage cuda_image(ros_image);

  EXPECT_EQ(cuda_image.width, width);
  EXPECT_EQ(cuda_image.height, height);
  EXPECT_NE(cuda_image.data.get(), nullptr);

  // Verify round-trip using cudaMemcpy
  std::vector<uint8_t> result(ros_image.data.size());
  cudaMemcpy(result.data(), cuda_image.data.get(), result.size(), cudaMemcpyDeviceToHost);
  EXPECT_EQ(result, ros_image.data);
}

}  // namespace test
}  // namespace cuda_blackboard
