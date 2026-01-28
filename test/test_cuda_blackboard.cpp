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

#include "cuda_blackboard/cuda_blackboard.hpp"

#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <thread>
#include <vector>

namespace cuda_blackboard
{
namespace test
{

class CudaBlackboardTest : public ::testing::Test
{
protected:
  void SetUp() override {}
  void TearDown() override {}

  std::unique_ptr<const CudaImage> createTestCudaImage()
  {
    sensor_msgs::msg::Image ros_image;
    ros_image.header.frame_id = "test_frame";
    ros_image.height = 100;
    ros_image.width = 100;
    ros_image.encoding = "rgb8";
    ros_image.step = 300;
    ros_image.data.resize(ros_image.height * ros_image.step, 42);

    return std::make_unique<CudaImage>(ros_image);
  }
};

TEST_F(CudaBlackboardTest, GetInstance)
{
  auto & instance1 = CudaBlackboard<CudaImage>::getInstance();
  auto & instance2 = CudaBlackboard<CudaImage>::getInstance();

  // Should return the same singleton instance
  EXPECT_EQ(&instance1, &instance2);
}

TEST_F(CudaBlackboardTest, RegisterAndQueryByInstanceId)
{
  auto & blackboard = CudaBlackboard<CudaImage>::getInstance();
  const std::string producer_name = "test_producer_1";
  const std::size_t tickets = 1;

  auto cuda_image = createTestCudaImage();
  uint64_t instance_id = blackboard.registerData(producer_name, std::move(cuda_image), tickets);

  EXPECT_NE(instance_id, 0u);

  auto retrieved = blackboard.queryData(instance_id);
  EXPECT_NE(retrieved, nullptr);
  EXPECT_EQ(retrieved->height, 100u);
  EXPECT_EQ(retrieved->width, 100u);
}

TEST_F(CudaBlackboardTest, RegisterAndQueryByProducerName)
{
  auto & blackboard = CudaBlackboard<CudaImage>::getInstance();
  const std::string producer_name = "test_producer_2";
  const std::size_t tickets = 1;

  auto cuda_image = createTestCudaImage();
  blackboard.registerData(producer_name, std::move(cuda_image), tickets);

  auto retrieved = blackboard.queryData(producer_name);
  EXPECT_NE(retrieved, nullptr);
  EXPECT_EQ(retrieved->height, 100u);
}

TEST_F(CudaBlackboardTest, TicketSystemSingleTicket)
{
  auto & blackboard = CudaBlackboard<CudaImage>::getInstance();
  const std::string producer_name = "test_producer_3";
  const std::size_t tickets = 1;

  auto cuda_image = createTestCudaImage();
  uint64_t instance_id = blackboard.registerData(producer_name, std::move(cuda_image), tickets);

  // First query should succeed
  auto retrieved1 = blackboard.queryData(instance_id);
  EXPECT_NE(retrieved1, nullptr);

  // Second query should fail (ticket exhausted)
  auto retrieved2 = blackboard.queryData(instance_id);
  EXPECT_EQ(retrieved2, nullptr);
}

TEST_F(CudaBlackboardTest, TicketSystemMultipleTickets)
{
  auto & blackboard = CudaBlackboard<CudaImage>::getInstance();
  const std::string producer_name = "test_producer_4";
  const std::size_t tickets = 3;

  auto cuda_image = createTestCudaImage();
  uint64_t instance_id = blackboard.registerData(producer_name, std::move(cuda_image), tickets);

  // Should be able to query 3 times
  for (std::size_t i = 0; i < tickets; ++i) {
    auto retrieved = blackboard.queryData(instance_id);
    EXPECT_NE(retrieved, nullptr) << "Query " << i << " should succeed";
  }

  // Fourth query should fail
  auto retrieved4 = blackboard.queryData(instance_id);
  EXPECT_EQ(retrieved4, nullptr);
}

TEST_F(CudaBlackboardTest, QueryNonExistentInstanceId)
{
  auto & blackboard = CudaBlackboard<CudaImage>::getInstance();

  auto retrieved = blackboard.queryData(static_cast<uint64_t>(999999999));
  EXPECT_EQ(retrieved, nullptr);
}

TEST_F(CudaBlackboardTest, QueryNonExistentProducerName)
{
  auto & blackboard = CudaBlackboard<CudaImage>::getInstance();

  auto retrieved = blackboard.queryData("non_existent_producer");
  EXPECT_EQ(retrieved, nullptr);
}

TEST_F(CudaBlackboardTest, OverwriteExistingProducer)
{
  auto & blackboard = CudaBlackboard<CudaImage>::getInstance();
  const std::string producer_name = "test_producer_5";
  const std::size_t tickets = 2;

  // Register first data
  auto cuda_image1 = createTestCudaImage();
  uint64_t instance_id1 = blackboard.registerData(producer_name, std::move(cuda_image1), tickets);

  // Register second data with same producer name (should overwrite)
  auto cuda_image2 = createTestCudaImage();
  uint64_t instance_id2 = blackboard.registerData(producer_name, std::move(cuda_image2), tickets);

  // Instance IDs should be different
  EXPECT_NE(instance_id1, instance_id2);

  // Old instance ID should no longer work
  auto retrieved_old = blackboard.queryData(instance_id1);
  EXPECT_EQ(retrieved_old, nullptr);

  // New instance ID should work
  auto retrieved_new = blackboard.queryData(instance_id2);
  EXPECT_NE(retrieved_new, nullptr);
}

TEST_F(CudaBlackboardTest, SeparateBlackboardsForDifferentTypes)
{
  auto & image_blackboard = CudaBlackboard<CudaImage>::getInstance();
  auto & pc_blackboard = CudaBlackboard<CudaPointCloud2>::getInstance();

  // They should be different instances (different template instantiation)
  // We can't directly compare addresses due to different types,
  // but we can verify they work independently

  const std::string producer_name = "shared_producer_name";

  // Register in image blackboard
  auto cuda_image = createTestCudaImage();
  image_blackboard.registerData(producer_name, std::move(cuda_image), 1);

  // Query from pointcloud blackboard should return nullptr
  auto pc_result = pc_blackboard.queryData(producer_name);
  EXPECT_EQ(pc_result, nullptr);

  // Query from image blackboard should succeed
  auto image_result = image_blackboard.queryData(producer_name);
  EXPECT_NE(image_result, nullptr);
}

}  // namespace test
}  // namespace cuda_blackboard
