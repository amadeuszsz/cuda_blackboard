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

#ifndef CUDA_BLACKBOARD__CUDA_BLACKBOARD_HPP_
#define CUDA_BLACKBOARD__CUDA_BLACKBOARD_HPP_

#include "cuda_blackboard/cuda_image.hpp"
#include "cuda_blackboard/cuda_pointcloud2.hpp"
#include "cuda_blackboard/visibility.hpp"

#include <memory>
#include <mutex>
#include <random>
#include <string>
#include <unordered_map>

namespace cuda_blackboard
{

/// @brief Wrapper class for data stored in the blackboard
/// @tparam T Data type (e.g., CudaImage, CudaPointCloud2)
///
/// Holds a shared pointer to the data along with metadata for tracking
/// ownership and access through the ticket system.
template <typename T>
class CudaBlackboardDataWrapper
{
public:
  /// @brief Construct a new data wrapper
  /// @param data_ptr Shared pointer to the data
  /// @param producer_name Name/signature of the data producer
  /// @param instance_id Unique identifier for this data instance
  /// @param tickets Number of allowed accesses before data is removed
  CudaBlackboardDataWrapper(
    std::shared_ptr<const T> data_ptr, const std::string & producer_name, uint64_t instance_id,
    std::size_t tickets)
  : data_ptr_(data_ptr), producer_name_(producer_name), instance_id_(instance_id), tickets_(tickets)
  {
  }

  std::shared_ptr<const T> data_ptr_;  ///< Shared pointer to the actual data
  std::string producer_name_;          ///< Name of the producer that registered this data
  uint64_t instance_id_;               ///< Unique identifier for this data instance
  std::size_t tickets_;                ///< Remaining access count before removal
};

/// @brief Thread-safe singleton blackboard for sharing CUDA data between ROS nodes
/// @tparam T Data type to store (e.g., CudaImage, CudaPointCloud2)
///
/// The CudaBlackboard enables zero-copy data sharing between nodes in the same process.
/// Data is registered with a producer name and can be queried by either the producer name
/// or a unique instance ID. A ticket system controls data lifetime - each query decrements
/// the ticket count, and data is automatically removed when tickets reach zero.
template <typename T>
class CUDA_BLACKBOARD_PUBLIC CudaBlackboard
{
public:
  using DataUniquePtrConst = std::unique_ptr<const T>;
  using DataPtrConst = std::shared_ptr<const T>;
  using CudaBlackboardDataWrapperPtr = std::shared_ptr<CudaBlackboardDataWrapper<T>>;

  /// @brief Get the singleton instance of the blackboard
  /// @return Reference to the singleton instance
  static CudaBlackboard & getInstance();

  /// @brief Register data in the blackboard
  /// @param producer_name Unique name identifying the data producer
  /// @param value Data to store (ownership is transferred)
  /// @param tickets Number of times the data can be queried before removal
  /// @return Unique instance ID for the registered data
  uint64_t registerData(
    const std::string & producer_name, std::unique_ptr<const T> value, std::size_t tickets);

  /// @brief Query data by producer name
  /// @param producer_name Name of the producer that registered the data
  /// @return Shared pointer to the data, or nullptr if not found
  std::shared_ptr<const T> queryData(const std::string & producer_name);

  /// @brief Query data by instance ID
  /// @param instance_id Unique identifier returned by registerData
  /// @return Shared pointer to the data, or nullptr if not found
  std::shared_ptr<const T> queryData(uint64_t instance_id);

  // Singleton: disable copy and move
  CudaBlackboard(const CudaBlackboard &) = delete;
  CudaBlackboard & operator=(const CudaBlackboard &) = delete;
  CudaBlackboard(CudaBlackboard &&) = delete;
  CudaBlackboard & operator=(CudaBlackboard &&) = delete;
  ~CudaBlackboard() = default;

private:
  CudaBlackboard() = default;

  std::unordered_map<std::string, CudaBlackboardDataWrapperPtr> producer_to_data_map_;
  std::unordered_map<uint64_t, CudaBlackboardDataWrapperPtr> instance_id_to_data_map_;
  std::mutex mutex_;
  std::random_device rd_;
};

}  // namespace cuda_blackboard

#endif  // CUDA_BLACKBOARD__CUDA_BLACKBOARD_HPP_
