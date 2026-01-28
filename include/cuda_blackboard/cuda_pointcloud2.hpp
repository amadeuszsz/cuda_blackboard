
#pragma once

#include "cuda_blackboard/cuda_unique_ptr.hpp"

#include <sensor_msgs/msg/point_cloud2.hpp>

#include <cstdint>
#include <memory>

namespace cuda_blackboard
{

class CudaPointCloud2 : public sensor_msgs::msg::PointCloud2
{
public:
  using ros_type = sensor_msgs::msg::PointCloud2;
  using SharedPtr = std::shared_ptr<CudaPointCloud2>;
  using ConstSharedPtr = std::shared_ptr<CudaPointCloud2 const>;

  template <typename Deleter = std::default_delete<CudaPointCloud2>>
  using UniquePtrWithDeleter = std::unique_ptr<CudaPointCloud2, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template <typename Deleter = std::default_delete<CudaPointCloud2>>
  using ConstUniquePtrWithDeleter = std::unique_ptr<CudaPointCloud2 const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  CudaPointCloud2();
  CudaPointCloud2(const CudaPointCloud2 & pointcloud);  // This is needed for ROS compliance
  CudaPointCloud2 & operator=(const CudaPointCloud2 &) = delete;

  CudaPointCloud2(CudaPointCloud2 && pointcloud) noexcept;
  CudaPointCloud2 & operator=(CudaPointCloud2 &&) noexcept;
  explicit CudaPointCloud2(const sensor_msgs::msg::PointCloud2 & source);

  ~CudaPointCloud2();

  /// @brief Get raw pointer to device memory
  /// @return Pointer to CUDA device memory, or nullptr if not allocated
  void * get_device_ptr() const { return data.get(); }

  /// @brief Get size of the point cloud data in bytes
  /// @return Size of point cloud data (height * width * point_step)
  std::size_t get_data_size() const { return height * width * point_step; }

  CudaUniquePtr<std::uint8_t[]> data;
};

}  // namespace cuda_blackboard
