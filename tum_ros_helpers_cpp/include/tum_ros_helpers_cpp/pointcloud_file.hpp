// Copyright 2025 Maximilian Leitenstern
#pragma once

#include <filesystem>  // NOLINT
#include <fstream>
#include <stdexcept>
#include <string>

#include <sensor_msgs/msg/point_cloud2.hpp>
#include <tum_map_msgs/msg/point_cloud_file.hpp>

namespace tam::ros
{
/**
 * @brief Write a PointCloud2 message to a binary file and return a PointCloudFile message.
 * @param cloud The PointCloud2 message to write.
 * @param file_path The file path to write the binary data to (e.g. in /dev/shm).
 * @return A PointCloudFile message containing the metadata and file path.
 * @throws std::runtime_error if the file cannot be opened for writing.
 */
inline tum_map_msgs::msg::PointCloudFile write_pointcloud_file(
  const sensor_msgs::msg::PointCloud2 & cloud, const std::string & file_path)
{
  std::ofstream ofs(file_path, std::ios::binary);
  if (!ofs) {
    throw std::runtime_error("Failed to open file for writing: " + file_path);
  }
  ofs.write(reinterpret_cast<const char *>(cloud.data.data()), cloud.data.size());

  tum_map_msgs::msg::PointCloudFile msg;
  msg.header = cloud.header;
  msg.fields = cloud.fields;
  msg.width = cloud.width;
  msg.is_bigendian = cloud.is_bigendian;
  msg.point_step = cloud.point_step;
  msg.file_path = file_path;
  return msg;
}

/**
 * @brief Read a PointCloudFile message from disk and reconstruct a PointCloud2 message.
 * @param msg The PointCloudFile message containing metadata and the file path.
 * @return A fully populated PointCloud2 message with unorganized point data.
 * @throws std::runtime_error if the file cannot be opened for reading.
 */
inline sensor_msgs::msg::PointCloud2 read_pointcloud_file(
  const tum_map_msgs::msg::PointCloudFile & msg)
{
  std::ifstream ifs(msg.file_path, std::ios::binary | std::ios::ate);
  if (!ifs) {
    throw std::runtime_error("Failed to open file for reading: " + msg.file_path);
  }
  const auto file_size = ifs.tellg();
  ifs.seekg(0, std::ios::beg);

  sensor_msgs::msg::PointCloud2 cloud;
  cloud.header = msg.header;
  cloud.fields = msg.fields;
  cloud.width = msg.width;
  cloud.height = 1;
  cloud.is_bigendian = msg.is_bigendian;
  cloud.point_step = msg.point_step;
  cloud.row_step = msg.point_step * msg.width;
  cloud.is_dense = true;
  cloud.data.resize(file_size);
  ifs.read(reinterpret_cast<char *>(cloud.data.data()), file_size);
  return cloud;
}
/**
 * @brief Remove the binary file referenced by a PointCloudFile message, if it exists.
 * @param msg The PointCloudFile message whose file_path should be removed.
 * @return True if the file was removed, false if it did not exist.
 */
inline bool remove_pointcloud_file(const tum_map_msgs::msg::PointCloudFile & msg)
{
  if (!std::filesystem::exists(msg.file_path)) {
    return false;
  }
  return std::filesystem::remove(msg.file_path);
}
}  // namespace tam::ros
