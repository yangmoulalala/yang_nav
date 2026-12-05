#pragma once

#include <Eigen/Core>
#include <string>
#include <vector>

namespace pnav_localization {

using PointList = std::vector<Eigen::Vector3f>;

/// Read binary or ASCII .pcd file (extracts finite x,y,z points; zero PCL dependency).
bool readPcdFile(const std::string& path, PointList& out_points, std::string* error = nullptr);

/// Atomic power-safe binary .pcd writer: writes .tmp -> fsync(fd) -> rename -> fsync(dir).
bool writePcdAtomic(const std::string& path, const PointList& points, std::string* error = nullptr);

/// Voxel grid centroid downsample.
PointList voxelDownsample(const PointList& points, float voxel_size_m);

}  // namespace pnav_localization
