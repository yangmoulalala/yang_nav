#include "pnav_localization/pcd_io.hpp"

#include <fcntl.h>
#include <unistd.h>

#include <atomic>
#include <cerrno>
#include <cmath>
#include <cstdint>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <sstream>
#include <unordered_map>

namespace pnav_localization {
namespace {

struct VoxelKey {
  int64_t x, y, z;
  bool operator==(const VoxelKey& o) const noexcept { return x == o.x && y == o.y && z == o.z; }
};

struct VoxelKeyHash {
  size_t operator()(const VoxelKey& k) const noexcept {
    uint64_t h = static_cast<uint64_t>(k.x) * 73856093ULL ^
                 static_cast<uint64_t>(k.y) * 19349663ULL ^
                 static_cast<uint64_t>(k.z) * 83492791ULL;
    return static_cast<size_t>(h);
  }
};

}  // namespace

bool readPcdFile(const std::string& path, PointList& out_points, std::string* error) {
  out_points.clear();
  std::ifstream in(path, std::ios::binary);
  if (!in) {
    if (error) *error = "cannot open PCD file: " + path;
    return false;
  }

  std::vector<std::string> fields;
  std::vector<int> sizes;
  std::vector<char> types;
  std::vector<int> counts;
  size_t num_points = 0;
  std::string data_mode;

  std::string line;
  while (std::getline(in, line)) {
    if (!line.empty() && line.back() == '\r') line.pop_back();
    if (line.empty() || line[0] == '#') continue;
    std::istringstream iss(line);
    std::string key;
    iss >> key;
    if (key == "FIELDS") {
      std::string f;
      while (iss >> f) fields.push_back(f);
    } else if (key == "SIZE") {
      int s;
      while (iss >> s) sizes.push_back(s);
    } else if (key == "TYPE") {
      char t;
      while (iss >> t) types.push_back(t);
    } else if (key == "COUNT") {
      int c;
      while (iss >> c) counts.push_back(c);
    } else if (key == "POINTS") {
      iss >> num_points;
    } else if (key == "DATA") {
      iss >> data_mode;
      break;
    }
  }

  if (counts.empty()) counts.assign(fields.size(), 1);
  if (fields.empty() || fields.size() != sizes.size() || fields.size() != types.size() ||
      fields.size() != counts.size()) {
    if (error) *error = "malformed PCD header in " + path;
    return false;
  }

  int off_x = -1, off_y = -1, off_z = -1;
  int idx_x = -1, idx_y = -1, idx_z = -1;
  int col_x = -1, col_y = -1, col_z = -1;
  int col_cursor = 0;
  int stride = 0;
  for (size_t i = 0; i < fields.size(); ++i) {
    if (sizes[i] <= 0 || sizes[i] > 16 || counts[i] <= 0 || counts[i] > 64) {
      if (error) *error = "invalid PCD field size/count in " + path;
      return false;
    }
    if (fields[i] == "x") { off_x = stride; idx_x = static_cast<int>(i); col_x = col_cursor; }
    else if (fields[i] == "y") { off_y = stride; idx_y = static_cast<int>(i); col_y = col_cursor; }
    else if (fields[i] == "z") { off_z = stride; idx_z = static_cast<int>(i); col_z = col_cursor; }
    col_cursor += counts[i];
    const int64_t next_stride = static_cast<int64_t>(stride) + static_cast<int64_t>(sizes[i]) * counts[i];
    if (next_stride <= 0 || next_stride > 4096) {
      if (error) *error = "invalid PCD stride in " + path;
      return false;
    }
    stride = static_cast<int>(next_stride);
  }
  if (stride <= 0 || off_x < 0 || off_y < 0 || off_z < 0 ||
      off_x + 4 > stride || off_y + 4 > stride || off_z + 4 > stride) {
    if (error) *error = "PCD missing or out-of-bounds x/y/z fields: " + path;
    return false;
  }

  constexpr size_t kMaxPcdPoints = 20000000ULL;
  if (num_points > kMaxPcdPoints) {
    if (error) *error = "PCD point count exceeds safety limit in " + path;
    return false;
  }

  if (data_mode == "binary") {
    if (sizes[idx_x] != 4 || sizes[idx_y] != 4 || sizes[idx_z] != 4 ||
        types[idx_x] != 'F' || types[idx_y] != 'F' || types[idx_z] != 'F') {
      if (error) *error = "PCD binary x/y/z must be float32: " + path;
      return false;
    }
    const std::streampos data_pos = in.tellg();
    in.seekg(0, std::ios::end);
    const std::streampos end_pos = in.tellg();
    if (data_pos < 0 || end_pos < data_pos) {
      if (error) *error = "invalid PCD binary stream bounds: " + path;
      return false;
    }
    in.seekg(data_pos, std::ios::beg);
    const size_t avail_bytes = static_cast<size_t>(end_pos - data_pos);
    const size_t max_pts_in_file = avail_bytes / static_cast<size_t>(stride);
    const size_t pts_to_read = std::min(num_points, max_pts_in_file);
    if (pts_to_read == 0) {
      if (error) *error = "PCD binary payload empty or truncated: " + path;
      return false;
    }
    out_points.reserve(pts_to_read);
    std::vector<uint8_t> buf(pts_to_read * static_cast<size_t>(stride));
    in.read(reinterpret_cast<char*>(buf.data()), static_cast<std::streamsize>(buf.size()));
    const size_t read_pts = static_cast<size_t>(in.gcount()) / static_cast<size_t>(stride);
    for (size_t i = 0; i < read_pts; ++i) {
      const uint8_t* ptr = buf.data() + i * static_cast<size_t>(stride);
      float x = 0.f, y = 0.f, z = 0.f;
      std::memcpy(&x, ptr + off_x, sizeof(float));
      std::memcpy(&y, ptr + off_y, sizeof(float));
      std::memcpy(&z, ptr + off_z, sizeof(float));
      if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
        out_points.emplace_back(x, y, z);
      }
    }
    return true;
  }
  if (data_mode == "ascii") {
    out_points.reserve(std::min(num_points, static_cast<size_t>(2000000ULL)));
    while (std::getline(in, line)) {
      if (line.empty()) continue;
      std::istringstream iss(line);
      std::vector<float> vals;
      float v;
      while (iss >> v) vals.push_back(v);
      const int need = std::max({col_x, col_y, col_z});
      if (static_cast<int>(vals.size()) > need) {
        const float x = vals[col_x], y = vals[col_y], z = vals[col_z];
        if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
          out_points.emplace_back(x, y, z);
        }
      }
    }
    return true;
  }

  if (error) *error = "unsupported PCD DATA mode '" + data_mode + "' in " + path;
  return false;
}

bool writePcdAtomic(const std::string& path, const PointList& points, std::string* error) {
  namespace fs = std::filesystem;
  const fs::path dst(path);
  std::error_code ec;
  if (dst.has_parent_path()) {
    fs::create_directories(dst.parent_path(), ec);
    if (ec) {
      if (error) *error = "failed to create dir for " + path + ": " + ec.message();
      return false;
    }
  }
  static std::atomic<uint64_t> tmp_seq{0};
  const fs::path tmp = dst.string() + ".tmp." + std::to_string(::getpid()) + "." +
                       std::to_string(tmp_seq.fetch_add(1, std::memory_order_relaxed));

  std::ostringstream hdr;
  hdr << "# .PCD v0.7\nVERSION 0.7\nFIELDS x y z intensity\nSIZE 4 4 4 4\nTYPE F F F F\n"
      << "COUNT 1 1 1 1\nWIDTH " << points.size() << "\nHEIGHT 1\nVIEWPOINT 0 0 0 1 0 0 0\n"
      << "POINTS " << points.size() << "\nDATA binary\n";
  const std::string hdr_str = hdr.str();

  int fd = ::open(tmp.c_str(), O_WRONLY | O_CREAT | O_TRUNC, 0644);
  if (fd < 0) {
    if (error) *error = "open failed for " + tmp.string();
    return false;
  }

  auto write_all = [fd](const void* data, size_t bytes) -> bool {
    const uint8_t* p = static_cast<const uint8_t*>(data);
    size_t left = bytes;
    while (left > 0) {
      ssize_t n = ::write(fd, p, left);
      if (n < 0) {
        if (errno == EINTR) continue;
        return false;
      }
      if (n == 0) return false;
      p += n;
      left -= static_cast<size_t>(n);
    }
    return true;
  };

  std::vector<float> payload(points.size() * 4);
  for (size_t i = 0; i < points.size(); ++i) {
    payload[i * 4 + 0] = points[i].x();
    payload[i * 4 + 1] = points[i].y();
    payload[i * 4 + 2] = points[i].z();
    payload[i * 4 + 3] = 1.0f;
  }

  bool ok = write_all(hdr_str.data(), hdr_str.size()) &&
            write_all(payload.data(), payload.size() * sizeof(float)) &&
            (::fsync(fd) == 0);
  ::close(fd);
  if (!ok) {
    ::unlink(tmp.c_str());
    if (error) *error = "write/fsync failed for " + tmp.string();
    return false;
  }

  if (::rename(tmp.c_str(), dst.c_str()) != 0) {
    ::unlink(tmp.c_str());
    if (error) *error = "atomic rename failed for " + path;
    return false;
  }

  // Sync parent directory entry for power-loss durability.
  const fs::path dir = dst.has_parent_path() ? dst.parent_path() : fs::path(".");
  int dfd = ::open(dir.c_str(), O_RDONLY | O_DIRECTORY);
  if (dfd >= 0) {
    ::fsync(dfd);
    ::close(dfd);
  }
  return true;
}

PointList voxelDownsample(const PointList& points, float voxel_size_m) {
  if (points.empty() || voxel_size_m <= 1e-5f) return points;
  const float inv = 1.0f / voxel_size_m;
  struct Accum { Eigen::Vector3f sum{0.f, 0.f, 0.f}; int count = 0; };
  std::unordered_map<VoxelKey, Accum, VoxelKeyHash> grid;
  grid.reserve(points.size() / 2 + 16);
  for (const auto& p : points) {
    if (!p.allFinite()) continue;
    const VoxelKey k{
        static_cast<int64_t>(std::floor(p.x() * inv)),
        static_cast<int64_t>(std::floor(p.y() * inv)),
        static_cast<int64_t>(std::floor(p.z() * inv))};
    auto& a = grid[k];
    a.sum += p;
    a.count += 1;
  }
  PointList out;
  out.reserve(grid.size());
  for (const auto& kv : grid) {
    out.push_back(kv.second.sum / static_cast<float>(kv.second.count));
  }
  return out;
}

}  // namespace pnav_localization
