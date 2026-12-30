#include <cmath>
#include <iostream>
#include <string>

#include "pnav_localization/lowband_matcher.hpp"
#include "pnav_localization/pcd_io.hpp"

int main(int argc, char** argv) {
  if (argc < 3) {
    std::cerr << "Usage: pnav_match_cli <prior.pcd> <source.pcd> "
                 "[hint_x hint_y hint_yaw_deg [match_z_max_m [hint_z_m]]]\n";
    return 1;
  }
  pnav_localization::LowBandMatcher matcher;
  if (argc >= 7) {
    auto mc = matcher.config();
    mc.match_z_max_m = std::stof(argv[6]);
    matcher.setConfig(mc);
  }
  std::string err;
  if (!matcher.loadPriorFile(argv[1], &err)) {
    std::cerr << "Prior load failed: " << err << "\n";
    return 2;
  }
  pnav_localization::PointList src;
  if (!pnav_localization::readPcdFile(argv[2], src, &err)) {
    std::cerr << "Source load failed: " << err << "\n";
    return 3;
  }
  double hx = 1.0, hy = 1.0, hyaw_deg = 0.0, hz = 0.05;
  if (argc >= 6) {
    hx = std::stod(argv[3]);
    hy = std::stod(argv[4]);
    hyaw_deg = std::stod(argv[5]);
  }
  if (argc >= 8) {
    hz = std::stod(argv[7]);
  }
  Eigen::Isometry3d hint = Eigen::Isometry3d::Identity();
  hint.linear() = Eigen::AngleAxisd(hyaw_deg * M_PI / 180.0, Eigen::Vector3d::UnitZ()).toRotationMatrix();
  hint.translation() = Eigen::Vector3d(hx, hy, hz);

  const auto res = matcher.matchAroundHint(src, hint, true);
  const double yaw_deg = std::atan2(res.pose_map.linear()(1, 0), res.pose_map.linear()(0, 0)) * 180.0 / M_PI;
  std::cout << "Result: " << res.summary
            << " | pose=(" << res.pose_map.translation().x() << ", "
            << res.pose_map.translation().y() << ", yaw=" << yaw_deg << " deg)\n";
  return 0;
}
