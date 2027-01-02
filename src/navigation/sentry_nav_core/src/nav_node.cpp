#include "sentry_nav_core/nav_node.hpp"

#include <fcntl.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <iomanip>
#include <limits>
#include <rclcpp_components/register_node_macro.hpp>
#include <sstream>

namespace sentry_nav_core {

namespace {
bool extractJsonDouble(const std::string& js, const std::string& key, double& val) {
  const std::string pat = "\"" + key + "\"";
  auto pos = js.find(pat);
  if (pos == std::string::npos) return false;
  pos = js.find(':', pos + pat.size());
  if (pos == std::string::npos) return false;
  try {
    val = std::stod(js.substr(pos + 1));
    return std::isfinite(val);
  } catch (...) {
    return false;
  }
}

bool extractJsonBool(const std::string& js, const std::string& key, bool& val) {
  const std::string pat = "\"" + key + "\"";
  auto pos = js.find(pat);
  if (pos == std::string::npos) return false;
  pos = js.find(':', pos + pat.size());
  if (pos == std::string::npos) return false;
  auto sub = js.substr(pos + 1, 12);
  if (sub.find("true") != std::string::npos) { val = true; return true; }
  if (sub.find("false") != std::string::npos) { val = false; return true; }
  return false;
}

bool extractJsonString(const std::string& js, const std::string& key, std::string& val) {
  const std::string pat = "\"" + key + "\"";
  auto pos = js.find(pat);
  if (pos == std::string::npos) return false;
  pos = js.find(':', pos + pat.size());
  if (pos == std::string::npos) return false;
  auto q1 = js.find('"', pos + 1);
  if (q1 == std::string::npos) return false;
  auto q2 = js.find('"', q1 + 1);
  if (q2 == std::string::npos) return false;
  val = js.substr(q1 + 1, q2 - q1 - 1);
  return true;
}

Eigen::Isometry3d isoFromTf(const geometry_msgs::msg::TransformStamped& tf) {
  Eigen::Isometry3d T = Eigen::Isometry3d::Identity();
  T.translation() = Eigen::Vector3d(tf.transform.translation.x, tf.transform.translation.y,
                                    tf.transform.translation.z);
  Eigen::Quaterniond q(tf.transform.rotation.w, tf.transform.rotation.x,
                       tf.transform.rotation.y, tf.transform.rotation.z);
  if (q.norm() > 1e-6) T.linear() = q.normalized().toRotationMatrix();
  return T;
}

inline double stampToSec(const builtin_interfaces::msg::Time& st) {
  if (st.sec < 0) return -1.0;
  if (st.sec == 0 && st.nanosec == 0) return 0.0;
  return static_cast<double>(st.sec) + static_cast<double>(st.nanosec) * 1e-9;
}

struct ExtrapolationVel {
  bool valid = false;
  Eigen::Vector3d linear_vel = Eigen::Vector3d::Zero();
  Eigen::Vector3d ang_axis = Eigen::Vector3d::UnitZ();
  double ang_rate_radps = 0.0;
};

ExtrapolationVel computeTailVelocity(const std::vector<OdomPoseSample>& samples) {
  ExtrapolationVel vel;
  if (samples.size() < 2) return vel;
  const auto& last = samples.back();
  int anchor = -1;
  for (int i = static_cast<int>(samples.size()) - 1; i >= 1; --i) {
    if (samples[static_cast<size_t>(i)].discontinuous_from_prev) break;
    const double dt = last.stamp_s - samples[static_cast<size_t>(i - 1)].stamp_s;
    if (dt > 0.060) break;
    if (dt >= 0.008) {
      anchor = i - 1;
      break;
    }
    if (dt >= 0.001) {
      anchor = i - 1;
    }
  }
  if (anchor < 0) return vel;

  const auto& base = samples[static_cast<size_t>(anchor)];
  const double dt = last.stamp_s - base.stamp_s;
  if (!(dt >= 0.001 && dt <= 0.060)) return vel;

  const Eigen::Vector3d v = (last.translation - base.translation) / dt;
  Eigen::Quaterniond dq = base.rotation.inverse() * last.rotation;
  if (dq.w() < 0.0) dq.coeffs() = -dq.coeffs();
  dq.normalize();
  const Eigen::AngleAxisd aa(dq);
  const double omega = aa.angle() / dt;
  if (!v.allFinite() || !std::isfinite(omega) || v.norm() > 8.0 || std::abs(omega) > 12.0) {
    return vel;
  }
  vel.valid = true;
  vel.linear_vel = v;
  vel.ang_axis = aa.axis().allFinite() ? aa.axis() : Eigen::Vector3d::UnitZ();
  vel.ang_rate_radps = omega;
  return vel;
}

struct PointTimeField {
  int offset = -1;
  uint8_t datatype = 0;
  double scale_to_s = 0.0;  // 0.0 => infer unit (s / ms / us / ns) from float values
  int priority = 0;
};

size_t pointFieldByteSize(uint8_t datatype) {
  switch (datatype) {
    case sensor_msgs::msg::PointField::INT32:
    case sensor_msgs::msg::PointField::UINT32:
    case sensor_msgs::msg::PointField::FLOAT32:
      return 4;
    case sensor_msgs::msg::PointField::FLOAT64:
      return 8;
    default:
      return 0;
  }
}

double readPointTimeRaw(const uint8_t* pt_ptr, int offset, uint8_t datatype) {
  switch (datatype) {
    case sensor_msgs::msg::PointField::UINT32: {
      uint32_t v = 0;
      std::memcpy(&v, pt_ptr + offset, sizeof(uint32_t));
      return static_cast<double>(v);
    }
    case sensor_msgs::msg::PointField::INT32: {
      int32_t v = 0;
      std::memcpy(&v, pt_ptr + offset, sizeof(int32_t));
      return static_cast<double>(v);
    }
    case sensor_msgs::msg::PointField::FLOAT32: {
      float v = 0.f;
      std::memcpy(&v, pt_ptr + offset, sizeof(float));
      return static_cast<double>(v);
    }
    case sensor_msgs::msg::PointField::FLOAT64: {
      double v = 0.0;
      std::memcpy(&v, pt_ptr + offset, sizeof(double));
      return v;
    }
    default:
      return std::numeric_limits<double>::quiet_NaN();
  }
}

double inferFloatTimeScaleToSeconds(const uint8_t* data, size_t n, size_t point_step,
                                    int offset, uint8_t datatype) {
  std::vector<double> mags;
  mags.reserve(128);
  const size_t stride = std::max<size_t>(1, n / 128);
  for (size_t i = 0; i < n && mags.size() < 128; i += stride) {
    const double v = readPointTimeRaw(data + i * point_step, offset, datatype);
    if (std::isfinite(v)) {
      const double av = std::abs(v);
      if (av > 1e-9 && av < 1e11) {
        mags.push_back(av);
      }
    }
  }
  if (mags.empty()) return 1.0;
  const size_t mid = mags.size() / 2;
  std::nth_element(mags.begin(), mags.begin() + static_cast<std::ptrdiff_t>(mid), mags.end());
  const double med = mags[mid];
  if (med > 5e5) return 1e-9;   // nanoseconds (0.5ms..250ms => 5e5..2.5e8)
  if (med > 500.0) return 1e-6; // microseconds (0.5ms..250ms => 500..2.5e5)
  if (med > 1.0) return 1e-3;   // milliseconds (1ms..250ms => 1..250)
  return 1.0;                   // seconds
}
}  // namespace

size_t OdomPoseHistory::lowerBoundLocked(double t_s) const {
  size_t lo = 0;
  size_t hi = count_;
  while (lo < hi) {
    const size_t mid = lo + (hi - lo) / 2;
    if (atLocked(mid).stamp_s < t_s) {
      lo = mid + 1;
    } else {
      hi = mid;
    }
  }
  return lo;
}

void OdomPoseHistory::push(double stamp_s, const Eigen::Isometry3d& T_odom_gimbal, uint64_t odom_epoch) {
  if (!std::isfinite(stamp_s) || stamp_s <= 0.0) return;
  if (!T_odom_gimbal.translation().allFinite() || !T_odom_gimbal.linear().allFinite()) return;
  Eigen::Quaterniond q(T_odom_gimbal.linear());
  if (!q.coeffs().allFinite() || q.norm() <= 1e-6) return;
  q.normalize();

  std::lock_guard<std::mutex> lk(mtx_);
  if (count_ == 0) {
    head_ = 0;
    count_ = 1;
    ring_[0] = OdomPoseSample{stamp_s, T_odom_gimbal.translation(), q, odom_epoch, false};
    return;
  }

  auto& back = atLocked(count_ - 1);
  if (stamp_s < back.stamp_s - kClockRollbackResetS) {
    // Clock rewound (e.g. bag --loop or simulator reset): clear stale future history cleanly.
    head_ = 0;
    count_ = 1;
    ring_[0] = OdomPoseSample{stamp_s, T_odom_gimbal.translation(), q, odom_epoch, false};
    return;
  }
  if (stamp_s < back.stamp_s) {
    // Ignore slightly out-of-order older sample to maintain strict monotonic order for binary search.
    return;
  }

  const double dt = stamp_s - back.stamp_s;
  const double d_trans = (T_odom_gimbal.translation() - back.translation).norm();
  const double d_rot = back.rotation.angularDistance(q);
  const bool disc = (odom_epoch != back.odom_epoch) ||
                    (dt > kMaxContinuousGapS) ||
                    (d_trans > std::max(0.35, 8.0 * dt)) ||
                    (d_rot > std::max(0.40, 12.0 * dt));

  if (dt < 1e-5) {
    // Coalesce burst/duplicate timestamp in place while preserving any discontinuity flag.
    back.stamp_s = stamp_s;
    back.translation = T_odom_gimbal.translation();
    back.rotation = q;
    back.odom_epoch = odom_epoch;
    back.discontinuous_from_prev = back.discontinuous_from_prev || disc;
    return;
  }

  const OdomPoseSample sample{stamp_s, T_odom_gimbal.translation(), q, odom_epoch, disc};
  if (count_ < kCapacity) {
    atLocked(count_) = sample;
    ++count_;
  } else {
    ring_[head_] = sample;
    head_ = (head_ + 1) % kCapacity;
    ring_[head_].discontinuous_from_prev = false;
  }
}

void OdomPoseHistory::clear() {
  std::lock_guard<std::mutex> lk(mtx_);
  head_ = 0;
  count_ = 0;
}

size_t OdomPoseHistory::size() const {
  std::lock_guard<std::mutex> lk(mtx_);
  return count_;
}

OdomPoseHistory::WindowSnapshot OdomPoseHistory::extractWindow(double t_start_s, double t_end_s) const {
  WindowSnapshot snap;
  if (!std::isfinite(t_start_s) || !std::isfinite(t_end_s)) return snap;
  if (t_start_s > t_end_s) std::swap(t_start_s, t_end_s);

  std::lock_guard<std::mutex> lk(mtx_);
  if (count_ == 0) return snap;

  snap.history_min_s = atLocked(0).stamp_s;
  snap.history_max_s = atLocked(count_ - 1).stamp_s;

  const size_t lo_ge = lowerBoundLocked(t_start_s);
  size_t left_idx = 0;
  if (lo_ge == 0) {
    left_idx = 0;
  } else if (lo_ge < count_ && atLocked(lo_ge).stamp_s <= t_start_s + 1e-9) {
    left_idx = lo_ge;
  } else {
    left_idx = lo_ge - 1;
  }

  const size_t hi_ge = lowerBoundLocked(t_end_s);
  const size_t right_idx = (hi_ge < count_) ? hi_ge : (count_ - 1);
  if (left_idx > right_idx) left_idx = right_idx;

  for (size_t i = left_idx + 1; i <= right_idx; ++i) {
    if (atLocked(i).discontinuous_from_prev) {
      snap.has_mid_window_discontinuity = true;
      break;
    }
  }

  // When scan end slightly exceeds history tail, pull a minimal <=25ms continuous prefix
  // (never crossing a discontinuity) so tail velocity extrapolation has a smooth >=8ms baseline.
  size_t copy_begin = left_idx;
  if (!snap.has_mid_window_discontinuity && right_idx == count_ - 1 && t_end_s > snap.history_max_s) {
    while (copy_begin > 0 && !atLocked(copy_begin).discontinuous_from_prev &&
           (snap.history_max_s - atLocked(copy_begin).stamp_s) < 0.025) {
      --copy_begin;
    }
  }

  snap.samples.reserve(right_idx - copy_begin + 1);
  for (size_t i = copy_begin; i <= right_idx; ++i) {
    snap.samples.push_back(atLocked(i));
  }
  if (!snap.samples.empty()) {
    snap.samples.front().discontinuous_from_prev = false;
  }
  return snap;
}

double OdomPoseHistory::WindowSnapshot::maxReachableTime() const {
  if (samples.empty()) return 0.0;
  const ExtrapolationVel vel = computeTailVelocity(samples);
  return samples.back().stamp_s + (vel.valid ? OdomPoseHistory::kMaxExtrapolateS : 0.0);
}

bool OdomPoseHistory::WindowSnapshot::samplePose(double t_s, Eigen::Isometry3d& T_out) const {
  if (samples.empty() || !std::isfinite(t_s)) return false;
  if (t_s <= samples.front().stamp_s) {
    T_out = samples.front().toIsometry();
    return true;
  }
  if (t_s >= samples.back().stamp_s) {
    const double dt_ext = t_s - samples.back().stamp_s;
    if (dt_ext <= 1e-9) {
      T_out = samples.back().toIsometry();
      return true;
    }
    const ExtrapolationVel vel = computeTailVelocity(samples);
    if (!vel.valid) {
      T_out = samples.back().toIsometry();
      return true;
    }
    const double clamped_ext = std::min(dt_ext, OdomPoseHistory::kMaxExtrapolateS);
    const auto& last = samples.back();
    T_out = Eigen::Isometry3d::Identity();
    T_out.translation() = last.translation + vel.linear_vel * clamped_ext;
    const Eigen::Quaterniond q_ext =
        (last.rotation * Eigen::Quaterniond(Eigen::AngleAxisd(vel.ang_rate_radps * clamped_ext, vel.ang_axis)))
            .normalized();
    T_out.linear() = q_ext.toRotationMatrix();
    return true;
  }

  auto it = std::lower_bound(samples.begin(), samples.end(), t_s,
                             [](const OdomPoseSample& s, double t) { return s.stamp_s < t; });
  if (it == samples.begin()) {
    T_out = samples.front().toIsometry();
    return true;
  }
  const auto& s1 = *it;
  const auto& s0 = *(it - 1);
  if (s1.discontinuous_from_prev) {
    T_out = ((t_s - s0.stamp_s) <= (s1.stamp_s - t_s)) ? s0.toIsometry() : s1.toIsometry();
    return true;
  }
  const double dt = s1.stamp_s - s0.stamp_s;
  const double alpha = (dt > 1e-9) ? std::clamp((t_s - s0.stamp_s) / dt, 0.0, 1.0) : 1.0;
  T_out = Eigen::Isometry3d::Identity();
  T_out.translation() = (1.0 - alpha) * s0.translation + alpha * s1.translation;
  T_out.linear() = s0.rotation.slerp(alpha, s1.rotation).normalized().toRotationMatrix();
  return true;
}

bool OdomPoseHistory::lookupPose(double t_s, Eigen::Isometry3d& T_out) const {
  const WindowSnapshot win = extractWindow(t_s, t_s);
  if (win.empty() || win.has_mid_window_discontinuity) return false;
  if (t_s < win.history_min_s - 0.005 || t_s > win.maxReachableTime() + 1e-9) return false;
  return win.samplePose(t_s, T_out);
}

DeskewResult deskewPointCloud2ToGimbal(const sensor_msgs::msg::PointCloud2& msg,
                                       const Eigen::Isometry3d& T_gimbal_cloud,
                                       const OdomPoseHistory& odom_history,
                                       const Eigen::Isometry3d& T_odom_gimbal_fallback,
                                       bool has_fallback_pose) {
  DeskewResult res;
  res.T_odom_gimbal_ref = T_odom_gimbal_fallback;
  res.has_ref_pose = has_fallback_pose;

  int ox = -1, oy = -1, oz = -1;
  PointTimeField tf_info;
  for (const auto& f : msg.fields) {
    if (f.datatype == sensor_msgs::msg::PointField::FLOAT32) {
      if (f.name == "x") ox = static_cast<int>(f.offset);
      else if (f.name == "y") oy = static_cast<int>(f.offset);
      else if (f.name == "z") oz = static_cast<int>(f.offset);
    }
    const size_t fsize = pointFieldByteSize(f.datatype);
    if (fsize == 0 || f.count == 0 || static_cast<size_t>(f.offset) + fsize > msg.point_step) {
      continue;
    }
    int prio = 0;
    double scale = 0.0;
    if (f.name == "offset_time") {
      prio = 3;
      if (f.datatype == sensor_msgs::msg::PointField::UINT32 ||
          f.datatype == sensor_msgs::msg::PointField::INT32) {
        scale = 1e-9;
      }
    } else if (f.name == "time") {
      prio = 2;
      if (f.datatype == sensor_msgs::msg::PointField::FLOAT32 ||
          f.datatype == sensor_msgs::msg::PointField::FLOAT64) {
        scale = 1.0;
      } else {
        scale = 1e-9;
      }
    } else if (f.name == "t") {
      prio = 1;
      if (f.datatype == sensor_msgs::msg::PointField::UINT32 ||
          f.datatype == sensor_msgs::msg::PointField::INT32) {
        scale = 1e-9;
      }
    }
    if (prio > tf_info.priority) {
      tf_info = PointTimeField{static_cast<int>(f.offset), f.datatype, scale, prio};
    }
  }

  if (ox < 0 || oy < 0 || oz < 0 || msg.point_step == 0) return res;
  if (static_cast<size_t>(ox) + sizeof(float) > msg.point_step ||
      static_cast<size_t>(oy) + sizeof(float) > msg.point_step ||
      static_cast<size_t>(oz) + sizeof(float) > msg.point_step) {
    return res;
  }

  const size_t n_pts_cap = msg.data.size() / msg.point_step;
  const size_t n = std::min(static_cast<size_t>(msg.width) * static_cast<size_t>(msg.height), n_pts_cap);
  if (n == 0) return res;

  const Eigen::Isometry3d T_gc =
      (T_gimbal_cloud.translation().allFinite() && T_gimbal_cloud.linear().allFinite())
          ? T_gimbal_cloud
          : Eigen::Isometry3d::Identity();
  const Eigen::Matrix3f R_rigid = T_gc.linear().cast<float>();
  const Eigen::Vector3f t_rigid = T_gc.translation().cast<float>();
  const uint8_t* data = msg.data.data();
  const size_t step = msg.point_step;
  const double stamp_s = stampToSec(msg.header.stamp);
  res.t_ref_s = stamp_s;

  auto runRigidFallback = [&](DeskewStatus reason,
                              const Eigen::Isometry3d* override_pose = nullptr) -> DeskewResult {
    auto pts = std::make_shared<std::vector<Eigen::Vector3f>>();
    pts->reserve(n);
    for (size_t i = 0; i < n; ++i) {
      const uint8_t* p = data + i * step;
      float x = 0.f, y = 0.f, z = 0.f;
      std::memcpy(&x, p + ox, sizeof(float));
      std::memcpy(&y, p + oy, sizeof(float));
      std::memcpy(&z, p + oz, sizeof(float));
      if (std::isfinite(x) && std::isfinite(y) && std::isfinite(z)) {
        pts->emplace_back(R_rigid * Eigen::Vector3f(x, y, z) + t_rigid);
      }
    }
    res.points_in_gimbal = std::move(pts);
    res.status = reason;
    if (override_pose != nullptr) {
      res.T_odom_gimbal_ref = *override_pose;
      res.has_ref_pose = true;
    } else if (!res.has_ref_pose && stamp_s > 0.0) {
      Eigen::Isometry3d T_hist = Eigen::Isometry3d::Identity();
      if (odom_history.lookupPose(stamp_s, T_hist)) {
        res.T_odom_gimbal_ref = T_hist;
        res.has_ref_pose = true;
      }
    }
    return res;
  };

  if (tf_info.offset < 0) {
    return runRigidFallback(DeskewStatus::RIGID_NO_TIME_FIELD);
  }
  if (!(stamp_s > 0.0)) {
    return runRigidFallback(DeskewStatus::RIGID_NO_ODOM_COVERAGE);
  }

  const double scale_to_s = (tf_info.scale_to_s > 0.0)
                                ? tf_info.scale_to_s
                                : inferFloatTimeScaleToSeconds(data, n, step, tf_info.offset, tf_info.datatype);

  // Pass 1: find in-range per-point offset span [-0.25s, +0.25s]
  constexpr double kMaxValidOffsetAbsS = 0.25;
  double ot_min = std::numeric_limits<double>::infinity();
  double ot_max = -std::numeric_limits<double>::infinity();
  size_t valid_time_count = 0;
  for (size_t i = 0; i < n; ++i) {
    const double ot_s = readPointTimeRaw(data + i * step, tf_info.offset, tf_info.datatype) * scale_to_s;
    if (std::isfinite(ot_s) && ot_s >= -kMaxValidOffsetAbsS && ot_s <= kMaxValidOffsetAbsS) {
      if (ot_s < ot_min) ot_min = ot_s;
      if (ot_s > ot_max) ot_max = ot_s;
      ++valid_time_count;
    }
  }
  if (valid_time_count == 0) {
    return runRigidFallback(DeskewStatus::RIGID_BAD_OFFSETS);
  }
  const double span_s = ot_max - ot_min;
  if (span_s < 1e-4) {
    return runRigidFallback(DeskewStatus::RIGID_ZERO_SPAN);
  }
  if (span_s > kMaxValidOffsetAbsS + 1e-6) {
    return runRigidFallback(DeskewStatus::RIGID_BAD_OFFSETS);
  }

  const double t_start = stamp_s + ot_min;
  const double t_end = stamp_s + ot_max;

  const OdomPoseHistory::WindowSnapshot win = odom_history.extractWindow(t_start, t_end);
  if (win.empty() || win.samples.size() < 2) {
    return runRigidFallback(DeskewStatus::RIGID_NO_ODOM_COVERAGE);
  }
  // Reject cross-clock-domain mismatch (> 1.0s) or completely stale/disjoint odom buffer
  constexpr double kMaxClockMismatchS = 1.0;
  const double t_max_reachable = win.maxReachableTime();
  if (std::abs(stamp_s - win.history_max_s) > kMaxClockMismatchS ||
      t_end < win.history_min_s - OdomPoseHistory::kMaxExtrapolateS ||
      t_start > t_max_reachable) {
    return runRigidFallback(DeskewStatus::RIGID_NO_ODOM_COVERAGE);
  }
  if (win.has_mid_window_discontinuity) {
    // Never interpolate across a ZLIO odom_epoch reset or kinematic discontinuity!
    if (!has_fallback_pose) {
      const Eigen::Isometry3d T_post = win.samples.back().toIsometry();
      return runRigidFallback(DeskewStatus::RIGID_EPOCH_JUMP, &T_post);
    }
    return runRigidFallback(DeskewStatus::RIGID_EPOCH_JUMP);
  }

  // Reference time = scan end (clamped to continuous reachable odom range): zero smear + ~100ms lower latency!
  const double t_ref = std::clamp(t_end, win.history_min_s, t_max_reachable);
  Eigen::Isometry3d T_og_ref = Eigen::Isometry3d::Identity();
  if (!win.samplePose(t_ref, T_og_ref)) {
    return runRigidFallback(DeskewStatus::RIGID_NO_ODOM_COVERAGE);
  }
  const Eigen::Isometry3d T_ref_odom = T_og_ref.inverse();

  // Pass 2: 1ms-bucketed exact SE(3) deskew:
  //   p_g(t_ref) = T_odom_gimbal(t_ref)^{-1} * T_odom_gimbal(t_bin) * T_gimbal_cloud * p_cloud
  struct BinTransform {
    Eigen::Matrix3f R = Eigen::Matrix3f::Identity();
    Eigen::Vector3f t = Eigen::Vector3f::Zero();
  };
  constexpr size_t kMaxBins = 256;
  constexpr size_t kRefBin = kMaxBins;
  std::array<BinTransform, kMaxBins + 1> bins{};
  std::array<uint8_t, kMaxBins + 1> bin_valid{};
  bins[kRefBin] = BinTransform{R_rigid, t_rigid};
  bin_valid[kRefBin] = 1;

  size_t occupied_bins = 0;
  size_t clamped_offsets = 0;
  auto pts = std::make_shared<std::vector<Eigen::Vector3f>>();
  pts->reserve(n);

  for (size_t i = 0; i < n; ++i) {
    const uint8_t* p = data + i * step;
    float x = 0.f, y = 0.f, z = 0.f;
    std::memcpy(&x, p + ox, sizeof(float));
    std::memcpy(&y, p + oy, sizeof(float));
    std::memcpy(&z, p + oz, sizeof(float));
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(z)) continue;

    const double ot_s = readPointTimeRaw(p, tf_info.offset, tf_info.datatype) * scale_to_s;
    size_t bin_idx = kRefBin;
    if (std::isfinite(ot_s)) {
      double ot_clamped = ot_s;
      if (ot_s < ot_min) {
        ot_clamped = ot_min;
        ++clamped_offsets;
      } else if (ot_s > ot_max) {
        ot_clamped = ot_max;
        ++clamped_offsets;
      }
      const long long b_raw = std::llround((ot_clamped - ot_min) * 1000.0);
      bin_idx = static_cast<size_t>(std::clamp<long long>(b_raw, 0, static_cast<long long>(kMaxBins - 1)));
    } else {
      ++clamped_offsets;
    }

    if (!bin_valid[bin_idx]) {
      const double t_bin = std::clamp(t_start + static_cast<double>(bin_idx) * 0.001, t_start, t_end);
      Eigen::Isometry3d T_og_bin = T_og_ref;
      win.samplePose(t_bin, T_og_bin);
      const Eigen::Isometry3d T_eff = T_ref_odom * T_og_bin * T_gc;
      bins[bin_idx].R = T_eff.linear().cast<float>();
      bins[bin_idx].t = T_eff.translation().cast<float>();
      bin_valid[bin_idx] = 1;
      ++occupied_bins;
    }

    const auto& tf = bins[bin_idx];
    pts->emplace_back(tf.R * Eigen::Vector3f(x, y, z) + tf.t);
  }

  res.points_in_gimbal = std::move(pts);
  res.T_odom_gimbal_ref = T_og_ref;
  res.t_ref_s = t_ref;
  res.has_ref_pose = true;
  res.status = DeskewStatus::DESKEWED;
  res.occupied_bins = occupied_bins;
  res.clamped_offset_count = clamped_offsets;
  return res;
}

void AsyncBlackboxWriter::start(const std::string& jsonl_path, double fsync_period_s) {
  if (jsonl_path.empty() || running_.exchange(true)) return;
  path_ = jsonl_path;
  fsync_period_s_ = std::max(0.2, fsync_period_s);
  thread_ = std::thread([this] { loop(); });
}

void AsyncBlackboxWriter::stop() {
  if (!running_.exchange(false)) return;
  cv_.notify_all();
  if (thread_.joinable()) thread_.join();
}

void AsyncBlackboxWriter::enqueue(std::string line) {
  if (!running_.load()) return;
  std::lock_guard<std::mutex> lk(mtx_);
  if (queue_.size() >= kMaxQueue) {
    queue_.pop_front();  // Bounded non-blocking drop: NEVER stalls 50Hz control!
  }
  queue_.push_back(std::move(line));
  cv_.notify_one();
}

void AsyncBlackboxWriter::loop() {
  namespace fs = std::filesystem;
  std::error_code ec;
  fs::path p(path_);
  if (p.has_parent_path()) fs::create_directories(p.parent_path(), ec);

  int fd = ::open(path_.c_str(), O_WRONLY | O_CREAT | O_APPEND, 0644);
  if (fd < 0) return;

  auto last_sync = std::chrono::steady_clock::now();
  bool dirty = false;

  while (running_.load()) {
    std::deque<std::string> batch;
    {
      std::unique_lock<std::mutex> lk(mtx_);
      cv_.wait_for(lk, std::chrono::milliseconds(100),
                   [this] { return !queue_.empty() || !running_.load(); });
      batch.swap(queue_);
    }
    for (const auto& line : batch) {
      std::string row = line + "\n";
      ssize_t ignored = ::write(fd, row.data(), row.size());
      (void)ignored;
      dirty = true;
    }
    const auto now = std::chrono::steady_clock::now();
    if (dirty && std::chrono::duration<double>(now - last_sync).count() >= fsync_period_s_) {
      ::fdatasync(fd);
      last_sync = now;
      dirty = false;
    }
  }
  if (dirty) ::fdatasync(fd);
  ::close(fd);
}

NavNode::NavNode(const rclcpp::NodeOptions& options) : Node("sentry_nav_core", options) {
  const auto& param_overrides = get_node_parameters_interface()->get_parameter_overrides();
  odom_timeout_overridden_ = (param_overrides.find("odom_timeout_s") != param_overrides.end());
  fold_timeout_overridden_ = (param_overrides.find("fold_state_timeout_s") != param_overrides.end());

  config_path_ = declare_parameter<std::string>("navigation_config", "config/navigation.yaml");
  const std::string& cfg_path = config_path_;
  const std::string session_dir = declare_parameter<std::string>("session_dir", "logs/latest");
  const std::string terrain_override = declare_parameter<std::string>("terrain_bin", "");
  const bool default_lock = declare_parameter<bool>("default_control_locked", false);
  emergency_locked_ = default_lock;

  std::string err;
  if (!engine_.loadConfigYaml(cfg_path, &err)) {
    RCLCPP_WARN(get_logger(), "Nav config load warning: %s", err.c_str());
  }
  const double yaml_odom_timeout =
      (std::isfinite(engine_.config().odom_timeout_s) && engine_.config().odom_timeout_s > 0.0f)
          ? static_cast<double>(engine_.config().odom_timeout_s)
          : 0.50;
  odom_timeout_s_ = declare_parameter<double>("odom_timeout_s", yaml_odom_timeout);
  if (!std::isfinite(odom_timeout_s_) || odom_timeout_s_ <= 0.0) {
    RCLCPP_WARN(get_logger(), "Invalid odom_timeout_s=%.3f; clamping to %.3fs",
                odom_timeout_s_, yaml_odom_timeout);
    odom_timeout_s_ = yaml_odom_timeout;
  }
  const double yaml_fold_timeout =
      (std::isfinite(engine_.config().fold_state_timeout_s) && engine_.config().fold_state_timeout_s > 0.0f)
          ? static_cast<double>(engine_.config().fold_state_timeout_s)
          : 0.50;
  fold_state_timeout_s_ = declare_parameter<double>("fold_state_timeout_s", yaml_fold_timeout);
  if (!std::isfinite(fold_state_timeout_s_) || fold_state_timeout_s_ <= 0.0) {
    fold_state_timeout_s_ = yaml_fold_timeout;
  }

  std::string terrain_path = terrain_override;
  if (terrain_path.empty() && std::filesystem::exists(cfg_path)) {
    try {
      const YAML::Node root = YAML::LoadFile(cfg_path);
      if (const auto ar = root["arena"]; ar && ar["terrain_file"]) {
        std::filesystem::path tf(ar["terrain_file"].as<std::string>());
        if (tf.extension() == ".msgpack") tf.replace_extension(".bin");
        if (tf.is_relative()) {
          const auto ws_root = std::filesystem::absolute(cfg_path).parent_path().parent_path();
          if (std::filesystem::exists(ws_root / tf)) tf = ws_root / tf;
        }
        terrain_path = tf.string();
      }
    } catch (const std::exception& e) {
      RCLCPP_WARN(get_logger(), "Failed parsing terrain_file from %s: %s", cfg_path.c_str(), e.what());
    }
  }
  if (!terrain_path.empty() && std::filesystem::exists(terrain_path)) {
    if (engine_.loadTerrainBin(terrain_path, &err)) {
      loaded_terrain_path_ = terrain_path;
      const auto& tg = engine_.terrain();
      RCLCPP_INFO(get_logger(),
                  "Loaded 2.5D terrain.bin: %s (%dx%d @ %.3fm, origin=[%.3f, %.3f], span=[%.2f, %.2f])",
                  terrain_path.c_str(), tg.width(), tg.height(), tg.resolution(),
                  tg.originX(), tg.originY(),
                  tg.originX() + tg.width() * tg.resolution(),
                  tg.originY() + tg.height() * tg.resolution());
    } else {
      RCLCPP_WARN(get_logger(), "Failed loading terrain.bin %s: %s", terrain_path.c_str(), err.c_str());
    }
  }

  blackbox_.start((std::filesystem::path(session_dir) / "flight.jsonl").string(), 1.0);

  tf_buffer_ = std::make_unique<tf2_ros::Buffer>(get_clock());
  // Attach TransformListener to this node (intra-process TF in component_container_mt, zero extra node/socket!).
  tf_listener_ = std::make_unique<tf2_ros::TransformListener>(*tf_buffer_, this, false);

  control_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  cloud_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  admin_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);
  telemetry_cb_group_ = create_callback_group(rclcpp::CallbackGroupType::MutuallyExclusive);

  rclcpp::SubscriptionOptions cloud_opts;
  cloud_opts.callback_group = cloud_cb_group_;
  rclcpp::SubscriptionOptions admin_opts;
  admin_opts.callback_group = admin_cb_group_;

  // Default group: ultra-lightweight 200Hz odom, localization health, atomic uplink, legacy fallbacks, TF listener
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/localization/odometry", 20, [this](const nav_msgs::msg::Odometry::ConstSharedPtr m) { onOdom(m); });
  loc_health_sub_ = create_subscription<localization_interfaces::msg::LocalizationHealth>(
      "/localization/health", 20,
      [this](const localization_interfaces::msg::LocalizationHealth::ConstSharedPtr m) { onLocHealth(m); });
  uplink_sub_ = create_subscription<localization_interfaces::msg::McuUplink>(
      "/chassis/uplink", 50,
      [this](const localization_interfaces::msg::McuUplink::ConstSharedPtr m) { onUplink(m); });
  yaw_enc_sub_ = create_subscription<std_msgs::msg::Float32>(
      "/chassis/big_yaw", 50, [this](const std_msgs::msg::Float32::ConstSharedPtr m) { onYawEnc(m); });
  fold_state_sub_ = create_subscription<std_msgs::msg::UInt8>(
      "/chassis/fold_state", 50, [this](const std_msgs::msg::UInt8::ConstSharedPtr m) { onFoldState(m); });
  goal_valid_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/chassis/goal_valid", 20, [this](const std_msgs::msg::Bool::ConstSharedPtr m) { onGoalValid(m); });
  goal_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
      "/nav/goal_xy", 10, [this](const geometry_msgs::msg::PointStamped::ConstSharedPtr m) { onGoalPoint(m); });

  // Isolated heavy / administrative callback groups (never stall 200Hz odom/uplink/TF or 50Hz control!)
  cloud_sub_ = create_subscription<sensor_msgs::msg::PointCloud2>(
      "/lidar/points", rclcpp::SensorDataQoS(),
      [this](const sensor_msgs::msg::PointCloud2::ConstSharedPtr m) { onCloud(m); }, cloud_opts);
  cmd_json_sub_ = create_subscription<std_msgs::msg::String>(
      "/nav/command_json", 10,
      [this](const std_msgs::msg::String::ConstSharedPtr m) { onCommandJson(m); }, admin_opts);

  chassis_cmd_pub_ = create_publisher<localization_interfaces::msg::ChassisCommand>("/chassis/command", 20);
  cmd_vel_pub_ = create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 20);
  yaw_mode_pub_ = create_publisher<std_msgs::msg::UInt8>("/chassis/yaw_mode", 20);
  hole_pub_ = create_publisher<std_msgs::msg::Bool>("/chassis/pass_hole", 20);
  lock_tx_pub_ = create_publisher<std_msgs::msg::Bool>("/chassis/pause_tx", 10);
  pause_match_pub_ = create_publisher<std_msgs::msg::Bool>("/nav/pause_match_update", 10);
  path_pub_ = create_publisher<nav_msgs::msg::Path>("/nav/path", 5);
  status_pub_ = create_publisher<std_msgs::msg::String>("/nav/status_json", 10);

  const int period_ms = std::max(5, static_cast<int>(std::round(1000.0 / std::max(10.0f, engine_.config().control_rate_hz))));
  control_timer_ = create_wall_timer(
      std::chrono::milliseconds(period_ms), [this] { onTimer50Hz(); }, control_cb_group_);
  telemetry_timer_ = create_wall_timer(
      std::chrono::milliseconds(100), [this] { onTelemetry10Hz(); }, telemetry_cb_group_);
  RCLCPP_INFO(get_logger(), "sentry_nav_core %.1fHz engine started (locked=%d, odom_timeout_s=%.3f)",
              1000.0 / period_ms, emergency_locked_, odom_timeout_s_);
}

NavNode::~NavNode() { blackbox_.stop(); }

void NavNode::onOdom(const nav_msgs::msg::Odometry::ConstSharedPtr msg) {
  if (!std::isfinite(msg->pose.pose.position.x) || !std::isfinite(msg->pose.pose.position.y) ||
      !std::isfinite(msg->pose.pose.position.z) || !std::isfinite(msg->pose.pose.orientation.w) ||
      !std::isfinite(msg->pose.pose.orientation.x) || !std::isfinite(msg->pose.pose.orientation.y) ||
      !std::isfinite(msg->pose.pose.orientation.z)) {
    return;
  }
  Eigen::Isometry3d T_map_g = Eigen::Isometry3d::Identity();
  T_map_g.translation() = Eigen::Vector3d(msg->pose.pose.position.x, msg->pose.pose.position.y,
                                          msg->pose.pose.position.z);
  Eigen::Quaterniond q(msg->pose.pose.orientation.w, msg->pose.pose.orientation.x,
                       msg->pose.pose.orientation.y, msg->pose.pose.orientation.z);
  if (q.norm() <= 1e-6) return;
  T_map_g.linear() = q.normalized().toRotationMatrix();

  // Single atomic TF lookup for map -> odom, deriving T_odom_gimbal = T_map_odom^-1 * T_map_g
  // so T_map_odom * T_odom_gimbal == T_map_g is ALWAYS exact and never mixes pre/post-reanchor TF edges!
  Eigen::Isometry3d T_mo = Eigen::Isometry3d::Identity();
  Eigen::Isometry3d T_og = T_map_g;
  bool has_tf_mo = false;
  try {
    const auto tf_mo = tf_buffer_->lookupTransform(map_frame_, odom_frame_, tf2::TimePointZero);
    const Eigen::Isometry3d cand_mo = isoFromTf(tf_mo);
    if (cand_mo.translation().allFinite() && cand_mo.linear().allFinite()) {
      T_mo = cand_mo;
      T_og = T_mo.inverse() * T_map_g;
      has_tf_mo = true;
    }
  } catch (const tf2::TransformException&) {
  }

  // Record continuous lio_odom -> gimbal_nav pose into the 200Hz deskew history buffer.
  // Prefer direct TF lio_odom -> gimbal_nav at msg->header.stamp so 2Hz T_map_odom soft-pulls /
  // reloc snaps never leak into the continuous odom trajectory; fall back cleanly when TF is absent.
  const double odom_stamp_s = stampToSec(msg->header.stamp);
  Eigen::Isometry3d T_og_hist = T_og;
  if (odom_stamp_s > 0.0 && (has_tf_mo || tf_buffer_->canTransform(odom_frame_, gimbal_frame_, msg->header.stamp))) {
    try {
      const auto tf_og = tf_buffer_->lookupTransform(odom_frame_, gimbal_frame_, msg->header.stamp);
      const Eigen::Isometry3d cand_og = isoFromTf(tf_og);
      if (cand_og.translation().allFinite() && cand_og.linear().allFinite()) {
        T_og_hist = cand_og;
      }
    } catch (const tf2::TransformException&) {
      if (has_tf_mo) {
        try {
          const auto tf_mo_st = tf_buffer_->lookupTransform(map_frame_, odom_frame_, msg->header.stamp);
          const Eigen::Isometry3d cand_mo = isoFromTf(tf_mo_st);
          if (cand_mo.translation().allFinite() && cand_mo.linear().allFinite()) {
            T_og_hist = cand_mo.inverse() * T_map_g;
          }
        } catch (const tf2::TransformException&) {
        }
      }
    }
  }

  // Rotate body-frame (gimbal_nav) twist into map world frame using the message's own T_map_gimbal
  // so velocity transformation stays strictly time-consistent with msg->twist!
  const Eigen::Vector3d v_body(msg->twist.twist.linear.x, msg->twist.twist.linear.y,
                               msg->twist.twist.linear.z);
  const Eigen::Vector3d v_map = T_map_g.linear() * v_body;
  const auto rx_steady = std::chrono::steady_clock::now();

  uint64_t odom_epoch_snap = 0;
  {
    std::lock_guard<std::mutex> lk(mtx_);
    T_map_odom_ = T_mo;
    T_odom_gimbal_ = T_og;
    vel_map_ = v_map.allFinite() ? Eigen::Vector2f(static_cast<float>(v_map.x()), static_cast<float>(v_map.y()))
                                 : Eigen::Vector2f::Zero();
    has_odom_ = true;
    last_odom_rx_ = rx_steady;
    odom_epoch_snap = odom_epoch_;
  }
  if (odom_stamp_s > 0.0) {
    odom_history_.push(odom_stamp_s, T_og_hist, odom_epoch_snap);
  }
}

void NavNode::onLocHealth(const localization_interfaces::msg::LocalizationHealth::ConstSharedPtr msg) {
  const auto rx_steady = std::chrono::steady_clock::now();
  std::lock_guard<std::mutex> lk(mtx_);
  has_loc_health_ = true;
  last_loc_health_rx_ = rx_steady;
  odom_epoch_ = msg->odom_epoch;
  map_epoch_ = msg->map_epoch;
  loc_health_mode_ = msg->health_mode;
  loc_locked_ = msg->locked;
  lidar_age_s_ = std::isfinite(msg->lidar_age_s) ? std::max(0.0f, msg->lidar_age_s) : 0.0f;
  recommended_max_vel_mps_ =
      (std::isfinite(msg->recommended_max_vel_mps) && msg->recommended_max_vel_mps > 0.0f)
          ? msg->recommended_max_vel_mps
          : 0.0f;
}

void NavNode::onCloud(const sensor_msgs::msg::PointCloud2::ConstSharedPtr msg) {
  Eigen::Isometry3d T_g_cloud = Eigen::Isometry3d::Identity();
  if (!msg->header.frame_id.empty() && msg->header.frame_id != gimbal_frame_) {
    try {
      T_g_cloud = isoFromTf(tf_buffer_->lookupTransform(gimbal_frame_, msg->header.frame_id, tf2::TimePointZero));
    } catch (const tf2::TransformException&) {
    }
  }

  DeskewResult deskewed =
      deskewPointCloud2ToGimbal(*msg, T_g_cloud, odom_history_, Eigen::Isometry3d::Identity(), false);
  if (!deskewed.points_in_gimbal) return;

  Eigen::Isometry3d T_og_cloud = deskewed.T_odom_gimbal_ref;
  bool has_cloud_tf = deskewed.has_ref_pose;
  if (deskewed.status != DeskewStatus::DESKEWED) {
    // Rigid fallback: short non-blocking TF lookup of odom -> gimbal_nav (use latest post-jump pose on
    // RIGID_EPOCH_JUMP so we never mix pre-jump odom with post-jump T_map_odom; otherwise stamp -> latest).
    bool got_tf = false;
    if (deskewed.status != DeskewStatus::RIGID_EPOCH_JUMP) {
      try {
        const auto tf_og = tf_buffer_->lookupTransform(odom_frame_, gimbal_frame_, msg->header.stamp);
        T_og_cloud = isoFromTf(tf_og);
        got_tf = true;
      } catch (const tf2::TransformException&) {
      }
    }
    if (!got_tf) {
      try {
        const auto tf_og = tf_buffer_->lookupTransform(odom_frame_, gimbal_frame_, tf2::TimePointZero);
        T_og_cloud = isoFromTf(tf_og);
        got_tf = true;
      } catch (const tf2::TransformException&) {
      }
    }
    if (got_tf) {
      has_cloud_tf = true;
    }
  }

  const Eigen::Vector3f t_sensor = T_g_cloud.translation().cast<float>();
  auto frame = std::make_shared<CloudFrame>();
  frame->points_in_gimbal = std::move(deskewed.points_in_gimbal);
  frame->sensor_origin_gimbal = t_sensor.allFinite() ? t_sensor : Eigen::Vector3f::Zero();
  frame->T_odom_gimbal_cloud = T_og_cloud;
  frame->has_pose = has_cloud_tf;

  // O(1) atomic pointer swap under mtx_ (zero point-cloud copy while holding mtx_!)
  std::lock_guard<std::mutex> lk(mtx_);
  latest_cloud_frame_ = std::move(frame);
  ++cloud_seq_;
}

bool NavNode::isAtomicUplinkActiveLocked(std::chrono::steady_clock::time_point now_steady) const {
  return has_atomic_uplink_ &&
         std::chrono::duration<double>(now_steady - last_atomic_uplink_rx_).count() < kAtomicUplinkActiveWindowS;
}

void NavNode::commitGoalValidFalseLocked() {
  goal_valid_false_pending_ = false;
  has_last_mcu_goal_ = false;
  mcu_goal_suppressed_ = false;
  if (goal_source_ == GoalSource::MCU) {
    has_goal_ = false;
    goal_source_ = GoalSource::NONE;
  }
}

void NavNode::applyGoalValidLocked(bool valid, std::chrono::steady_clock::time_point rx_steady) {
  if (valid) {
    goal_valid_false_pending_ = false;
    return;
  }
  if (!goal_valid_false_pending_) {
    goal_valid_false_pending_ = true;
    goal_valid_false_since_ = rx_steady;
  }
  if (std::chrono::duration<double>(rx_steady - goal_valid_false_since_).count() >= kGoalValidFalseDebounceS) {
    commitGoalValidFalseLocked();
  }
}

void NavNode::applyMcuGoalPointLocked(const Eigen::Vector2f& incoming) {
  const bool changed = !has_last_mcu_goal_ || (incoming - last_mcu_goal_xy_).norm() > 1e-3f;
  last_mcu_goal_xy_ = incoming;
  has_last_mcu_goal_ = true;
  if (changed) {
    // Any fresh MCU goal (startup, confirmed 0->1 goal_valid edge, or new coordinates) immediately takes control.
    mcu_goal_suppressed_ = false;
    goal_xy_ = incoming;
    has_goal_ = true;
    goal_source_ = GoalSource::MCU;
  } else if (!mcu_goal_suppressed_ && goal_source_ != GoalSource::WEBUI) {
    goal_xy_ = incoming;
    has_goal_ = true;
    goal_source_ = GoalSource::MCU;
  }
}

void NavNode::onUplink(const localization_interfaces::msg::McuUplink::ConstSharedPtr msg) {
  const auto rx_steady = std::chrono::steady_clock::now();
  std::lock_guard<std::mutex> lk(mtx_);
  has_atomic_uplink_ = true;
  last_atomic_uplink_rx_ = rx_steady;
  if (std::isfinite(msg->yaw_enc_rad)) {
    yaw_enc_rad_ = msg->yaw_enc_rad;
  }
  if (msg->fold_state <= FOLD_FAULT) {
    fold_state_ = msg->fold_state;
    has_fold_state_ = true;
    last_fold_state_rx_ = rx_steady;
  }
  applyGoalValidLocked(msg->goal_valid, rx_steady);
  if (msg->goal_valid && std::isfinite(msg->goal_x) && std::isfinite(msg->goal_y)) {
    applyMcuGoalPointLocked(Eigen::Vector2f(msg->goal_x, msg->goal_y));
  }
}

void NavNode::onYawEnc(const std_msgs::msg::Float32::ConstSharedPtr msg) {
  if (!std::isfinite(msg->data)) return;
  const auto rx_steady = std::chrono::steady_clock::now();
  std::lock_guard<std::mutex> lk(mtx_);
  if (isAtomicUplinkActiveLocked(rx_steady)) return;
  yaw_enc_rad_ = msg->data;
}

void NavNode::onFoldState(const std_msgs::msg::UInt8::ConstSharedPtr msg) {
  if (msg->data > FOLD_FAULT) return;
  const auto rx_steady = std::chrono::steady_clock::now();
  std::lock_guard<std::mutex> lk(mtx_);
  if (isAtomicUplinkActiveLocked(rx_steady)) return;
  fold_state_ = msg->data;
  has_fold_state_ = true;
  last_fold_state_rx_ = rx_steady;
}

void NavNode::onGoalValid(const std_msgs::msg::Bool::ConstSharedPtr msg) {
  const auto rx_steady = std::chrono::steady_clock::now();
  std::lock_guard<std::mutex> lk(mtx_);
  if (isAtomicUplinkActiveLocked(rx_steady)) return;
  applyGoalValidLocked(msg->data, rx_steady);
}

void NavNode::onGoalPoint(const geometry_msgs::msg::PointStamped::ConstSharedPtr msg) {
  if (!std::isfinite(msg->point.x) || !std::isfinite(msg->point.y)) return;
  const Eigen::Vector2f incoming(static_cast<float>(msg->point.x), static_cast<float>(msg->point.y));
  const auto rx_steady = std::chrono::steady_clock::now();
  std::lock_guard<std::mutex> lk(mtx_);
  if (isAtomicUplinkActiveLocked(rx_steady)) return;
  const bool changed = !has_last_mcu_goal_ || (incoming - last_mcu_goal_xy_).norm() > 1e-3f;
  if (!goal_valid_false_pending_ || changed) {
    goal_valid_false_pending_ = false;
    applyMcuGoalPointLocked(incoming);
  }
}

void NavNode::onCommandJson(const std_msgs::msg::String::ConstSharedPtr msg) {
  const std::string& js = msg->data;
  std::string action;
  if (!extractJsonString(js, "action", action)) return;

  if (action == "set_goal") {
    double gx = 0.0, gy = 0.0;
    if (extractJsonDouble(js, "x", gx) && extractJsonDouble(js, "y", gy)) {
      std::lock_guard<std::mutex> lk(mtx_);
      goal_xy_ = Eigen::Vector2f(static_cast<float>(gx), static_cast<float>(gy));
      has_goal_ = true;
      goal_source_ = GoalSource::WEBUI;
      mcu_goal_suppressed_ = has_last_mcu_goal_;
    }
  } else if (action == "clear_goal") {
    std::lock_guard<std::mutex> lk(mtx_);
    has_goal_ = false;
    goal_source_ = GoalSource::NONE;
    mcu_goal_suppressed_ = has_last_mcu_goal_;
  } else if (action == "set_lock") {
    bool locked = true;
    if (extractJsonBool(js, "locked", locked)) {
      std::lock_guard<std::mutex> lk(mtx_);
      emergency_locked_ = locked;
    }
  } else if (action == "set_use_prior") {
    std::lock_guard<std::mutex> elk(engine_mtx_);
    bool up = true;
    if (extractJsonBool(js, "use_prior_terrain_map", up)) engine_.setUsePriorTerrain(up);
    bool fpc = false;
    if (extractJsonBool(js, "allow_free_prior_ray_clear", fpc)) {
      engine_.setAllowFreePriorRayClear(fpc);
      RCLCPP_INFO(get_logger(), "Live updated allow_free_prior_ray_clear -> %d", fpc ? 1 : 0);
    }
    force_costmap_snap_ = true;
  } else if (action == "set_free_prior_clear") {
    bool fpc = false;
    if (extractJsonBool(js, "allow_free_prior_ray_clear", fpc)) {
      std::lock_guard<std::mutex> elk(engine_mtx_);
      engine_.setAllowFreePriorRayClear(fpc);
      force_costmap_snap_ = true;
      RCLCPP_INFO(get_logger(), "Live updated allow_free_prior_ray_clear -> %d", fpc ? 1 : 0);
    }
  } else if (action == "reload_map") {
    reloadMapFromConfig();
  } else if (action == "set_quick_params" || action == "set_obs_z_max" ||
             action == "set_duck_obs_z_max" || action == "set_max_vel") {
    std::lock_guard<std::mutex> elk(engine_mtx_);
    double zmax = 0.0;
    if (extractJsonDouble(js, "obs_z_max_m", zmax) || extractJsonDouble(js, "normal_obs_z_max_m", zmax)) {
      engine_.setObsZMax(static_cast<float>(zmax));
      force_costmap_snap_ = true;
      RCLCPP_INFO(get_logger(), "Live updated normal obs_z_max_m -> %.3fm (duck=%.3fm)",
                  engine_.obsZMax(), engine_.duckObsZMax());
    }
    double duck_zmax = 0.0;
    if (extractJsonDouble(js, "duck_obs_z_max_m", duck_zmax)) {
      engine_.setDuckObsZMax(static_cast<float>(duck_zmax));
      force_costmap_snap_ = true;
      RCLCPP_INFO(get_logger(), "Live updated duck_obs_z_max_m -> %.3fm (normal=%.3fm)",
                  engine_.duckObsZMax(), engine_.obsZMax());
    }
    double vmax = 0.0;
    if (extractJsonDouble(js, "max_vel_xy_mps", vmax)) {
      engine_.setMaxVelXy(static_cast<float>(vmax));
      RCLCPP_INFO(get_logger(), "Live updated max_vel_xy_mps -> %.2fm/s", engine_.maxVelXy());
    }
  }
}

void NavNode::reloadMapFromConfig() {
  if (config_path_.empty() || !std::filesystem::exists(config_path_)) return;
  double new_odom_timeout = -1.0;
  double new_fold_timeout = -1.0;
  {
    std::lock_guard<std::mutex> elk(engine_mtx_);
    std::string err;
    if (!engine_.loadConfigYaml(config_path_, &err)) {
      RCLCPP_WARN(get_logger(), "Hot-reload nav config failed: %s", err.c_str());
      return;
    }
    if (std::isfinite(engine_.config().odom_timeout_s) && engine_.config().odom_timeout_s > 0.0f) {
      new_odom_timeout = static_cast<double>(engine_.config().odom_timeout_s);
    }
    if (std::isfinite(engine_.config().fold_state_timeout_s) && engine_.config().fold_state_timeout_s > 0.0f) {
      new_fold_timeout = static_cast<double>(engine_.config().fold_state_timeout_s);
    }
    std::string terrain_path;
    try {
      const YAML::Node root = YAML::LoadFile(config_path_);
      if (const auto ar = root["arena"]; ar && ar["terrain_file"]) {
        std::filesystem::path tf(ar["terrain_file"].as<std::string>());
        if (tf.extension() == ".msgpack") tf.replace_extension(".bin");
        if (tf.is_relative()) {
          const auto ws_root = std::filesystem::absolute(config_path_).parent_path().parent_path();
          if (std::filesystem::exists(ws_root / tf)) tf = ws_root / tf;
        }
        terrain_path = tf.string();
      }
    } catch (const std::exception& e) {
      RCLCPP_WARN(get_logger(), "Hot-reload YAML parse error (%s): %s", config_path_.c_str(), e.what());
      return;
    }
    if (!terrain_path.empty() && std::filesystem::exists(terrain_path)) {
      if (engine_.loadTerrainBin(terrain_path, &err)) {
        loaded_terrain_path_ = terrain_path;
        const auto& tg = engine_.terrain();
        RCLCPP_INFO(get_logger(),
                    "Hot-reloaded 2.5D terrain.bin: %s (%dx%d @ %.3fm, origin=[%.3f, %.3f])",
                    terrain_path.c_str(), tg.width(), tg.height(), tg.resolution(), tg.originX(), tg.originY());
      } else {
        RCLCPP_WARN(get_logger(), "Hot-reload terrain.bin failed (%s): %s", terrain_path.c_str(), err.c_str());
      }
    } else {
      engine_.clearTerrain();
      loaded_terrain_path_.clear();
    }
    force_costmap_snap_ = true;
  }
  // Clear active goal & refresh non-overridden timeout parameters outside engine_mtx_ (zero nested locks!)
  {
    std::lock_guard<std::mutex> lk(mtx_);
    has_goal_ = false;
    goal_source_ = GoalSource::NONE;
    mcu_goal_suppressed_ = has_last_mcu_goal_;
    if (!odom_timeout_overridden_ && new_odom_timeout > 0.0) odom_timeout_s_ = new_odom_timeout;
    if (!fold_timeout_overridden_ && new_fold_timeout > 0.0) fold_state_timeout_s_ = new_fold_timeout;
  }
}

void NavNode::onTimer50Hz() {
  NavStepInput in;
  in.now_s = now().seconds();
  const auto now_steady = std::chrono::steady_clock::now();
  OdomFreshnessStatus freshness;
  std::shared_ptr<const CloudFrame> cloud_frame;
  float lidar_age_snap = 0.f;
  {
    std::lock_guard<std::mutex> lk(mtx_);
    if (goal_valid_false_pending_ &&
        std::chrono::duration<double>(now_steady - goal_valid_false_since_).count() >= kGoalValidFalseDebounceS) {
      commitGoalValidFalseLocked();
    }
    freshness = evaluateOdomFreshness(has_odom_, last_odom_rx_, now_steady, odom_timeout_s_);
    in.has_odom = freshness.ever_received;
    in.odom_fresh = freshness.fresh;
    in.T_map_odom = T_map_odom_;
    in.T_odom_gimbal = T_odom_gimbal_;
    in.vel_map = vel_map_;
    in.yaw_enc_rad = yaw_enc_rad_;

    in.odom_epoch = odom_epoch_;
    in.map_epoch = map_epoch_;
    in.loc_health_mode = loc_health_mode_;
    in.loc_locked = loc_locked_;
    in.recommended_max_vel_mps = recommended_max_vel_mps_;
    lidar_age_snap = lidar_age_s_;

    const auto fold_freshness =
        evaluateOdomFreshness(has_fold_state_, last_fold_state_rx_, now_steady, fold_state_timeout_s_);
    in.has_fold_state = fold_freshness.fresh;
    in.fold_state = fold_freshness.fresh ? fold_state_ : FOLD_UNFOLDED;

    if (freshness.fresh) {
      // Estimate TRUE world-frame chassis angular velocity d(yaw_gimbal - yaw_enc)/dt.
      // Differentiating raw yaw_enc alone conflates fast turret motion with chassis spin!
      const Eigen::Isometry3d T_mg_now = T_map_odom_ * T_odom_gimbal_;
      const float yaw_g_now = static_cast<float>(std::atan2(T_mg_now.linear()(1, 0), T_mg_now.linear()(0, 0)));
      const float yaw_b_now = yaw_g_now - yaw_enc_rad_;
      if (has_last_yaw_base_) {
        const double dt = in.now_s - last_yaw_base_s_;
        if (dt > 1e-3 && dt < 0.25) {
          const float dy = std::atan2(std::sin(yaw_b_now - last_yaw_base_rad_),
                                      std::cos(yaw_b_now - last_yaw_base_rad_));
          const float raw_rate = dy / static_cast<float>(dt);
          spin_rate_radps_ = 0.65f * spin_rate_radps_ + 0.35f * raw_rate;
        }
      }
      last_yaw_base_rad_ = yaw_b_now;
      last_yaw_base_s_ = in.now_s;
      has_last_yaw_base_ = true;
    } else {
      has_last_yaw_base_ = false;
      spin_rate_radps_ = 0.f;
    }
    in.spin_rate_radps = spin_rate_radps_;
    in.has_goal = has_goal_;
    in.goal_xy = goal_xy_;
    in.emergency_locked = emergency_locked_;
    if (cloud_seq_ != last_ingested_cloud_seq_ && latest_cloud_frame_) {
      cloud_frame = latest_cloud_frame_;
      last_ingested_cloud_seq_ = cloud_seq_;
      in.has_new_cloud = true;
    } else {
      in.has_new_cloud = false;
      in.has_cloud_pose = false;
    }
  }
  if (cloud_frame) {
    in.cloud_in_gimbal_ptr = cloud_frame->points_in_gimbal;
    in.sensor_origin_in_gimbal = cloud_frame->sensor_origin_gimbal;
    in.T_odom_gimbal_cloud = cloud_frame->T_odom_gimbal_cloud;
    in.has_cloud_pose = cloud_frame->has_pose;
  }

  if (!freshness.fresh) {
    if (last_odom_fresh_) {
      RCLCPP_WARN(get_logger(),
                  "Localization odometry stale (age=%.3fs > %.3fs); zeroing /cmd_vel and holding goal",
                  freshness.age_s, odom_timeout_s_);
    } else if (!freshness.ever_received && !logged_waiting_odom_) {
      RCLCPP_INFO(get_logger(),
                  "Waiting for initial /localization/odometry; outputting zero /cmd_vel");
      logged_waiting_odom_ = true;
    }
  } else if (!last_odom_fresh_) {
    RCLCPP_INFO(get_logger(), "Localization odometry fresh; navigation control active");
    logged_waiting_odom_ = false;
  }
  last_odom_fresh_ = freshness.fresh;

  NavStepOutput out;
  auto telem = std::make_shared<TelemetrySnapshot>();
  ++tick_count_;
  {
    std::lock_guard<std::mutex> elk(engine_mtx_);
    out = engine_.step(in);
    telem->obs_z_max_m = engine_.obsZMax();
    telem->duck_obs_z_max_m = engine_.duckObsZMax();
    telem->max_vel_xy_mps = engine_.maxVelXy();
    telem->use_prior_terrain_map = engine_.config().use_prior_terrain_map;
    telem->allow_free_prior_ray_clear = engine_.allowFreePriorRayClear();
    telem->loaded_terrain_path = loaded_terrain_path_;
    const uint64_t cur_map_ver = engine_.costmap().mapVersion();
    if (!cached_costmap_snap_ || force_costmap_snap_ ||
        (tick_count_ % 5 == 0 && cur_map_ver != last_snap_map_version_)) {
      cached_costmap_snap_ = engine_.costmap().makeSnapshot();
      last_snap_map_version_ = cur_map_ver;
      force_costmap_snap_ = false;
    }
    telem->costmap_snap = cached_costmap_snap_;
  }

  const Eigen::Isometry3d T_mg = in.T_map_odom * in.T_odom_gimbal;
  const Eigen::Vector2f pos = T_mg.translation().head<2>().cast<float>();
  const float yaw_g = static_cast<float>(std::atan2(T_mg.linear()(1, 0), T_mg.linear()(0, 0)));
  const float yaw_b = yaw_g - in.yaw_enc_rad;

  // Primary atomic downlink command: ALWAYS publish at 50Hz (including pause_tx=true!) so ChassisCommNode
  // stays cleanly in atomic mode and suppresses serial TX without any cross-topic race.
  {
    auto cmd_msg = std::make_unique<localization_interfaces::msg::ChassisCommand>();
    cmd_msg->stamp = now();
    cmd_msg->seq = ++chassis_cmd_seq_;
    cmd_msg->yaw_mode = out.yaw_mode;
    cmd_msg->vx_gimbal = out.vx_gimbal;
    cmd_msg->vy_gimbal = out.vy_gimbal;
    cmd_msg->wr_chassis = out.wr_radps;
    cmd_msg->self_x = std::isfinite(pos.x()) ? pos.x() : 0.f;
    cmd_msg->self_y = std::isfinite(pos.y()) ? pos.y() : 0.f;
    cmd_msg->pause_tx = out.pause_tx_for_lock;
    chassis_cmd_pub_->publish(std::move(cmd_msg));
  }

  // Read-only legacy mirrors (for WebUI, bags, and backwards-compatible tests)
  auto pause_match = std::make_unique<std_msgs::msg::Bool>();
  pause_match->data = out.pause_match_update;
  pause_match_pub_->publish(std::move(pause_match));

  auto lock_msg = std::make_unique<std_msgs::msg::Bool>();
  lock_msg->data = out.pause_tx_for_lock;
  lock_tx_pub_->publish(std::move(lock_msg));

  auto ym = std::make_unique<std_msgs::msg::UInt8>();
  ym->data = out.yaw_mode;
  yaw_mode_pub_->publish(std::move(ym));

  auto hole = std::make_unique<std_msgs::msg::Bool>();
  hole->data = (out.is_through_hole != 0);
  hole_pub_->publish(std::move(hole));

  if (!out.pause_tx_for_lock) {
    auto tw = std::make_unique<geometry_msgs::msg::Twist>();
    tw->linear.x = out.vx_gimbal;
    tw->linear.y = out.vy_gimbal;
    tw->angular.z = out.wr_radps;
    cmd_vel_pub_->publish(std::move(tw));
  }

  // Hand off immutable telemetry snapshot to dedicated 10Hz telemetry_timer_ (ZERO JSON formatting in 50Hz loop!)
  telem->out = out;
  telem->pos_xy = pos;
  telem->yaw_gimbal = yaw_g;
  telem->yaw_base = yaw_b;
  telem->has_goal = in.has_goal;
  telem->goal_xy = in.goal_xy;
  telem->loc_health_mode = in.loc_health_mode;
  telem->loc_locked = in.loc_locked;
  telem->lidar_age_s = lidar_age_snap;
  telem->recommended_max_vel_mps = in.recommended_max_vel_mps;
  {
    std::lock_guard<std::mutex> tlk(telemetry_mtx_);
    latest_telem_ = std::move(telem);
  }

  if (tick_count_ % 3 == 0) {
    std::ostringstream bb;
    bb << std::fixed << std::setprecision(3)
       << "{\"t\":" << in.now_s
       << ",\"x\":" << pos.x() << ",\"y\":" << pos.y()
       << ",\"yaw_g\":" << yaw_g << ",\"yaw_b\":" << yaw_b
       << ",\"gx\":" << in.goal_xy.x() << ",\"gy\":" << in.goal_xy.y()
       << ",\"vx\":" << out.vx_gimbal << ",\"vy\":" << out.vy_gimbal << ",\"wr\":" << out.wr_radps
       << ",\"yaw_mode\":" << static_cast<int>(out.yaw_mode)
       << ",\"fold_state\":" << static_cast<int>(out.fold_state)
       << ",\"mode\":\"" << passageModeName(out.passage_mode) << "\""
       << ",\"state\":\"" << out.nav_state << "\""
       << ",\"td_s\":" << out.tunnel_duck_elapsed_s
       << ",\"cl\":" << out.min_clearance_m << ",\"ms\":" << out.mppi_ms << "}";
    blackbox_.enqueue(bb.str());
  }
}

void NavNode::onTelemetry10Hz() {
  std::shared_ptr<const TelemetrySnapshot> snap;
  {
    std::lock_guard<std::mutex> tlk(telemetry_mtx_);
    snap = latest_telem_;
  }
  if (!snap) return;

  const auto& out = snap->out;
  if (!out.plan.path.empty()) {
    nav_msgs::msg::Path pmsg;
    pmsg.header.stamp = now();
    pmsg.header.frame_id = map_frame_;
    pmsg.poses.reserve(out.plan.path.size());
    for (const auto& pt : out.plan.path) {
      geometry_msgs::msg::PoseStamped ps;
      ps.header = pmsg.header;
      ps.pose.position.x = pt.x();
      ps.pose.position.y = pt.y();
      ps.pose.orientation.w = 1.0;
      pmsg.poses.push_back(ps);
    }
    path_pub_->publish(pmsg);
  }

  const bool locked_any = (out.pause_tx_for_lock || out.lock_braking_active);
  std::ostringstream os;
  os << std::fixed << std::setprecision(3)
     << "{\"nav_state\":\"" << out.nav_state << "\","
     << "\"passage_mode\":\"" << passageModeName(out.passage_mode) << "\","
     << "\"plan_status\":\"" << out.plan.status << "\","
     << "\"detail\":\"" << out.detail << "\","
     << "\"yaw_mode\":" << static_cast<int>(out.yaw_mode) << ","
     << "\"fold_state\":" << static_cast<int>(out.fold_state) << ","
     << "\"fold_state_name\":\"" << foldStateName(out.fold_state) << "\","
     << "\"fold_state_fresh\":" << (out.fold_state_fresh ? "true" : "false") << ","
     << "\"waiting_for_fold\":" << (out.waiting_for_fold ? "true" : "false") << ","
     << "\"fold_fault_active\":" << (out.fold_fault_active ? "true" : "false") << ","
     << "\"fold_capability_degraded\":" << (out.fold_capability_degraded ? "true" : "false") << ","
     << "\"is_through_hole\":" << static_cast<int>(out.is_through_hole) << ","
     << "\"tunnel_duck_elapsed_s\":" << out.tunnel_duck_elapsed_s << ","
     << "\"tunnel_retreating\":" << (out.tunnel_retreating ? "true" : "false") << ","
     << "\"tunnel_timeout_count\":" << out.tunnel_timeout_count << ","
     << "\"emergency_locked\":" << (locked_any ? "true" : "false") << ","
     << "\"lock_braking_active\":" << (out.lock_braking_active ? "true" : "false") << ","
     << "\"pause_match_update\":" << (out.pause_match_update ? "true" : "false") << ","
     << "\"loc_health_mode\":" << static_cast<int>(snap->loc_health_mode) << ","
     << "\"loc_locked\":" << (snap->loc_locked ? "true" : "false") << ","
     << "\"lidar_age_s\":" << snap->lidar_age_s << ","
     << "\"recommended_max_vel_mps\":" << snap->recommended_max_vel_mps << ","
     << "\"pos\":{\"x\":" << snap->pos_xy.x() << ",\"y\":" << snap->pos_xy.y()
     << ",\"yaw_gimbal\":" << snap->yaw_gimbal << ",\"yaw_base\":" << snap->yaw_base << "},"
     << "\"goal\":{\"has\":" << (snap->has_goal ? "true" : "false")
     << ",\"x\":" << snap->goal_xy.x() << ",\"y\":" << snap->goal_xy.y()
     << ",\"dist\":" << out.dist_to_goal_m << "},"
     << "\"cmd\":{\"vx\":" << out.vx_gimbal << ",\"vy\":" << out.vy_gimbal
     << ",\"wr\":" << out.wr_radps << "},"
     << "\"min_clearance_m\":" << out.min_clearance_m << ","
     << "\"mppi_ms\":" << out.mppi_ms << ","
     << "\"obs_z_max_m\":" << snap->obs_z_max_m << ","
     << "\"duck_obs_z_max_m\":" << snap->duck_obs_z_max_m << ","
     << "\"max_vel_xy_mps\":" << snap->max_vel_xy_mps << ","
     << "\"use_prior_terrain_map\":" << (snap->use_prior_terrain_map ? "true" : "false") << ","
     << "\"allow_free_prior_ray_clear\":" << (snap->allow_free_prior_ray_clear ? "true" : "false") << ","
     << "\"loaded_terrain_path\":\"" << snap->loaded_terrain_path << "\","
     << "\"path\":[";
  const size_t pstep = std::max<size_t>(1, out.plan.path.size() / 80);
  bool first = true;
  for (size_t i = 0; i < out.plan.path.size(); i += pstep) {
    if (!first) os << ",";
    first = false;
    os << "[" << out.plan.path[i].x() << "," << out.plan.path[i].y() << "]";
  }
  os << "],\"mppi_traj\":[";
  first = true;
  for (const auto& pt : out.mppi.best_trajectory) {
    if (!first) os << ",";
    first = false;
    os << "[" << pt.x() << "," << pt.y() << "]";
  }

  // Export compact live obstacle map cells from immutable LocalCostmap snapshot (lock-free!)
  std::vector<Eigen::Vector2f> static_cells;
  std::vector<Eigen::Vector2f> hard_cells;
  std::vector<Eigen::Vector2f> dyn_cells;
  if (snap->costmap_snap) {
    const auto& cm = *snap->costmap_snap;
    const auto& fused = cm.fusedOccupied();
    const auto& dyn = cm.dynamicOccupied();
    const auto& hard = cm.hardSafetyOccupied();
    const int cw = cm.width();
    const int ch = cm.height();
    static_cells.reserve(512);
    hard_cells.reserve(256);
    dyn_cells.reserve(256);
    for (int r = 0; r < ch; r += 2) {
      for (int c = 0; c < cw; c += 2) {
        const size_t idx = static_cast<size_t>(r) * cw + c;
        if (idx < dyn.size() && dyn[idx]) {
          float wx = 0.f, wy = 0.f;
          cm.cellToWorld(c, r, wx, wy);
          dyn_cells.emplace_back(wx, wy);
        } else if (idx < hard.size() && hard[idx]) {
          float wx = 0.f, wy = 0.f;
          cm.cellToWorld(c, r, wx, wy);
          hard_cells.emplace_back(wx, wy);
        } else if (idx < fused.size() && fused[idx]) {
          float wx = 0.f, wy = 0.f;
          cm.cellToWorld(c, r, wx, wy);
          static_cells.emplace_back(wx, wy);
        }
      }
    }
  }
  os << std::setprecision(2) << "],\"obs_static\":[";
  const size_t sstep = std::max<size_t>(1, static_cells.size() / 1800);
  first = true;
  for (size_t i = 0; i < static_cells.size(); i += sstep) {
    if (!first) os << ",";
    first = false;
    os << "[" << static_cells[i].x() << "," << static_cells[i].y() << "]";
  }
  os << "],\"obs_hard\":[";
  const size_t hstep = std::max<size_t>(1, hard_cells.size() / 900);
  first = true;
  for (size_t i = 0; i < hard_cells.size(); i += hstep) {
    if (!first) os << ",";
    first = false;
    os << "[" << hard_cells[i].x() << "," << hard_cells[i].y() << "]";
  }
  os << "],\"obs_dyn\":[";
  const size_t dstep = std::max<size_t>(1, dyn_cells.size() / 240);
  first = true;
  for (size_t i = 0; i < dyn_cells.size(); i += dstep) {
    if (!first) os << ",";
    first = false;
    os << "[" << dyn_cells[i].x() << "," << dyn_cells[i].y() << "]";
  }
  os << "]}";

  std_msgs::msg::String sm;
  sm.data = os.str();
  status_pub_->publish(sm);
}

}  // namespace sentry_nav_core

RCLCPP_COMPONENTS_REGISTER_NODE(sentry_nav_core::NavNode)
