#include "chassis_comm/chassis_comm_node.hpp"

#include <errno.h>
#include <fcntl.h>
#include <poll.h>
#include <termios.h>
#include <unistd.h>
#include <yaml-cpp/yaml.h>

#include <chrono>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <rclcpp_components/register_node_macro.hpp>
#include <sstream>

namespace chassis_comm {

namespace {
speed_t toBaud(int baud) {
  switch (baud) {
    case 115200: return B115200;
    case 230400: return B230400;
    case 460800: return B460800;
    case 921600: return B921600;
    default: return B921600;
  }
}
}  // namespace

ChassisCommNode::ChassisCommNode(const rclcpp::NodeOptions& options) : Node("chassis_comm", options) {
  const std::string hw_cfg = declare_parameter<std::string>("hardware_config", "config/hardware.yaml");
  transport_ = declare_parameter<std::string>("transport", "");
  serial_port_ = declare_parameter<std::string>("serial_port", "");
  std::string proto_str = declare_parameter<std::string>("protocol", "");

  if (std::filesystem::exists(hw_cfg)) {
    try {
      const YAML::Node root = YAML::LoadFile(hw_cfg);
      if (const auto ch = root["chassis"]) {
        if (transport_.empty()) transport_ = ch["transport"].as<std::string>("sim");
        if (serial_port_.empty()) serial_port_ = ch["serial_port"].as<std::string>("/dev/pnav_mcu");
        if (proto_str.empty() && ch["protocol"]) proto_str = ch["protocol"].as<std::string>("v2");
        serial_baud_ = ch["serial_baud"].as<int>(921600);
        const double rx_to = ch["rx_timeout_s"].as<double>(rx_timeout_s_);
        if (std::isfinite(rx_to) && rx_to > 0.02) rx_timeout_s_ = rx_to;
        const double recon = ch["reconnect_interval_s"].as<double>(reconnect_interval_s_);
        if (std::isfinite(recon) && recon >= 0.1) reconnect_interval_s_ = recon;
        encoder_sign_ = ch["encoder_yaw_sign"].as<double>(1.0);
      }
    } catch (const std::exception& e) {
      RCLCPP_WARN(get_logger(), "Failed parsing %s: %s", hw_cfg.c_str(), e.what());
    }
  }
  if (transport_.empty()) transport_ = "sim";
  if (serial_port_.empty()) serial_port_ = "/dev/pnav_mcu";
  if (proto_str == "rmpp_v1" || proto_str == "v1") {
    protocol_ = WireProtocol::RmppV1;
  } else {
    protocol_ = WireProtocol::V2;
  }
  parser_.setProtocol(protocol_);

  cmd_vel_sub_ = create_subscription<geometry_msgs::msg::Twist>(
      "/cmd_vel", 20, [this](const geometry_msgs::msg::Twist::ConstSharedPtr m) {
        if (!std::isfinite(m->linear.x) || !std::isfinite(m->linear.y) || !std::isfinite(m->angular.z)) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000, "Ignoring non-finite /cmd_vel message");
          return;
        }
        DownlinkCmd cmd;
        bool pause_tx = false;
        {
          std::lock_guard<std::mutex> lk(mtx_);
          latest_cmd_.vx_gimbal = static_cast<float>(m->linear.x);
          latest_cmd_.vy_gimbal = static_cast<float>(m->linear.y);
          latest_cmd_.wr_radps = static_cast<float>(m->angular.z);
          cmd = latest_cmd_;
          pause_tx = pause_tx_for_lock_;
        }
        // Pure transparent relay: transmit strictly when a fresh /cmd_vel arrives (no synthetic replay or zeroing).
        if (!pause_tx) {
          transmitDownlink(cmd);
        }
      });
  yaw_mode_sub_ = create_subscription<std_msgs::msg::UInt8>(
      "/chassis/yaw_mode", 20, [this](const std_msgs::msg::UInt8::ConstSharedPtr m) {
        if (m->data > WIRE_TUNNEL_DUCK) {
          RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 2000,
                               "Ignoring invalid /chassis/yaw_mode=%u (valid 0..%u)",
                               static_cast<unsigned>(m->data), static_cast<unsigned>(WIRE_TUNNEL_DUCK));
          return;
        }
        std::lock_guard<std::mutex> lk(mtx_);
        latest_cmd_.yaw_mode = m->data;
      });
  pause_tx_sub_ = create_subscription<std_msgs::msg::Bool>(
      "/chassis/pause_tx", 10, [this](const std_msgs::msg::Bool::ConstSharedPtr m) {
        std::lock_guard<std::mutex> lk(mtx_);
        pause_tx_for_lock_ = m->data;
      });
  odom_sub_ = create_subscription<nav_msgs::msg::Odometry>(
      "/localization/odometry", 20, [this](const nav_msgs::msg::Odometry::ConstSharedPtr m) {
        if (!std::isfinite(m->pose.pose.position.x) || !std::isfinite(m->pose.pose.position.y)) return;
        std::lock_guard<std::mutex> lk(mtx_);
        latest_cmd_.self_x = static_cast<float>(m->pose.pose.position.x);
        latest_cmd_.self_y = static_cast<float>(m->pose.pose.position.y);
      });
  sim_goal_sub_ = create_subscription<geometry_msgs::msg::PointStamped>(
      "/chassis/sim_goal_xy", 10, [this](const geometry_msgs::msg::PointStamped::ConstSharedPtr m) {
        if (!std::isfinite(m->point.x) || !std::isfinite(m->point.y)) return;
        std::lock_guard<std::mutex> lk(mtx_);
        latest_fb_.goal_valid = 1;
        latest_fb_.goal_x = static_cast<float>(m->point.x);
        latest_fb_.goal_y = static_cast<float>(m->point.y);
      });

  yaw_enc_pub_ = create_publisher<std_msgs::msg::Float32>("/chassis/big_yaw", 50);
  fold_state_pub_ = create_publisher<std_msgs::msg::UInt8>("/chassis/fold_state", 50);
  goal_valid_pub_ = create_publisher<std_msgs::msg::Bool>("/chassis/goal_valid", 20);
  goal_pub_ = create_publisher<geometry_msgs::msg::PointStamped>("/nav/goal_xy", 10);
  status_pub_ = create_publisher<std_msgs::msg::String>("/chassis/status_json", 10);

  rx_timer_ = create_wall_timer(std::chrono::milliseconds(5), [this] { onRxTimer(); });       // 200 Hz
  status_timer_ = create_wall_timer(std::chrono::milliseconds(100), [this] { publishStatusJson(); });

  RCLCPP_INFO(get_logger(), "chassis_comm pure-relay started (transport=%s, protocol=%s, port=%s)",
              transport_.c_str(), wireProtocolName(protocol_), serial_port_.c_str());
}

ChassisCommNode::~ChassisCommNode() {
  std::lock_guard<std::mutex> slk(serial_mtx_);
  closeSerial();
}

void ChassisCommNode::closeSerial() {
  if (serial_fd_ >= 0) {
    ::tcflush(serial_fd_, TCIOFLUSH);
    ::close(serial_fd_);
    serial_fd_ = -1;
  }
}

void ChassisCommNode::openSerialIfNeeded() {
  if (transport_ == "sim" || serial_fd_ >= 0) return;
  const auto steady_now = std::chrono::steady_clock::now();
  if (has_reconnect_attempt_ &&
      std::chrono::duration<double>(steady_now - last_reconnect_tp_).count() < reconnect_interval_s_) {
    return;
  }
  last_reconnect_tp_ = steady_now;
  has_reconnect_attempt_ = true;

  int fd = ::open(serial_port_.c_str(), O_RDWR | O_NOCTTY | O_NONBLOCK);
  if (fd < 0) {
    RCLCPP_WARN_THROTTLE(get_logger(), *get_clock(), 5000,
                         "Failed to open chassis serial port %s (errno=%d)",
                         serial_port_.c_str(), errno);
    return;
  }

  struct termios tty{};
  if (::tcgetattr(fd, &tty) == 0) {
    ::cfmakeraw(&tty);
    const speed_t spd = toBaud(serial_baud_);
    ::cfsetispeed(&tty, spd);
    ::cfsetospeed(&tty, spd);
    tty.c_cflag |= (CLOCAL | CREAD);
    tty.c_cflag &= ~CRTSCTS;
    tty.c_cc[VMIN] = 0;
    tty.c_cc[VTIME] = 0;
    if (::tcsetattr(fd, TCSANOW, &tty) != 0) {
      RCLCPP_WARN(get_logger(), "tcsetattr failed on %s (errno=%d)", serial_port_.c_str(), errno);
    }
    ::tcflush(fd, TCIOFLUSH);
  }
  serial_fd_ = fd;
  parser_.reset();
  RCLCPP_INFO(get_logger(), "Opened chassis serial port %s", serial_port_.c_str());
}

void ChassisCommNode::transmitDownlink(const DownlinkCmd& cmd) {
  if (transport_ == "sim") {
    std::lock_guard<std::mutex> lk(mtx_);
    ++tx_frames_;
    return;
  }

  const auto bytes = encodeDownlink(cmd, protocol_);
  if (bytes.empty()) return;

  std::lock_guard<std::mutex> slk(serial_mtx_);
  openSerialIfNeeded();
  if (serial_fd_ < 0) return;
  const ssize_t n = ::write(serial_fd_, bytes.data(), bytes.size());
  if (n < 0) {
    if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) {
      return;
    }
    RCLCPP_WARN(get_logger(), "Serial TX error (errno=%d); closing port for reconnect", errno);
    closeSerial();
  } else if (n != static_cast<ssize_t>(bytes.size())) {
    RCLCPP_WARN(get_logger(), "Serial partial TX (%zd/%zu); closing port for reconnect", n, bytes.size());
    closeSerial();
  } else {
    std::lock_guard<std::mutex> lk(mtx_);
    ++tx_frames_;
  }
}

void ChassisCommNode::onRxTimer() {
  const double t = now().seconds();
  const auto steady_now = std::chrono::steady_clock::now();
  if (transport_ == "sim") {
    const double dt = (last_sim_t_ > 0.0 && t >= last_sim_t_) ? std::min(0.05, t - last_sim_t_) : 0.005;
    last_sim_t_ = t;
    UplinkFeedback fb;
    {
      std::lock_guard<std::mutex> lk(mtx_);
      if (!pause_tx_for_lock_) {
        const float omega = (latest_cmd_.yaw_mode == WIRE_FREE_SPIN) ? 4.712f : latest_cmd_.wr_radps;
        sim_yaw_enc_ = std::atan2(std::sin(sim_yaw_enc_ - omega * static_cast<float>(dt)),
                                  std::cos(sim_yaw_enc_ - omega * static_cast<float>(dt)));
        latest_fb_.yaw_enc_rad = sim_yaw_enc_;

        constexpr float kSimFoldDurationS = 0.40f;
        const float step = static_cast<float>(dt) / kSimFoldDurationS;
        if (latest_cmd_.yaw_mode == WIRE_TUNNEL_DUCK) {
          sim_fold_progress_ = std::min(1.0f, sim_fold_progress_ + step);
          latest_fb_.fold_state = (sim_fold_progress_ >= 1.0f) ? WIRE_FOLD_FOLDED : WIRE_FOLD_FOLDING;
        } else {
          sim_fold_progress_ = std::max(0.0f, sim_fold_progress_ - step);
          latest_fb_.fold_state = (sim_fold_progress_ <= 0.0f) ? WIRE_FOLD_UNFOLDED : WIRE_FOLD_UNFOLDING;
        }
      }

      fb = latest_fb_;
      ++rx_frames_;
      has_rx_ = true;
      last_rx_tp_ = steady_now;
    }
    std_msgs::msg::Float32 ym;
    ym.data = fb.yaw_enc_rad;
    yaw_enc_pub_->publish(ym);

    std_msgs::msg::UInt8 fs;
    fs.data = fb.fold_state;
    fold_state_pub_->publish(fs);

    std_msgs::msg::Bool gv;
    gv.data = (fb.goal_valid != 0);
    goal_valid_pub_->publish(gv);

    if (fb.goal_valid != 0) {
      geometry_msgs::msg::PointStamped gp;
      gp.header.stamp = now();
      gp.header.frame_id = "map";
      gp.point.x = fb.goal_x;
      gp.point.y = fb.goal_y;
      gp.point.z = 0.0;
      goal_pub_->publish(gp);
    }
    return;
  }

  uint8_t buf[256];
  std::vector<UplinkFeedback> frames;
  {
    std::lock_guard<std::mutex> slk(serial_mtx_);
    openSerialIfNeeded();
    if (serial_fd_ < 0) return;
    struct pollfd pfd{};
    pfd.fd = serial_fd_;
    pfd.events = POLLIN;
    const int pr = ::poll(&pfd, 1, 0);
    if (pr < 0) {
      if (errno != EINTR) closeSerial();
      return;
    }
    if (pfd.revents & (POLLHUP | POLLERR | POLLNVAL)) {
      RCLCPP_WARN(get_logger(), "Serial RX hangup/error (revents=0x%x); closing port for reconnect",
                  static_cast<unsigned>(pfd.revents));
      closeSerial();
      return;
    }
    if (!(pfd.revents & POLLIN)) return;
    // Drain queued USB-CDC URBs in a bounded non-blocking loop so bursts never lag behind the newest frame.
    constexpr int kMaxReadsPerTick = 8;
    for (int iter = 0; iter < kMaxReadsPerTick; ++iter) {
      const ssize_t n = ::read(serial_fd_, buf, sizeof(buf));
      if (n < 0) {
        if (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR) break;
        RCLCPP_WARN(get_logger(), "Serial RX error (errno=%d); closing port for reconnect", errno);
        closeSerial();
        return;
      }
      if (n == 0) {
        if (iter == 0) {
          // Non-blocking poll(POLLIN) + read()==0 indicates EOF/disconnect on USB-CDC or PTY peer.
          RCLCPP_WARN(get_logger(), "Serial RX EOF; closing port for reconnect");
          closeSerial();
          return;
        }
        break;
      }
      auto parsed = parser_.feed(buf, static_cast<size_t>(n));
      frames.insert(frames.end(), parsed.begin(), parsed.end());
    }
  }
  for (auto fb : frames) {
    // MCU feeds back zero-calibrated gimbal yaw encoder; apply sign convention and normalize to [-pi, pi].
    fb.yaw_enc_rad = static_cast<float>(
        std::atan2(std::sin(encoder_sign_ * fb.yaw_enc_rad),
                   std::cos(encoder_sign_ * fb.yaw_enc_rad)));
    {
      std::lock_guard<std::mutex> lk(mtx_);
      if (protocol_ == WireProtocol::RmppV1) {
        // Upstream rmpp_v1 15B 0xA4 omits fold_state; track transition locally from yaw_mode.
        const double dt = (last_sim_t_ > 0.0 && t >= last_sim_t_) ? std::min(0.05, t - last_sim_t_) : 0.005;
        last_sim_t_ = t;
        constexpr float kV1FoldDurationS = 0.40f;
        const float step = static_cast<float>(dt) / kV1FoldDurationS;
        if (latest_cmd_.yaw_mode == WIRE_TUNNEL_DUCK) {
          sim_fold_progress_ = std::min(1.0f, sim_fold_progress_ + step);
          fb.fold_state = (sim_fold_progress_ >= 1.0f) ? WIRE_FOLD_FOLDED : WIRE_FOLD_FOLDING;
        } else {
          sim_fold_progress_ = std::max(0.0f, sim_fold_progress_ - step);
          fb.fold_state = (sim_fold_progress_ <= 0.0f) ? WIRE_FOLD_UNFOLDED : WIRE_FOLD_UNFOLDING;
        }
      }
      latest_fb_ = fb;
      ++rx_frames_;
      has_rx_ = true;
      last_rx_tp_ = steady_now;
    }
    std_msgs::msg::Float32 ym;
    ym.data = fb.yaw_enc_rad;
    yaw_enc_pub_->publish(ym);

    std_msgs::msg::UInt8 fs;
    fs.data = fb.fold_state;
    fold_state_pub_->publish(fs);

    std_msgs::msg::Bool gv;
    gv.data = (fb.goal_valid != 0);
    goal_valid_pub_->publish(gv);

    if (fb.goal_valid != 0) {
      geometry_msgs::msg::PointStamped gp;
      gp.header.stamp = now();
      gp.header.frame_id = "map";
      gp.point.x = fb.goal_x;
      gp.point.y = fb.goal_y;
      goal_pub_->publish(gp);
    }
  }
}

void ChassisCommNode::publishStatusJson() {
  std::ostringstream os;
  os << std::fixed << std::setprecision(3);
  bool fd_open = false;
  uint64_t bad_crc = 0;
  {
    std::lock_guard<std::mutex> slk(serial_mtx_);
    fd_open = (serial_fd_ >= 0);
    bad_crc = parser_.badCrcCount();
  }
  std::lock_guard<std::mutex> lk(mtx_);
  const auto steady_now = std::chrono::steady_clock::now();
  const double rx_age_s =
      has_rx_ ? std::chrono::duration<double>(steady_now - last_rx_tp_).count() : 1e9;
  const bool online = (transport_ == "sim") || (fd_open && rx_age_s >= 0.0 && rx_age_s < rx_timeout_s_);
  auto safeF = [](float v) { return std::isfinite(v) ? v : 0.0f; };
  os << "{"
     << "\"transport\":\"" << transport_ << "\","
     << "\"protocol\":\"" << wireProtocolName(protocol_) << "\","
     << "\"port\":\"" << serial_port_ << "\","
     << "\"online\":" << (online ? "true" : "false") << ","
     << "\"pause_tx\":" << (pause_tx_for_lock_ ? "true" : "false") << ","
     << "\"tx_frames\":" << tx_frames_ << ","
     << "\"rx_frames\":" << rx_frames_ << ","
     << "\"bad_crc\":" << bad_crc << ","
     << "\"yaw_enc\":" << safeF(latest_fb_.yaw_enc_rad) << ","
     << "\"fold_state\":" << static_cast<int>(latest_fb_.fold_state) << ","
     << "\"fold_state_name\":\"" << foldStateName(latest_fb_.fold_state) << "\","
     << "\"goal_valid\":" << static_cast<int>(latest_fb_.goal_valid) << ","
     << "\"goal_x\":" << safeF(latest_fb_.goal_x) << ","
     << "\"goal_y\":" << safeF(latest_fb_.goal_y) << ","
     << "\"tx\":{\"yaw_mode\":" << static_cast<int>(latest_cmd_.yaw_mode)
     << ",\"vx\":" << safeF(latest_cmd_.vx_gimbal)
     << ",\"vy\":" << safeF(latest_cmd_.vy_gimbal)
     << ",\"wr\":" << safeF(latest_cmd_.wr_radps) << "}"
     << "}";
  std_msgs::msg::String sm;
  sm.data = os.str();
  status_pub_->publish(sm);
}

}  // namespace chassis_comm

RCLCPP_COMPONENTS_REGISTER_NODE(chassis_comm::ChassisCommNode)
