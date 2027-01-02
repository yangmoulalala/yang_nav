#include <gtest/gtest.h>
#include <tf2_ros/static_transform_broadcaster.h>

#include <atomic>
#include <chrono>
#include <cmath>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <geometry_msgs/msg/transform_stamped.hpp>
#include <localization_interfaces/msg/chassis_command.hpp>
#include <localization_interfaces/msg/frontend_odometry.hpp>
#include <localization_interfaces/msg/frontend_session.hpp>
#include <localization_interfaces/srv/reset_frontend.hpp>
#include <nav_msgs/msg/odometry.hpp>
#include <rcl_interfaces/msg/log.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/imu.hpp>
#include <sensor_msgs/msg/point_cloud2.hpp>
#include <sensor_msgs/point_cloud2_iterator.hpp>
#include <string>
#include <system_error>
#include <thread>
#include <vector>

#include "node.hpp"

namespace {

class RclcppGuard {
public:
    RclcppGuard() {
        if (!rclcpp::ok())
            rclcpp::init(0, nullptr);
    }
    ~RclcppGuard() {
        if (rclcpp::ok())
            rclcpp::shutdown();
    }
};

struct TempYamlCleanup {
    std::filesystem::path path;
    ~TempYamlCleanup() {
        std::error_code ec;
        if (!path.empty())
            std::filesystem::remove(path, ec);
    }
};

std::string writeFrontendTestYaml(const std::string& filename,
                                  bool coordinated_reset,
                                  double max_imu_interval = 0.1) {
    const auto path = std::filesystem::temp_directory_path() / filename;
    std::ofstream ofs(path);
    ofs << "zlio:\n"
        << "  ros__parameters:\n"
        << "    frames:\n"
        << "      world: odom\n"
        << "      imu: imu\n"
        << "      lidar: livox_frame\n"
        << "      base: imu\n"
        << "    input:\n"
        << "      type: pointcloud2\n"
        << "      point_time_field: offset_time\n"
        << "      point_time_scale: 1.0e-9\n"
        << "      point_time_absolute: false\n"
        << "      livox_use_timebase: false\n"
        << "      imu_acceleration_scale: 1.0\n"
        << "      imu_history_seconds: 30.0\n"
        << "      maximum_imu_interval: " << max_imu_interval << "\n"
        << "      maximum_imu_samples: 65536\n"
        << "      maximum_buffered_points: 1000000\n"
        << "      maximum_queue_events: 8192\n"
        << "    output:\n"
        << "      resolution: 0.10\n"
        << "      publish_tf: false\n"
        << "      base_extrinsic_tolerance: 0.2\n"
        << "    session:\n"
        << "      wait_for_start: false\n"
        << "      reset_mode: warm\n"
        << "      coordinated_reset: " << (coordinated_reset ? "true" : "false") << "\n"
        << "    sensor:\n"
        << "      gravity: 9.81\n"
        << "      minimum_range: 0.3\n"
        << "      maximum_range: 100.0\n"
        << "    initialization:\n"
        << "      accel_bias: [0.0, 0.0, 0.0]\n"
        << "      accel_bias_std: [0.3, 0.3, 0.3]\n"
        << "      window_frames: 4\n"
        << "      seed_imu_samples: 10\n"
        << "      maximum_refinements: 15\n"
        << "      sample_size: 0.2\n"
        << "      fallback_sample_size: 0.1\n"
        << "      minimum_sampled_points: 50\n"
        << "      minimum_directional_support: 5.0\n"
        << "      relative_cost_tolerance: [0.05, 0.01]\n"
        << "      registration:\n"
        << "        voxel_size: 0.5\n"
        << "        neighbors: 5\n"
        << "        minimum_map_points: 50\n"
        << "        maximum_iterations: 4\n"
        << "        plane_residual_tolerance: 0.1\n"
        << "        prior_covariance_scale: 1000.0\n"
        << "        rotation_tolerance: 0.0002\n"
        << "        position_tolerance: 0.0002\n"
        << "        gyro_variance: 0.1\n"
        << "        accel_variance: 1.0\n"
        << "        bias_variance: 0.0001\n"
        << "        initial_state_variance: 0.0001\n"
        << "        initial_bias_variance: 0.00001\n"
        << "      optimization:\n"
        << "        voxel_size: 1.0\n"
        << "        maximum_depth: 2\n"
        << "        minimum_points: 5\n"
        << "        minimum_planes: 6\n"
        << "        plane_variance: [0.02, 0.0025]\n"
        << "        plane_eigenvalue_ratio: 0.25\n"
        << "        plane_middle_ratio: 0.12\n"
        << "        imu_weight: 0.0001\n"
        << "        thread_count: 2\n"
        << "        maximum_iterations: 3\n"
        << "        gyro_variance: 0.01\n"
        << "        accel_variance: 1.0\n"
        << "        gyro_bias_psd: 0.0001\n"
        << "        accel_bias_psd: 0.0001\n"
        << "      uncertainty:\n"
        << "        allow_configured_fallback: true\n"
        << "        state_variance: [1.0, 1.0, 1.0, 0.0001, 0.001]\n"
        << "    filter:\n"
        << "      association_threads: 1\n"
        << "      maximum_iterations: 5\n"
        << "      convergence_tolerance: 0.001\n"
        << "      gyro_variance: 0.25\n"
        << "      accel_variance: 0.5\n"
        << "      gyro_bias_psd: 0.00000133\n"
        << "      accel_bias_psd: 0.0000215\n"
        << "    map:\n"
        << "      voxel_size: 1.0\n"
        << "      maximum_roots: 100000\n"
        << "      range_sigma: 0.02\n"
        << "      angle_sigma_degrees: 0.05\n"
        << "    sampling:\n"
        << "      initial_size: 0.25\n"
        << "      minimum_size: 0.05\n"
        << "      maximum_size: 1.0\n"
        << "      history_size: 5\n"
        << "      minimum_points: 100.0\n"
        << "      maximum_points: 4000.0\n"
        << "      scale_threshold: 30.0\n"
        << "      exponent: 2.0\n"
        << "      proportional_scale: 0.1\n"
        << "      derivative_scale: 0.2\n"
        << "      proportional_minimum: 0.000001\n"
        << "      proportional_maximum: 0.0001\n"
        << "      derivative_minimum: 0.000000001\n"
        << "      derivative_maximum: 0.0000001\n"
        << "    window:\n"
        << "      maximum_interval: 0.12\n"
        << "      minimum_interval: 0.03\n"
        << "      normalized_error: 2.0\n";
    return path.string();
}

builtin_interfaces::msg::Time stampNs(std::int64_t ns) {
    builtin_interfaces::msg::Time t;
    t.sec = static_cast<std::int32_t>(ns / 1000000000LL);
    t.nanosec = static_cast<std::uint32_t>(ns % 1000000000LL);
    return t;
}

sensor_msgs::msg::Imu makeImu(std::int64_t t_ns, double ax = 0.0, double ay = 0.0, double az = 9.81) {
    sensor_msgs::msg::Imu msg;
    msg.header.stamp = stampNs(t_ns);
    msg.header.frame_id = "imu";
    msg.linear_acceleration.x = ax;
    msg.linear_acceleration.y = ay;
    msg.linear_acceleration.z = az;
    return msg;
}

struct PointXYZTime {
    float x;
    float y;
    float z;
    std::uint32_t offset_time;
};

sensor_msgs::msg::PointCloud2 makeCloud(std::int64_t begin_ns, const std::vector<PointXYZTime>& pts) {
    sensor_msgs::msg::PointCloud2 cloud;
    cloud.header.stamp = stampNs(begin_ns);
    cloud.header.frame_id = "livox_frame";
    cloud.height = 1;
    cloud.width = static_cast<std::uint32_t>(pts.size());
    cloud.is_bigendian = false;
    cloud.is_dense = true;

    sensor_msgs::PointCloud2Modifier modifier(cloud);
    modifier.setPointCloud2Fields(4, "x", 1, sensor_msgs::msg::PointField::FLOAT32, "y", 1,
                                  sensor_msgs::msg::PointField::FLOAT32, "z", 1,
                                  sensor_msgs::msg::PointField::FLOAT32, "offset_time", 1,
                                  sensor_msgs::msg::PointField::UINT32);
    modifier.resize(pts.size());
    sensor_msgs::PointCloud2Iterator<float> ix(cloud, "x"), iy(cloud, "y"), iz(cloud, "z");
    sensor_msgs::PointCloud2Iterator<std::uint32_t> it(cloud, "offset_time");
    for (const auto& p : pts) {
        *ix = p.x;
        *iy = p.y;
        *iz = p.z;
        *it = p.offset_time;
        ++ix;
        ++iy;
        ++iz;
        ++it;
    }
    return cloud;
}

template <typename YShiftFn>
std::vector<PointXYZTime> makeShiftedRoomBoxPoints(std::int64_t begin_ns,
                                                   std::uint32_t duration_ns,
                                                   YShiftFn&& y_shift_m) {
    std::vector<PointXYZTime> pts;
    std::vector<std::array<float, 3>> raw;
    for (int i = -4; i <= 4; ++i) {
        for (int j = -4; j <= 4; ++j) {
            const float a = 0.45f * static_cast<float>(i);
            const float b = 0.45f * static_cast<float>(j);
            raw.push_back({3.5f, a, b});
            raw.push_back({-3.5f, a, b});
            raw.push_back({a, 3.5f, b});
            raw.push_back({a, -3.5f, b});
            raw.push_back({a, b, 2.5f});
            raw.push_back({a, b, -1.5f});
        }
    }
    pts.reserve(raw.size());
    for (std::size_t idx = 0; idx < raw.size(); ++idx) {
        const std::uint32_t off =
            std::min(static_cast<std::uint32_t>((idx * duration_ns) / raw.size()), duration_ns);
        const float dy = static_cast<float>(y_shift_m(begin_ns + static_cast<std::int64_t>(off)));
        pts.push_back({raw[idx][0], raw[idx][1] - dy, raw[idx][2], off});
    }
    return pts;
}

std::vector<PointXYZTime> makeRoomBoxPoints(std::uint32_t duration_ns) {
    return makeShiftedRoomBoxPoints(0, duration_ns, [](std::int64_t) { return 0.0; });
}

std::vector<PointXYZTime> makeWeakSinglePlanePoints(std::uint32_t duration_ns) {
    std::vector<PointXYZTime> pts;
    for (int i = 0; i < 64; ++i) {
        const float x = -3.0f + 0.1f * static_cast<float>(i % 8);
        const float y = -3.0f + 0.1f * static_cast<float>(i / 8);
        const std::uint32_t off = static_cast<std::uint32_t>((i * duration_ns) / 64);
        pts.push_back({x, y, -1.5f, std::min(off, duration_ns)});
    }
    return pts;
}

class StaticExtrinsicBroadcaster {
public:
    StaticExtrinsicBroadcaster() : node_(std::make_shared<rclcpp::Node>("zlio_test_static_tf")) {
        broadcaster_ = std::make_shared<tf2_ros::StaticTransformBroadcaster>(node_);
        geometry_msgs::msg::TransformStamped tf;
        tf.header.frame_id = "imu";
        tf.child_frame_id = "livox_frame";
        tf.transform.rotation.w = 1.0;
        broadcaster_->sendTransform(tf);
    }
    rclcpp::Node::SharedPtr node() const { return node_; }

private:
    rclcpp::Node::SharedPtr node_;
    std::shared_ptr<tf2_ros::StaticTransformBroadcaster> broadcaster_;
};

}  // namespace

TEST(OdometryNodeRecoveryTest, PhysicalFuseTriggersCleanColdRecoveryAndResetsAttemptDiagnostics) {
    RclcppGuard guard;
    const std::string yaml = writeFrontendTestYaml("zlio_recovery_fuse_test.yaml", false);
    TempYamlCleanup yaml_cleanup{yaml};

    StaticExtrinsicBroadcaster static_tf;
    rclcpp::executors::SingleThreadedExecutor tf_exec;
    tf_exec.add_node(static_tf.node());
    std::atomic<bool> stop_tf{false};
    std::thread tf_thread([&] {
        while (!stop_tf.load()) {
            tf_exec.spin_some();
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    });

    rclcpp::NodeOptions opts;
    opts.arguments({"--ros-args", "--params-file", yaml});
    auto zlio_node = std::make_shared<zlio::ros::OdometryNode>(opts);
    stop_tf.store(true);
    tf_thread.join();

    auto tester = std::make_shared<rclcpp::Node>("zlio_fuse_tester");
    std::vector<localization_interfaces::msg::FrontendSession> sessions;
    std::vector<localization_interfaces::msg::FrontendOdometry> preds;
    std::vector<nav_msgs::msg::Odometry> odoms;
    std::vector<std::string> logs;

    auto session_sub = tester->create_subscription<localization_interfaces::msg::FrontendSession>(
        "frontend/session", rclcpp::QoS(10).reliable().transient_local(),
        [&](const localization_interfaces::msg::FrontendSession::SharedPtr m) { sessions.push_back(*m); });
    auto pred_sub = tester->create_subscription<localization_interfaces::msg::FrontendOdometry>(
        "frontend/odometry", 100,
        [&](const localization_interfaces::msg::FrontendOdometry::SharedPtr m) { preds.push_back(*m); });
    auto odom_sub = tester->create_subscription<nav_msgs::msg::Odometry>(
        "odometry", 100, [&](const nav_msgs::msg::Odometry::SharedPtr m) { odoms.push_back(*m); });
    auto rosout_sub = tester->create_subscription<rcl_interfaces::msg::Log>(
        "/rosout", 200, [&](const rcl_interfaces::msg::Log::SharedPtr m) { logs.push_back(m->msg); });

    auto imu_pub = tester->create_publisher<sensor_msgs::msg::Imu>(
        "imu", rclcpp::SensorDataQoS().keep_last(500));
    auto cloud_pub = tester->create_publisher<sensor_msgs::msg::PointCloud2>(
        "lidar", rclcpp::SensorDataQoS().keep_last(100));

    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(zlio_node);
    exec.add_node(tester);

    auto pump = [&](int ms) {
        const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
        while (std::chrono::steady_clock::now() < end) {
            exec.spin_some();
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    };

    const auto disc_end = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < disc_end &&
           (imu_pub->get_subscription_count() == 0 || cloud_pub->get_subscription_count() == 0 ||
            session_sub->get_publisher_count() == 0 || pred_sub->get_publisher_count() == 0 ||
            odom_sub->get_publisher_count() == 0 || rosout_sub->get_publisher_count() == 0)) {
        pump(10);
    }
    ASSERT_GT(imu_pub->get_subscription_count(), 0U);
    ASSERT_GT(cloud_pub->get_subscription_count(), 0U);
    ASSERT_GT(rosout_sub->get_publisher_count(), 0U);

    // 1. Feed valid room scans + 200Hz IMU so epoch 0 initializes on attempt 1
    std::int64_t t_ns = 1000000000LL;
    const auto room_pts = makeRoomBoxPoints(40000000U);
    for (int frame = 0; frame < 8; ++frame) {
        for (int k = 0; k < 20; ++k) {
            imu_pub->publish(makeImu(t_ns));
            t_ns += 5000000LL;
            exec.spin_some();
        }
        cloud_pub->publish(makeCloud(t_ns - 60000000LL, room_pts));
        pump(30);
    }
    pump(200);
    ASSERT_FALSE(preds.empty()) << "Expected epoch 0 FrontendOdometry after initialization (sessions="
                                << sessions.size() << ")";
    EXPECT_EQ(preds.back().epoch, 0U);
    EXPECT_TRUE(std::any_of(logs.begin(), logs.end(), [](const std::string& s) {
        return s.find("initialization complete after 1 attempt(s)") != std::string::npos;
    }));

    // 2. Inject extreme acceleration to trip physical velocity fuse (> 5.0 m/s)
    for (int k = 0; k < 25; ++k) {
        imu_pub->publish(makeImu(t_ns, 0.0, 200.0, 9.81));
        t_ns += 5000000LL;
        exec.spin_some();
    }
    cloud_pub->publish(makeCloud(t_ns - 60000000LL, room_pts));
    pump(200);

    ASSERT_FALSE(sessions.empty());
    EXPECT_EQ(sessions.back().epoch, 1U);
    EXPECT_FALSE(sessions.back().reset_required);
    EXPECT_FALSE(sessions.back().failed);

    EXPECT_FALSE(std::any_of(logs.begin(), logs.end(), [](const std::string& s) {
        return s.find("warm recovering") != std::string::npos;
    })) << "Physical fuse must NOT claim warm recovering when cancelling queue for cold recovery!";
    EXPECT_TRUE(std::any_of(logs.begin(), logs.end(), [](const std::string& s) {
        return s.find("ZLIO physical fuse triggered") != std::string::npos &&
               s.find("cold re-init") != std::string::npos;
    }));

    // 3. In epoch 1, IMU-only data must NOT publish stale/fake /odometry or /frontend/odometry
    preds.clear();
    odoms.clear();
    logs.clear();
    for (int k = 0; k < 20; ++k) {
        imu_pub->publish(makeImu(t_ns));
        t_ns += 5000000LL;
        exec.spin_some();
    }
    pump(60);
    EXPECT_TRUE(preds.empty()) << "Epoch 1 must not publish /frontend/odometry before valid LiDAR init";
    EXPECT_TRUE(odoms.empty()) << "Epoch 1 must not publish /odometry before valid LiDAR init";

    // 4. Feed weak single-plane scans in epoch 1 -> attempt 1 rejection MUST be logged (logged_attempts_ reset!)
    const auto weak_pts = makeWeakSinglePlanePoints(40000000U);
    for (int frame = 0; frame < 6; ++frame) {
        for (int k = 0; k < 20; ++k) {
            imu_pub->publish(makeImu(t_ns));
            t_ns += 5000000LL;
            exec.spin_some();
        }
        cloud_pub->publish(makeCloud(t_ns - 60000000LL, weak_pts));
        pump(30);
    }
    pump(120);
    EXPECT_TRUE(std::any_of(logs.begin(), logs.end(), [](const std::string& s) {
        return s.find("initialization attempt 1 rejected") != std::string::npos;
    })) << "New cold session must reset logged_attempts_ so attempt 1 diagnostics are not suppressed!";
    EXPECT_TRUE(odoms.empty());

    // 5. Feed valid room scans -> epoch 1 completes initialization and publishes epoch=1 odometry
    for (int frame = 0; frame < 8; ++frame) {
        for (int k = 0; k < 20; ++k) {
            imu_pub->publish(makeImu(t_ns));
            t_ns += 5000000LL;
            exec.spin_some();
        }
        cloud_pub->publish(makeCloud(t_ns - 60000000LL, room_pts));
        pump(30);
    }
    pump(200);
    ASSERT_FALSE(preds.empty());
    EXPECT_EQ(preds.back().epoch, 1U);
    EXPECT_FALSE(odoms.empty());
}

TEST(OdometryNodeRecoveryTest, CoordinatedResetAfterInterruptActivatesColdSessionWithoutBoundary) {
    RclcppGuard guard;
    const std::string yaml = writeFrontendTestYaml("zlio_recovery_coord_test.yaml", true);
    TempYamlCleanup yaml_cleanup{yaml};

    StaticExtrinsicBroadcaster static_tf;
    rclcpp::executors::SingleThreadedExecutor tf_exec;
    tf_exec.add_node(static_tf.node());
    std::atomic<bool> stop_tf{false};
    std::thread tf_thread([&] {
        while (!stop_tf.load()) {
            tf_exec.spin_some();
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    });

    rclcpp::NodeOptions opts;
    opts.arguments({"--ros-args", "--params-file", yaml});
    auto zlio_node = std::make_shared<zlio::ros::OdometryNode>(opts);
    stop_tf.store(true);
    tf_thread.join();

    auto tester = std::make_shared<rclcpp::Node>("zlio_coord_tester");
    std::vector<localization_interfaces::msg::FrontendSession> sessions;
    auto session_sub = tester->create_subscription<localization_interfaces::msg::FrontendSession>(
        "frontend/session", rclcpp::QoS(10).reliable().transient_local(),
        [&](const localization_interfaces::msg::FrontendSession::SharedPtr m) { sessions.push_back(*m); });
    auto imu_pub = tester->create_publisher<sensor_msgs::msg::Imu>(
        "imu", rclcpp::SensorDataQoS().keep_last(500));
    auto cloud_pub = tester->create_publisher<sensor_msgs::msg::PointCloud2>(
        "lidar", rclcpp::SensorDataQoS().keep_last(100));
    auto reset_client = tester->create_client<localization_interfaces::srv::ResetFrontend>("/zlio/reset_internal");

    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(zlio_node);
    exec.add_node(tester);

    auto pump = [&](int ms) {
        const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
        while (std::chrono::steady_clock::now() < end) {
            exec.spin_some();
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    };

    const auto disc_end = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < disc_end &&
           (imu_pub->get_subscription_count() == 0 || cloud_pub->get_subscription_count() == 0 ||
            session_sub->get_publisher_count() == 0)) {
        pump(10);
    }
    ASSERT_GT(imu_pub->get_subscription_count(), 0U);
    ASSERT_GT(cloud_pub->get_subscription_count(), 0U);

    std::int64_t t_ns = 1000000000LL;
    const auto room_pts = makeRoomBoxPoints(40000000U);
    for (int frame = 0; frame < 8; ++frame) {
        for (int k = 0; k < 20; ++k) {
            imu_pub->publish(makeImu(t_ns));
            t_ns += 5000000LL;
            exec.spin_some();
        }
        cloud_pub->publish(makeCloud(t_ns - 60000000LL, room_pts));
        pump(30);
    }
    pump(200);

    // Trigger IMU discontinuity (> 0.1s gap) -> coordinated_reset_ sets reset_required=true
    t_ns += 250000000LL;
    imu_pub->publish(makeImu(t_ns));
    pump(150);

    ASSERT_FALSE(sessions.empty());
    EXPECT_EQ(sessions.back().epoch, 0U);
    EXPECT_TRUE(sessions.back().reset_required);
    EXPECT_FALSE(sessions.back().failed);

    ASSERT_TRUE(reset_client->wait_for_service(std::chrono::seconds(2)));
    auto req = std::make_shared<localization_interfaces::srv::ResetFrontend::Request>();
    req->requester_instance_id = 42;
    req->transaction_id = 1;
    req->target_epoch = 1;
    auto fut = reset_client->async_send_request(req);
    const auto end = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < end &&
           fut.wait_for(std::chrono::milliseconds(5)) != std::future_status::ready) {
        exec.spin_some();
    }
    ASSERT_EQ(fut.wait_for(std::chrono::seconds(0)), std::future_status::ready);
    const auto resp = fut.get();
    EXPECT_EQ(resp->outcome, localization_interfaces::srv::ResetFrontend::Response::COMPLETED);
    EXPECT_FALSE(resp->has_boundary);
    EXPECT_EQ(resp->target_epoch, 1U);

    pump(50);
    EXPECT_EQ(sessions.back().epoch, 1U);
    EXPECT_FALSE(sessions.back().reset_required);
    EXPECT_FALSE(sessions.back().failed);
}

TEST(OdometryNodeRecoveryTest, CoordinatedResetFuseOnFirstInitializedBatchPerformsLocalColdReinit) {
    RclcppGuard guard;
    const std::string yaml = writeFrontendTestYaml("zlio_recovery_init_fuse_coord_test.yaml", true);
    TempYamlCleanup yaml_cleanup{yaml};

    StaticExtrinsicBroadcaster static_tf;
    rclcpp::executors::SingleThreadedExecutor tf_exec;
    tf_exec.add_node(static_tf.node());
    std::atomic<bool> stop_tf{false};
    std::thread tf_thread([&] {
        while (!stop_tf.load()) {
            tf_exec.spin_some();
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    });

    rclcpp::NodeOptions opts;
    opts.arguments({"--ros-args", "--params-file", yaml});
    auto zlio_node = std::make_shared<zlio::ros::OdometryNode>(opts);
    stop_tf.store(true);
    tf_thread.join();

    auto tester = std::make_shared<rclcpp::Node>("zlio_init_fuse_coord_tester");
    std::vector<localization_interfaces::msg::FrontendSession> sessions;
    std::vector<localization_interfaces::msg::FrontendOdometry> preds;
    std::vector<nav_msgs::msg::Odometry> odoms;
    std::vector<nav_msgs::msg::Odometry> posteriors;
    std::vector<std::string> logs;

    auto session_sub = tester->create_subscription<localization_interfaces::msg::FrontendSession>(
        "frontend/session", rclcpp::QoS(10).reliable().transient_local(),
        [&](const localization_interfaces::msg::FrontendSession::SharedPtr m) { sessions.push_back(*m); });
    auto pred_sub = tester->create_subscription<localization_interfaces::msg::FrontendOdometry>(
        "frontend/odometry", 100,
        [&](const localization_interfaces::msg::FrontendOdometry::SharedPtr m) { preds.push_back(*m); });
    auto odom_sub = tester->create_subscription<nav_msgs::msg::Odometry>(
        "odometry", 100, [&](const nav_msgs::msg::Odometry::SharedPtr m) { odoms.push_back(*m); });
    auto post_sub = tester->create_subscription<nav_msgs::msg::Odometry>(
        "lidar_odometry", 100,
        [&](const nav_msgs::msg::Odometry::SharedPtr m) { posteriors.push_back(*m); });
    auto rosout_sub = tester->create_subscription<rcl_interfaces::msg::Log>(
        "/rosout", 200, [&](const rcl_interfaces::msg::Log::SharedPtr m) { logs.push_back(m->msg); });

    auto imu_pub = tester->create_publisher<sensor_msgs::msg::Imu>(
        "imu", rclcpp::SensorDataQoS().keep_last(500));
    auto cloud_pub = tester->create_publisher<sensor_msgs::msg::PointCloud2>(
        "lidar", rclcpp::SensorDataQoS().keep_last(100));

    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(zlio_node);
    exec.add_node(tester);

    auto pump = [&](int ms) {
        const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
        while (std::chrono::steady_clock::now() < end) {
            exec.spin_some();
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    };

    const auto disc_end = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < disc_end &&
           (imu_pub->get_subscription_count() == 0 || cloud_pub->get_subscription_count() == 0 ||
            session_sub->get_publisher_count() == 0 || pred_sub->get_publisher_count() == 0 ||
            odom_sub->get_publisher_count() == 0 || post_sub->get_publisher_count() == 0)) {
        pump(10);
    }
    ASSERT_GT(imu_pub->get_subscription_count(), 0U);
    ASSERT_GT(cloud_pub->get_subscription_count(), 0U);

    // 1. Feed 5 startup frames (boundary + seed + 3 window frames; 1 short of window_frames=4)
    std::int64_t t_ns = 1000000000LL;
    const auto room_pts = makeRoomBoxPoints(40000000U);
    for (int frame = 0; frame < 5; ++frame) {
        for (int k = 0; k < 20; ++k) {
            imu_pub->publish(makeImu(t_ns));
            t_ns += 5000000LL;
            exec.spin_some();
        }
        cloud_pub->publish(makeCloud(t_ns - 60000000LL, room_pts));
        pump(25);
    }
    ASSERT_TRUE(preds.empty());
    ASSERT_TRUE(odoms.empty());

    // 2. Buffer the 4th window scan (end=t_base+80ms) AND an immediate follow-on scan (end=t_base+130ms)
    //    while IMU only reaches t_base+75ms; then send one valid-gap IMU at t_base+150ms (dt=75ms < 0.1s)
    //    with extreme acceleration so initialization + first processed frame fuse in the SAME collect()!
    const std::int64_t t_base = t_ns;
    for (int k = 0; k < 16; ++k) {  // t_base + 0ms .. t_base + 75ms
        imu_pub->publish(makeImu(t_base + k * 5000000LL));
        exec.spin_some();
    }
    cloud_pub->publish(makeCloud(t_base + 40000000LL, room_pts));  // end = t_base + 80ms
    cloud_pub->publish(makeCloud(t_base + 90000000LL, room_pts));  // end = t_base + 130ms
    pump(30);
    ASSERT_TRUE(preds.empty());

    // Single IMU covering both buffered scans with huge lateral acceleration -> speed > 5 m/s in first batch!
    t_ns = t_base + 150000000LL;
    imu_pub->publish(makeImu(t_ns, 0.0, 400.0, 9.81));
    pump(200);

    EXPECT_TRUE(std::any_of(logs.begin(), logs.end(), [](const std::string& s) {
        return s.find("ZLIO physical fuse triggered") != std::string::npos &&
               s.find("local cold re-init") != std::string::npos;
    })) << "Expected physical fuse on first initialized batch to trigger local cold re-init";
    EXPECT_TRUE(preds.empty()) << "Fused initial batch must never publish /frontend/odometry";
    EXPECT_TRUE(odoms.empty()) << "Fused initial batch must never publish /odometry";
    EXPECT_TRUE(posteriors.empty()) << "Fused initial batch must never publish /lidar_odometry";
    ASSERT_FALSE(sessions.empty());
    EXPECT_EQ(sessions.back().epoch, 0U);
    EXPECT_FALSE(sessions.back().reset_required)
        << "Under coordinated_reset=true, unvalidated first-batch fuse must locally cold re-init rather than waiting for backend coordination";
    EXPECT_FALSE(sessions.back().failed);

    // 3. Subsequent valid LiDAR+IMU in the clean local cold session initializes and publishes cleanly
    logs.clear();
    t_ns += 20000000LL;
    for (int frame = 0; frame < 8; ++frame) {
        for (int k = 0; k < 20; ++k) {
            imu_pub->publish(makeImu(t_ns));
            t_ns += 5000000LL;
            exec.spin_some();
        }
        cloud_pub->publish(makeCloud(t_ns - 60000000LL, room_pts));
        pump(30);
    }
    pump(200);

    EXPECT_TRUE(std::any_of(logs.begin(), logs.end(), [](const std::string& s) {
        return s.find("initialization complete after 1 attempt(s)") != std::string::npos;
    })) << "Local cold re-init must reset logged_attempts_ cleanly";
    ASSERT_FALSE(preds.empty());
    EXPECT_EQ(preds.back().epoch, 0U);
    EXPECT_FALSE(odoms.empty());
}

TEST(OdometryNodeRecoveryTest, MultiResultFirstInitializedBatchChecksChronologicalStepsWithoutFalseJump) {
    RclcppGuard guard;
    // Allow a single 0.34s IMU step so one collect() after initialization yields >= 3 results
    // whose total displacement exceeds 0.40m while every sequential step stays < 0.40m (and v < 5 m/s).
    const std::string yaml =
        writeFrontendTestYaml("zlio_multi_result_first_batch_test.yaml", true, 0.40);
    TempYamlCleanup yaml_cleanup{yaml};

    StaticExtrinsicBroadcaster static_tf;
    rclcpp::executors::SingleThreadedExecutor tf_exec;
    tf_exec.add_node(static_tf.node());
    std::atomic<bool> stop_tf{false};
    std::thread tf_thread([&] {
        while (!stop_tf.load()) {
            tf_exec.spin_some();
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    });

    rclcpp::NodeOptions opts;
    opts.arguments({"--ros-args", "--params-file", yaml});
    auto zlio_node = std::make_shared<zlio::ros::OdometryNode>(opts);
    stop_tf.store(true);
    tf_thread.join();

    auto tester = std::make_shared<rclcpp::Node>("zlio_multi_first_batch_tester");
    std::vector<localization_interfaces::msg::FrontendSession> sessions;
    std::vector<localization_interfaces::msg::FrontendFrame> frames;
    std::vector<localization_interfaces::msg::FrontendOdometry> preds;
    std::vector<nav_msgs::msg::Odometry> posteriors;
    std::vector<std::string> logs;

    auto session_sub = tester->create_subscription<localization_interfaces::msg::FrontendSession>(
        "frontend/session", rclcpp::QoS(10).reliable().transient_local(),
        [&](const localization_interfaces::msg::FrontendSession::SharedPtr m) { sessions.push_back(*m); });
    auto frame_sub = tester->create_subscription<localization_interfaces::msg::FrontendFrame>(
        "frontend/frame", 100,
        [&](const localization_interfaces::msg::FrontendFrame::SharedPtr m) { frames.push_back(*m); });
    auto pred_sub = tester->create_subscription<localization_interfaces::msg::FrontendOdometry>(
        "frontend/odometry", 100,
        [&](const localization_interfaces::msg::FrontendOdometry::SharedPtr m) { preds.push_back(*m); });
    auto post_sub = tester->create_subscription<nav_msgs::msg::Odometry>(
        "lidar_odometry", 100,
        [&](const nav_msgs::msg::Odometry::SharedPtr m) { posteriors.push_back(*m); });
    auto rosout_sub = tester->create_subscription<rcl_interfaces::msg::Log>(
        "/rosout", 200, [&](const rcl_interfaces::msg::Log::SharedPtr m) { logs.push_back(m->msg); });

    auto imu_pub = tester->create_publisher<sensor_msgs::msg::Imu>(
        "imu", rclcpp::SensorDataQoS().keep_last(500));
    auto cloud_pub = tester->create_publisher<sensor_msgs::msg::PointCloud2>(
        "lidar", rclcpp::SensorDataQoS().keep_last(100));

    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(zlio_node);
    exec.add_node(tester);

    auto pump = [&](int ms) {
        const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
        while (std::chrono::steady_clock::now() < end) {
            exec.spin_some();
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    };

    const auto disc_end = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < disc_end &&
           (imu_pub->get_subscription_count() == 0 || cloud_pub->get_subscription_count() == 0 ||
            session_sub->get_publisher_count() == 0 || frame_sub->get_publisher_count() == 0 ||
            pred_sub->get_publisher_count() == 0 || post_sub->get_publisher_count() == 0 ||
            rosout_sub->get_publisher_count() == 0)) {
        pump(10);
    }
    ASSERT_GT(imu_pub->get_subscription_count(), 0U);
    ASSERT_GT(cloud_pub->get_subscription_count(), 0U);

    // 1. Feed 5 static startup frames (1 short of window_frames=4)
    std::int64_t t_ns = 1000000000LL;
    const auto room_pts = makeRoomBoxPoints(40000000U);
    for (int frame = 0; frame < 5; ++frame) {
        for (int k = 0; k < 20; ++k) {
            imu_pub->publish(makeImu(t_ns));
            t_ns += 5000000LL;
            exec.spin_some();
        }
        cloud_pub->publish(makeCloud(t_ns - 60000000LL, room_pts));
        pump(25);
    }
    ASSERT_TRUE(frames.empty());

    // 2. Buffer the 4th startup scan (end=t_base+80ms) plus 3 moving scans ending at
    //    t_base+190ms, +295ms, +400ms while IMU reaches t_base+75ms.
    const std::int64_t t_base = t_ns;
    const std::int64_t t_motion0 = t_base + 75000000LL;
    constexpr double kAccelMax = 26.0;
    constexpr double kSpanS = 0.34;
    auto motionY = [&](std::int64_t pt_ns) -> double {
        if (pt_ns <= t_motion0)
            return 0.0;
        const double s = std::min(kSpanS, static_cast<double>(pt_ns - t_motion0) * 1e-9);
        return (kAccelMax / (6.0 * kSpanS)) * s * s * s;
    };

    for (int k = 0; k < 16; ++k) {  // t_base + 0ms .. t_base + 75ms
        imu_pub->publish(makeImu(t_base + k * 5000000LL));
        exec.spin_some();
    }
    cloud_pub->publish(makeCloud(t_base + 40000000LL, room_pts));  // end = t_base + 80ms
    const std::int64_t scan_begins[3] = {
        t_base + 150000000LL,  // end = t_base + 190ms
        t_base + 255000000LL,  // end = t_base + 295ms
        t_base + 360000000LL,  // end = t_base + 400ms
    };
    for (const auto begin_ns : scan_begins) {
        cloud_pub->publish(makeCloud(
            begin_ns, makeShiftedRoomBoxPoints(begin_ns, 40000000U, motionY)));
    }
    pump(30);
    ASSERT_TRUE(frames.empty());

    // 3. One valid-gap IMU (dt = 0.34s < 0.40s) unlocks initialization AND all 3 buffered scans
    //    in the SAME collect() call. Total displacement > 0.40m, each step < 0.40m, speed < 5.0 m/s.
    imu_pub->publish(makeImu(t_motion0 + 340000000LL, 0.0, kAccelMax, 9.81));
    pump(200);

    EXPECT_FALSE(std::any_of(logs.begin(), logs.end(), [](const std::string& s) {
        return s.find("ZLIO physical fuse triggered") != std::string::npos;
    })) << "Ordered per-step displacement check must not falsely compare results[0] to results.back()!";
    ASSERT_GE(frames.size(), 3U) << "Expected multi-result first initialized batch";
    EXPECT_FALSE(posteriors.empty());
    ASSERT_FALSE(sessions.empty());
    EXPECT_EQ(sessions.back().epoch, 0U);
    EXPECT_FALSE(sessions.back().reset_required);
    EXPECT_FALSE(sessions.back().failed);

    // One subsequent IMU after commit triggers high-rate /frontend/odometry prediction
    imu_pub->publish(makeImu(t_motion0 + 345000000LL, 0.0, kAccelMax, 9.81));
    pump(50);
    EXPECT_FALSE(preds.empty());

    // Verify the test genuinely exercises total displacement > 0.40m across the first batch
    const auto& first_p = frames.front().odometry.pose.pose.position;
    const auto& last_p = frames.back().odometry.pose.pose.position;
    const double batch_span = std::hypot(last_p.x - first_p.x, last_p.y - first_p.y);
    EXPECT_GT(batch_span, 0.40) << "Test batch must span > max_single_step_jump_m (0.40m)";
}

TEST(OdometryNodeRecoveryTest, LidarBlackoutUsesBoundedKinematicDeadReckoningAndWarmResumesOnReturn) {
    RclcppGuard guard;
    const std::string yaml = writeFrontendTestYaml("zlio_blackout_bounded_test.yaml", false);
    TempYamlCleanup yaml_cleanup{yaml};

    StaticExtrinsicBroadcaster static_tf;
    rclcpp::executors::SingleThreadedExecutor tf_exec;
    tf_exec.add_node(static_tf.node());
    std::atomic<bool> stop_tf{false};
    std::thread tf_thread([&] {
        while (!stop_tf.load()) {
            tf_exec.spin_some();
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    });

    rclcpp::NodeOptions opts;
    opts.arguments({"--ros-args", "--params-file", yaml});
    auto zlio_node = std::make_shared<zlio::ros::OdometryNode>(opts);
    stop_tf.store(true);
    tf_thread.join();

    auto tester = std::make_shared<rclcpp::Node>("zlio_blackout_tester");
    std::vector<localization_interfaces::msg::FrontendSession> sessions;
    std::vector<localization_interfaces::msg::FrontendOdometry> preds;
    auto session_sub = tester->create_subscription<localization_interfaces::msg::FrontendSession>(
        "frontend/session", rclcpp::QoS(10).reliable().transient_local(),
        [&](const localization_interfaces::msg::FrontendSession::SharedPtr m) { sessions.push_back(*m); });
    auto pred_sub = tester->create_subscription<localization_interfaces::msg::FrontendOdometry>(
        "frontend/odometry", 500,
        [&](const localization_interfaces::msg::FrontendOdometry::SharedPtr m) { preds.push_back(*m); });
    auto imu_pub = tester->create_publisher<sensor_msgs::msg::Imu>(
        "imu", rclcpp::SensorDataQoS().keep_last(1000));
    auto cloud_pub = tester->create_publisher<sensor_msgs::msg::PointCloud2>(
        "lidar", rclcpp::SensorDataQoS().keep_last(100));
    auto chassis_cmd_pub = tester->create_publisher<localization_interfaces::msg::ChassisCommand>(
        "/chassis/command", 20);

    rclcpp::executors::SingleThreadedExecutor exec;
    exec.add_node(zlio_node);
    exec.add_node(tester);

    auto pump = [&](int ms) {
        const auto end = std::chrono::steady_clock::now() + std::chrono::milliseconds(ms);
        while (std::chrono::steady_clock::now() < end) {
            exec.spin_some();
            std::this_thread::sleep_for(std::chrono::milliseconds(5));
        }
    };

    const auto disc_end = std::chrono::steady_clock::now() + std::chrono::seconds(2);
    while (std::chrono::steady_clock::now() < disc_end &&
           (imu_pub->get_subscription_count() == 0 || cloud_pub->get_subscription_count() == 0 ||
            chassis_cmd_pub->get_subscription_count() == 0 || pred_sub->get_publisher_count() == 0)) {
        pump(10);
    }
    ASSERT_GT(imu_pub->get_subscription_count(), 0U);
    ASSERT_GT(chassis_cmd_pub->get_subscription_count(), 0U);

    // 1. Initialize ZLIO cleanly at epoch 0
    std::int64_t t_ns = 1000000000LL;
    const auto room_pts = makeRoomBoxPoints(40000000U);
    for (int frame = 0; frame < 8; ++frame) {
        for (int k = 0; k < 20; ++k) {
            imu_pub->publish(makeImu(t_ns));
            t_ns += 5000000LL;
            exec.spin_some();
        }
        cloud_pub->publish(makeCloud(t_ns - 60000000LL, room_pts));
        pump(25);
    }
    pump(150);
    ASSERT_FALSE(preds.empty());
    EXPECT_EQ(preds.back().epoch, 0U);
    EXPECT_EQ(preds.back().tracking_state, 0U);
    EXPECT_LT(preds.back().lidar_age_s, 0.15f);

    // 2. Simulate 2.2s LiDAR blackout while raw IMU has a +2.5 m/s^2 lateral bias AND
    //    /chassis/command asks for vx_gimbal = 1.8 m/s (must be capped <= 0.85 m/s in blackout!).
    bool saw_coasting = false;
    bool saw_blackout = false;
    double max_blackout_vx = 0.0;
    preds.clear();
    for (int step = 0; step < 220; ++step) {
        if (step % 5 == 0) {
            localization_interfaces::msg::ChassisCommand cmd;
            cmd.vx_gimbal = 1.8f;
            cmd.vy_gimbal = 0.0f;
            chassis_cmd_pub->publish(cmd);
        }
        // 100Hz IMU (10ms steps) with huge +2.5 m/s^2 lateral bias that would double-integrate to >6m!
        imu_pub->publish(makeImu(t_ns, 0.0, 2.5, 9.81));
        t_ns += 10000000LL;
        exec.spin_some();
        if (step % 20 == 19)
            pump(10);
    }
    pump(80);

    ASSERT_FALSE(preds.empty());
    for (const auto& p : preds) {
        if (p.tracking_state == 1U) saw_coasting = true;
        if (p.tracking_state == 2U) {
            saw_blackout = true;
            max_blackout_vx = std::max(max_blackout_vx, std::abs(p.odometry.twist.twist.linear.x));
        }
    }
    EXPECT_TRUE(saw_coasting) << "Expected COASTING_DEGRADED (tracking_state=1) during 0.15..1.5s gap";
    EXPECT_TRUE(saw_blackout) << "Expected LIDAR_BLACKOUT (tracking_state=2) beyond 1.5s gap";
    EXPECT_GT(preds.back().lidar_age_s, 1.8f);
    // Zero quadratic accelerometer runaway in Y despite +2.5 m/s^2 lateral accel for 2.2s!
    EXPECT_LT(std::abs(preds.back().odometry.pose.pose.position.y), 0.60)
        << "Raw accelerometer double-integrated during LiDAR blackout!";
    // Blackout speed clamped <= 0.85 m/s (allow small transient while ramping down from coasting)!
    EXPECT_LE(std::abs(preds.back().odometry.twist.twist.linear.x), 0.90);
    EXPECT_GT(preds.back().odometry.pose.pose.position.x, 0.50)
        << "Bounded kinematic dead-reckoning should integrate fresh /chassis/command velocity";
    EXPECT_EQ(preds.back().epoch, 0U) << "LiDAR blackout must NOT trigger epoch reset/cold restart!";

    // 3. LiDAR returns after 2.2s blackout -> fast-forward + warm-resume back to TRACKING (state=0) at epoch 0!
    preds.clear();
    for (int frame = 0; frame < 5; ++frame) {
        for (int k = 0; k < 20; ++k) {
            imu_pub->publish(makeImu(t_ns));
            t_ns += 5000000LL;
            exec.spin_some();
        }
        cloud_pub->publish(makeCloud(t_ns - 60000000LL, room_pts));
        pump(35);
    }
    pump(150);
    ASSERT_FALSE(preds.empty());
    EXPECT_EQ(preds.back().epoch, 0U) << "Warm resume after LiDAR blackout must keep epoch 0 (no cold restart)!";
    EXPECT_EQ(preds.back().tracking_state, 0U) << "Must return to TRACKING (0) once LiDAR resumes!";
    EXPECT_LT(preds.back().lidar_age_s, 0.15f);
    ASSERT_FALSE(sessions.empty());
    EXPECT_FALSE(sessions.back().failed);
}
