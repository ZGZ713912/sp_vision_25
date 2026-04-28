#include <array>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <filesystem>
#include <fstream>
#include <list>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <thread>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <eigen3/Eigen/Dense>
#include <fmt/format.h>
#include <opencv2/highgui.hpp>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/hard_sync_snapshot.hpp>
#include <rmcs_msgs/target_snapshot.hpp>
#include <yaml-cpp/yaml.h>

#include "io/camera.hpp"
#include "tasks/auto_aim/planner/planner.hpp"
#include "tasks/auto_aim/solver.hpp"
#include "tasks/auto_aim/target.hpp"
#include "tasks/auto_aim/tracker.hpp"
#include "tasks/auto_aim/yolo.hpp"
#include "tools/img_tools.hpp"

namespace sp_vision_25::bridge {
namespace {

using Clock = std::chrono::steady_clock;

struct AutoAimOutput {
    rmcs_msgs::TargetSnapshot target_snapshot;
    Eigen::Vector3d control_direction = Eigen::Vector3d::Zero();
    bool fire_control = false;
    double plan_yaw = 0.0;
    double plan_pitch = 0.0;
    double plan_yaw_velocity = 0.0;
    double plan_yaw_acceleration = 0.0;
    double plan_pitch_velocity = 0.0;
    double plan_pitch_acceleration = 0.0;
    Clock::time_point timestamp{};
};

Eigen::Quaterniond snapshot_to_pose(const rmcs_msgs::HardSyncSnapshot& snapshot) {
    Eigen::Quaterniond pose{snapshot.qw, snapshot.qx, snapshot.qy, snapshot.qz};
    pose.normalize();
    return pose;
}

Eigen::Vector3d planner_direction(double yaw, double pitch) {
    Eigen::Vector3d direction{
        std::cos(pitch) * std::cos(yaw),
        std::cos(pitch) * std::sin(yaw),
        -std::sin(pitch),
    };
    if (direction.norm() > 1e-9)
        direction.normalize();
    else
        direction.setZero();
    return direction;
}

std::filesystem::path
    resolve_path_parameter(const std::filesystem::path& package_share, const std::string& path) {
    std::filesystem::path result(path);
    if (result.empty())
        return package_share / "configs/standard3.yaml";
    if (result.is_relative())
        result = package_share / result;
    return result.lexically_normal();
}

std::filesystem::path
    resolve_package_asset_path(const std::filesystem::path& package_root, const std::string& path) {
    std::filesystem::path result(path);
    if (result.empty() || result.is_absolute())
        return result;
    return (package_root / result).lexically_normal();
}

std::filesystem::path prepare_runtime_config(
    const std::filesystem::path& config_path, const std::string& component_name) {
    YAML::Node yaml = YAML::LoadFile(config_path.string());

    std::filesystem::path package_root = config_path.parent_path().parent_path();
    if (!std::filesystem::exists(package_root / "assets"))
        package_root = config_path.parent_path();

    constexpr std::array<const char*, 5> path_keys{
        "classify_model", "yolo11_model_path", "yolov8_model_path", "yolov5_model_path", "model",
    };
    for (const char* key : path_keys) {
        if (!yaml[key] || !yaml[key].IsScalar())
            continue;
        yaml[key] = resolve_package_asset_path(package_root, yaml[key].as<std::string>()).string();
    }

    std::filesystem::path runtime_config =
        std::filesystem::temp_directory_path() / (component_name + "_resolved.yaml");
    YAML::Emitter emitter;
    emitter << yaml;

    std::ofstream output(runtime_config);
    if (!output.is_open())
        throw std::runtime_error("Failed to create runtime config: " + runtime_config.string());
    output << emitter.c_str();
    output.close();

    return runtime_config;
}

void draw_reprojected_armor(
    cv::Mat& frame, const auto_aim::Solver& solver, auto_aim::ArmorType armor_type,
    auto_aim::ArmorName armor_name, const Eigen::Vector4d& xyza, const cv::Scalar& color,
    int thickness = 2) {
    const auto image_points = solver.reproject_armor(xyza.head(3), xyza[3], armor_type, armor_name);
    tools::draw_points(frame, image_points, color, thickness);
}

void draw_debug_frame(
    const cv::Mat& source_frame, const std::list<auto_aim::Armor>& armors,
    const std::list<auto_aim::Target>& targets, const auto_aim::Solver& solver,
    const auto_aim::Tracker& tracker) {
    auto debug_frame = source_frame.clone();

    tools::draw_text(
        debug_frame, fmt::format("[{}] targets={}", tracker.state(), targets.size()), {10, 30},
        {255, 255, 255});

    for (const auto& armor : armors) {
        auto info = fmt::format(
            "{:.2f} {} {} {}", armor.confidence, auto_aim::COLORS[armor.color],
            auto_aim::ARMOR_NAMES[armor.name], auto_aim::ARMOR_TYPES[armor.type]);
        tools::draw_points(debug_frame, armor.points, {0, 255, 255}, 2);
        tools::draw_text(debug_frame, info, armor.center, {0, 255, 255}, 0.6, 2);
    }

    if (!targets.empty()) {
        const auto& target = targets.front();
        for (const Eigen::Vector4d& xyza : target.armor_xyza_list()) {
            draw_reprojected_armor(
                debug_frame, solver, target.armor_type, target.name, xyza, {0, 255, 0}, 1);
        }
    }

    cv::resize(debug_frame, debug_frame, {}, 0.5, 0.5);
    cv::imshow("reprojection", debug_frame);
    cv::waitKey(1);
}

rmcs_msgs::TargetSnapshot make_target_snapshot(
    std::optional<auto_aim::Target> target, const Clock::time_point& timestamp) {
    rmcs_msgs::TargetSnapshot snapshot;
    snapshot.timestamp = timestamp;

    if (!target.has_value())
        return snapshot;

    snapshot.valid = true;
    snapshot.converged = target->convergened();
    snapshot.armor_count = static_cast<uint8_t>(target->armor_count());
    snapshot.armor_type = static_cast<rmcs_msgs::TargetSnapshotArmorType>(target->armor_type);
    snapshot.armor_name = static_cast<rmcs_msgs::TargetSnapshotArmorName>(target->name);

    const Eigen::VectorXd state = target->ekf_x();
    for (size_t i = 0; i < snapshot.state.size() && i < static_cast<size_t>(state.size()); ++i)
        snapshot.state[i] = state[static_cast<Eigen::Index>(i)];

    return snapshot;
}

AutoAimOutput make_auto_aim_output(
    std::optional<auto_aim::Target> target, const Clock::time_point& timestamp,
    auto_aim::Planner& planner, double bullet_speed, bool fire_control_enabled) {
    AutoAimOutput output;
    output.target_snapshot = make_target_snapshot(target, timestamp);
    output.timestamp = timestamp;

    auto plan = planner.plan(target, bullet_speed);
    if (!plan.control)
        return output;

    output.control_direction = planner_direction(plan.yaw, plan.pitch);
    output.fire_control = fire_control_enabled && plan.fire;
    output.plan_yaw = plan.yaw;
    output.plan_pitch = plan.pitch;
    output.plan_yaw_velocity = plan.yaw_vel;
    output.plan_yaw_acceleration = plan.yaw_acc;
    output.plan_pitch_velocity = plan.pitch_vel;
    output.plan_pitch_acceleration = plan.pitch_acc;
    return output;
}

} // namespace

class SpVisionBridge
    : public rmcs_executor::Component
    , public rclcpp::Node {
public:
    SpVisionBridge()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) {
        const std::string package_share =
            ament_index_cpp::get_package_share_directory("sp_vision_25");

        if (!has_parameter("config_file"))
            declare_parameter<std::string>(
                "config_file", package_share + "/configs/standard3.yaml");
        if (!has_parameter("bullet_speed_fallback"))
            declare_parameter<double>("bullet_speed_fallback", 23.0);
        if (!has_parameter("result_timeout"))
            declare_parameter<double>("result_timeout", 0.2);
        if (!has_parameter("debug"))
            declare_parameter<bool>("debug", false);
        if (!has_parameter("fire_control_enabled"))
            declare_parameter<bool>("fire_control_enabled", true);

        register_input("/gimbal/hard_sync_snapshot", hard_sync_snapshot_);
        register_input("/predefined/timestamp", timestamp_);
        register_input("/referee/shooter/initial_speed", bullet_speed_, false);

        register_output(
            "/gimbal/auto_aim/target_snapshot", target_snapshot_, rmcs_msgs::TargetSnapshot{});
        register_output(
            "/gimbal/auto_aim/control_direction", auto_aim_control_direction_,
            Eigen::Vector3d::Zero());
        register_output("/gimbal/auto_aim/fire_control", fire_control_, false);
        register_output("/gimbal/auto_aim/plan_yaw", plan_yaw_, 0.0);
        register_output("/gimbal/auto_aim/plan_pitch", plan_pitch_, 0.0);
        register_output("/gimbal/auto_aim/plan_yaw_velocity", plan_yaw_velocity_, 0.0);
        register_output("/gimbal/auto_aim/plan_yaw_acceleration", plan_yaw_acceleration_, 0.0);
        register_output("/gimbal/auto_aim/plan_pitch_velocity", plan_pitch_velocity_, 0.0);
        register_output("/gimbal/auto_aim/plan_pitch_acceleration", plan_pitch_acceleration_, 0.0);
    }

    ~SpVisionBridge() override {
        stop_worker_.store(true, std::memory_order_relaxed);
        if (worker_thread_.joinable())
            worker_thread_.join();
        if (debug_)
            cv::destroyWindow("reprojection");
    }

    void before_updating() override {
        bullet_speed_fallback_storage_ =
            static_cast<float>(get_parameter("bullet_speed_fallback").as_double());
        latest_bullet_speed_.store(bullet_speed_fallback_storage_, std::memory_order_relaxed);
        if (!bullet_speed_.ready())
            bullet_speed_.bind_directly(bullet_speed_fallback_storage_);

        result_timeout_ = get_parameter("result_timeout").as_double();
        debug_ = get_parameter("debug").as_bool();
        fire_control_enabled_ = get_parameter("fire_control_enabled").as_bool();

        const auto config_path = resolve_path_parameter(
            ament_index_cpp::get_package_share_directory("sp_vision_25"),
            get_parameter("config_file").as_string());
        runtime_config_path_ = prepare_runtime_config(config_path, get_component_name()).string();
        store_latest_hard_sync_snapshot(*hard_sync_snapshot_);
        latest_bullet_speed_.store(*bullet_speed_, std::memory_order_relaxed);

        RCLCPP_INFO(
            get_logger(), "Starting sp_vision bridge with config %s", runtime_config_path_.c_str());
        worker_thread_ = std::thread(&SpVisionBridge::worker_main, this, runtime_config_path_);
    }

    void update() override {
        store_latest_hard_sync_snapshot(*hard_sync_snapshot_);
        latest_bullet_speed_.store(*bullet_speed_, std::memory_order_relaxed);
        publish_latest_auto_aim_output(*timestamp_);
    }

private:
    void store_latest_hard_sync_snapshot(const rmcs_msgs::HardSyncSnapshot& snapshot) {
        std::lock_guard<std::mutex> lock(hard_sync_snapshot_mutex_);
        latest_hard_sync_snapshot_ = snapshot;
    }

    rmcs_msgs::HardSyncSnapshot load_latest_hard_sync_snapshot() {
        std::lock_guard<std::mutex> lock(hard_sync_snapshot_mutex_);
        return latest_hard_sync_snapshot_;
    }

    void store_latest_auto_aim_output(const AutoAimOutput& output) {
        std::lock_guard<std::mutex> lock(auto_aim_output_mutex_);
        latest_auto_aim_output_ = output;
    }

    AutoAimOutput load_latest_auto_aim_output() {
        std::lock_guard<std::mutex> lock(auto_aim_output_mutex_);
        return latest_auto_aim_output_;
    }

    void publish_latest_auto_aim_output(const Clock::time_point& timestamp) {
        auto output = load_latest_auto_aim_output();
        const bool has_output = output.timestamp.time_since_epoch().count() != 0;
        const double output_age =
            std::chrono::duration<double>(timestamp - output.timestamp).count();
        if (!has_output || output_age > result_timeout_) {
            output = AutoAimOutput{};
            output.target_snapshot.timestamp = timestamp;
        }

        *target_snapshot_ = output.target_snapshot;
        *auto_aim_control_direction_ = output.control_direction;
        *fire_control_ = output.fire_control;
        *plan_yaw_ = output.plan_yaw;
        *plan_pitch_ = output.plan_pitch;
        *plan_yaw_velocity_ = output.plan_yaw_velocity;
        *plan_yaw_acceleration_ = output.plan_yaw_acceleration;
        *plan_pitch_velocity_ = output.plan_pitch_velocity;
        *plan_pitch_acceleration_ = output.plan_pitch_acceleration;
    }

    void worker_main(std::string runtime_config_path) {
        try {
            io::Camera camera(runtime_config_path);
            auto_aim::YOLO detector(runtime_config_path, false);
            auto_aim::Solver solver(runtime_config_path);
            auto_aim::Tracker tracker(runtime_config_path, solver);
            auto_aim::Planner planner(runtime_config_path);
            size_t consumed_snapshot_count = 0;
            auto next_log_time = Clock::now() + std::chrono::seconds(1);

            while (!stop_worker_.load(std::memory_order_relaxed)) {
                cv::Mat frame;
                Clock::time_point frame_timestamp;
                camera.read(frame, frame_timestamp);
                if (frame.empty())
                    continue;

                const auto snapshot = load_latest_hard_sync_snapshot();
                if (!snapshot.valid)
                    continue;

                frame_timestamp = snapshot.exposure_timestamp;
                solver.set_R_gimbal2world(snapshot_to_pose(snapshot));
                ++consumed_snapshot_count;

                if (Clock::now() >= next_log_time) {
                    RCLCPP_INFO(
                        get_logger(),
                        "[hard sync] bridge consumed %zu snapshots in the last second",
                        consumed_snapshot_count);
                    consumed_snapshot_count = 0;
                    next_log_time = Clock::now() + std::chrono::seconds(1);
                }

                auto armors = detector.detect(frame);
                auto targets = tracker.track(armors, frame_timestamp);
                const std::optional<auto_aim::Target> target =
                    targets.empty() ? std::nullopt
                                    : std::optional<auto_aim::Target>{targets.front()};
                store_latest_auto_aim_output(make_auto_aim_output(
                    target, frame_timestamp, planner,
                    latest_bullet_speed_.load(std::memory_order_relaxed), fire_control_enabled_));

                if (debug_)
                    draw_debug_frame(frame, armors, targets, solver, tracker);
            }
        } catch (const std::exception& e) {
            RCLCPP_ERROR(get_logger(), "sp_vision bridge worker stopped: %s", e.what());
        }
    }

    InputInterface<rmcs_msgs::HardSyncSnapshot> hard_sync_snapshot_;
    InputInterface<Clock::time_point> timestamp_;
    InputInterface<float> bullet_speed_;

    OutputInterface<rmcs_msgs::TargetSnapshot> target_snapshot_;
    OutputInterface<Eigen::Vector3d> auto_aim_control_direction_;
    OutputInterface<bool> fire_control_;
    OutputInterface<double> plan_yaw_;
    OutputInterface<double> plan_pitch_;
    OutputInterface<double> plan_yaw_velocity_;
    OutputInterface<double> plan_yaw_acceleration_;
    OutputInterface<double> plan_pitch_velocity_;
    OutputInterface<double> plan_pitch_acceleration_;

    std::thread worker_thread_;
    std::atomic<bool> stop_worker_{false};
    std::atomic<float> latest_bullet_speed_{23.0F};

    std::mutex auto_aim_output_mutex_;
    AutoAimOutput latest_auto_aim_output_{};

    std::mutex hard_sync_snapshot_mutex_;
    rmcs_msgs::HardSyncSnapshot latest_hard_sync_snapshot_{};

    float bullet_speed_fallback_storage_ = 23.0F;
    double result_timeout_ = 0.2;
    bool fire_control_enabled_ = true;
    bool debug_ = false;
    std::string runtime_config_path_;
};

} // namespace sp_vision_25::bridge

PLUGINLIB_EXPORT_CLASS(sp_vision_25::bridge::SpVisionBridge, rmcs_executor::Component)
