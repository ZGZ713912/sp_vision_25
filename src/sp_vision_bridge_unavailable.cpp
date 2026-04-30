#include <chrono>
#include <cstddef>

#include <eigen3/Eigen/Dense>
#include <pluginlib/class_list_macros.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/node_options.hpp>
#include <rmcs_description/tf_description.hpp>
#include <rmcs_executor/component.hpp>
#include <rmcs_msgs/hard_sync_snapshot.hpp>
#include <rmcs_msgs/switch.hpp>

namespace sp_vision_25::bridge {
namespace {

using Clock = std::chrono::steady_clock;

class IdleOutputs {
protected:
    void register_auto_aim_outputs(rmcs_executor::Component& component) {
        component.register_output(
            "/gimbal/auto_aim/control_direction", control_direction_, Eigen::Vector3d::Zero());
        component.register_output("/gimbal/auto_aim/fire_control", fire_control_, false);
        component.register_output("/gimbal/auto_aim/laser_distance", laser_distance_, 0.0);
        component.register_output("/gimbal/auto_aim/plan_yaw", plan_yaw_, 0.0);
        component.register_output("/gimbal/auto_aim/plan_pitch", plan_pitch_, 0.0);
        component.register_output("/gimbal/auto_aim/plan_yaw_velocity", plan_yaw_velocity_, 0.0);
        component.register_output(
            "/gimbal/auto_aim/plan_yaw_acceleration", plan_yaw_acceleration_, 0.0);
        component.register_output(
            "/gimbal/auto_aim/plan_pitch_velocity", plan_pitch_velocity_, 0.0);
        component.register_output(
            "/gimbal/auto_aim/plan_pitch_acceleration", plan_pitch_acceleration_, 0.0);
    }

    void publish_idle_result() {
        *control_direction_ = Eigen::Vector3d::Zero();
        *fire_control_ = false;
        *laser_distance_ = 0.0;
        *plan_yaw_ = 0.0;
        *plan_pitch_ = 0.0;
        *plan_yaw_velocity_ = 0.0;
        *plan_yaw_acceleration_ = 0.0;
        *plan_pitch_velocity_ = 0.0;
        *plan_pitch_acceleration_ = 0.0;
    }

    rmcs_executor::Component::OutputInterface<Eigen::Vector3d> control_direction_;
    rmcs_executor::Component::OutputInterface<bool> fire_control_;
    rmcs_executor::Component::OutputInterface<double> laser_distance_;
    rmcs_executor::Component::OutputInterface<double> plan_yaw_;
    rmcs_executor::Component::OutputInterface<double> plan_pitch_;
    rmcs_executor::Component::OutputInterface<double> plan_yaw_velocity_;
    rmcs_executor::Component::OutputInterface<double> plan_yaw_acceleration_;
    rmcs_executor::Component::OutputInterface<double> plan_pitch_velocity_;
    rmcs_executor::Component::OutputInterface<double> plan_pitch_acceleration_;
};

} // namespace

class SpVisionBridge
    : public rmcs_executor::Component
    , public rclcpp::Node
    , private IdleOutputs {
public:
    SpVisionBridge()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) {
        register_input("/gimbal/hard_sync_snapshot", hard_sync_snapshot_);
        register_input("/predefined/timestamp", timestamp_);
        register_input("/referee/shooter/initial_speed", bullet_speed_, false);
        register_auto_aim_outputs(*this);
    }

    void before_updating() override {
        RCLCPP_WARN(
            get_logger(),
            "OpenVINO is unavailable for this target; SpVisionBridge outputs idle auto-aim data");
    }

    void update() override { publish_idle_result(); }

private:
    InputInterface<rmcs_msgs::HardSyncSnapshot> hard_sync_snapshot_;
    InputInterface<Clock::time_point> timestamp_;
    InputInterface<float> bullet_speed_;
};

class SpVisionResponseTestBridge
    : public rmcs_executor::Component
    , public rclcpp::Node
    , private IdleOutputs {
public:
    SpVisionResponseTestBridge()
        : Node(
              get_component_name(),
              rclcpp::NodeOptions{}.automatically_declare_parameters_from_overrides(true)) {
        register_input("/tf", tf_);
        register_input("/predefined/timestamp", timestamp_);
        register_input("/predefined/update_count", update_count_);
        register_input("/remote/switch/right", switch_right_);
        register_input("/remote/switch/left", switch_left_);
        register_input("/gimbal/yaw/velocity_imu", yaw_velocity_imu_, false);
        register_input("/gimbal/pitch/velocity_imu", pitch_velocity_imu_, false);
        register_input("/referee/shooter/initial_speed", bullet_speed_, false);
        register_auto_aim_outputs(*this);
    }

    void before_updating() override {
        if (!yaw_velocity_imu_.ready())
            yaw_velocity_imu_.make_and_bind_directly(0.0);
        if (!pitch_velocity_imu_.ready())
            pitch_velocity_imu_.make_and_bind_directly(0.0);
        if (!bullet_speed_.ready())
            bullet_speed_.bind_directly(bullet_speed_fallback_storage_);

        RCLCPP_WARN(
            get_logger(),
            "OpenVINO is unavailable for this target; SpVisionResponseTestBridge outputs idle "
            "auto-aim data");
    }

    void update() override { publish_idle_result(); }

private:
    InputInterface<rmcs_description::Tf> tf_;
    InputInterface<Clock::time_point> timestamp_;
    InputInterface<std::size_t> update_count_;
    InputInterface<rmcs_msgs::Switch> switch_right_;
    InputInterface<rmcs_msgs::Switch> switch_left_;
    InputInterface<double> yaw_velocity_imu_;
    InputInterface<double> pitch_velocity_imu_;
    InputInterface<float> bullet_speed_;

    float bullet_speed_fallback_storage_ = 23.0F;
};

} // namespace sp_vision_25::bridge

PLUGINLIB_EXPORT_CLASS(sp_vision_25::bridge::SpVisionBridge, rmcs_executor::Component)
PLUGINLIB_EXPORT_CLASS(sp_vision_25::bridge::SpVisionResponseTestBridge, rmcs_executor::Component)
