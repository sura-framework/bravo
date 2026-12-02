#ifndef BRAVO_HARDWARE__STONEFISH_HARDWARE_HPP_
#define BRAVO_HARDWARE__STONEFISH_HARDWARE_HPP_

#include <chrono>
#include <cstddef>
#include <limits>
#include <optional>
#include <string>
#include <unordered_map>
#include <vector>

#include <hardware_interface/system_interface.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

namespace bravo_hardware
{

class BravoStonefishHardware : public hardware_interface::SystemInterface
{
public:
  hardware_interface::CallbackReturn on_init(const hardware_interface::HardwareInfo & info) override;
  std::vector<hardware_interface::StateInterface> export_state_interfaces() override;
  std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

  hardware_interface::return_type prepare_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;
  hardware_interface::return_type perform_command_mode_switch(
    const std::vector<std::string> & start_interfaces,
    const std::vector<std::string> & stop_interfaces) override;

  hardware_interface::return_type read(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;
  hardware_interface::return_type write(
    const rclcpp::Time & time, const rclcpp::Duration & period) override;

private:
  using JointState = sensor_msgs::msg::JointState;

  enum class ControlMode { kNone, kPosition, kVelocity };

  struct JointFeedback
  {
    double position{0.0};
    double velocity{0.0};
    double effort{0.0};
    bool seen{false};
    bool warned_missing{false};
  };

  struct JointCommand
  {
    double position{std::numeric_limits<double>::quiet_NaN()};
    double velocity{std::numeric_limits<double>::quiet_NaN()};
    ControlMode mode{ControlMode::kNone};
    bool stop_velocity{false};
  };

  struct MimicJoint
  {
    std::size_t index;
    std::size_t source_index;
    double multiplier;
  };

  void configure_joints(const hardware_interface::HardwareInfo & info);
  void joint_state_callback(const JointState & msg);

  rclcpp::Node::SharedPtr node_;
  rclcpp::Publisher<JointState>::SharedPtr joint_command_pub_;
  rclcpp::Publisher<JointState>::SharedPtr normalized_joint_state_pub_;
  rclcpp::Subscription<JointState>::SharedPtr joint_state_sub_;
  std::optional<rclcpp::executors::SingleThreadedExecutor> executor_;

  // The ros2_control joints occupy the first entries, followed by the mimics.
  std::vector<std::string> joint_names_;
  std::unordered_map<std::string, std::size_t> joint_indices_;
  std::vector<JointFeedback> feedback_;
  std::vector<JointCommand> commands_;
  std::vector<MimicJoint> mimics_;
  std::vector<ControlMode> prepared_modes_;
  std::optional<std::chrono::steady_clock::time_point> first_read_;
};

}  // namespace bravo_hardware

#endif  // BRAVO_HARDWARE__STONEFISH_HARDWARE_HPP_
