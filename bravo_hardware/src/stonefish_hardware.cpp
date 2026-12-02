#include "bravo_hardware/stonefish_hardware.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

#include <hardware_interface/types/hardware_interface_type_values.hpp>
#include <pluginlib/class_list_macros.hpp>

namespace bravo_hardware
{
namespace
{

using hardware_interface::CallbackReturn;
using hardware_interface::HW_IF_EFFORT;
using hardware_interface::HW_IF_POSITION;
using hardware_interface::HW_IF_VELOCITY;
using hardware_interface::return_type;

std::string hardware_parameter(
  const hardware_interface::HardwareInfo & info, const std::string & key,
  const std::string & default_value = "")
{
  const auto parameter = info.hardware_parameters.find(key);
  return parameter == info.hardware_parameters.end() || parameter->second.empty() ?
         default_value : parameter->second;
}

std::string node_name_from_hardware(const std::string & hardware_name)
{
  std::string name = "bravo_stonefish_hardware_";
  constexpr char hex[] = "0123456789abcdef";
  for (const unsigned char character : hardware_name) {
    if ((character >= 'a' && character <= 'z') || (character >= 'A' && character <= 'Z') ||
      (character >= '0' && character <= '9'))
    {
      name += character;
    } else {
      // Escape underscores too so distinct hardware names cannot produce the same node name.
      name += '_';
      name += hex[character >> 4];
      name += hex[character & 0x0f];
    }
  }
  return name;
}

std::string trim(const std::string & value)
{
  constexpr char whitespace[] = " \t\r\n";
  const auto first = value.find_first_not_of(whitespace);
  if (first == std::string::npos) {
    return {};
  }
  return value.substr(first, value.find_last_not_of(whitespace) - first + 1);
}

std::vector<std::string> split_parameter(const std::string & value)
{
  if (trim(value).empty()) {
    return {};
  }

  std::vector<std::string> parts;
  std::size_t first = 0;
  for (;;) {
    const auto comma = value.find(',', first);
    parts.push_back(trim(value.substr(first, comma - first)));
    if (comma == std::string::npos) {
      return parts;
    }
    first = comma + 1;
  }
}

double parse_number(const std::string & value, const std::string & parameter)
{
  const auto trimmed = trim(value);
  std::size_t consumed = 0;
  try {
    const auto parsed = std::stod(trimmed, &consumed);
    if (consumed == trimmed.size() && std::isfinite(parsed)) {
      return parsed;
    }
  } catch (const std::logic_error &) {
    // Report the parameter and value for both invalid and out-of-range numbers.
  }
  throw std::invalid_argument(parameter + " must be a finite number, got '" + value + "'");
}

void update_feedback(const std::vector<double> & values, std::size_t index, double & state)
{
  if (index < values.size() && std::isfinite(values[index])) {
    state = values[index];
  }
}

}  // namespace

CallbackReturn BravoStonefishHardware::on_init(const hardware_interface::HardwareInfo & info)
{
  if (SystemInterface::on_init(info) != CallbackReturn::SUCCESS) {
    return CallbackReturn::ERROR;
  }

  const auto node_name = node_name_from_hardware(info.name);
  try {
    configure_joints(info);
  } catch (const std::invalid_argument & error) {
    RCLCPP_ERROR(rclcpp::get_logger(node_name), "%s", error.what());
    return CallbackReturn::ERROR;
  }

  node_ = rclcpp::Node::make_shared(node_name, rclcpp::NodeOptions().use_global_arguments(false));
  joint_command_pub_ = node_->create_publisher<JointState>(
    hardware_parameter(info, "desired_joint_states_topic", "/girona500/bravo/desired_joint_states"),
    10);
  normalized_joint_state_pub_ = node_->create_publisher<JointState>(
    hardware_parameter(info, "normalized_joint_states_topic", "/girona500/bravo/joint_states"),
    10);
  joint_state_sub_ = node_->create_subscription<JointState>(
    hardware_parameter(info, "joint_states_topic", "/girona500/stonefish/bravo/joint_states"),
    10, [this](const JointState & msg) { joint_state_callback(msg); });
  executor_.emplace();
  executor_->add_node(node_);
  return CallbackReturn::SUCCESS;
}

void BravoStonefishHardware::configure_joints(const hardware_interface::HardwareInfo & info)
{
  const auto mimic_names = split_parameter(hardware_parameter(info, "mimic_joints"));
  const auto mimic_sources = split_parameter(hardware_parameter(info, "mimic_sources"));
  const auto mimic_multipliers = split_parameter(hardware_parameter(info, "mimic_multipliers"));
  if (mimic_names.size() != mimic_sources.size() || mimic_names.size() != mimic_multipliers.size()) {
    throw std::invalid_argument(
            "mimic_joints, mimic_sources and mimic_multipliers must match in size");
  }

  commands_.resize(info.joints.size());
  prepared_modes_.resize(info.joints.size(), ControlMode::kNone);
  feedback_.resize(info.joints.size() + mimic_names.size());
  for (const auto & joint : info.joints) {
    const auto index = joint_names_.size();
    if (!joint_indices_.emplace(joint.name, index).second) {
      throw std::invalid_argument("Duplicate ros2_control joint '" + joint.name + "'");
    }
    joint_names_.push_back(joint.name);
    auto & state = feedback_[index];
    for (const auto & interface : joint.state_interfaces) {
      if (interface.initial_value.empty()) {
        continue;
      }
      const auto initial_value = parse_number(
        interface.initial_value, joint.name + "/" + interface.name + " initial_value");
      if (interface.name == HW_IF_POSITION) {
        state.position = initial_value;
      } else if (interface.name == HW_IF_VELOCITY) {
        state.velocity = initial_value;
      } else if (interface.name == HW_IF_EFFORT) {
        state.effort = initial_value;
      }
    }
  }

  for (std::size_t i = 0; i < mimic_names.size(); ++i) {
    const auto source = joint_indices_.find(mimic_sources[i]);
    if (source == joint_indices_.end() || source->second >= commands_.size()) {
      throw std::invalid_argument(
              "Mimic source '" + mimic_sources[i] + "' must be a ros2_control joint");
    }
    const auto source_index = source->second;
    const auto index = joint_names_.size();
    if (mimic_names[i].empty() || !joint_indices_.emplace(mimic_names[i], index).second) {
      throw std::invalid_argument("Empty or duplicate mimic joint name '" + mimic_names[i] + "'");
    }
    joint_names_.push_back(mimic_names[i]);
    mimics_.push_back({index, source_index, parse_number(mimic_multipliers[i], "mimic_multipliers")});
  }
}

std::vector<hardware_interface::StateInterface> BravoStonefishHardware::export_state_interfaces()
{
  std::vector<hardware_interface::StateInterface> interfaces;
  interfaces.reserve(3 * commands_.size());
  for (std::size_t i = 0; i < commands_.size(); ++i) {
    interfaces.emplace_back(joint_names_[i], HW_IF_POSITION, &feedback_[i].position);
    interfaces.emplace_back(joint_names_[i], HW_IF_VELOCITY, &feedback_[i].velocity);
    interfaces.emplace_back(joint_names_[i], HW_IF_EFFORT, &feedback_[i].effort);
  }
  return interfaces;
}

std::vector<hardware_interface::CommandInterface> BravoStonefishHardware::export_command_interfaces()
{
  std::vector<hardware_interface::CommandInterface> interfaces;
  interfaces.reserve(2 * commands_.size());
  for (std::size_t i = 0; i < commands_.size(); ++i) {
    interfaces.emplace_back(joint_names_[i], HW_IF_POSITION, &commands_[i].position);
    interfaces.emplace_back(joint_names_[i], HW_IF_VELOCITY, &commands_[i].velocity);
  }
  return interfaces;
}

return_type BravoStonefishHardware::prepare_command_mode_switch(
  const std::vector<std::string> & start_interfaces,
  const std::vector<std::string> & stop_interfaces)
{
  const auto contains = [](const std::vector<std::string> & interfaces, const std::string & key) {
    return std::find(interfaces.begin(), interfaces.end(), key) != interfaces.end();
  };
  for (std::size_t i = 0; i < commands_.size(); ++i) {
    const auto position = joint_names_[i] + "/" + HW_IF_POSITION;
    const auto velocity = joint_names_[i] + "/" + HW_IF_VELOCITY;
    const auto mode = commands_[i].mode;
    const bool use_position = contains(start_interfaces, position) ||
      (mode == ControlMode::kPosition && !contains(stop_interfaces, position));
    const bool use_velocity = contains(start_interfaces, velocity) ||
      (mode == ControlMode::kVelocity && !contains(stop_interfaces, velocity));
    if (use_position && use_velocity) {
      RCLCPP_ERROR(
        node_->get_logger(), "Joint '%s' cannot use position and velocity control together",
        joint_names_[i].c_str());
      return return_type::ERROR;
    }
    prepared_modes_[i] = use_position ? ControlMode::kPosition :
      (use_velocity ? ControlMode::kVelocity : ControlMode::kNone);
  }
  return return_type::OK;
}

return_type BravoStonefishHardware::perform_command_mode_switch(
  const std::vector<std::string> &, const std::vector<std::string> &)
{
  for (std::size_t i = 0; i < commands_.size(); ++i) {
    auto & command = commands_[i];
    const auto next_mode = prepared_modes_[i];
    if (command.mode == next_mode) {
      continue;
    }
    if (command.mode == ControlMode::kVelocity) {
      command.stop_velocity = true;
    }
    if (next_mode == ControlMode::kVelocity) {
      command.velocity = 0.0;
      command.stop_velocity = false;
    } else if (next_mode == ControlMode::kPosition) {
      command.position = std::numeric_limits<double>::quiet_NaN();
    }
    command.mode = next_mode;
  }
  return return_type::OK;
}

return_type BravoStonefishHardware::read(const rclcpp::Time &, const rclcpp::Duration &)
{
  executor_->spin_some();

  const auto now = std::chrono::steady_clock::now();
  if (!first_read_) {
    first_read_ = now;
  }
  if (now - *first_read_ >= std::chrono::seconds(5)) {
    for (std::size_t i = 0; i < feedback_.size(); ++i) {
      auto & state = feedback_[i];
      if (!state.seen && !state.warned_missing) {
        RCLCPP_WARN(
          node_->get_logger(), "No Stonefish joint state received for '%s' on %s",
          joint_names_[i].c_str(), joint_state_sub_->get_topic_name());
        state.warned_missing = true;
      }
    }
  }
  return return_type::OK;
}

return_type BravoStonefishHardware::write(const rclcpp::Time & time, const rclcpp::Duration &)
{
  JointState positions;
  JointState velocities;
  positions.header.stamp = time;
  velocities.header.stamp = time;

  const auto append_command =
    [&](std::size_t index, const JointCommand & command, double multiplier)
    {
      if (command.mode == ControlMode::kPosition) {
        const auto value = multiplier * command.position;
        if (std::isfinite(value)) {
          positions.name.push_back(joint_names_[index]);
          positions.position.push_back(value);
        }
      }
      if (command.stop_velocity || command.mode == ControlMode::kVelocity) {
        const auto value = command.stop_velocity ? 0.0 : multiplier * command.velocity;
        if (std::isfinite(value)) {
          velocities.name.push_back(joint_names_[index]);
          velocities.velocity.push_back(value);
        }
      }
    };
  for (std::size_t i = 0; i < commands_.size(); ++i) {
    append_command(i, commands_[i], 1.0);
  }
  for (const auto & mimic : mimics_) {
    append_command(mimic.index, commands_[mimic.source_index], mimic.multiplier);
  }

  // Stonefish only applies one mode per message. Send velocity stops before new positions.
  if (!velocities.name.empty()) {
    joint_command_pub_->publish(velocities);
  }
  if (!positions.name.empty()) {
    joint_command_pub_->publish(positions);
  }
  for (auto & command : commands_) {
    command.stop_velocity = false;
  }
  return return_type::OK;
}

void BravoStonefishHardware::joint_state_callback(const JointState & msg)
{
  bool matched = false;
  for (std::size_t i = 0; i < msg.name.size(); ++i) {
    const auto joint = joint_indices_.find(msg.name[i]);
    if (joint == joint_indices_.end()) {
      continue;
    }
    matched = true;
    auto & state = feedback_[joint->second];
    state.seen = true;
    update_feedback(msg.position, i, state.position);
    update_feedback(msg.velocity, i, state.velocity);
    update_feedback(msg.effort, i, state.effort);
  }
  if (!matched) {
    return;
  }

  JointState normalized;
  normalized.header = msg.header;
  normalized.name = joint_names_;
  normalized.position.reserve(feedback_.size());
  normalized.velocity.reserve(feedback_.size());
  normalized.effort.reserve(feedback_.size());
  for (const auto & state : feedback_) {
    normalized.position.push_back(state.position);
    normalized.velocity.push_back(state.velocity);
    normalized.effort.push_back(state.effort);
  }
  normalized_joint_state_pub_->publish(normalized);
}

}  // namespace bravo_hardware

PLUGINLIB_EXPORT_CLASS(bravo_hardware::BravoStonefishHardware, hardware_interface::SystemInterface)
