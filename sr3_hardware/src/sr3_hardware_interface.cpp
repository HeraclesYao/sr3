#include "sr3_hardware_interface.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>

#include "hardware_interface/types/hardware_interface_type_values.hpp"
#include "rclcpp/rclcpp.hpp"

namespace sr3_hardware
{

  hardware_interface::CallbackReturn Sr3HardwareInterface::on_init(
      const hardware_interface::HardwareInfo &info)
  {
    if (hardware_interface::SystemInterface::on_init(info) !=
        hardware_interface::CallbackReturn::SUCCESS)
    {
      return hardware_interface::CallbackReturn::ERROR;
    }

    hw_pos_commands_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
    hw_vel_commands_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
    hw_positions_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
    hw_velocities_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
    hw_efforts_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());

    for (const auto &joint : info_.joints)
    {
      joint_names_.push_back(joint.name);
    }

    RCLCPP_INFO(rclcpp::get_logger("sr3_hardware"), "Hardware interface initialized with %zu joints", joint_names_.size());

    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::CallbackReturn Sr3HardwareInterface::on_configure(
      const rclcpp_lifecycle::State & /*previous_state*/)
  {
    RCLCPP_INFO(rclcpp::get_logger("sr3_hardware"), "Configuring hardware interface");

    // 初始化关节状态数据
    for (auto i = 0u; i < hw_positions_.size(); i++)
    {
      hw_positions_[i] = 0.0;
      hw_velocities_[i] = 0.0;
      hw_efforts_[i] = 0.0;
    }

    RCLCPP_INFO(rclcpp::get_logger("sr3_hardware"), "Hardware interface configured successfully");

    return hardware_interface::CallbackReturn::SUCCESS;
  }

  std::vector<hardware_interface::StateInterface>
  Sr3HardwareInterface::export_state_interfaces()
  {
    std::vector<hardware_interface::StateInterface> state_interfaces;
    for (auto i = 0u; i < info_.joints.size(); i++)
    {
      state_interfaces.emplace_back(
          hardware_interface::StateInterface(
              info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_positions_[i]));
      state_interfaces.emplace_back(
          hardware_interface::StateInterface(
              info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_velocities_[i]));
      state_interfaces.emplace_back(
          hardware_interface::StateInterface(
              info_.joints[i].name, hardware_interface::HW_IF_EFFORT, &hw_efforts_[i]));
    }

    RCLCPP_INFO(rclcpp::get_logger("sr3_hardware"), "Exported %zu state interfaces", state_interfaces.size());
    return state_interfaces;
  }

  std::vector<hardware_interface::CommandInterface>
  Sr3HardwareInterface::export_command_interfaces()
  {
    std::vector<hardware_interface::CommandInterface> command_interfaces;
    for (auto i = 0u; i < info_.joints.size(); i++)
    {
      command_interfaces.emplace_back(
          hardware_interface::CommandInterface(
              info_.joints[i].name, hardware_interface::HW_IF_POSITION, &hw_pos_commands_[i]));
      command_interfaces.emplace_back(
          hardware_interface::CommandInterface(
              info_.joints[i].name, hardware_interface::HW_IF_VELOCITY, &hw_vel_commands_[i]));
    }

    RCLCPP_INFO(rclcpp::get_logger("sr3_hardware"), "Exported %zu command interfaces", command_interfaces.size());
    return command_interfaces;
  }

  hardware_interface::CallbackReturn Sr3HardwareInterface::on_activate(
      const rclcpp_lifecycle::State & /*previous_state*/)
  {
    RCLCPP_INFO(rclcpp::get_logger("sr3_hardware"), "Activating hardware interface");

    // 初始化关节命令为当前位置
    for (auto i = 0u; i < hw_pos_commands_.size(); i++)
    {
      hw_pos_commands_[i] = hw_positions_[i];
      hw_vel_commands_[i] = 0.0;
    }

    RCLCPP_INFO(rclcpp::get_logger("sr3_hardware"), "Hardware interface activated successfully");

    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::CallbackReturn Sr3HardwareInterface::on_deactivate(
      const rclcpp_lifecycle::State & /*previous_state*/)
  {
    RCLCPP_INFO(rclcpp::get_logger("sr3_hardware"), "Deactivating hardware interface");

    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::return_type Sr3HardwareInterface::read(
      const rclcpp::Time &time, const rclcpp::Duration &period)
  {
    (void)time;
    (void)period;

    static int read_count = 0;
    read_count++;

    // 模拟读取机械臂状态（实际应该从硬件读取）
    for (auto i = 0u; i < hw_positions_.size(); i++)
    {
      // 这里应该从实际硬件读取数据
      // 暂时使用模拟数据
      hw_positions_[i] = hw_pos_commands_[i]; // 模拟位置
      hw_velocities_[i] = 0.0;                // 模拟速度
    }

    if (read_count % 100 == 0)
    {
      RCLCPP_DEBUG(rclcpp::get_logger("sr3_hardware"), "Read cycle #%d", read_count);
    }

    return hardware_interface::return_type::OK;
  }

  hardware_interface::return_type Sr3HardwareInterface::write(
      const rclcpp::Time &time, const rclcpp::Duration &period)
  {
    (void)time;
    (void)period;

    static int write_count = 0;
    write_count++;

    // 模拟发送命令到机械臂（实际应该发送到硬件）
    // 这里应该将hw_commands_发送到实际硬件

    if (write_count % 100 == 0)
    {
      RCLCPP_DEBUG(rclcpp::get_logger("sr3_hardware"), "Write cycle #%d - Commands: ", write_count);
      for (size_t i = 0; i < hw_pos_commands_.size(); i++)
      {
        RCLCPP_DEBUG(rclcpp::get_logger("sr3_hardware"), "  Joint %zu: %f", i, hw_pos_commands_[i]);
        RCLCPP_DEBUG(rclcpp::get_logger("sr3_hardware"), "  Joint %zu: %f", i, hw_vel_commands_[i]);
      }
    }

    return hardware_interface::return_type::OK;
  }

} // namespace sr3_hardware

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
    sr3_hardware::Sr3HardwareInterface, hardware_interface::SystemInterface)