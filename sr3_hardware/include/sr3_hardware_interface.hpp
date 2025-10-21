#ifndef SR3_HARDWARE__SR3_HARDWARE_INTERFACE_HPP_
#define SR3_HARDWARE__SR3_HARDWARE_INTERFACE_HPP_

#include <memory>
#include <string>
#include <vector>
#include <mutex>

#include "hardware_interface/system_interface.hpp"
#include "hardware_interface/hardware_info.hpp"
#include "hardware_interface/types/hardware_interface_return_values.hpp"
#include "rclcpp/rclcpp.hpp"
#include "rclcpp_lifecycle/state.hpp"

// 添加插件库导出宏
#include "pluginlib/class_list_macros.hpp"

namespace sr3_hardware
{

  class Sr3HardwareInterface : public hardware_interface::SystemInterface
  {
  public:
    hardware_interface::CallbackReturn on_init(
        const hardware_interface::HardwareInfo &info) override;

    hardware_interface::CallbackReturn on_configure(
        const rclcpp_lifecycle::State &previous_state) override;

    std::vector<hardware_interface::StateInterface> export_state_interfaces() override;

    std::vector<hardware_interface::CommandInterface> export_command_interfaces() override;

    hardware_interface::CallbackReturn on_activate(
        const rclcpp_lifecycle::State &previous_state) override;

    hardware_interface::CallbackReturn on_deactivate(
        const rclcpp_lifecycle::State &previous_state) override;

    hardware_interface::return_type read(
        const rclcpp::Time &time, const rclcpp::Duration &period) override;

    hardware_interface::return_type write(
        const rclcpp::Time &time, const rclcpp::Duration &period) override;

  private:
    // 硬件接口数据
    std::vector<double> hw_pos_commands_;
    std::vector<double> hw_vel_commands_;

    std::vector<double> hw_positions_;
    std::vector<double> hw_velocities_;
    std::vector<double> hw_efforts_;
    std::vector<std::string> joint_names_;
  };

} // namespace sr3_hardware

// 添加插件注册宏 - 这是关键！
PLUGINLIB_EXPORT_CLASS(sr3_hardware::Sr3HardwareInterface, hardware_interface::SystemInterface)

#endif // SR3_HARDWARE__SR3_HARDWARE_INTERFACE_HPP_