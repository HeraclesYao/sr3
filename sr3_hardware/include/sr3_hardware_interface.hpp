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

// 添加机械臂接口相关的头文件
#include "mercury_interface/msg/robot_data.hpp"
#include "mercury_interface/msg/robot_state.hpp"
#include "mercury_interface/msg/robot_task_state.hpp"
#include "amit_interface/srv/ctrl_srv.hpp"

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
    // 机械臂状态回调函数
    void state_callback(const mercury_interface::msg::RobotData::SharedPtr msg);
    
    // 发送控制命令到机械臂
    void send_control_command(const std::vector<double>& target_positions);
    
    // 初始化机械臂接口
    bool init_mechanical_arm_interface();

    // 检查关节是否到达目标位置
    bool joints_reached_target(const std::vector<double>& target_positions, double tolerance = 0.01);

    // 硬件接口数据
    std::vector<double> hw_pos_commands_;
    std::vector<double> hw_vel_commands_;

    std::vector<double> hw_positions_;
    std::vector<double> hw_velocities_;
    std::vector<double> hw_efforts_;
    std::vector<std::string> joint_names_;

    // 机械臂接口相关成员变量
    rclcpp::Node::SharedPtr ros_node_;
    rclcpp::Publisher<mercury_interface::msg::RobotData>::SharedPtr state_publisher_;
    rclcpp::Subscription<mercury_interface::msg::RobotData>::SharedPtr state_subscription_;
    rclcpp::Client<amit_interface::srv::CtrlSrv>::SharedPtr ctrl_client_;
    
    // 机械臂连接状态
    bool mechanical_arm_connected_;
    rclcpp::Time last_state_update_time_;
    
    // 互斥锁保护共享数据
    std::mutex state_mutex_;
    
    // 状态更新计数器
    int state_update_count_;
    
    // 新增：控制命令发送状态
    bool control_active_;           // 是否正在发送控制命令
    std::vector<double> last_sent_commands_;  // 上次发送的命令
    bool initial_position_set_;     // 初始位置是否已设置
  };

} // namespace sr3_hardware

// 添加插件注册宏 - 这是关键！
PLUGINLIB_EXPORT_CLASS(sr3_hardware::Sr3HardwareInterface, hardware_interface::SystemInterface)

#endif // SR3_HARDWARE__SR3_HARDWARE_INTERFACE_HPP_