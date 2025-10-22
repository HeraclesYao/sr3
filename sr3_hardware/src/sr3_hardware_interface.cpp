#include "sr3_hardware_interface.hpp"

#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <vector>
#include <json/json.h>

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

    // 初始化机械臂接口相关变量
    mechanical_arm_connected_ = false;
    state_update_count_ = 0;
    control_active_ = false;  // 初始时不发送控制命令
    initial_position_set_ = false;  // 初始位置未设置
    last_sent_commands_.resize(info_.joints.size(), std::numeric_limits<double>::quiet_NaN());
    
    RCLCPP_INFO(rclcpp::get_logger("sr3_hardware"), "Hardware interface initialized with %zu joints", joint_names_.size());

    return hardware_interface::CallbackReturn::SUCCESS;
  }

  hardware_interface::CallbackReturn Sr3HardwareInterface::on_configure(
      const rclcpp_lifecycle::State & /*previous_state*/)
  {
    RCLCPP_INFO(rclcpp::get_logger("sr3_hardware"), "Configuring hardware interface");

    // 初始化关节状态数据 - 不设置为0，而是保持NaN，等待实际位置更新
    for (auto i = 0u; i < hw_positions_.size(); i++)
    {
      hw_positions_[i] = std::numeric_limits<double>::quiet_NaN();  // 不初始化为0
      hw_velocities_[i] = 0.0;
      hw_efforts_[i] = 0.0;
    }

    // 初始化机械臂接口
    if (!init_mechanical_arm_interface())
    {
      RCLCPP_WARN(rclcpp::get_logger("sr3_hardware"), "Failed to initialize mechanical arm interface, running in simulation mode");
    }
    else
    {
      RCLCPP_INFO(rclcpp::get_logger("sr3_hardware"), "Mechanical arm interface connected successfully");
    }

    RCLCPP_INFO(rclcpp::get_logger("sr3_hardware"), "Hardware interface configured successfully");

    return hardware_interface::CallbackReturn::SUCCESS;
  }

  bool Sr3HardwareInterface::init_mechanical_arm_interface()
  {
    try
    {
      // 创建ROS节点
      ros_node_ = std::make_shared<rclcpp::Node>("sr3_hardware_node");
      
      // 创建机械臂控制客户端
      ctrl_client_ = ros_node_->create_client<amit_interface::srv::CtrlSrv>("/MU/RA/CTRL");
      
      // 等待服务可用
      RCLCPP_INFO(ros_node_->get_logger(), "Waiting for CtrlSrv service...");
      if (!ctrl_client_->wait_for_service(std::chrono::seconds(5)))
      {
        RCLCPP_WARN(ros_node_->get_logger(), "CtrlSrv service not available, mechanical arm interface disabled");
        return false;
      }
      
      // 创建机械臂状态订阅器
      auto qos = rclcpp::QoS(10);
      state_subscription_ = ros_node_->create_subscription<mercury_interface::msg::RobotData>(
          "/MU/RA/STATE", qos,
          std::bind(&Sr3HardwareInterface::state_callback, this, std::placeholders::_1));
      
      // 创建状态发布器（如果需要发布状态）
      state_publisher_ = ros_node_->create_publisher<mercury_interface::msg::RobotData>("/MU/RA/STATE", qos);
      
      mechanical_arm_connected_ = true;
      last_state_update_time_ = ros_node_->now();
      
      RCLCPP_INFO(ros_node_->get_logger(), "Mechanical arm interface initialized successfully");
      return true;
    }
    catch (const std::exception& e)
    {
      RCLCPP_ERROR(rclcpp::get_logger("sr3_hardware"), "Failed to initialize mechanical arm interface: %s", e.what());
      return false;
    }
  }

  // 修正state_callback方法以设置初始位置
  void Sr3HardwareInterface::state_callback(const mercury_interface::msg::RobotData::SharedPtr msg)
  {
    std::lock_guard<std::mutex> lock(state_mutex_);
    
    try
    {
      if (mechanical_arm_connected_)
      {
        // 根据参考代码，RobotData消息包含jointangle字段
        if (msg->jointangle.size() >= 6)
        {
          // 更新当前关节状态（取前6个关节）
          for (auto i = 0u; i < 6 && i < hw_positions_.size(); i++)
          {
            hw_positions_[i] = static_cast<double>(msg->jointangle[i]);
          }
          
          // 设置初始位置（仅第一次收到状态时设置）
          if (!initial_position_set_)
          {
            for (auto i = 0u; i < hw_pos_commands_.size(); i++)
            {
              hw_pos_commands_[i] = hw_positions_[i];
            }
            initial_position_set_ = true;
            RCLCPP_INFO(ros_node_->get_logger(), "Initial position set from mechanical arm: [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f]", 
                       hw_positions_[0], hw_positions_[1], hw_positions_[2], 
                       hw_positions_[3], hw_positions_[4], hw_positions_[5]);
          }
          
          // 更新时间戳
          last_state_update_time_ = ros_node_->now();
          
          // 记录调试信息（只记录前几次，避免日志过多）
          if (state_update_count_ < 5)
          {
            RCLCPP_INFO(ros_node_->get_logger(), "Updated joint states from mechanical arm: [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f]", 
                       hw_positions_[0], hw_positions_[1], hw_positions_[2], 
                       hw_positions_[3], hw_positions_[4], hw_positions_[5]);
            state_update_count_++;
          }
          else if (state_update_count_ == 5)
          {
            RCLCPP_INFO(ros_node_->get_logger(), "Joint state updates are working correctly. Reducing log frequency.");
            state_update_count_++;
          }
          
          // 定期记录关节状态（每100次更新记录一次）
          if (state_update_count_ % 100 == 0)
          {
            RCLCPP_DEBUG(ros_node_->get_logger(), "Current joint positions: [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f]", 
                        hw_positions_[0], hw_positions_[1], hw_positions_[2], 
                        hw_positions_[3], hw_positions_[4], hw_positions_[5]);
          }
        }
        else
        {
          RCLCPP_WARN(ros_node_->get_logger(), "jointangle field has insufficient length: %zu (expected at least 6)", msg->jointangle.size());
        }
      }
    }
    catch (const std::exception& e)
    {
      RCLCPP_ERROR(ros_node_->get_logger(), "State callback error: %s", e.what());
    }
  }

  void Sr3HardwareInterface::send_control_command(const std::vector<double>& target_positions)
  {
    if (!mechanical_arm_connected_)
    {
      // 模拟模式：直接更新关节状态
      for (auto i = 0u; i < target_positions.size() && i < hw_positions_.size(); i++)
      {
        hw_positions_[i] = target_positions[i];
      }
      RCLCPP_INFO(ros_node_->get_logger(), "Sent control command (simulation): [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f]", 
                 target_positions[0]/M_PI*180.0, target_positions[1]/M_PI*180.0, target_positions[2]/M_PI*180.0,
                 target_positions[3]/M_PI*180.0, target_positions[4]/M_PI*180.0, target_positions[5]/M_PI*180.0);
      return;
    }

    try
    {
      // 检查是否需要发送控制命令（位置有变化）
      bool need_to_send = false;
      if (last_sent_commands_.size() != target_positions.size())
      {
        need_to_send = true;
      }
      else
      {
        for (auto i = 0u; i < target_positions.size(); i++)
        {
          if (std::isnan(last_sent_commands_[i]) || 
              std::abs(target_positions[i] - last_sent_commands_[i]) > 0.001)
          {
            need_to_send = true;
            break;
          }
        }
      }
      
      if (!need_to_send)
      {
        // 位置没有变化，不需要发送命令
        return;
      }
      
      // 使用真实的机械臂接口
      auto request = std::make_shared<amit_interface::srv::CtrlSrv::Request>();
      
      // 构建控制消息JSON
      Json::Value control_msg;
      control_msg["Cmd"] = 2;  // 位置控制模式
      
      Json::Value joint_position(Json::arrayValue);
      for (const auto& pos : target_positions)
      {
        joint_position.append(static_cast<float>(pos/M_PI*180.0));
      }
      control_msg["jointPosition"] = joint_position;
      
      Json::Value speed(Json::arrayValue);
      for (auto i = 0u; i < target_positions.size(); i++)
      {
        speed.append(0.15f);  // 速度参数
      }
      control_msg["speed"] = speed;
      
      Json::Value acc(Json::arrayValue);
      for (auto i = 0u; i < target_positions.size(); i++)
      {
        acc.append(0.0f);  // 加速度参数
      }
      control_msg["acc"] = acc;
      
      Json::StreamWriterBuilder writer;
      request->req = Json::writeString(writer, control_msg);
      
      // 发送控制命令（异步调用）
      auto future = ctrl_client_->async_send_request(request);
      
      // 更新上次发送的命令
      last_sent_commands_ = target_positions;
      control_active_ = true;
      
      // 记录详细的控制命令信息
      RCLCPP_INFO(ros_node_->get_logger(), "Sent control command to mechanical arm: [%.3f, %.3f, %.3f, %.3f, %.3f, %.3f]", 
                 target_positions[0]/M_PI*180.0, target_positions[1]/M_PI*180.0, target_positions[2]/M_PI*180.0,
                 target_positions[3]/M_PI*180.0, target_positions[4]/M_PI*180.0, target_positions[5]/M_PI*180.0);
                 
      // 检查服务响应（非阻塞方式）
      if (future.valid())
      {
        auto status = future.wait_for(std::chrono::milliseconds(100));
        if (status == std::future_status::ready)
        {
          auto response = future.get();
          if (response)
          {
            RCLCPP_INFO(ros_node_->get_logger(), "Control command response received: %s", response->res.c_str());
          }
          else
          {
            RCLCPP_WARN(ros_node_->get_logger(), "Control command response is null");
          }
        }
        else
        {
          RCLCPP_DEBUG(ros_node_->get_logger(), "Control command response pending...");
        }
      }
    }
    catch (const std::exception& e)
    {
      RCLCPP_ERROR(ros_node_->get_logger(), "Control command error: %s", e.what());
    }
  }

  // 添加joints_reached_target方法实现
  bool Sr3HardwareInterface::joints_reached_target(const std::vector<double>& target_positions, double tolerance)
  {
    if (target_positions.size() != hw_positions_.size())
    {
      RCLCPP_DEBUG(rclcpp::get_logger("sr3_hardware"), "Size mismatch: target=%zu, current=%zu", 
                  target_positions.size(), hw_positions_.size());
      return false;
    }
    
    // 修正逻辑：所有关节都到达目标位置才算到达
    for (auto i = 0u; i < target_positions.size(); i++)
    {
      if (std::isnan(target_positions[i]) || std::isnan(hw_positions_[i]))
      {
        RCLCPP_DEBUG(rclcpp::get_logger("sr3_hardware"), "NaN detected: target[%u]=%f, current[%u]=%f", 
                    i, target_positions[i], i, hw_positions_[i]);
        return false;
      }
      
      double position_diff = std::abs(target_positions[i] - hw_positions_[i]);
      if (position_diff > tolerance)
      {
        RCLCPP_DEBUG(rclcpp::get_logger("sr3_hardware"), 
                    "Joint %u not reached: target=%.6f, current=%.6f, diff=%.6f, tolerance=%.6f", 
                    i, target_positions[i], hw_positions_[i], position_diff, tolerance);
        return false;
      }
    }
    
    RCLCPP_DEBUG(rclcpp::get_logger("sr3_hardware"), "All joints reached target position within tolerance %.6f", tolerance);
    return true;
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

    // 处理ROS事件（接收机械臂状态）
    if (mechanical_arm_connected_ && ros_node_)
    {
      rclcpp::spin_some(ros_node_);
      
      // 检查机械臂连接状态
      auto current_time = ros_node_->now();
      auto time_since_last_update = (current_time - last_state_update_time_).seconds();
      if (time_since_last_update > 5.0)
      {
        RCLCPP_WARN(ros_node_->get_logger(), "No state update from mechanical arm for %.1f seconds", time_since_last_update);
      }
    }
    else
    {
      // 模拟模式：使用命令作为当前位置
      for (auto i = 0u; i < hw_positions_.size(); i++)
      {
        hw_positions_[i] = hw_pos_commands_[i];
        hw_velocities_[i] = 0.0;
      }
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

    // 只有在初始位置已设置时才处理控制命令
    if (!initial_position_set_)
    {
      if (write_count % 100 == 0)
      {
        RCLCPP_DEBUG(rclcpp::get_logger("sr3_hardware"), "Waiting for initial position to be set...");
      }
      return hardware_interface::return_type::OK;
    }

    // 检查关节是否已经到达目标位置
    if (joints_reached_target(hw_pos_commands_, 0.01))  // 0.01弧度约等于0.57度
    {
      // 关节已经到达目标位置，停止发送控制命令
      if (control_active_)
      {
        RCLCPP_INFO(rclcpp::get_logger("sr3_hardware"), 
                   "All joints reached target position, stopping control commands");
        control_active_ = false;
      }
    }
    else
    {
      // 关节未到达目标位置，发送控制命令
      send_control_command(hw_pos_commands_);
    }

    if (write_count % 100 == 0)
    {
      RCLCPP_INFO(rclcpp::get_logger("sr3_hardware"), "Write cycle #%d", write_count);
      RCLCPP_INFO(rclcpp::get_logger("sr3_hardware"), "Target positions: [%.6f, %.6f, %.6f, %.6f, %.6f, %.6f]", 
                 hw_pos_commands_[0], hw_pos_commands_[1], hw_pos_commands_[2],
                 hw_pos_commands_[3], hw_pos_commands_[4], hw_pos_commands_[5]);
      RCLCPP_INFO(rclcpp::get_logger("sr3_hardware"), "Current positions: [%.6f, %.6f, %.6f, %.6f, %.6f, %.6f]", 
                 hw_positions_[0], hw_positions_[1], hw_positions_[2],
                 hw_positions_[3], hw_positions_[4], hw_positions_[5]);
    }

    return hardware_interface::return_type::OK;
  }

} // namespace sr3_hardware

#include "pluginlib/class_list_macros.hpp"
PLUGINLIB_EXPORT_CLASS(
    sr3_hardware::Sr3HardwareInterface, hardware_interface::SystemInterface)