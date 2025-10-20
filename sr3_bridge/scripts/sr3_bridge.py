#!/usr/bin/env python3

import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer
from control_msgs.action import FollowJointTrajectory
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint
from sensor_msgs.msg import JointState
import json
import math
import threading
import time

# 导入您的自定义接口
try:
    from amit_interface.srv import CtrlSrv
    from mercury_interface.msg import RobotData, AngleData
    MECHANICAL_ARM_INTERFACE_AVAILABLE = True
except ImportError:
    MECHANICAL_ARM_INTERFACE_AVAILABLE = False
    print("Warning: Mechanical arm interface packages not found. Running in simulation mode.")

class Sr3Bridge(Node):
    def __init__(self):
        super().__init__('sr3_bridge')
        
        self.get_logger().info("=== SR3 Bridge Starting ===")
        self.get_logger().info("Step 1: Node created successfully")
        # 初始化关节状态
        # self.joint_names = ['joint1', 'joint2', 'joint3', 'joint4', 'joint5', 'joint6', 'joint7']
        # self.current_joint_positions = [0.0] * 7
        # self.current_joint_velocities = [0.0] * 7
        self.joint_names = [
            'XMS3_R580_W4G3B1C_joint_1',
            'XMS3_R580_W4G3B1C_joint_2', 
            'XMS3_R580_W4G3B1C_joint_3',
            'XMS3_R580_W4G3B1C_joint_4',
            'XMS3_R580_W4G3B1C_joint_5',
            'XMS3_R580_W4G3B1C_joint_6'
        ]
        
        self.get_logger().info(f"Step 2: Joint names configured: {len(self.joint_names)} joints")

        self.current_joint_positions = [0.0] * 6  # 改为6个关节
        self.current_joint_velocities = [0.0] * 6  # 改为6个关节

        # 创建关节状态发布器
        self.joint_state_pub = self.create_publisher(JointState, '/sr3/joint_states', 10)
        self.get_logger().info("Step 3: Joint state publisher created")

        # 机械臂连接状态
        self.mechanical_arm_connected = False
        self.last_state_update_time = None
        
        # 轨迹执行状态
        self.is_executing_trajectory = False
        self.current_trajectory = None
        self.trajectory_thread = None
        self.trajectory_start_time = None
        
        # 状态更新计数器（用于控制日志频率）
        self.state_update_count = 0
        
        # 机械臂接口状态
        self.mechanical_arm_connected = False
        self.last_state_update_time = None
        
        # 创建FollowJointTrajectory action server
        self.action_server = ActionServer(
            self,
            FollowJointTrajectory,
            'sr3_controller/follow_joint_trajectory',
            self.execute_trajectory_callback
        )
        self.get_logger().info("Step 4: Action server created")
        
        # 创建定时器用于状态发布（30Hz）
        self.timer = self.create_timer(1.0/30.0, self.publish_joint_states)
        
        # 如果机械臂接口可用，创建相应的客户端和订阅器
        if MECHANICAL_ARM_INTERFACE_AVAILABLE:
            # 创建机械臂控制客户端
            self.ctrl_client = self.create_client(CtrlSrv, '/MU/RA/CTRL')
            
            # 等待服务可用
            while not self.ctrl_client.wait_for_service(timeout_sec=5.0):
                self.get_logger().info('Waiting for CtrlSrv service...')
            
            # 创建机械臂状态订阅器
            self.state_sub = self.create_subscription(
                RobotData, '/MU/RA/STATE', self.state_callback, 10
            )
            
            self.mechanical_arm_connected = True
            self.get_logger().info('Mechanical arm interface connected successfully')
        else:
            self.get_logger().warning('Running in simulation mode - no real mechanical arm connection')
        
        self.get_logger().info('SR3 Bridge initialized')
        self.get_logger().info("=== SR3 Bridge Initialization Complete ===")
    
    def execute_trajectory_callback(self, goal_handle):
        """处理MoveIt发送的轨迹执行请求"""
        self.get_logger().info('Received trajectory execution request')
        
        trajectory = goal_handle.request.trajectory
        
        # 验证关节名称匹配
        if list(trajectory.joint_names) != self.joint_names:
            self.get_logger().error('Joint names mismatch')
            goal_handle.abort()
            return FollowJointTrajectory.Result()
        
        # 开始执行轨迹
        self.is_executing_trajectory = True
        self.current_trajectory = trajectory
        self.trajectory_start_time = self.get_clock().now()
        
        # 在线程中执行轨迹
        self.trajectory_thread = threading.Thread(target=self.execute_trajectory, args=(goal_handle,))
        self.trajectory_thread.start()
        
        goal_handle.succeed()
        
        return FollowJointTrajectory.Result()
    
    def execute_trajectory(self, goal_handle):
        """在线程中执行轨迹"""
        try:
            trajectory = self.current_trajectory
            start_time = self.trajectory_start_time
            
            # 获取轨迹点
            points = trajectory.points
            
            for i, point in enumerate(points):
                # 计算当前点的时间偏移
                point_time = rclpy.time.Duration(seconds=point.time_from_start.sec, 
                                               nanoseconds=point.time_from_start.nanosec)
                target_time = start_time + point_time
                
                # 等待到目标时间
                while self.get_clock().now() < target_time and self.is_executing_trajectory:
                    time.sleep(0.001)  # 1ms精度
                
                if not self.is_executing_trajectory:
                    break
                
                # 获取目标位置
                target_positions = point.positions
                
                # 发送控制命令到机械臂
                self.send_control_command(target_positions)
                
                # 更新反馈
                if goal_handle.is_active:
                    feedback = FollowJointTrajectory.Feedback()
                    feedback.joint_names = self.joint_names
                    feedback.actual.positions = self.current_joint_positions
                    feedback.desired.positions = target_positions
                    goal_handle.publish_feedback(feedback)
            
            # 轨迹执行完成
            self.is_executing_trajectory = False
            self.current_trajectory = None
            
        except Exception as e:
            self.get_logger().error(f'Trajectory execution error: {str(e)}')
            self.is_executing_trajectory = False
            self.current_trajectory = None
    
    def send_control_command(self, target_positions):
        """发送控制命令到机械臂"""
        try:
            if self.mechanical_arm_connected:
                # 使用真实的机械臂接口
                req = CtrlSrv.Request()
                control_msg = {
                    "Cmd": 2,  # 位置控制模式
                    "jointPosition": [float(pos) for pos in target_positions],
                    "speed": [0.15] * 6,  # 速度参数
                    "acc": [0.0] * 6      # 加速度参数
                }
                req.req = json.dumps(control_msg)
                
                # 发送控制命令
                future = self.ctrl_client.call_async(req)
                # 注意：这里使用非阻塞调用，避免阻塞轨迹执行线程
                
                self.get_logger().info(f'Sent control command to mechanical arm: {target_positions}')
            else:
                # 模拟模式：直接更新关节状态
                for i, pos in enumerate(target_positions):
                    self.current_joint_positions[i] = pos
                
                self.get_logger().info(f'Sent control command (simulation): {target_positions}')
            
        except Exception as e:
            self.get_logger().error(f'Control command error: {str(e)}')

    def state_callback(self, msg):
        """处理机械臂状态更新"""
        try:
            if self.mechanical_arm_connected:
                # 根据参考代码，RobotData消息包含jointangle字段（numpy数组）
                if hasattr(msg, 'jointangle'):
                    # 将numpy数组转换为列表
                    joint_angles = msg.jointangle.tolist()
                    
                    # 检查关节角度数据的长度（应该有7个关节，但我们只使用前6个）
                    if len(joint_angles) >= 6:
                        # 更新当前关节状态（取前6个关节）
                        for i in range(6):
                            self.current_joint_positions[i] = float(joint_angles[i])
                        
                        # 更新时间戳
                        self.last_state_update_time = self.get_clock().now()
                        
                        # 记录调试信息（只记录前几次，避免日志过多）
                        if self.state_update_count < 5:
                            self.get_logger().info(f'Updated joint states from mechanical arm: {[f"{angle:.3f}" for angle in joint_angles[:6]]}')
                            self.state_update_count += 1
                        elif self.state_update_count == 5:
                            self.get_logger().info('Joint state updates are working correctly. Reducing log frequency.')
                            self.state_update_count += 1
                        
                        # 定期记录关节状态（每100次更新记录一次）
                        if self.state_update_count % 100 == 0:
                            self.get_logger().info(f'Current joint positions: {[f"{pos:.3f}" for pos in self.current_joint_positions]}')
                            
                    else:
                        self.get_logger().warning(f'jointangle field has insufficient length: {len(joint_angles)} (expected at least 6)')
                        
                        # 临时使用模拟数据
                        for i in range(6):
                            self.current_joint_positions[i] = 0.0
                        self.last_state_update_time = self.get_clock().now()
                else:
                    # 如果找不到jointangle字段，打印调试信息
                    self.get_logger().warning('Could not find jointangle field in RobotData message')
                    self.get_logger().info(f'Available fields: {[attr for attr in dir(msg) if not attr.startswith("_")]}')
                    
                    # 临时使用模拟数据，避免阻塞系统
                    for i in range(6):
                        self.current_joint_positions[i] = 0.0
                    self.last_state_update_time = self.get_clock().now()
            
        except Exception as e:
            self.get_logger().error(f'State callback error: {str(e)}')
    
    def publish_joint_states(self):
        """发布关节状态到ROS2系统 - 发布到硬件接口期望的话题"""
        joint_state_msg = JointState()
        joint_state_msg.header.stamp = self.get_clock().now().to_msg()
        joint_state_msg.name = self.joint_names
        joint_state_msg.position = self.current_joint_positions
        joint_state_msg.velocity = self.current_joint_velocities
        
        # 发布到硬件接口期望的话题
        self.joint_state_pub.publish(joint_state_msg)
        self.get_logger().debug("Joint states published to '/sr3/joint_states' successfully")
        # # 检查机械臂连接状态
        # if self.mechanical_arm_connected and self.last_state_update_time:
        #     time_since_last_update = (self.get_clock().now() - self.last_state_update_time).nanoseconds / 1e9
        #     if time_since_last_update > 5.0:  # 5秒没有收到状态更新
        #         self.get_logger().warning(f'No state update from mechanical arm for {time_since_last_update:.1f} seconds')

def main(args=None):
    rclpy.init(args=args)
    node = Sr3Bridge()
    
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.is_executing_trajectory = False
        if node.trajectory_thread and node.trajectory_thread.is_alive():
            node.trajectory_thread.join()
        node.destroy_node()
        rclpy.shutdown()

if __name__ == '__main__':
    main()