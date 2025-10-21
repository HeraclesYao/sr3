
# build
```bash
cd ./SR3/XMS3_R580_W4G3B1C_description/
conda deactivate
source /opt/ros/humble/setup.bash
colcon build --packages-select XMS3_R580_W4G3B1C_description
source install/setup.bash

cd sr3_moveit_config/
colcon build --packages-select sr3_moveit_config
source install/setup.bash
```


#第一步：验证当前配置
```bash

# ros2 launch XMS3_R580_W4G3B1C_description display.launch.py

## 终端1：启动MoveIt
ros2 launch sr3_moveit_config demo.launch.py

## 终端2：启动Rviz
ros2 launch sr3_moveit_config moveit_rviz.launch.py


ros2 launch sr3_hardware teleop_realtime.launch.py

ros2 run sr3_bridge  sr3_bridge.py

# 步骤1
ros2 launch sr3_hardware sr3_hardware.launch.py
# 步骤2
ros2 launch sr3_hardware teleop_realtime.launch.py

```

## 控制结构
```bash
MoveIt → FollowJointTrajectory Action → 控制器管理器 → sr3_hardware插件 → 真实机械臂

Rviz → MoveIt → 控制器管理器 → sr3_hardware插件 → 实际机械臂
Rviz → MoveIt → FollowJointTrajectory Action → 控制器管理器 → test_hardware_interface插件 → 真实机械臂

# 终端1：启动控制器管理器
ros2 launch sr3_hardware sr3_control.launch.py

# 终端2：启动MoveIt
ros2 launch sr3_moveit_config move_group.launch.py

# 终端3：启动RViz
ros2 launch sr3_moveit_config moveit_rviz.launch.py


## 单独启动控制管理器
ros2 run controller_manager ros2_control_node --ros-args -p use_sim_time:=false --params-file install/sr3_hardware/share/sr3_hardware/config/sr3_hardware.yaml --params-file install/sr3_hardware/share/sr3_hardware/config/sr3_controllers.yaml

## 然后手动加载控制器：
ros2 control load_controller joint_state_broadcaster --set-state active -c /controller_manager
ros2 control load_controller sr3_controller --set-state active -c /controller_manager

ros2 run controller_manager ros2_control_node --ros-args -p sr3_hardware.yaml -p sr3_controllers.yaml
ros2 run controller_manager ros2_control_node --params-file sr3_hardware/config/sr3_hardware.yaml --params-file sr3_hardware/config/sr3_controllers.yaml --log-level debug
# 在新的终端中启动控制器管理器
ros2 run controller_manager ros2_control_node --ros-args -p $(pwd)/sr3_hardware/config/sr3_hardware.yaml -p $(pwd)/sr3_hardware/config/sr3_controllers.yaml --log-level debug

ros2 control load_controller joint_state_broadcaster --set-state active -c /controller_manager
ros2 control load_controller sr3_controller --set-state active -c /controller_manager

# 在新的终端中启动控制器管理器
ros2 run controller_manager ros2_control_node --ros-args -p $(pwd)/sr3_hardware/config/sr3_hardware.yaml -p $(pwd)/sr3_hardware/config/sr3_controllers.yaml --log-level debug

# 检查控制器配置文件
yamllint sr3_hardware/config/sr3_controllers.yaml

# 检查硬件配置文件
yamllint sr3_hardware/config/sr3_hardware.yaml

# 2. 验证插件注册
ros2 component types | grep sr3_hardware
```

## 启动
```bash
ros2 launch sr3_moveit_config demo.launch.py
```
