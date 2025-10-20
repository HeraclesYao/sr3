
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