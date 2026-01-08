## Teleoperation using geomagic touch

**Teleoperation using doossan's SpeedlStream topic**

1. Clone the official doosan-robot2 repository https://github.com/DoosanRobotics/doosan-robot2

2. Install the Geomagic_Ros2 drivers [OpenHaptics for Linux Developer Edition v3.4](https://support.3dsystems.com/s/article/OpenHaptics-for-Linux-Developer-Edition-v34?language=en_US)

3. Clone the Geomagic_Touch_Ros2 package and follow the instructions https://github.com/IvoD1998/Geomagic_Touch_ROS2

4. Launch the doosan in real/virtual mode
```
ros2 launch dsr_bringup2 dsr_bringup2_rviz.launch.py mode:=real host:=<robot_ip> port:=12345 model:=<model_name>
 ```

5. Launch the omni_node:
```
ros2 launch omni_common omni_state_launch.py
```

6. Run the speedl node that publishes velocity command from touch to doosan's /dsr01/speedl_stream topic
```
ros2 run <pkg_name> speedl_node
```

Press the touch's grey button to teleoperate the doosan robot with geomagic touch 





