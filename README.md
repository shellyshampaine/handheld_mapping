# Mapping using Lidar

This package is supposed to be used with the Navigation2 package and Cartographer. Odometry comes from the robot (`/group_4/odom`); the `odom_to_tf` node turns it into the `odom -> base_link` transform on the Jetson's own TF topic (`/group_4/tf_local`). We are using the Lidar from Slamtec RPLidar C1, so we use the sllidar_ros2 package

```bash
 apt-get install ros-humble-navigation2 \
    ros-humble-nav2-bringup \
    ros-humble-turtlebot3 \
    ros-humble-gazebo-ros-pkgs \
    ros-humble-cartographer \
    ros-humble-cartographer-ros
```

```bash
mkdir -p ~/ros2_ws/src
cd ~/ros2_ws/src
```

```bash
git clone https://github.com/Slamtec/sllidar_ros2.git
``` 

```bash
cd ~/ros2_ws/
source /opt/ros/<rosdistro>/setup.bash
colcon build --symlink-install
```

Launch:
```bash
ros2 launch navigation mapping.launch.py
```
> [!IMPORTANT]
> Is Lidar properly plugged in?

For visualization on a machine in the network (your own laptop):

```bash
rviz2 --ros-args -r /tf:=/group_4/tf_local -r /tf_static:=/group_4/tf_local_static
```