# Patrol Task
## 1. Mapping in real scenario
### Terminal 1 (SSH)
roslaunch spark_rtabmap spark_rtabmap_teleop.launch #camera_type_tel:=astrapro

### Terminal 2 (WSL)
rosrun rviz rviz

### Terminal 3 (SSH)
rosrun spark_teleop spark_teleop_node 0.25 0.5 

### Terminal 4 (WSL)
cd ~/catkin_ws_final/src/spark_patrol/maps
rosrun map_server map_saver -f my_map

## 2. Start the patrol task in real robot
### Terminal 1 (SSH)
source devel/setup.bash
roslaunch spark_bringup 1902_bringup.launch

### Terminal 2 (WSL2)
cd ~/catkin_ws
source devel/setup.bash
roslaunch /home/gk/catkin_ws/src/lab3_path_planning/launch/path_planning_ex.launch map_file:=/home/gk/catkin_ws_final/src/spark_patrol/maps/my_map.yaml

### Terminal 3 (WSL2)
cd ~/catkin_ws_final
source devel/setup.bash
cd ~/catkin_ws_final/src/spark_patrol/
roslaunch spark_patrol patrol_task.launch
