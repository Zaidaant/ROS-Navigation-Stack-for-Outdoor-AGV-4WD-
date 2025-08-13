#!/bin/bash

# Source ROS environment
source ~/catkin_ws/devel/setup.bash

echo "Starting ROS Master..."
roscore &  # Pastikan ROS Master berjalan
sleep 3  # Tunggu beberapa detik agar node bisa connect

echo "Launching arduino_serial..."
roslaunch arduino_serial arduino.launch &

echo "Launching ece_node..."
roslaunch ece_node ece.launch &

echo "Launching gmapping..."
roslaunch slam_gmapping gmapping.launch &

echo "Launching my_algorithm..."
roslaunch my_algorithm my_algorithm.launch &

echo "Launching ransac_filter..."
roslaunch ransac_filter ransac.launch &

echo "Launching rplidar_ros..."
roslaunch rplidar_ros rplidar.launch &

echo "Launching teleop_to_arduino..."
roslaunch teleop_to_arduino teleop.launch &

# Tunggu beberapa detik sebelum membuka RViz (opsional)
sleep 5
echo "Launching RViz..."
rosrun rviz rviz &

echo "All nodes started successfully!"
wait  # Menjaga agar script tetap berjalan
