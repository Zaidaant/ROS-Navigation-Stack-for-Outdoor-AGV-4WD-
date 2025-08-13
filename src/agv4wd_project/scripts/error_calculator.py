#!/usr/bin/env python3

import rospy
import numpy as np
from nav_msgs.msg import Path, Odometry
from std_msgs.msg import Float64

class ErrorCalculator:
    def __init__(self):
        rospy.init_node('error_calculator', anonymous=True)
        
        self.current_path = None
        self.error_pub = rospy.Publisher('/path_cross_track_error', Float64, queue_size=1)
        
        rospy.Subscriber("/move_base/GlobalPlanner/plan", Path, self.path_callback)
        # Topik untuk posisi robot. Ganti dengan /amcl_pose jika Anda menggunakan amcl
        rospy.Subscriber("/odom", Odometry, self.odometry_callback) 
        
        rospy.spin()

    def path_callback(self, path_msg):
        self.current_path = path_msg

    def odometry_callback(self, odom_msg):
        if self.current_path is None or not self.current_path.poses:
            return

        robot_x = odom_msg.pose.pose.position.x
        robot_y = odom_msg.pose.pose.position.y

        min_distance_sq = float('inf')
        
        # Cari jarak kuadrat terdekat dari robot ke setiap titik di jalur
        for pose_stamped in self.current_path.poses:
            dx = robot_x - pose_stamped.pose.position.x
            dy = robot_y - pose_stamped.pose.position.y
            distance_sq = dx**2 + dy**2
            
            if distance_sq < min_distance_sq:
                min_distance_sq = distance_sq

        cross_track_error = np.sqrt(min_distance_sq)
        
        # Publikasikan nilai eror
        error_msg = Float64()
        error_msg.data = cross_track_error
        self.error_pub.publish(error_msg)
        
if __name__ == '__main__':
    try:
        ErrorCalculator()
    except rospy.ROSInterruptException:
        pass
