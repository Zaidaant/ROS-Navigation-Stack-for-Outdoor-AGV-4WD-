#!/usr/bin/env python3

import rospy
import numpy as np
from nav_msgs.msg import Path
from geometry_msgs.msg import PoseStamped, PoseWithCovarianceStamped

class NavigationTracker:
    def __init__(self):
        rospy.init_node('nav_data_logger', anonymous=True)
        
        self.global_plan = []
        self.checkpoint_index = 0
        self.last_goal_time = rospy.Time.now()

        # Jarak toleransi untuk menganggap checkpoint telah tercapai (dalam meter)
        self.checkpoint_tolerance = 0.5 

        # Subscriber untuk Global Plan dan Robot Pose
        rospy.Subscriber("/move_base/GlobalPlanner/plan", Path, self.path_callback)
        # Menggunakan /amcl_pose untuk lokalisasi yang lebih akurat, jika Anda menggunakannya
        # Jika Anda hanya menggunakan odometri, ganti topiknya ke "/odom"
        rospy.Subscriber("/amcl_pose", PoseWithCovarianceStamped, self.pose_callback) 
        rospy.loginfo("Menunggu Global Plan...")

    def path_callback(self, path_msg):
        # Reset tracker setiap kali ada global plan baru
        self.global_plan = path_msg.poses
        self.checkpoint_index = 0
        self.last_goal_time = rospy.Time.now()
        
        rospy.loginfo("\n" + "="*50)
        rospy.loginfo(f"[{self.last_goal_time}]")
        rospy.loginfo(f"Global Plan baru diterima. Jumlah CheckPoint: {len(self.global_plan)}")
        
        # Cetak semua checkpoint yang direncanakan
        for i, pose_stamped in enumerate(self.global_plan):
            x = pose_stamped.pose.position.x
            y = pose_stamped.pose.position.y
            theta = self.get_yaw_from_pose(pose_stamped.pose.orientation)
            rospy.loginfo(f"CP {i+1}: (x, y, theta) = ({x:.2f}, {y:.2f}, {theta:.2f})")
            
    def pose_callback(self, pose_msg):
        if not self.global_plan:
            return

        robot_pose = pose_msg.pose.pose if isinstance(pose_msg, PoseWithCovarianceStamped) else pose_msg.pose
        robot_x = robot_pose.position.x
        robot_y = robot_pose.position.y
        robot_theta = self.get_yaw_from_pose(robot_pose.orientation)
        
        # Cek apakah checkpoint saat ini sudah tercapai
        if self.checkpoint_index < len(self.global_plan):
            cp_pose = self.global_plan[self.checkpoint_index].pose
            cp_x = cp_pose.position.x
            cp_y = cp_pose.position.y
            cp_theta = self.get_yaw_from_pose(cp_pose.orientation)
            
            # Hitung jarak dan eror orientasi
            distance = np.sqrt((cp_x - robot_x)**2 + (cp_y - robot_y)**2)
            theta_error = np.degrees(self.normalize_angle(cp_theta - robot_theta))
            
            # Jika robot sudah dekat dengan checkpoint
            if distance < self.checkpoint_tolerance:
                rospy.loginfo("\n" + "-"*50)
                rospy.loginfo(f"CheckPoint {self.checkpoint_index + 1} tercapai.")
                rospy.loginfo(f"Waktu: {rospy.Time.now()}")
                
                rospy.loginfo("Koordinat Robot:")
                rospy.loginfo(f"   (x, y, theta) = ({robot_x:.2f}, {robot_y:.2f}, {robot_theta:.2f})")
                
                rospy.loginfo("Koordinat CheckPoint:")
                rospy.loginfo(f"   (x, y, theta) = ({cp_x:.2f}, {cp_y:.2f}, {cp_theta:.2f})")
                
                rospy.loginfo("Eror:")
                rospy.loginfo(f"   Jarak: {distance:.2f} m")
                rospy.loginfo(f"   Sudut: {theta_error:.2f} derajat")
                
                self.checkpoint_index += 1
                if self.checkpoint_index >= len(self.global_plan):
                    rospy.loginfo("Semua checkpoint telah tercapai. Navigasi selesai.")
                    self.global_plan = []
    
    def get_yaw_from_pose(self, orientation):
        # Konversi quaternion ke Euler (yaw)
        t3 = +2.0 * (orientation.w * orientation.z + orientation.x * orientation.y)
        t4 = +1.0 - 2.0 * (orientation.y * orientation.y + orientation.z * orientation.z)
        yaw_rad = np.arctan2(t3, t4)
        return np.degrees(yaw_rad)

    def normalize_angle(self, angle):
        while angle > np.pi:
            angle -= 2.0 * np.pi
        while angle < -np.pi:
            angle += 2.0 * np.pi
        return angle

if __name__ == '__main__':
    try:
        NavigationTracker()
    except rospy.ROSInterruptException:
        pass