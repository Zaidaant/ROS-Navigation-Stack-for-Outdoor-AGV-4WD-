#!/usr/bin/env python3

import rospy
from nav_msgs.msg import Path
from visualization_msgs.msg import Marker, MarkerArray

def path_callback(path_msg):
    global checkpoint_pub
    
    # Inisialisasi MarkerArray
    marker_array = MarkerArray()
    
    # Hapus marker sebelumnya
    clear_marker = Marker()
    clear_marker.action = Marker.DELETEALL
    marker_array.markers.append(clear_marker)
    checkpoint_pub.publish(marker_array)
    
    marker_array.markers.clear()

    # Buat marker untuk setiap titik ke-N di jalur
    checkpoint_id = 0
    # Ambil setiap 10 titik sebagai checkpoint
    for i in range(0, len(path_msg.poses), 10): 
        pose_stamped = path_msg.poses[i]
        
        marker = Marker()
        marker.header.frame_id = path_msg.header.frame_id
        marker.header.stamp = rospy.Time.now()
        marker.ns = "checkpoints"
        marker.id = checkpoint_id
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.pose.position.x = pose_stamped.pose.position.x
        marker.pose.position.y = pose_stamped.pose.position.y
        marker.pose.position.z = 0.1 # Atur tinggi di atas tanah
        marker.scale.x = 0.3
        marker.scale.y = 0.3
        marker.scale.z = 0.3
        marker.color.a = 1.0  # transparansi
        marker.color.r = 1.0  # merah
        marker.color.g = 0.0
        marker.color.b = 0.0

        marker_array.markers.append(marker)
        checkpoint_id += 1

    checkpoint_pub.publish(marker_array)

def checkpoint_publisher_node():
    global checkpoint_pub
    rospy.init_node('checkpoint_publisher', anonymous=True)
    
    # Topik untuk membaca jalur global
    rospy.Subscriber("/move_base/GlobalPlanner/plan", Path, path_callback)
    
    # Topik untuk mempublikasikan marker
    checkpoint_pub = rospy.Publisher('/path_checkpoints', MarkerArray, queue_size=1)
    
    rospy.spin()

if __name__ == '__main__':
    try:
        checkpoint_publisher_node()
    except rospy.ROSInterruptException:
        pass
