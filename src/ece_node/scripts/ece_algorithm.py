#!/usr/bin/env python3

import rospy
import pcl
from sensor_msgs.msg import PointCloud2
from visualization_msgs.msg import Marker, MarkerArray
import numpy as np
from pcl_helper import ros_to_pcl, pcl_to_ros

def ece_callback(data):
    # Konversi PointCloud2 ROS ke format PCL
    cloud = ros_to_pcl(data)

    # Filter VoxelGrid untuk downsampling
    vox = cloud.make_voxel_grid_filter()
    vox.set_leaf_size(0.01, 0.01, 0.01)
    cloud_filtered = vox.filter()

    # Membuat KD-Tree untuk pencarian tetangga
    tree = cloud_filtered.make_kdtree()

    # Algoritma Euclidean Cluster Extraction
    ec = cloud_filtered.make_EuclideanClusterExtraction()
    ec.set_ClusterTolerance(0.02)  # Toleransi jarak antar titik
    ec.set_MinClusterSize(100)     # Ukuran minimum kluster
    ec.set_MaxClusterSize(2500)    # Ukuran maksimum kluster
    ec.set_SearchMethod(tree)
    cluster_indices = ec.Extract()

    # Visualisasi hasil kluster sebagai MarkerArray
    marker_array = MarkerArray()
    for i, indices in enumerate(cluster_indices):
        marker = Marker()
        marker.header.frame_id = "base_link"
        marker.type = Marker.SPHERE
        marker.action = Marker.ADD
        marker.id = i

        # Hitung centroid kluster
        points = []
        for index in indices:
            points.append(cloud_filtered[index])
        centroid = np.mean(points, axis=0)

        # Atur posisi, ukuran, dan warna marker
        marker.pose.position.x = centroid[0]
        marker.pose.position.y = centroid[1]
        marker.pose.position.z = centroid[2]
        marker.scale.x = marker.scale.y = marker.scale.z = 0.1
        marker.color.r = 1.0
        marker.color.g = 0.0
        marker.color.b = 0.0
        marker.color.a = 1.0
        marker_array.markers.append(marker)

    # Publikasikan MarkerArray
    pub.publish(marker_array)

if __name__ == '__main__':
    rospy.init_node('ece_node', anonymous=True)
    rospy.Subscriber("/point_cloud", PointCloud2, ece_callback)
    pub = rospy.Publisher('/cluster_markers', MarkerArray, queue_size=1)
    rospy.spin()

