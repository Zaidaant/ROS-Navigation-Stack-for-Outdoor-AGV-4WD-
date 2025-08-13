#!/usr/bin/env python3
import rospy
import numpy as np
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
from sklearn.cluster import DBSCAN

def polar_to_cartesian(ranges, angle_min, angle_increment, r_min=0.1, r_max=5.0):
    points = []
    for i, r in enumerate(ranges):
        if r_min < r < r_max and np.isfinite(r):  # Batasi pembacaan 0.1m s.d. 5.0m
            angle = angle_min + i * angle_increment
            x = r * np.cos(angle)
            y = r * np.sin(angle)
            points.append([x, y])
    return np.array(points)

def detect_clusters_with_dbscan(points, eps=0.2, min_samples=2):
    db = DBSCAN(eps=eps, min_samples=min_samples).fit(points)
    labels = db.labels_
    rospy.loginfo(f"DBSCAN: Found {len(set(labels)) - (1 if -1 in labels else 0)} clusters, {sum(labels == -1)} noise points.")
    clusters = []
    for label in set(labels):
        if label != -1:
            clusters.append(points[labels == label])
    return clusters

def filter_cluster_by_distance(cluster, max_distance=1.0):
    if len(cluster) == 0:
        return cluster
    centroid = np.mean(cluster, axis=0)
    distances = np.linalg.norm(cluster - centroid, axis=1)
    return cluster[distances < max_distance]

def classify_wall_or_tree(cluster):
    if len(cluster) < 2:
        return "tree"  # terlalu kecil untuk dianalisis

    min_pt = np.min(cluster, axis=0)
    max_pt = np.max(cluster, axis=0)
    size = max_pt - min_pt
    width, height = size[0], size[1]
    aspect_ratio = max(width, height) / (min(width, height) + 1e-6)  # Hindari pembagian nol
    length = np.linalg.norm(size)

    # Aturan sederhana untuk klasifikasi
    if length > 1.0 and aspect_ratio > 3.0:
        return "wall"
    else:
        return "tree"

def publish_marker(marker_pub, points, category="tree"):
    marker = Marker()
    marker.header.frame_id = "laser"
    marker.header.stamp = rospy.Time.now()
    marker.ns = category
    marker.id = np.random.randint(0, 1000)
    marker.action = Marker.ADD
    marker.pose.orientation.w = 1.0

    if category == "wall":
        marker.type = Marker.LINE_STRIP
        marker.scale.x = 0.05
        marker.color.r = 0.0
        marker.color.g = 1.0
        marker.color.b = 0.0
    else:
        marker.type = Marker.POINTS
        marker.scale.x = 0.05
        marker.scale.y = 0.05
        marker.color.r = 1.0
        marker.color.g = 0.5
        marker.color.b = 0.0

    marker.color.a = 1.0

    for point in points:
        p = Point()
        p.x, p.y, p.z = point[0], point[1], 0
        marker.points.append(p)

    rospy.loginfo(f"Publishing {category} marker with {len(points)} points.")
    marker_pub.publish(marker)

def lidar_callback(msg, marker_pub):
    points = polar_to_cartesian(
        msg.ranges,
        msg.angle_min,
        msg.angle_increment,
        r_min=0.1,
        r_max=5.0  # ← batas maksimal pembacaan
    )

    clusters = detect_clusters_with_dbscan(points)

    for cluster in clusters:
        filtered = filter_cluster_by_distance(cluster, max_distance=1.0)
        if len(filtered) >= 2:
            category = classify_wall_or_tree(filtered)
            publish_marker(marker_pub, filtered, category)

if __name__ == "__main__":
    rospy.init_node("wall_and_tree_detection")
    marker_pub = rospy.Publisher("/wall_and_tree_markers", Marker, queue_size=10)
    rospy.Subscriber("/scan", LaserScan, lidar_callback, callback_args=marker_pub)
    rospy.loginfo("Wall and tree detection node started.")
    rospy.spin()

