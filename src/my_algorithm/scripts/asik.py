#!/usr/bin/env python3
import rospy
import numpy as np
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
from sklearn.cluster import DBSCAN
from sklearn.linear_model import LinearRegression
from sklearn.linear_model import RANSACRegressor

# Konversi data LiDAR dari polar (range, angle) ke kartesius (x, y)
def polar_to_cartesian(ranges, angle_min, angle_increment):
    points = []
    for i, r in enumerate(ranges):
        if r > 0.1 and np.isfinite(r):  # Filter noise
            angle = angle_min + i * angle_increment
            x = r * np.cos(angle)
            y = r * np.sin(angle)
            points.append([x, y])
    return np.array(points)

# DBSCAN untuk clusterisasi
def detect_clusters_with_dbscan(points, eps=0.2, min_samples=2):
    db = DBSCAN(eps=eps, min_samples=min_samples).fit(points)
    labels = db.labels_

    rospy.loginfo(f"DBSCAN: Found {len(set(labels)) - (1 if -1 in labels else 0)} clusters, {sum(labels == -1)} noise points.")

    clusters = []
    for label in set(labels):
        if label != -1:
            clusters.append(points[labels == label])

    return clusters

# RANSAC untuk klasifikasi cluster
def classify_cluster_with_ransac(cluster, ransac_threshold=0.5):
    if len(cluster) < 2:
        return "rubble"  # Cluster terlalu kecil dianggap reruntuhan

    try:
        model = RANSACRegressor(residual_threshold=ransac_threshold)
        x = cluster[:, 0].reshape(-1, 1)
        y = cluster[:, 1]
        model.fit(x, y)

        inliers = model.inlier_mask_
        inlier_ratio = np.sum(inliers) / len(cluster)
        rospy.loginfo(f"Cluster analyzed: {len(cluster)} points, {np.sum(inliers)} inliers ({inlier_ratio*100:.2f}% inliers)")

        # Jika 80% titik membentuk garis lurus, dianggap tembok
        if inlier_ratio > 0.8:
            return "wall"
    except Exception as e:
        rospy.logwarn(f"RANSAC failed: {e}")

    return "rubble"  # Jika gagal membentuk garis lurus, dianggap reruntuhan

# Publikasikan marker untuk tembok
def publish_wall_marker(marker_pub, points):
    marker = Marker()
    marker.header.frame_id = "laser"
    marker.header.stamp = rospy.Time.now()
    marker.ns = "wall"
    marker.id = np.random.randint(0, 1000)
    marker.type = Marker.LINE_STRIP
    marker.action = Marker.ADD
    marker.scale.x = 0.05
    marker.color.r = 0.0
    marker.color.g = 1.0
    marker.color.b = 0.0
    marker.color.a = 1.0

    marker.pose.orientation.x = 0.0
    marker.pose.orientation.y = 0.0
    marker.pose.orientation.z = 0.0
    marker.pose.orientation.w = 1.0

    for point in points:
        p = Point()
        p.x, p.y, p.z = point[0], point[1], 0
        marker.points.append(p)

    rospy.loginfo(f"Publishing wall marker with {len(points)} points.")
    marker_pub.publish(marker)

# Publikasikan marker untuk reruntuhan
def publish_rubble_marker(marker_pub, points):
    marker = Marker()
    marker.header.frame_id = "laser"
    marker.header.stamp = rospy.Time.now()
    marker.ns = "rubble"
    marker.id = np.random.randint(0, 1000)
    marker.type = Marker.POINTS
    marker.action = Marker.ADD
    marker.scale.x = 0.05
    marker.scale.y = 0.05
    marker.color.r = 1.0
    marker.color.g = 0.0
    marker.color.b = 0.0
    marker.color.a = 1.0

    marker.pose.orientation.x = 0.0
    marker.pose.orientation.y = 0.0
    marker.pose.orientation.z = 0.0
    marker.pose.orientation.w = 1.0

    for point in points:
        p = Point()
        p.x, p.y, p.z = point[0], point[1], 0
        marker.points.append(p)

    rospy.loginfo(f"Publishing rubble marker with {len(points)} points.")
    marker_pub.publish(marker)

# Callback LiDAR
def lidar_callback(msg, marker_pub):
    points = polar_to_cartesian(msg.ranges, msg.angle_min, msg.angle_increment)

    clusters = detect_clusters_with_dbscan(points)

    for cluster in clusters:
        category = classify_cluster_with_ransac(cluster)
        if category == "wall":
            publish_wall_marker(marker_pub, cluster)
        elif category == "rubble":
            publish_rubble_marker(marker_pub, cluster)

if __name__ == "__main__":
    rospy.init_node("wall_and_rubble_detection")
    marker_pub = rospy.Publisher("/wall_and_rubble_markers", Marker, queue_size=10)
    rospy.Subscriber("/scan", LaserScan, lidar_callback, callback_args=marker_pub)
    rospy.loginfo("Wall and rubble detection node started.")
    rospy.spin()

