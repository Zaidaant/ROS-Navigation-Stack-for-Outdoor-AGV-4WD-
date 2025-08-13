#!/usr/bin/env python3
import rospy
import numpy as np
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
from sklearn.cluster import DBSCAN
from sklearn.linear_model import RANSACRegressor

def polar_to_cartesian(ranges, angle_min, angle_increment):
    points = []
    for i, r in enumerate(ranges):
        if 0.1 < r < 15.0 and np.isfinite(r):
            angle = angle_min + i * angle_increment
            x = r * np.cos(angle)
            y = r * np.sin(angle)
            points.append([x, y])
    return np.array(points)

def is_likely_tree(cluster):
    bounds = cluster.max(axis=0) - cluster.min(axis=0)
    length = np.linalg.norm(bounds)
    aspect_ratio = min(bounds) / max(bounds) if max(bounds) > 0 else 0
    size = len(cluster)
    return length < 2.0 and size >= 4 and aspect_ratio > 0.2  # lebih toleran bentuk bulat

def detect_clusters_with_dbscan(points, eps=0.2, min_samples=2):
    if len(points) == 0:
        return []
    db = DBSCAN(eps=eps, min_samples=min_samples).fit(points)
    labels = db.labels_
    rospy.loginfo(f"[DBSCAN] Clusters: {len(set(labels)) - (1 if -1 in labels else 0)} | Noise: {np.sum(labels == -1)}")
    return [points[labels == label] for label in set(labels) if label != -1]

def classify_cluster_with_ransac(cluster, ransac_threshold=0.25, inlier_cutoff=0.9):
    if len(cluster) < 3:
        return "tree"
    try:
        model = RANSACRegressor(residual_threshold=ransac_threshold)
        x = cluster[:, 0].reshape(-1, 1)
        y = cluster[:, 1]
        model.fit(x, y)
        inlier_ratio = np.sum(model.inlier_mask_) / len(cluster)
        length = np.linalg.norm(cluster.max(axis=0) - cluster.min(axis=0))
        rospy.loginfo(f"→ Cluster size: {len(cluster)}, Inliers: {inlier_ratio:.2f}, Length: {length:.2f}")
        if inlier_ratio > inlier_cutoff and length > 0.8:
            return "wall"
        if inlier_ratio < 0.85 and is_likely_tree(cluster):  # lebih toleran untuk batang
            return "tree"
    except Exception as e:
        rospy.logwarn(f"[RANSAC error] {e}")
    return "ignore"

def publish_marker(marker_array, points, marker_id, ns, mtype, color, scale):
    marker = Marker()
    marker.header.frame_id = "laser"
    marker.header.stamp = rospy.Time.now()
    marker.ns = ns
    marker.id = marker_id
    marker.type = mtype
    marker.action = Marker.ADD
    marker.scale.x = scale[0]
    marker.scale.y = scale[1] if len(scale) > 1 else scale[0]
    marker.color.r, marker.color.g, marker.color.b, marker.color.a = color
    marker.pose.orientation.w = 1.0
    marker.points = [Point(pt[0], pt[1], 0) for pt in points]
    marker_array.markers.append(marker)

    if ns == "tree":
        centroid = np.mean(points, axis=0)
        distance = np.linalg.norm(centroid)
        text_marker = Marker()
        text_marker.header = marker.header
        text_marker.ns = "tree_label"
        text_marker.id = marker_id + 1000
        text_marker.type = Marker.TEXT_VIEW_FACING
        text_marker.action = Marker.ADD
        text_marker.pose.position.x = centroid[0]
        text_marker.pose.position.y = centroid[1]
        text_marker.pose.position.z = 0.3
        text_marker.scale.z = 0.25
        text_marker.color.r, text_marker.color.g, text_marker.color.b, text_marker.color.a = 0.0, 0.6, 0.0, 1.0
        text_marker.text = f"Tree ({distance:.2f} m)"
        marker_array.markers.append(text_marker)

def lidar_callback(msg, marker_pub):
    points = polar_to_cartesian(msg.ranges, msg.angle_min, msg.angle_increment)
    clusters = detect_clusters_with_dbscan(points)
    marker_array = MarkerArray()
    marker_id = 0

    delete_all = Marker()
    delete_all.action = Marker.DELETEALL
    delete_all.header.frame_id = "laser"
    delete_all.header.stamp = rospy.Time.now()
    marker_array.markers.append(delete_all)

    for cluster in clusters:
        centroid = np.mean(cluster, axis=0)
        distance = np.linalg.norm(centroid)
        if distance < 0.3 or distance > 5.0:
            rospy.loginfo(f"→ Cluster #{marker_id} skipped (distance {distance:.2f} m)")
            continue

        category = classify_cluster_with_ransac(cluster)
        rospy.loginfo(f"→ Cluster #{marker_id}: {category}")

        if category == "wall":
            publish_marker(marker_array, cluster, marker_id, "wall", Marker.LINE_STRIP, (1.0, 0.5, 0.0, 1.0), [0.05])
        elif category == "tree":
            publish_marker(marker_array, cluster, marker_id, "tree", Marker.POINTS, (0.0, 0.9, 0.0, 1.0), [0.07, 0.07])
        else:
            continue  # skip "unknown" or "ignore"

        marker_id += 1

    marker_pub.publish(marker_array)

if __name__ == "__main__":
    rospy.init_node("wall_and_tree_detection")
    marker_pub = rospy.Publisher("/wall_and_tree_markers", MarkerArray, queue_size=10)
    rospy.Subscriber("/scan", LaserScan, lidar_callback, callback_args=marker_pub)
    rospy.loginfo("[Started] Wall and Tree Detection Node is running.")
    rospy.spin()

