#!/usr/bin/env python3
import rospy
import cv2
import numpy as np
from sklearn.cluster import DBSCAN
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point
from collections import defaultdict

# Struktur untuk menyimpan marker
existing_markers = defaultdict(dict)

# Konversi data LiDAR dari polar ke kartesius
def polar_to_cartesian(ranges, angle_min, angle_increment):
    points = []
    for i, r in enumerate(ranges):
        if r > 0.1 and np.isfinite(r):  # Hanya data valid
            angle = angle_min + i * angle_increment
            x = r * np.cos(angle)
            y = r * np.sin(angle)
            points.append([x, y])
    return np.array(points)


# Deteksi garis menggunakan Hough Transform
def detect_lines_with_hough(points, resolution=0.05):
    # Konversi ke grid 2D
    min_x, min_y = np.min(points, axis=0)
    max_x, max_y = np.max(points, axis=0)

    grid_width = int((max_x - min_x) / resolution) + 1
    grid_height = int((max_y - min_y) / resolution) + 1

    grid = np.zeros((grid_height, grid_width), dtype=np.uint8)
    for x, y in points:
        grid_x = int((x - min_x) / resolution)
        grid_y = int((y - min_y) / resolution)
        grid[grid_y, grid_x] = 255

    # Apply Hough Transform
    lines = cv2.HoughLinesP(grid, 1, np.pi / 180, threshold=50, minLineLength=10, maxLineGap=5)
    return lines, min_x, min_y, resolution


# Klasifikasi cluster sebagai tembok atau reruntuhan
def classify_with_hough(points, lines, min_x, min_y, resolution, threshold=0.2):
    if lines is None:
        return "rubble"

    # Hitung jarak ke garis
    for line in lines:
        for x1, y1, x2, y2 in line:
            line_vec = np.array([x2 - x1, y2 - y1])
            line_vec = line_vec / np.linalg.norm(line_vec)  # Normalisasi
            for x, y in points:
                point_vec = np.array([x - x1, y - y1])
                proj_length = np.dot(point_vec, line_vec)
                proj_point = np.array([x1, y1]) + proj_length * line_vec
                distance = np.linalg.norm(proj_point - np.array([x, y]))
                if distance < threshold:
                    return "wall"

    return "rubble"


# Publikasikan marker
def publish_marker(marker_pub, cluster_id, points, category):
    marker = Marker()
    marker.header.frame_id = "laser"
    marker.header.stamp = rospy.Time.now()
    marker.ns = "wall_and_rubble"  # Namespace
    marker.id = cluster_id  # Unique ID
    marker.type = Marker.POINTS if category == "rubble" else Marker.LINE_STRIP
    marker.action = Marker.ADD
    marker.scale.x = 0.05
    marker.scale.y = 0.05
    marker.color.r = 1.0 if category == "rubble" else 0.0
    marker.color.g = 0.0 if category == "rubble" else 1.0
    marker.color.b = 0.0
    marker.color.a = 1.0

    for point in points:
        p = Point()
        p.x, p.y, p.z = point[0], point[1], 0
        marker.points.append(p)

    # Simpan marker ke dalam list yang persist
    existing_markers[cluster_id]['marker'] = marker
    existing_markers[cluster_id]['category'] = category

    marker_pub.publish(marker)


# Callback LiDAR
def lidar_callback(msg, marker_pub):
    global existing_markers
    points = polar_to_cartesian(msg.ranges, msg.angle_min, msg.angle_increment)
    clusters = DBSCAN(eps=0.1, min_samples=3).fit(points)

    labels = clusters.labels_
    unique_labels = set(labels)

    current_markers = set()

    for label in unique_labels:
        if label == -1:  # Noise
            continue

        cluster_points = points[labels == label]
        # Buat ID unik untuk cluster (dalam batas int32)
        cluster_id = abs(hash(tuple(np.mean(cluster_points, axis=0)))) % (2**31)

        # Hough Transform
        lines, min_x, min_y, resolution = detect_lines_with_hough(cluster_points)
        category = classify_with_hough(cluster_points, lines, min_x, min_y, resolution)

        # Simpan ID marker saat ini
        current_markers.add(cluster_id)

        # Publish atau update marker
        publish_marker(marker_pub, cluster_id, cluster_points, category)

    # Hapus marker lama yang tidak lagi ada
    for cluster_id in list(existing_markers.keys()):
        if cluster_id not in current_markers:
            marker = existing_markers[cluster_id]['marker']
            marker.action = Marker.DELETE
            marker_pub.publish(marker)
            del existing_markers[cluster_id]

if __name__ == "__main__":
    rospy.init_node("wall_and_rubble_detection_hough")
    marker_pub = rospy.Publisher("/wall_and_rubble_markers", Marker, queue_size=10)
    rospy.Subscriber("/scan", LaserScan, lidar_callback, callback_args=marker_pub)
    rospy.spin()

