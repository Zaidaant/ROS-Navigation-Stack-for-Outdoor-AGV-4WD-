#!/usr/bin/env python3
import rospy
import numpy as np
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker
from geometry_msgs.msg import Point  # Import Point untuk marker
from sklearn.linear_model import LinearRegression

# Fungsi untuk konversi polar ke kartesius
def polar_to_cartesian(ranges, angle_min, angle_increment):
    points = []
    for i, r in enumerate(ranges):
        if np.isfinite(r) and r > 0.1:  # Filter noise jarak minimum
            angle = angle_min + i * angle_increment
            x = r * np.cos(angle)
            y = r * np.sin(angle)
            points.append([x, y])
    return np.array(points)

# Algoritma RANSAC untuk deteksi garis
def apply_ransac(points):
    if len(points) < 2:
        return None, []
    
    best_model = None
    best_inliers = []
    max_inliers = 0
    threshold = 0.05  # Threshold jarak maksimum
    iterations = 100

    for _ in range(iterations):
        # Pilih dua titik secara acak
        sample_indices = np.random.choice(len(points), 2, replace=False)
        sample_points = points[sample_indices]

        # Buat model garis
        x = sample_points[:, 0]
        y = sample_points[:, 1]
        try:
            model = LinearRegression().fit(x.reshape(-1, 1), y)
            inliers = []
            for point in points:
                pred_y = model.predict([[point[0]]])[0]
                if abs(pred_y - point[1]) < threshold:
                    inliers.append(point)
            if len(inliers) > max_inliers:
                max_inliers = len(inliers)
                best_model = model
                best_inliers = inliers
        except:
            continue

    return best_model, best_inliers

# Callback data LiDAR
def lidar_callback(msg):
    # Konversi data LiDAR ke koordinat kartesius
    points = polar_to_cartesian(msg.ranges, msg.angle_min, msg.angle_increment)

    # Terapkan RANSAC
    model, inliers = apply_ransac(points)

    # Visualisasi hasil RANSAC dengan Marker di RViz
    if model and inliers:
        publish_marker(np.array(inliers))

# Publikasikan hasil ke RViz
def publish_marker(points):
    marker = Marker()
    marker.header.frame_id = "laser"
    marker.header.stamp = rospy.Time.now()
    marker.ns = "ransac"
    marker.id = 0
    marker.type = Marker.POINTS  # Marker tipe titik-titik
    marker.action = Marker.ADD
    marker.scale.x = 0.05
    marker.scale.y = 0.05
    marker.color.r = 1.0
    marker.color.g = 0.0
    marker.color.b = 0.0
    marker.color.a = 1.0

    # Tambahkan titik-titik ke marker
    marker.points = []
    for point in points:
        p = Point()  # Gunakan Point, bukan Marker
        p.x = point[0]  # Koordinat X
        p.y = point[1]  # Koordinat Y
        p.z = 0         # Koordinat Z tetap 0 (2D LiDAR)
        marker.points.append(p)

    # Publikasikan marker
    marker_pub.publish(marker)

if __name__ == "__main__":
    rospy.init_node("ransac_filter")
    marker_pub = rospy.Publisher("/ransac_inliers", Marker, queue_size=10)
    rospy.Subscriber("/scan", LaserScan, lidar_callback)
    rospy.spin()

