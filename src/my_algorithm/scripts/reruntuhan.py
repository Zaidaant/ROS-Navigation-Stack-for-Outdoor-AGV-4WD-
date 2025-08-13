#!/usr/bin/env python3
import rospy
import numpy as np
from sensor_msgs.msg import LaserScan
from visualization_msgs.msg import Marker, MarkerArray
from geometry_msgs.msg import Point
from sklearn.cluster import DBSCAN
from sklearn.linear_model import RANSACRegressor
from sklearn.decomposition import PCA

class LidarProcessor:
    @staticmethod
    def polar_to_cartesian(ranges, angle_min, angle_increment):
        indices = np.arange(len(ranges))
        angles = angle_min + indices * angle_increment
        ranges = np.array(ranges)
        valid = (0.2 < ranges) & (ranges < 6.0) & np.isfinite(ranges)
        x = ranges[valid] * np.cos(angles[valid])
        y = ranges[valid] * np.sin(angles[valid])
        return np.vstack((x, y)).T

class ClusterDetector:
    def __init__(self, eps=0.15, min_samples=4):
        self.eps = eps
        self.min_samples = min_samples

    def detect_clusters(self, points):
        if len(points) == 0:
            return []
        db = DBSCAN(eps=self.eps, min_samples=self.min_samples, metric='euclidean').fit(points)
        labels = db.labels_
        clusters = [points[labels == label] for label in set(labels) if label != -1]
        return clusters

class ClusterClassifier:
    def __init__(self, ransac_threshold=0.1):
        self.ransac_threshold = ransac_threshold

    def classify_cluster(self, cluster):
        if len(cluster) < 5:
            return "rubble"
        try:
            pca = PCA(n_components=2)
            pca.fit(cluster)
            lengths = np.sqrt(pca.explained_variance_)
            major_length, minor_length = sorted(lengths, reverse=True)
            aspect_ratio = major_length / (minor_length + 1e-6)

            model = RANSACRegressor(residual_threshold=self.ransac_threshold)
            x = cluster[:, 0].reshape(-1, 1)
            y = cluster[:, 1]
            model.fit(x, y)
            inliers = model.inlier_mask_
            inlier_ratio = np.sum(inliers) / len(cluster)

            cluster_size = np.ptp(cluster, axis=0)
            density = len(cluster) / (cluster_size[0] * cluster_size[1] + 1e-6)

            if inlier_ratio > 0.8 and aspect_ratio > 5:
                return "wall"

            if (0.4 < cluster_size[0] < 0.9 and 1.0 < cluster_size[1] < 2.5 and density > 2):
                return "human"

            if (0.3 < cluster_size[0] < 0.8 and 0.3 < cluster_size[1] < 0.8 and density > 2):
                return "chair"

        except ValueError as e:
            rospy.logwarn(f"Cluster classification failed: {e}")

        return "rubble"

class MarkerManager:
    def __init__(self, frame_id="map"):
        self.frame_id = frame_id

    def create_marker(self, points, marker_id, category):
        marker = Marker()
        marker.header.frame_id = self.frame_id
        marker.header.stamp = rospy.Time.now()
        marker.ns = category
        marker.id = marker_id
        marker.type = Marker.LINE_STRIP if category == "wall" else Marker.CUBE if category in ["human", "chair"] else Marker.SPHERE_LIST
        marker.action = Marker.ADD
        marker.lifetime = rospy.Duration(0)

        sizes = {"wall": 0.1, "rubble": 0.15, "human": 0.5, "chair": 0.4}
        marker.scale.x = sizes.get(category, 0.1)
        marker.scale.y = sizes.get(category, 0.1)
        marker.scale.z = 0.1

        colors = {
            "wall": (0.0, 1.0, 0.0, 1.0),
            "rubble": (1.0, 0.5, 0.0, 1.0),
            "human": (0.0, 0.0, 1.0, 1.0),
            "chair": (1.0, 0.0, 1.0, 1.0),
        }
        marker.color.r, marker.color.g, marker.color.b, marker.color.a = colors.get(category, (1.0, 1.0, 1.0, 1.0))

        for point in points:
            p = Point()
            p.x, p.y, p.z = point[0], point[1], 0
            marker.points.append(p)

        return marker

    def create_label(self, cluster, category, marker_id):
        label = Marker()
        label.header.frame_id = self.frame_id
        label.header.stamp = rospy.Time.now()
        label.ns = "labels"
        label.id = marker_id
        label.type = Marker.TEXT_VIEW_FACING
        label.action = Marker.ADD
        label.scale.z = 0.2
        label.color.r, label.color.g, label.color.b, label.color.a = 1.0, 1.0, 1.0, 1.0
        label.text = category
        label.lifetime = rospy.Duration(0)
        centroid = np.mean(cluster, axis=0)
        label.pose.position.x, label.pose.position.y, label.pose.position.z = centroid[0], centroid[1], 0.5
        return label

class DynamicDetectionNode:
    def __init__(self):
        rospy.init_node("dynamic_wall_rubble_human_detection")
        self.lidar_processor = LidarProcessor()
        self.cluster_detector = ClusterDetector()
        self.cluster_classifier = ClusterClassifier()
        self.marker_manager = MarkerManager()
        self.marker_pub = rospy.Publisher("/wall_rubble_human_markers", MarkerArray, queue_size=10)
        rospy.Subscriber("/scan", LaserScan, self.lidar_callback)
        rospy.loginfo("Dynamic wall, rubble, human, and chair detection node started.")
        rospy.spin()

    def lidar_callback(self, msg):
        if rospy.is_shutdown():
            return

        marker_array = MarkerArray()
        points = self.lidar_processor.polar_to_cartesian(msg.ranges, msg.angle_min, msg.angle_increment)
        clusters = self.cluster_detector.detect_clusters(points)

        for i, cluster in enumerate(clusters):
            category = self.cluster_classifier.classify_cluster(cluster)
            marker = self.marker_manager.create_marker(cluster, i, category)
            label = self.marker_manager.create_label(cluster, category, i + 1000)
            marker_array.markers.append(marker)
            marker_array.markers.append(label)

        self.marker_pub.publish(marker_array)

if __name__ == "__main__":
    try:
        DynamicDetectionNode()
    except rospy.ROSInterruptException:
        pass

