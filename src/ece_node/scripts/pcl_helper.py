import pcl
from sensor_msgs.msg import PointCloud2
import sensor_msgs.point_cloud2 as pc2

def ros_to_pcl(ros_cloud):
    points_list = []
    for data in pc2.read_points(ros_cloud, skip_nans=True):
        points_list.append([data[0], data[1], data[2]])
    pcl_data = pcl.PointCloud()
    pcl_data.from_list(points_list)
    return pcl_data

def pcl_to_ros(pcl_array):
    ros_msg = PointCloud2()
    ros_msg = pc2.create_cloud_xyz32(ros_msg.header, pcl_array.to_list())
    return ros_msg

