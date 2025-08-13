#!/usr/bin/env python3

import rospy
from std_msgs.msg import Float32
from nav_msgs.msg import Odometry
import serial
import time
import tf
import sys

def talker():
    # Initialize the ROS node
    rospy.init_node('arduino_odom', anonymous=True)

    # Initialize the publisher for odometry data
    odom_pub = rospy.Publisher('odom', Odometry, queue_size=10)
    odom_broadcaster = tf.TransformBroadcaster()

    # Open the serial connection to the Arduino
    ser = serial.Serial('/dev/ttyACM0', 115200, timeout=1)
    ser.flush()

    rate = rospy.Rate(10)  # 10 Hz

    while not rospy.is_shutdown():
        if ser.in_waiting > 0:
            line = ser.readline().decode('utf-8', errors='ignore').rstrip()  # Ignore any decoding errors

            # Parse data from the serial input
            try:
                data = line.split(',')
                left_speed = float(data[0].split(':')[1])
                right_speed = float(data[1].split(':')[1])
                xPos = float(data[2].split(':')[1])
                yPos = float(data[3].split(':')[1])
                theta = float(data[4].split(':')[1])

                # Create the odometry message
                odom_msg = Odometry()
                odom_msg.header.stamp = rospy.Time.now()
                odom_msg.header.frame_id = "odom"
                odom_msg.child_frame_id = "base_link"

                # Set the position
                odom_msg.pose.pose.position.x = xPos
                odom_msg.pose.pose.position.y = yPos
                odom_msg.pose.pose.position.z = 0.0

                # Convert theta to a quaternion for orientation
                quat = tf.transformations.quaternion_from_euler(0, 0, theta)
                odom_msg.pose.pose.orientation.x = quat[0]
                odom_msg.pose.pose.orientation.y = quat[1]
                odom_msg.pose.pose.orientation.z = quat[2]
                odom_msg.pose.pose.orientation.w = quat[3]

                # Set the linear and angular velocity
                odom_msg.twist.twist.linear.x = (left_speed + right_speed) / 2.0
                odom_msg.twist.twist.linear.y = 0.0
                odom_msg.twist.twist.angular.z = (right_speed - left_speed) / 0.37  # Assuming 0.37m wheel base

                # Publish the odometry message
                odom_pub.publish(odom_msg)

                # Broadcast the transform over TF
                odom_broadcaster.sendTransform(
                    (xPos, yPos, 0),
                    quat,
                    rospy.Time.now(),
                    "base_link",
                    "odom"
                )

                # Print the updated odometry information on the same line
                sys.stdout.write(f"\rLeft Speed: {left_speed:.2f}, Right Speed: {right_speed:.2f}, X: {xPos:.2f}, Y: {yPos:.2f}, Theta: {theta:.2f}")
                sys.stdout.flush()

            except Exception as e:
                rospy.logerr(f"Failed to parse data: {e}")

        rate.sleep()

if __name__ == '__main__':
    try:
        talker()
    except rospy.ROSInterruptException:
        pass
