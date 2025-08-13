#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import Twist
import serial

def callback(cmd_vel):
    # Convert the Twist message to a string to send via serial
    linear_x = cmd_vel.linear.x
    angular_z = cmd_vel.angular.z

    # Format the message for Arduino (e.g., "L:0.5,A:0.1\n")
    message = "L:{:.2f},A:{:.2f}\n".format(linear_x, angular_z)
    
    # Log the message for debugging
    rospy.loginfo(f"Sending to Arduino: {message}")

    # Send the message to the Arduino
    if ser.isOpen():
        ser.write(message.encode())
        ser.flush()  # Ensure the data is sent immediately

if __name__ == '__main__':
    try:
        # Initialize the ROS node
        rospy.init_node('cmd_vel_to_serial')

        # Open the serial port
        ser = serial.Serial('/dev/ttyACM0', 115200, timeout=1)
        
        if ser.isOpen():
            rospy.loginfo("Serial port opened successfully")

        # Subscribe to the 'cmd_vel' topic
        rospy.Subscriber('cmd_vel', Twist, callback)

        # Keep the node running
        rospy.spin()

    except serial.SerialException as e:
        rospy.logerr(f"Serial error: {e}")

    except rospy.ROSInterruptException:
        pass

    finally:
        # Close the serial port if the node is stopped
        if ser.isOpen():
            ser.close()

