#!/usr/bin/env python3
import rospy
from geometry_msgs.msg import Twist
import sys, select, termios, tty

# Keyboard bindings for combined movements
MOVE_BINDINGS = {
    'w': (1, 0),   # Forward
    's': (-1, 0),  # Backward
    'a': (0, 1),   # Turn Left
    'd': (0, -1),  # Turn Right
    'wa': (1, 1),  # Forward Left
    'wd': (1, -1), # Forward Right
    'sa': (-1, 1), # Backward Left
    'sd': (-1, -1) # Backward Right
}

# Parameters for speed control
PWM_STEP = 5  # Step for increasing/decreasing PWM
PWM_MIN = 0   # Minimum PWM
PWM_MAX = 255 # Maximum PWM
pwm_value = PWM_MIN  # Initial PWM value

def get_key():
    tty.setraw(sys.stdin.fileno())
    select.select([sys.stdin], [], [], 0)
    key = sys.stdin.read(1)
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key

def print_status():
    print("Use WASD to move the robot (diagonal movements supported).")
    print("Use Up Arrow/Down Arrow to increase/decrease PWM.")
    print(f"Current PWM: {pwm_value}")

if __name__ == "__main__":
    settings = termios.tcgetattr(sys.stdin)

    # Initialize ROS node
    rospy.init_node('custom_teleop')

    # Publisher to /cmd_vel topic
    pub = rospy.Publisher('/cmd_vel', Twist, queue_size=10)
    
    twist = Twist()
    key_combination = ""  # To track key combinations
    print_status()

    try:
        while not rospy.is_shutdown():
            key = get_key()

            # Combine key presses for diagonal movements
            if key == 'w' or key == 's' or key == 'a' or key == 'd':
                key_combination += key

            # Handle the movement and key combinations
            if key_combination in MOVE_BINDINGS.keys():
                linear, angular = MOVE_BINDINGS[key_combination]
                twist.linear.x = linear * (pwm_value / 255.0)  # Scale the linear speed by PWM
                twist.angular.z = angular * (pwm_value / 255.0)  # Scale the angular speed by PWM
                pub.publish(twist)
                key_combination = ""

            # Handle increasing/decreasing PWM with Arrow Up/Down
            elif key == '\x1b[A':  # Arrow Up
                pwm_value = min(pwm_value + PWM_STEP, PWM_MAX)
                print_status()

            elif key == '\x1b[B':  # Arrow Down
                pwm_value = max(pwm_value - PWM_STEP, PWM_MIN)
                print_status()

            # Stop the robot on Space or Q
            elif key == ' ' or key == 'q':
                twist.linear.x = 0
                twist.angular.z = 0
                pub.publish(twist)
                if key == 'q':
                    break

            # Reset key combination for invalid keys
            if key not in ['w', 's', 'a', 'd']:
                key_combination = ""

    except Exception as e:
        print(e)

    finally:
        twist.linear.x = 0
        twist.angular.z = 0
        pub.publish(twist)

        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)

