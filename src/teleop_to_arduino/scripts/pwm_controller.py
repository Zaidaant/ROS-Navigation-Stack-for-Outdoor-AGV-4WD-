#!/usr/bin/env python3
import rospy
import sys, select, termios, tty
import serial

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

# Global variable to store terminal settings
settings = termios.tcgetattr(sys.stdin)

def get_key():
    tty.setraw(sys.stdin.fileno())
    select.select([sys.stdin], [], [], 0)
    key = sys.stdin.read(1)
    
    termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
    return key

def print_status():
    print("Use WASD to move the robot (hold the key for continuous movement).")
    print("Use 'i' to increase PWM and 'k' to decrease PWM.")
    print(f"Current PWM: {pwm_value}")

def pwm_controller():
    global pwm_value, settings

    # Initialize ROS node
    rospy.init_node('pwm_controller_node', anonymous=True)

    # Setup serial communication with Arduino
    ser = serial.Serial('/dev/ttyACM0', 115200, timeout=1)

    key_combination = ""  # To track key combinations
    rate = rospy.Rate(10)  # 10 Hz loop rate for continuous updates
    print_status()

    active_key = None  # Track active key pressed

    try:
        while not rospy.is_shutdown():
            key = get_key()

            # Combine key presses for diagonal movements (Analog kiri untuk arah)
            if key in MOVE_BINDINGS.keys() or key == active_key:
                if key in MOVE_BINDINGS.keys():
                    active_key = key
                linear, angular = MOVE_BINDINGS[active_key]

                # Calculate PWM for left and right motors based on movement direction
                pwm_left = int(pwm_value * (linear - angular))
                pwm_right = int(pwm_value * (linear + angular))

                # Make sure PWM stays within bounds
                pwm_left = max(min(pwm_left, PWM_MAX), -PWM_MAX)
                pwm_right = max(min(pwm_right, PWM_MAX), -PWM_MAX)

                # Format the PWM values to be sent to Arduino
                message = "L:{},R:{}\n".format(pwm_left, pwm_right)

                # Send the message to Arduino continuously while key is pressed
                ser.write(message.encode())
                
                # Log the message sent to Arduino
                rospy.loginfo(f"Sent to Arduino: {message.strip()}")
                
                rate.sleep()

            # Handle increasing PWM with "i" (Analog kanan untuk meningkatkan kecepatan)
            elif key == 'i':  # Increase PWM
                pwm_value = min(pwm_value + PWM_STEP, PWM_MAX)
                print_status()

            # Handle decreasing PWM with "k" (Analog kanan untuk menurunkan kecepatan)
            elif key == 'k':  # Decrease PWM
                pwm_value = max(pwm_value - PWM_STEP, PWM_MIN)
                print_status()

            # Stop the robot on Space or Q
            elif key == ' ' or key == 'q':
                message = "L:0,R:0\n"  # Stop both motors
                ser.write(message.encode())
                
                # Log the stop message
                rospy.loginfo(f"Sent to Arduino: {message.strip()}")
                
                if key == 'q':
                    break

            # Reset active key when no key is pressed
            else:
                ser.write("L:0,R:0\n".encode())  # Stop motors
                rospy.loginfo("Sent to Arduino: L:0,R:0")  # Log the stop message
                active_key = None
                rate.sleep()

    except Exception as e:
        rospy.logerr(f"Error: {e}")

    finally:
        # Stop the robot before exiting
        ser.write("L:0,R:0\n".encode())
        rospy.loginfo("Sent to Arduino: L:0,R:0")
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)

if __name__ == "__main__":
    try:
        pwm_controller()
    except rospy.ROSInterruptException:
        pass

