#!/usr/bin/env python3

import serial
from pynput import keyboard

# Initialize serial communication
serial_port = serial.Serial('/dev/ttyACM0', 115200)  # Use the correct port for your setup

# Speed settings
PWM_VALUE = 150  # Set a base PWM value
current_command = 'stop\n'  # Start with a stop command

def send_command():
    # Send the current command to Arduino
    serial_port.write(current_command.encode('utf-8'))

def on_press(key):
    global current_command
    try:
        if key.char == 'w':
            current_command = f'forward:{PWM_VALUE}\n'
        elif key.char == 's':
            current_command = f'backward:{PWM_VALUE}\n'
        elif key.char == 'q':
            current_command = f'left_forward:{PWM_VALUE}\n'
        elif key.char == 'e':
            current_command = f'right_forward:{PWM_VALUE}\n'
        elif key.char == 'z':
            current_command = f'left_backward:{PWM_VALUE}\n'
        elif key.char == 'c':
            current_command = f'right_backward:{PWM_VALUE}\n'
        else:
            return  # Ignore any other keys

        send_command()  # Send the command when a key is pressed
    except AttributeError:
        pass  # Handle special keys if necessary

def on_release(key):
    global current_command
    # Stop the robot if the key is released
    if key in {keyboard.Key.esc}:
        current_command = 'stop\n'  # Stop the robot on Esc key
        send_command()  # Send the stop command
        return False  # Stop the listener

# Set up the listener for keyboard events
with keyboard.Listener(on_press=on_press, on_release=on_release) as listener:
    listener.join()

