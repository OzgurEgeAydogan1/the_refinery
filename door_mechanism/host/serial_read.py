# Script for testing communication with Arduino over USB Serial

import serial

# Replace port with your port
with serial.Serial('/dev/cu.usbmodemF412FA6EDE882', 9600, timeout=1) as ser:
    while True:
        line = ser.readline()
        print(line)