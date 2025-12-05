import serial
from dronekit import connect, VehicleMode

import time
from math import hypot
from pymavlink import mavutil

ser = serial.Serial('/dev/ttyUSB0', 57600)  # Adjust port

print("Connecting...")
vehicle = connect('/dev/ttyACM0', baud=57600, wait_ready=False)
print("Good to go")
vehicle.mode = VehicleMode("GUIDED")
vehicle.armed = True

max_vel = 1.0

# Confirm vehicle armed before attempting to take off
while not vehicle.armed:
    print(" Waiting for arming...")
    time.sleep(1)

print("Taking off!")
vehicle.simple_takeoff(3)

print("Waiting for message...")

def send_ned_velocity(vel_x, vel_y, vel_z):
    msg = vehicle.message_factory.set_position_target_local_ned_encode(
        0, 0, 0, mavutil.mavlink.MAV_FRAME_BODY_NED,
        0b0000111111000111,
        0, 0, 0,
        vel_x, vel_y, vel_z,
        0, 0, 0,
        0, 0)
    vehicle.send_mavlink(msg)
    vehicle.flush()
    
while True:
        data = ser.readline()
        #print(data)
        filtered_data = data.decode('utf-8')
        #print(filtered_data)
        
        try:
          vx, vy, vz = filtered_data.split(',')
        except ValueError as ve:
          continue

        send_ned_velocity(vx, vy, vz)
        data = ""
        
        