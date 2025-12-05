from __future__ import print_function
import time
from dronekit import connect, VehicleMode, LocationGlobalRelative
from pymavlink import mavutil # <<< FIX: Missing import

import cv2
import numpy as np
import math

# --- Constants for Configuration ---
# Connection
drone_connect = "/dev/ttyACM0"
BAUD_RATE = 57600

# Flight
TAKEOFF_ALTITUDE = 0.4 # meters

# Movement Speeds & Durations
VELOCITY_FORWARD = 1.0  # m/s
VELOCITY_SIDEWAYS = 1.0 # m/s
MOVE_DURATION = 0.3 # seconds

# Vision Processing
YAW_CORRECTION_THRESHOLD = 10 # degrees
OFFSET_CORRECTION_THRESHOLD = 10 # pixels
BLUE_TURN_ANGLE_THRESHOLD = 20 # degrees, for detecting a turn
BLUE_FORWARD_ANGLE_THRESHOLD = 70 # degrees, for moving forward
RED_STOP_ANGLE_THRESHOLD_LOW = 20 # degrees
RED_STOP_ANGLE_THRESHOLD_HIGH = 70 # degrees

print("Connecting to vehicle on: %s" % drone_connect)
vehicle = connect(drone_connect, wait_ready=True, baud=BAUD_RATE)
home = vehicle.home_location


def send_ned_velocity(velocity_x, velocity_y, velocity_z, duration=0.3): #setted default duration to 0.3 seconds
    """
    Move vehicle in direction based on specified velocity vectors.
    """
    msg = vehicle.message_factory.set_position_target_local_ned_encode(
        0,       # time_boot_ms (not used)
        0, 0,    # target system, target component
        mavutil.mavlink.MAV_FRAME_LOCAL_NED, # frame
        0b0000111111000111, # type_mask (only speeds enabled)
        0, 0, 0, # x, y, z positions (not used)
        velocity_x, velocity_y, velocity_z, # x, y, z velocity in m/s
        0, 0, 0, # x, y, z acceleration (not supported yet, ignored in GCS_Mavlink)
        0, 0)    # yaw, yaw_rate (not supported yet, ignored in GCS_Mavlink)

    # send command to vehicle on 1 Hz cycle
    for x in range(int(10*duration)): # duration in seconds, 10 Hz cycle
        vehicle.send_mavlink(msg)
        time.sleep(0.1)
    

def condition_yaw(heading, relative=True):
    global dir #need to confirm
    if heading>=0:
        dir=-1 
    else:
        dir=1
    heading= abs(heading)
    if relative:
        is_relative=1 #yaw relative to direction of travel
    else:
        is_relative=0 #yaw is an absolute angle
    # create the CONDITION_YAW command using command_long_encode()
    msg = vehicle.message_factory.command_long_encode(
        0, 0,    # target system, target component
        mavutil.mavlink.MAV_CMD_CONDITION_YAW, #command
        0, #confirmation
        heading,    # param 1, yaw in degrees
        0,          # param 2, yaw speed deg/s
        1,          # param 3, direction -1 ccw, 1 cw
        is_relative, # param 4, relative offset 1, absolute angle 0
        0, 0, 0)    # param 5 ~ 7 not used
    # send command to vehicle
    vehicle.send_mavlink(msg)


def detect_led_line(frame, color_name):
    """
    Detects points of a specific color in a frame and returns their center coordinates.
    """
    color_ranges = {
        "green": ([40, 100, 100], [80, 255, 255]),
        "blue": ([110, 50, 50], [130, 255, 255]), # Using a common, robust range for blue
        "red": ([0, 100, 100], [10, 255, 255])
    }

    lower, upper = color_ranges[color_name]
    lower = np.array(lower, dtype=np.uint8)
    upper = np.array(upper, dtype=np.uint8)

    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)
    mask = cv2.inRange(hsv, lower, upper)
    # Use a kernel variable for clarity
    kernel = np.ones((5, 5), np.uint8)
    mask = cv2.morphologyEx(mask, cv2.MORPH_OPEN, kernel)
    contours, _ = cv2.findContours(mask, cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_SIMPLE)
    centers = []

    for cnt in contours:
        if cv2.contourArea(cnt) > 10:
            M = cv2.moments(cnt)
            if M['m00'] != 0:
                cx = int(M['m10'] / M['m00'])
                cy = int(M['m01'] / M['m00'])
                centers.append((cx, cy))
                # Draw a filled circle for better visibility
                cv2.circle(frame, (cx, cy), 5, (255, 255, 255), -1)

    return centers, mask


def process_frame(frame):
    global state, blue_following

    frame_height, frame_width, _ = frame.shape
    frame_center_x = frame_width // 2

    # --- Step 1: Detect all colors once for efficiency ---
    red_centers, _ = detect_led_line(frame, "red")
    green_centers, _ = detect_led_line(frame, "green")
    blue_centers, _ = detect_led_line(frame, "blue")

    # --- Step 2: Process logic in order of priority ---

    # Priority 1: Green line 
    if len(green_centers) >= 2:

        # Fit a line to the detected green points and make it vertical

        points = np.array(green_centers, dtype=np.int32)
        vx, vy, x0, y0 = [v.item() for v in cv2.fitLine(points, cv2.DIST_L2, 0, 0.01, 0.01)]

        # Prevent division by zero if the line is perfectly horizontal or vertical
        if vx == 0 or vy == 0:
            return frame # Skip this frame if line is invalid
        lefty = int((-x0 * vy / vx) + y0)
        righty = int(((frame_width - 1 - x0) * vy / vx) + y0)
        cv2.line(frame, (frame_width - 1, righty), (0, lefty), (0, 255, 0), 2)
        green_upper_half = [p for p in green_centers if p[1] < frame_height // 2]
        line_x_at_center_y = int((frame_height // 2 - y0) * (vx / vy) + x0)
        dx = line_x_at_center_y - frame_center_x 
        if len(green_upper_half) >= 2:
            yaw = math.degrees(math.atan2(vy, vx))
            if yaw < 0:
                yaw+=90
            else:
                yaw-=90
            if abs(yaw)>10: #need to be changed
                condition_yaw(yaw)
                return frame

            # Calculate offset from the center
            
            #values sign and magnitude need to be checked.
        if abs(dx) > 10:  # offset in pixel from center line need to be changed
            if dx > 0:
                print(f"Shift LEFT by {dx} px")
                send_ned_velocity(0, -VELOCITY_SIDEWAYS, 0, duration=MOVE_DURATION)
                send_ned_velocity(0, 0, 0) # stop after shifting
            else:
                print(f"Shift RIGHT by {abs(dx)} px")
                send_ned_velocity(0, VELOCITY_SIDEWAYS, 0, duration=MOVE_DURATION)
                send_ned_velocity(0, 0, 0) # stop after shifting
            return frame

        print(f"✅ Green alignment — Yaw: {yaw:.2f}°, Offset: {dx} px")
        green_upper_half = [p for p in green_centers if p[1] < frame_height // 2]
        green_lower_half = [p for p in green_centers if p[1] > frame_height // 2]
        
        if len(green_upper_half) >= 2 and len(green_lower_half) >= 2 and (len(green_upper_half) +2) >= len(green_lower_half):
            send_ned_velocity(1, 0, 0)#velocity in forward is 6 m/s that is x dir. need to be changed
            print("✅ Green line detected in upper half plane — Moving forward")
            send_ned_velocity(0, 0, 0)
            
        return frame
        

    # Priority 2: If following a blue line, continue or stop
    elif len(blue_centers) >= 2:
        print("🟦 blue line detected")
        bpoints = np.array(blue_centers, dtype=np.int32)
        bvx, bvy, bx0, by0 = [v.item() for v in cv2.fitLine(bpoints, cv2.DIST_L2, 0, 0.01, 0.01)]
        blue_angle = math.degrees(math.atan2(bvy, bvx))
        if abs(bvx) < 1e-6 or abs(bvy) < 1e-6:
            return frame
        blefty = int((-bx0 * bvy / bvx) + by0)
        brighty = int(((frame_width - 1 - bx0) * bvy / bvx) + by0)
        cv2.line(frame, (frame_width - 1, brighty), (0, blefty), (255, 0, 0), 2)

        blue_upper_half = [p for p in blue_centers if p[1] < frame_height // 2]
        blue_lower_half = [p for p in blue_centers if p[1] > frame_height // 2]
        
        if len(blue_upper_half) >= 2 :
            if abs(blue_angle) < BLUE_TURN_ANGLE_THRESHOLD:
                avg_blue_x = np.mean([p[0] for p in blue_centers])
                blue_following=True
                if avg_blue_x > frame_center_x:
                    print("➡ Blue line on RIGHT — Rotate RIGHT 90°")
                    condition_yaw(-90)# Rotate right 90 degrees
                else:
                    print("⬅ Blue line on LEFT — Rotate LEFT 90°")
                    condition_yaw(90) # Rotate left 90 degrees
            if abs(blue_angle) > BLUE_FORWARD_ANGLE_THRESHOLD:
                if len(blue_upper_half) >= 2 and len(blue_lower_half) >= 2 and (len(blue_upper_half) +2) >= len(blue_lower_half):    
                    send_ned_velocity(VELOCITY_FORWARD, 0, 0, duration=MOVE_DURATION)
                    send_ned_velocity(0, 0, 0) # stop after moving forward
                    # A nearly horizontal blue line is a turn signal
                    # Simplified condition, as abs(blue_angle) is always >= 0
                
          

    # Priority 3: Red light STOP
    
    elif len(red_centers) >= 2:
        print("🟥 Red line detected")
        rpoints = np.array(red_centers, dtype=np.int32)
        rvx, rvy, rx0, ry0 = [v.item() for v in cv2.fitLine(rpoints, cv2.DIST_L2, 0, 0.01, 0.01)]
            
        if abs(rvx) < 1e-6 or abs(rvy) < 1e-6:
            return frame
        rlefty = int((-rx0 * rvy / rvx) + ry0)
        rrighty = int(((frame_width - 1 - rx0) * rvy / rvx) + ry0)
        cv2.line(frame, (frame_width - 1, rrighty), (0, rlefty), (0, 0, 255), 2)
        red_upper_half = [p for p in red_centers if p[1] < frame_height // 2]
        if len(red_upper_half) >= 2:
            red_angle = math.degrees(math.atan2(rvy, rvx))
            print("🟥 RED line in the upper half plane")

            # Check if the line is vertical (within tolerance)
            # Simplified condition: stop if line is nearly horizontal or nearly vertical
            if (abs(red_angle) <= RED_STOP_ANGLE_THRESHOLD_LOW) or (RED_STOP_ANGLE_THRESHOLD_HIGH <= abs(red_angle) <= 89):
                print("🟥 STOP")
                send_ned_velocity(0, 0, 0)
                return frame
            print(f"red line angle: {red_angle}")
            return frame
    else :
        print("STOP")
        send_ned_velocity(0, 0, 0) # Stop if no conditions are met
    # Always return the frame to prevent crashes in the main loop
    return frame
def arm_and_takeoff(aTargetAltitude):
    """
    Arms vehicle and fly to aTargetAltitude.
    """

    print("Basic pre-arm checks")
    # Don't try to arm until autopilot is ready
    while not vehicle.is_armable:
        print(" Waiting for vehicle to initialise...")
        time.sleep(1)

    print("Arming motors")
    # Copter should arm in GUIDED mode
    vehicle.mode = VehicleMode("GUIDED")
    vehicle.armed = True

    # Confirm vehicle armed before attempting to take off
    while not vehicle.armed:
        print(" Waiting for arming...")
        time.sleep(1)

    print("Taking off!")
    vehicle.simple_takeoff(aTargetAltitude)  # Take off to target altitude

    # Wait until the vehicle reaches a safe height before processing the goto
    #  (otherwise the command after Vehicle.simple_takeoff will execute
    #   immediately).
    while True:
        print(" Altitude: ", vehicle.location.global_relative_frame.alt)
        # Break and return from function just below target altitude.
        if vehicle.location.global_relative_frame.alt >= aTargetAltitude * 0.95:
            print("Reached target altitude")
            break
        time.sleep(1)
    



if __name__ == "__main__": # <<< FIX: Correct syntax for main execution block
    # State flags
    state = "searching"
    blue_following = False
    arm_and_takeoff(TAKEOFF_ALTITUDE)
    # Capture from video file
    cap = cv2.VideoCapture("light_follow2.mp4")
    if not cap.isOpened():
        print("Error: Could not open video file.")
        exit()

    frame_width = int(cap.get(cv2.CAP_PROP_FRAME_WIDTH))
    frame_height = int(cap.get(cv2.CAP_PROP_FRAME_HEIGHT))

    # Define the codec and create VideoWriter object to save output
    fourcc = cv2.VideoWriter_fourcc(*'mp4v')
    out = cv2.VideoWriter('output.mp4', fourcc, 20.0, (frame_width, frame_height))

    while True:
        ret, frame = cap.read()
        if not ret:
            print("End of video.")
            break

        output = process_frame(frame.copy()) # Process a copy to keep original clean
        cv2.imshow("LED Navigation", output)
        out.write(output) # Write the frame with overlays to the output file

        # Press 'q' to exit
        if cv2.waitKey(30) & 0xFF == ord('q'):
            print("Landing...")
            vehicle.mode = VehicleMode("LAND")
            break

    # Release everything when done
    cap.release()
    out.release()
    cv2.destroyAllWindows()