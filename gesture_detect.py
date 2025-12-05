import cv2
import mediapipe as mp
import collections
import collections.abc
collections.MutableMapping = collections.abc.MutableMapping

from dronekit import connect, VehicleMode

import time
from math import hypot
from pymavlink import mavutil

import serial
import time

ser = serial.Serial('COM6', 57600)  # Adjust port and baud rate
time.sleep(2)  # Wait for connection
i=1

mp_hands = mp.solutions.hands
mp_drawing = mp.solutions.drawing_utils

cap = cv2.VideoCapture(0)

max_vel = 1.0
vx, vy, vz = 0, 0, 0

with mp_hands.Hands(max_num_hands=2,
                    min_detection_confidence=0.7,
                    min_tracking_confidence=0.7) as hands:
    while True:
        ret, frame = cap.read()
        if not ret:
            break
        frame = cv2.flip(frame, 1)
        rgb = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        result = hands.process(rgb)

        counts = {}
        distances = {}
        if result.multi_hand_landmarks:
            for hand_landmarks, handedness in zip(result.multi_hand_landmarks, result.multi_handedness):
                label = handedness.classification[0].label  # 'Left' or 'Right'
                lm = hand_landmarks.landmark
                # count fingers
                tips = [4,8,12,16,20]
                cnt = 0
                if lm[tips[0]].x < lm[tips[0]-1].x:
                    cnt += 1
                for tip in tips[1:]:
                    if lm[tip].y < lm[tip-2].y:
                        cnt += 1
                counts[label] = cnt
                # thumb-index distance
                d = hypot(lm[4].x - lm[8].x, lm[4].y - lm[8].y)
                distances[label] = d
                mp_drawing.draw_landmarks(frame, hand_landmarks, mp_hands.HAND_CONNECTIONS)

        cmd = None
        intensity = 0.0
        if "Right" in counts:
            fc = counts["Right"]
            # if "Left" in distances:
                # normalize d to percent
                # intensity = min(1.0, distances["Left"] / 0.2) * 100
            if "Left" in distances:
                # Distance between thumb and index
                d = distances["Left"]
                min_thresh = 0.05  # ~1 cm in normalized coords, adjust as needed
                if d >= min_thresh:
                    # normalize so that min_thresh = 0% and 0.2 = 100%
                    norm_d = (d - min_thresh) / (0.2 - min_thresh)
                    intensity = min(1.0, max(0.0, norm_d)) * 100
                else:
                    intensity = 0.0
                
            if fc == 0:
                cmd = ("DESCEND", intensity)
            elif fc == 1:
                cmd = ("LEFT", intensity)
            elif fc == 2:
                cmd = ("RIGHT", intensity)
            elif fc == 3:
                cmd = ("BACKWARD", intensity)
            elif fc == 4:
                cmd = ("FORWARD", intensity)
            elif fc == 5:
                cmd = ("ASCEND", intensity)

        # send MAVLink velocity based on cmd
        if cmd:
            name, inten = cmd
            speed = (inten/100.0) * max_vel
            vx = vy = vz = 0.0
            if name == "ASCEND":
                vz = -speed
            elif name == "DESCEND":
                vz = speed
            elif name == "LEFT":
                vy = -speed
            elif name == "RIGHT":
                vy = speed
            elif name == "FORWARD":
                vx = speed
            elif name == "BACKWARD":
                vx = -speed
                
            ###########################
            message = f"{vx},{vy},{vz} \n"
            if not ser.is_open:
                ser.open()
            ser.write(message.encode('utf-8'))
            print(f"{name} at {inten:.1f}%")
            time.sleep(0.2)  # Wait for connection
            ser.close()
            
            ###########################
            
            cv2.putText(frame, f"{name} {inten:.0f}%", (10, 50),
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (0,255,0), 2)
        else:
            print("HOVER")
            cv2.putText(frame, "HOVER", (10, 50),
                        cv2.FONT_HERSHEY_SIMPLEX, 1, (0,255,0), 2)

        cv2.imshow("Gesture Drone Control", frame)
        if cv2.waitKey(1) & 0xFF == ord('q'):
            print("Stopping")
            break

cap.release()
cv2.destroyAllWindows()