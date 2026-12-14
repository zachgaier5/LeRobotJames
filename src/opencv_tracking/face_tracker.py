#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# 
# Created for Peter Adamczyk, University of Wisconsin-Madison
# Standalone OpenCV face detection script modeled after yolo_detect.py.
# 
# Updated 2026-11-24

import cv2

# Initialize webcam
cap = cv2.VideoCapture(0)

# Load OpenCV's built-in Haar Cascade face detector
cascade_path = cv2.data.haarcascades + "haarcascade_frontalface_default.xml"
face_cascade = cv2.CascadeClassifier(cascade_path)

if face_cascade.empty():
    print(f"Could not load Haar Cascade model from {cascade_path}")
    cap.release()
    exit()

# Detection configuration
SCALE_FACTOR = 1.1
MIN_NEIGHBORS = 5
MIN_SIZE = (50, 50)

# Initialize frame counter
frame_num = 0

while True:
    # Capture frame from webcam
    ret, frame = cap.read()
    if not ret:
        print("Failed to grab frame")
        break

    frame_num += 1

    # Convert frame to grayscale for Haar Cascade detection
    gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY)

    # Detect faces (returns a list of [left, top, width, height] boxes)
    faces = face_cascade.detectMultiScale(
        gray,
        scaleFactor=SCALE_FACTOR,
        minNeighbors=MIN_NEIGHBORS,
        minSize=MIN_SIZE
    )

    if len(faces) > 0:
        for (left, top, width, height) in faces:
            # Draw bounding box and label on the frame
            cv2.rectangle(frame, (left, top), (left + width, top + height), (0, 255, 0), 2)
            label = "Face"
            cv2.putText(frame, label, (left, max(top - 10, 20)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
            print(f"Frame {frame_num}, Face detected at {[int(left), int(top), int(width), int(height)]}")

    # Display the frame
    cv2.imshow("Face Detection - press 'q' to exit", frame)

    # Break the loop on 'q' key press
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

# Release the webcam and close windows
cap.release()
cv2.destroyAllWindows()