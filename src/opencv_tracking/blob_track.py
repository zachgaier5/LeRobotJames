#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
Created on Tue Apr 22 12:21:32 2025

Created by Microsoft Copilot
for Peter Adamczyk, University of Wisconsin-Madison 

@author: pi
"""

import cv2
import numpy as np

# Initialize webcam
cap = cv2.VideoCapture(0)

# Initialize Count
frame_num = 0

while True:
    # Capture frame from webcam
    ret, frame = cap.read()
    if not ret:
        print("Failed to grab frame")
        break
    
    frame_num += 1

    # Convert frame to HSV color space
    hsv = cv2.cvtColor(frame, cv2.COLOR_BGR2HSV)

    # Define range for blue color
    lower_blue = np.array([100, 150, 0])
    upper_blue = np.array([140, 255, 255])
    
    # Example other colors: 
    lower_red1 = np.array([0, 150, 50])
    upper_red1 = np.array([10, 255, 255])
    lower_red2 = np.array([170, 150, 50])
    upper_red2 = np.array([180, 255, 255])
    
    lower_green = np.array([40, 50, 50])
    upper_green = np.array([90, 255, 255])
    
    lower_yellow = np.array([20, 150, 100])
    upper_yellow = np.array([30, 255, 255])
    
    lower_pink = np.array([140, 50, 50])
    upper_pink = np.array([170, 255, 255])
        

    # Create mask for the desired color
    mask = cv2.inRange(hsv, lower_blue, upper_blue)

    # Find contours in the mask
    contours, _ = cv2.findContours(mask, cv2.RETR_TREE, cv2.CHAIN_APPROX_SIMPLE)

    # Draw contours on the original frame
    for contour in contours:
        if cv2.contourArea(contour) > 500:  # Filter small blobs
            x, y, w, h = cv2.boundingRect(contour)
            cv2.rectangle(frame, (x, y), (x + w, y + h), (255, 0, 0), 2)
            print('Frame {}, Contour at {}'.format(frame_num, [x, y, w, h]))

    # Display the frame
    cv2.imshow("Frame - press 'q' to exit", frame)
    cv2.imshow("Mask - press 'q' to exit", mask)

    # Break the loop on 'q' key press
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

# Release the webcam and close windows
cap.release()
cv2.destroyAllWindows()
