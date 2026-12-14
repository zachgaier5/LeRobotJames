#!/usr/bin/env python3
# -*- coding: utf-8 -*-
# 
# Created for Peter Adamczyk, University of Wisconsin-Madison 
# Updated to use OpenCV DNN YOLO object detection instead of color blob tracking.
# 
# Updated 2026-11-24

import cv2
import numpy as np

# Initialize webcam
cap = cv2.VideoCapture(0)

# Load YOLO network (Ensure 'yolov8n.onnx' is in your working directory)
# You can export a YOLOv8 model to ONNX using Ultralytics: 
#   pip install ultralytics
#   yolo export model=yolov8n.pt format=onnx
model_path = "yolov8n.onnx"
try:
    net = cv2.dnn.readNet(model_path)
except Exception as e:
    print(f"Could not load YOLO model from {model_path}: {e}")
    print("Please download or export 'yolov8n.onnx' into the working directory.")
    cap.release()
    exit()

# COCO dataset configuration:
# Class ID 14 is 'bird' (covers ducks, geese, chickens, etc.)
# Class ID 56 is 'chair'
# Class ID 0 is 'person'
TARGET_CLASS_ID = 0  
target_name = "person"
CONFIDENCE_THRESHOLD = 0.5
NMS_THRESHOLD = 0.4

# Initialize Count
frame_num = 0

while True:
    # Capture frame from webcam
    ret, frame = cap.read()
    if not ret:
        print("Failed to grab frame")
        break
    
    frame_num += 1
    rows, cols, _ = frame.shape

    # Create a 4D blob from the frame for YOLO (YOLOv8 typically expects 640x640)
    blob = cv2.dnn.blobFromImage(frame, scalefactor=1/255.0, size=(640, 640), mean=[0, 0, 0], swapRB=True, crop=False)
    net.setInput(blob)
    
    # Run forward pass to get detections
    outputs = net.forward()
    
    # Reshape / process outputs for YOLOv8 ONNX format
    outputs = np.array(outputs[0])
    if len(outputs.shape) == 3:
        outputs = outputs[0]
    outputs = outputs.T  # Shape: (8400, 84)

    boxes = []
    confidences = []
    class_ids = []

    # Scaling factors to map 640x640 blob back to original frame dimensions
    x_factor = cols / 640.0
    y_factor = rows / 640.0

    for i in range(outputs.shape[0]):
        row = outputs[i]
        classes_scores = row[4:]
        max_score = np.max(classes_scores)
        class_id = np.argmax(classes_scores)

        # Filter by confidence threshold and target class ('bird' / duck)
        if max_score > CONFIDENCE_THRESHOLD and class_id == TARGET_CLASS_ID:
            cx, cy, w, h = row[0], row[1], row[2], row[3]
            
            # Map bounding box back to original frame size
            left = int((cx - w / 2) * x_factor)
            top = int((cy - h / 2) * y_factor)
            width = int(w * x_factor)
            height = int(h * y_factor)

            boxes.append([left, top, width, height])
            confidences.append(float(max_score))
            class_ids.append(class_id)

    # Apply Non-Maximum Suppression (NMS) to eliminate duplicate overlapping boxes
    indices = cv2.dnn.NMSBoxes(boxes, confidences, CONFIDENCE_THRESHOLD, NMS_THRESHOLD)

    if len(indices) > 0:
        for i in indices.flatten():
            left, top, width, height = boxes[i]
            confidence = confidences[i]
            
            # Draw bounding box and label on the frame
            cv2.rectangle(frame, (left, top), (left + width, top + height), (0, 255, 0), 2)
            label = f"{target_name:s}: {confidence:.2f}"
            cv2.putText(frame, label, (left, max(top - 10, 20)), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (0, 255, 0), 2)
            print(f'Frame {frame_num}, Item detected at {[left, top, width, height]} with confidence {confidence:.2f}')

    # Display the frame
    cv2.imshow("YOLO Detection - press 'q' to exit", frame)

    # Break the loop on 'q' key press
    if cv2.waitKey(1) & 0xFF == ord('q'):
        break

# Release the webcam and close windows
cap.release()
cv2.destroyAllWindows()