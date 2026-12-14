# -*- coding: utf-8 -*-
"""
Created on Mon Nov 23 17:08:36 2026

@author: padamczyk2
"""

import cv2
import mediapipe as mp
from mediapipe.tasks import python
from mediapipe.tasks.python import vision

# Landmark indices for different body segments (MediaPipe PoseLandmarker: 33-landmark topology)
    # (Note: PoseLandmarker gives 4 rough points per hand and 11 points on the 
    # face—ideal for whole-body tracking. If you ever need all 21 finger knuckles 
    # per hand or 478 facial mesh points, MediaPipe provides separate 
    # HandLandmarker and FaceLandmarker models for those.)

# --- 1. HEAD & FACE (Indices 0 - 10) ---
HEAD_AND_FACE_LANDMARKS = {
    "NOSE": 0,
    "LEFT_EYE_INNER": 1,
    "LEFT_EYE": 2,
    "LEFT_EYE_OUTER": 3,
    "RIGHT_EYE_INNER": 4,
    "RIGHT_EYE": 5,
    "RIGHT_EYE_OUTER": 6,
    "LEFT_EAR": 7,
    "RIGHT_EAR": 8,
    "MOUTH_LEFT": 9,
    "MOUTH_RIGHT": 10,
}

# --- 2. TRUNK / TORSO (Shoulders & Hips) ---
TRUNK_LANDMARKS = {
    "LEFT_SHOULDER": 11,
    "RIGHT_SHOULDER": 12,
    "LEFT_HIP": 23,
    "RIGHT_HIP": 24,
}

# --- 3. ARMS (Shoulders, Elbows & Wrists) ---
ARM_LANDMARKS = {
    "LEFT_SHOULDER": 11,
    "RIGHT_SHOULDER": 12,
    "LEFT_ELBOW": 13,
    "RIGHT_ELBOW": 14,
    "LEFT_WRIST": 15,
    "RIGHT_WRIST": 16,
}

# --- 4. HANDS (Wrists & Finger Base/Tips in Pose Model) ---
HAND_LANDMARKS = {
    "LEFT_WRIST": 15,
    "RIGHT_WRIST": 16,
    "LEFT_PINKY": 17,
    "RIGHT_PINKY": 18,
    "LEFT_INDEX": 19,
    "RIGHT_INDEX": 20,
    "LEFT_THUMB": 21,
    "RIGHT_THUMB": 22,
}

# --- 5. LEGS & FEET (Indices 23 - 32) ---
LEG_AND_FOOT_LANDMARKS = {
    "LEFT_HIP": 23,
    "RIGHT_HIP": 24,
    "LEFT_KNEE": 25,
    "RIGHT_KNEE": 26,
    "LEFT_ANKLE": 27,
    "RIGHT_ANKLE": 28,
    "LEFT_HEEL": 29,
    "RIGHT_HEEL": 30,
    "LEFT_FOOT_INDEX": 31,
    "RIGHT_FOOT_INDEX": 32,
}

# Uncomment the region (or combination) you want to track:
# ACTIVE_LANDMARKS = HEAD_AND_FACE_LANDMARKS
# ACTIVE_LANDMARKS = TRUNK_LANDMARKS
# ACTIVE_LANDMARKS = ARM_LANDMARKS
# ACTIVE_LANDMARKS = HAND_LANDMARKS
# ACTIVE_LANDMARKS = LEG_AND_FOOT_LANDMARKS

# Example: Combine Upper Body (Arms + Trunk)
# ACTIVE_LANDMARKS = {**TRUNK_LANDMARKS, **ARM_LANDMARKS}

# Example: Track all 33 landmarks at once
ACTIVE_LANDMARKS = {
    **HEAD_AND_FACE_LANDMARKS,
    **TRUNK_LANDMARKS,
    **ARM_LANDMARKS,
    **HAND_LANDMARKS,
    **LEG_AND_FOOT_LANDMARKS,
}


# Configure PoseLandmarker with the downloaded .task model
base_options = python.BaseOptions(model_asset_path="pose_landmarker_lite.task")
options = vision.PoseLandmarkerOptions(
    base_options=base_options,
    running_mode=vision.RunningMode.VIDEO,
    min_pose_detection_confidence=0.5,
    min_pose_presence_confidence=0.5,
    min_tracking_confidence=0.5,
)

# Connect to webcam (0 = built-in; change to 1 or 2 for external USB webcam)
CAMERA_INDEX = 0
cap = cv2.VideoCapture(CAMERA_INDEX)

if not cap.isOpened():
    raise RuntimeError(f"Could not open webcam at index {CAMERA_INDEX}.")

frame_timestamp_ms = 0

with vision.PoseLandmarker.create_from_options(options) as landmarker:
    while cap.isOpened():
        ret, frame = cap.read()
        if not ret:
            print("Failed to grab frame.")
            break

        height, width, _ = frame.shape

        # Convert OpenCV BGR frame to MediaPipe Image (RGB)
        rgb_frame = cv2.cvtColor(frame, cv2.COLOR_BGR2RGB)
        mp_image = mp.Image(image_format=mp.ImageFormat.SRGB, data=rgb_frame)

        # Video mode requires a monotonically increasing timestamp in milliseconds
        frame_timestamp_ms += 33  # ~30 FPS increment
        results = landmarker.detect_for_video(mp_image, frame_timestamp_ms)

        # Extract and draw leg and foot pixel coordinates for the first detected person
        if results.pose_landmarks:
            landmarks = results.pose_landmarks[0]
            pixel_coords = {}

            for name, idx in ACTIVE_LANDMARKS.items():
                lm = landmarks[idx]

                # Convert normalized (0.0 - 1.0) coordinates to pixels
                px = int(lm.x * width)
                py = int(lm.y * height)

                pixel_coords[name] = (px, py, round(lm.visibility, 2))

                if lm.visibility > 0.5:
                    cv2.circle(frame, (px, py), 6, (0, 255, 0), -1)
                    cv2.putText(
                        frame,
                        f"{name}: ({px}, {py})",
                        (px + 8, py - 8),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        0.45,
                        (255, 255, 255),
                        1,
                        cv2.LINE_AA,
                    )

            print(pixel_coords)

        cv2.imshow("Landmark Tracking (Press 'q' to quit)", frame)

        if cv2.waitKey(1) & 0xFF == ord("q"):
            break

cap.release()
cv2.destroyAllWindows()