#!/usr/bin/env python3
"""
RPM Meter with GUI - Measures rotational speed by detecting black tape on a rotor
Uses OpenCV with GStreamer backend
"""

import numpy as np
import cv2
import time
from collections import deque


class RPMMeterGUI:
    def __init__(self, camera_name="FLIR-1E10017E03FC-017E03FC"):
        self.camera_name = camera_name
        self.width = 720  # Downscaled for performance
        self.height = 540

        # RPM calculation state
        self.last_trigger_time = None
        self.time_deltas = deque(maxlen=6)  # Store recent time deltas
        self.current_rpm = 0.0
        self.min_readings = 4  # Require this many consistent readings before updating

        # Detection state
        self.in_dark_region = False
        self.threshold = 100
        self.brightness = 0

        # ROI (will be updated after capture starts with actual dimensions)
        self.roi_x = 620
        self.roi_y = 490
        self.roi_w = 200
        self.roi_h = 100

        self.frame_count = 0
        self.cap = None
        self.fps_time = time.perf_counter()
        self.fps = 0.0
        self.display_every_n = 2  # Only display every Nth frame (120/2 = 60 FPS display)

    def start_capture(self):
        # Set camera exposure for 120 FPS (8.33ms syncs with 60Hz lighting)
        import subprocess
        subprocess.run([
            'arv-tool-0.8', f'--name={self.camera_name}',
            'control', 'ExposureAuto=Off', 'ExposureTime=8333'
        ], capture_output=True)

        # GStreamer pipeline - capture at full resolution, process for speed
        # Use GRAY8 format for faster processing (we only need brightness for detection)
        pipeline = (
            f'aravissrc camera-name="{self.camera_name}" ! '
            'video/x-bayer,format=rggb ! '
            'bayer2rgb ! '
            'videoconvert ! '
            'video/x-raw,format=BGR ! '
            'appsink drop=true sync=false max-buffers=2'
        )

        self.cap = cv2.VideoCapture(pipeline, cv2.CAP_GSTREAMER)

        if not self.cap.isOpened():
            raise RuntimeError("Failed to open camera with GStreamer pipeline")

        # Get actual frame dimensions
        ret, frame = self.cap.read()
        if ret:
            self.height, self.width = frame.shape[:2]
            # Update ROI for new dimensions
            self.roi_x = self.width // 2 - 50
            self.roi_y = self.height // 2 - 25

    def read_frame(self):
        ret, frame = self.cap.read()
        if not ret:
            return None
        return frame

    def process_frame(self, frame):
        # Get ROI
        x = max(0, min(self.roi_x, self.width - self.roi_w))
        y = max(0, min(self.roi_y, self.height - self.roi_h))
        w = min(self.roi_w, self.width - x)
        h = min(self.roi_h, self.height - y)

        roi = frame[y:y+h, x:x+w]
        gray_roi = cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)

        self.brightness = np.mean(gray_roi)
        is_dark = self.brightness < self.threshold
        current_time = time.perf_counter()

        # Rising edge detection
        if is_dark and not self.in_dark_region:
            self.in_dark_region = True

            if self.last_trigger_time is not None:
                delta_time = current_time - self.last_trigger_time

                if delta_time > 0.001:  # Min 1ms between triggers (max 60000 RPM)
                    self.time_deltas.append(delta_time)

                    # Only update RPM if we have enough readings
                    if len(self.time_deltas) >= self.min_readings:
                        # Use median to reject outliers
                        sorted_deltas = sorted(self.time_deltas)
                        n = len(sorted_deltas)

                        # Remove highest and lowest, use middle values
                        if n >= 4:
                            trimmed = sorted_deltas[1:-1]  # Remove min and max
                        else:
                            trimmed = sorted_deltas

                        # Calculate median of trimmed values
                        mid = len(trimmed) // 2
                        if len(trimmed) % 2 == 0:
                            median_delta = (trimmed[mid-1] + trimmed[mid]) / 2
                        else:
                            median_delta = trimmed[mid]

                        # Calculate RPM from median delta
                        rpm = 60.0 / median_delta

                        if 1 < rpm < 200000:
                            self.current_rpm = rpm

            self.last_trigger_time = current_time

        elif not is_dark:
            self.in_dark_region = False

    def draw_overlay_scaled(self, frame, scale_x, scale_y):
        """Draw overlay on a scaled-down display frame"""
        # Scale ROI coordinates
        rx = int(self.roi_x * scale_x)
        ry = int(self.roi_y * scale_y)
        rw = int(self.roi_w * scale_x)
        rh = int(self.roi_h * scale_y)

        color = (0, 0, 255) if self.in_dark_region else (0, 255, 0)
        cv2.rectangle(frame, (rx, ry), (rx + rw, ry + rh), color, 2)

        # Draw info
        cv2.putText(frame, f"RPM: {self.current_rpm:.1f}", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
        cv2.putText(frame, f"Brightness: {self.brightness:.1f}", (10, 65),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        cv2.putText(frame, f"Threshold: {self.threshold}", (10, 95),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

        status = "TAPE DETECTED" if self.in_dark_region else "Waiting..."
        cv2.putText(frame, status, (10, 125),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)

        readings = len(self.time_deltas)
        cv2.putText(frame, f"Readings: {readings}/{self.min_readings}", (10, 155),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

        cv2.putText(frame, f"Processing FPS: {self.fps:.1f}", (10, 185),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)

        cv2.putText(frame, "Q:Quit T/Y:Threshold WASD:Move +/-:Resize",
                    (10, 530), cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)

        return frame

    def draw_overlay(self, frame):
        # Draw ROI rectangle
        color = (0, 0, 255) if self.in_dark_region else (0, 255, 0)
        cv2.rectangle(frame,
                      (self.roi_x, self.roi_y),
                      (self.roi_x + self.roi_w, self.roi_y + self.roi_h),
                      color, 2)

        # Draw info
        cv2.putText(frame, f"RPM: {self.current_rpm:.1f}", (10, 30),
                    cv2.FONT_HERSHEY_SIMPLEX, 1, (0, 255, 0), 2)
        cv2.putText(frame, f"Brightness: {self.brightness:.1f}", (10, 65),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)
        cv2.putText(frame, f"Threshold: {self.threshold}", (10, 95),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

        status = "TAPE DETECTED" if self.in_dark_region else "Waiting..."
        cv2.putText(frame, status, (10, 125),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)

        readings = len(self.time_deltas)
        cv2.putText(frame, f"Readings: {readings}/{self.min_readings}", (10, 155),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

        cv2.putText(frame, f"FPS: {self.fps:.1f}", (10, 185),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)

        cv2.putText(frame, "Q:Quit T/Y:Threshold WASD:Move +/-:Resize",
                    (10, self.height - 10),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.5, (200, 200, 200), 1)

        return frame

    def run(self):
        print("Starting RPM meter...")
        print("Controls: Q=Quit, T/Y=Threshold, WASD=Move ROI, +/-=Resize")

        self.start_capture()

        cv2.namedWindow('RPM Meter', cv2.WINDOW_NORMAL)
        cv2.resizeWindow('RPM Meter', 960, 720)

        try:
            while True:
                frame = self.read_frame()
                if frame is None:
                    print("Failed to read frame")
                    break

                # Process EVERY frame for RPM detection
                self.process_frame(frame)
                self.frame_count += 1

                # Calculate processing FPS every 60 frames
                if self.frame_count % 60 == 0:
                    now = time.perf_counter()
                    self.fps = 60.0 / (now - self.fps_time)
                    self.fps_time = now

                # Only display every Nth frame to reduce display overhead
                if self.frame_count % self.display_every_n == 0:
                    # Downscale for display
                    display = cv2.resize(frame, (720, 540))
                    # Scale ROI coordinates for display
                    scale_x = 720 / self.width
                    scale_y = 540 / self.height
                    display = self.draw_overlay_scaled(display, scale_x, scale_y)
                    cv2.imshow('RPM Meter', display)

                key = cv2.waitKey(1) & 0xFF
                if key == ord('q'):
                    break
                elif key == ord('t'):
                    self.threshold = min(255, self.threshold + 5)
                elif key == ord('y'):
                    self.threshold = max(0, self.threshold - 5)
                elif key == ord('w'):
                    self.roi_y = max(0, self.roi_y - 20)
                elif key == ord('s'):
                    self.roi_y = min(self.height - self.roi_h, self.roi_y + 20)
                elif key == ord('a'):
                    self.roi_x = max(0, self.roi_x - 20)
                elif key == ord('d'):
                    self.roi_x = min(self.width - self.roi_w, self.roi_x + 20)
                elif key == ord('+') or key == ord('='):
                    self.roi_w = min(self.width, self.roi_w + 40)
                    self.roi_h = min(self.height, self.roi_h + 20)
                elif key == ord('-'):
                    self.roi_w = max(40, self.roi_w - 40)
                    self.roi_h = max(20, self.roi_h - 20)

        finally:
            self.stop()

    def stop(self):
        if self.cap:
            self.cap.release()
        cv2.destroyAllWindows()
        print(f"\nFinal RPM: {self.current_rpm:.1f}")
        print(f"Total frames: {self.frame_count}")


def main():
    import argparse
    parser = argparse.ArgumentParser(description='RPM Meter with GUI')
    parser.add_argument('--camera', type=str, default="FLIR-1E10017E03FC-017E03FC")
    parser.add_argument('--threshold', type=int, default=100)
    args = parser.parse_args()

    meter = RPMMeterGUI(camera_name=args.camera)
    meter.threshold = args.threshold
    meter.run()


if __name__ == '__main__':
    main()
