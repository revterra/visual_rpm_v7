#!/usr/bin/env python3
"""
RPM Meter with GUI - Measures rotational speed by detecting black tape on a rotor
Uses Aravis for FLIR Blackfly S USB3 Vision camera control and streaming
"""

import numpy as np
import cv2
import time
from collections import deque

import gi
gi.require_version('Aravis', '0.8')
from gi.repository import Aravis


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
        self.exposure_us = 16667  # microseconds (16.67ms = 60Hz sync)

        # ROI (will be updated after capture starts with actual dimensions)
        self.roi_x = 620
        self.roi_y = 490
        self.roi_w = 200
        self.roi_h = 100

        self.frame_count = 0
        self.camera_fps = 0.0
        self.arv_device = None  # Aravis device handle for direct register access
        self.fps_time = time.perf_counter()
        self.fps = 0.0
        self.display_every_n = 10  # Display every Nth frame, process all for RPM

    def set_exposure(self, exposure_us):
        """Change camera exposure time in microseconds via Aravis GI bindings."""
        self.exposure_us = exposure_us
        if self.arv_device is not None:
            try:
                self.arv_device.set_float_feature_value("ExposureTime", float(exposure_us))
                # Read back the resulting max frame rate
                try:
                    fps = self.arv_device.get_float_feature_value("AcquisitionFrameRate")
                    self.camera_fps = fps
                except Exception:
                    pass
            except Exception as e:
                print(f"Aravis set_exposure error: {e}")

    def start_capture(self):
        # Open Aravis camera — single handle for both control and streaming
        self.arv_camera = Aravis.Camera.new(self.camera_name)
        self.arv_device = self.arv_camera.get_device()
        print(f"Aravis camera connected: {self.camera_name}")

        # Configure camera — 75% of previous 720x540 = 540x404
        self.arv_camera.set_pixel_format(Aravis.PIXEL_FORMAT_MONO_8)
        # Reset offsets before changing size
        self.arv_device.set_integer_feature_value("OffsetX", 0)
        self.arv_device.set_integer_feature_value("OffsetY", 0)
        self.arv_device.set_integer_feature_value("Width", 540)
        self.arv_device.set_integer_feature_value("Height", 404)
        # Center on sensor
        self.arv_device.set_integer_feature_value("OffsetX", 268)  # (1080-540)/2 rounded to mult of 4
        self.arv_device.set_integer_feature_value("OffsetY", 202)  # (810-404)/2 rounded to mult of 2
        self.arv_device.set_string_feature_value("ExposureAuto", "Off")
        self.arv_device.set_float_feature_value("ExposureTime", float(self.exposure_us))

        # Set frame rate to maximum
        try:
            self.arv_device.set_boolean_feature_value("AcquisitionFrameRateEnable", True)
            self.arv_device.set_float_feature_value("AcquisitionFrameRate", 120.0)
            max_fps = self.arv_device.get_float_feature_value("AcquisitionFrameRate")
            print(f"Camera configured: 720x540 Mono8, ExposureTime={self.exposure_us}us, FPS={max_fps:.1f}")
        except Exception:
            print(f"Camera configured: 720x540 Mono8, ExposureTime={self.exposure_us}us")

        # Create stream with minimal buffers to reduce lag
        self.stream = self.arv_camera.create_stream(None, None)
        payload = self.arv_camera.get_payload()
        for _ in range(5):
            self.stream.push_buffer(Aravis.Buffer.new_allocate(payload))

        self.arv_camera.start_acquisition()
        print("Acquisition started")

        # Get actual frame dimensions from camera
        self.width = self.arv_camera.get_region()[2]
        self.height = self.arv_camera.get_region()[3]
        print(f"Frame size: {self.width}x{self.height}")
        self._held_buffer = None
        # Update ROI for actual dimensions
        self.roi_x = self.width // 2 - 50
        self.roi_y = self.height // 2 - 25

    def read_frame(self):
        buffer = self.stream.timeout_pop_buffer(1000)  # 1ms
        if buffer is None:
            return None
        if buffer.get_status() != Aravis.BufferStatus.SUCCESS:
            self.stream.push_buffer(buffer)
            return None
        # Return previous buffer to pool before using new one
        if self._held_buffer is not None:
            self.stream.push_buffer(self._held_buffer)
        self._held_buffer = buffer
        # Zero-copy: numpy view directly into buffer memory
        data = buffer.get_data()
        return np.frombuffer(data, dtype=np.uint8).reshape(self.height, self.width)

    def process_frame(self, frame):
        # Get ROI
        x = max(0, min(self.roi_x, self.width - self.roi_w))
        y = max(0, min(self.roi_y, self.height - self.roi_h))
        w = min(self.roi_w, self.width - x)
        h = min(self.roi_h, self.height - y)

        roi = frame[y:y+h, x:x+w]
        gray_roi = roi if len(roi.shape) == 2 else cv2.cvtColor(roi, cv2.COLOR_BGR2GRAY)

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
        cv2.putText(frame, f"Exposure: {self.exposure_us/1000:.2f} ms", (10, 125),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

        status = "TAPE DETECTED" if self.in_dark_region else "Waiting..."
        cv2.putText(frame, status, (10, 155),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, color, 2)

        readings = len(self.time_deltas)
        cv2.putText(frame, f"Readings: {readings}/{self.min_readings}", (10, 185),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 255), 2)

        cv2.putText(frame, f"FPS: {self.fps:.1f}", (10, 215),
                    cv2.FONT_HERSHEY_SIMPLEX, 0.7, (255, 255, 0), 2)

        cv2.putText(frame, "Q:Quit  WASD:Move  +/-:Resize",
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

    def _on_threshold_trackbar(self, val):
        self.threshold = val

    def _on_exposure_trackbar(self, val):
        # Trackbar is in 0.1ms steps (100us), range 1-500 (0.1ms - 50ms)
        exposure_us = max(100, val * 100)
        self.set_exposure(exposure_us)

    def run(self):
        print("Starting RPM meter...")
        print("Controls: Q=Quit, WASD=Move ROI, +/-=Resize")

        self.start_capture()

        cv2.namedWindow('RPM Meter', cv2.WINDOW_NORMAL)
        cv2.resizeWindow('RPM Meter', 960, 720)

        # Trackbars for threshold and exposure
        cv2.createTrackbar('Threshold', 'RPM Meter', self.threshold, 255,
                           self._on_threshold_trackbar)
        cv2.createTrackbar('Exposure (0.1ms)', 'RPM Meter',
                           self.exposure_us // 100, 500,
                           self._on_exposure_trackbar)

        try:
            while True:
                frame = self.read_frame()
                if frame is None:
                    continue

                # Process EVERY frame for RPM detection
                self.process_frame(frame)
                self.frame_count += 1

                # Calculate processing FPS every 120 frames
                if self.frame_count % 120 == 0:
                    now = time.perf_counter()
                    self.fps = 120.0 / (now - self.fps_time)
                    self.fps_time = now

                # Only display + handle input every Nth frame
                if self.frame_count % self.display_every_n == 0:
                    # Convert mono to BGR for colored overlays
                    if len(frame.shape) == 2:
                        display = cv2.cvtColor(frame, cv2.COLOR_GRAY2BGR)
                    else:
                        display = frame.copy()
                    scale_x = display.shape[1] / self.width
                    scale_y = display.shape[0] / self.height
                    display = self.draw_overlay_scaled(display, scale_x, scale_y)
                    cv2.imshow('RPM Meter', display)

                    key = cv2.waitKey(1) & 0xFF
                    if key == ord('q'):
                        break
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
        if hasattr(self, 'arv_camera') and self.arv_camera:
            try:
                self.arv_camera.stop_acquisition()
            except Exception:
                pass
        self.arv_device = None
        self.arv_camera = None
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
