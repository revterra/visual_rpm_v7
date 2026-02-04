# Visual RPM Meter

A Python application that measures rotational speed (RPM) using a high-speed camera and visual detection of a marker (black tape) on a rotating object.

## Hardware

### Camera
- **Model**: FLIR Blackfly S (USB3 Vision)
- **Camera ID**: `FLIR-1E10017E03FC-017E03FC`
- **Resolution**: 1440x1080
- **Max Frame Rate**: 200 FPS (at full resolution)
- **Pixel Format**: BayerRG8

### Connection
- USB 3.0 connection required for full speed operation
- Camera communicates via the Aravis library (GigE Vision / USB3 Vision)

## Software Dependencies

### System Packages
```bash
sudo apt install python3-opencv python3-numpy \
    gstreamer1.0-plugins-base gstreamer1.0-plugins-good \
    gstreamer1.0-plugins-bad gir1.2-gst-plugins-base-1.0 \
    aravis-tools gstreamer1.0-aravis
```

### Python Requirements
- OpenCV (with GStreamer support)
- NumPy

## Camera Setup

### Initial Camera Detection
```bash
# List available cameras
arv-tool-0.8

# Should show: FLIR-1E10017E03FC-017E03FC (USB3)
```

### Camera Settings
The application automatically configures these settings on startup:

| Setting | Value | Notes |
|---------|-------|-------|
| ExposureAuto | Off | Manual exposure control |
| ExposureTime | 8333 µs | Syncs with 60Hz lighting (no flicker) |
| PixelFormat | BayerRG8 | Raw Bayer pattern |

### Exposure and Frame Rate Trade-offs

| Exposure Time | Max FPS | Lighting Sync | Flicker |
|---------------|---------|---------------|---------|
| 4.0 ms | 200 FPS | None | Yes |
| 8.33 ms | 120 FPS | 60 Hz | No |
| 10.0 ms | 100 FPS | 50 Hz | No |

For accurate RPM measurement without flicker, use 8.33ms exposure (120 FPS) with 60Hz lighting or 10ms exposure (100 FPS) with 50Hz lighting.

## Usage

### Basic Usage
```bash
python3 rpm_meter_gui.py
```

### Command Line Options
```bash
python3 rpm_meter_gui.py --camera "CAMERA_NAME" --threshold 100
```

### Controls
| Key | Action |
|-----|--------|
| Q | Quit |
| T | Increase brightness threshold |
| Y | Decrease brightness threshold |
| W/A/S/D | Move detection region |
| +/- | Resize detection region |

## How It Works

1. **Frame Capture**: Captures frames at ~120 FPS via GStreamer pipeline
2. **ROI Processing**: Monitors average brightness in a user-defined region of interest
3. **Edge Detection**: Detects when brightness drops below threshold (black tape passing)
4. **RPM Calculation**: Measures time between consecutive detections
5. **Outlier Rejection**: Uses median filtering with min/max trimming for stable readings
6. **Display**: Shows downscaled preview at ~60 FPS while processing all frames

### Detection Method
- Place black tape on the rotating object (one piece per revolution)
- Position the green detection rectangle over the path of the tape
- Adjust threshold until tape is reliably detected (rectangle turns red)
- RPM is calculated from the time between consecutive tape detections

### RPM Calculation Details
- Requires 4 consistent readings before displaying RPM
- Removes highest and lowest outliers
- Uses median of remaining values for stability
- Supports 1 marker per revolution

## Performance Notes

- **Processing FPS**: Shown in yellow on the display
- **Display FPS**: ~60 FPS (every 2nd frame displayed)
- **Max Measurable RPM**: At 120 FPS, can measure up to ~7200 RPM with 1 sample per revolution

## Troubleshooting

### Camera Not Found
```bash
# Check USB connection
lsusb | grep -i flir

# Reset camera by unplugging and replugging USB
```

### Camera Busy Error
```bash
# Kill any existing GStreamer processes
pkill -f gst-launch
pkill -f aravissrc
```

### Flickering Image
- Adjust exposure time to sync with your AC power frequency
- 60 Hz regions: Use 8.33ms or 16.67ms exposure
- 50 Hz regions: Use 10ms or 20ms exposure

## GStreamer Pipeline

The application uses this GStreamer pipeline:
```
aravissrc camera-name="CAMERA_NAME" !
video/x-bayer,format=rggb !
bayer2rgb !
videoconvert !
video/x-raw,format=BGR !
appsink drop=true sync=false max-buffers=2
```

## License

MIT License
