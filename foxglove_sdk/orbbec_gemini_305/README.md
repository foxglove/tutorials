---
title: "Streaming an Orbbec Gemini 305 depth camera to Foxglove"
short_description: "Stream color, depth, stereo IR images, a point cloud and TF from an Orbbec Gemini 305 using the Foxglove SDK, live or recorded to MCAP"
---

# Orbbec Gemini 305 + Foxglove

This example streams an [Orbbec Gemini 305](https://www.orbbec.com/products/stereo-vision-camera/gemini-305/) depth camera to Foxglove using the [Foxglove SDK](https://docs.foxglove.dev/docs/sdk/introduction) and Orbbec's Python SDK. The script `orbbec_foxglove.py` does the following:

* Opens the camera with the SDK's default stream profiles (848x530 @ 30 fps for color, depth and both infrared cameras on the camera this was developed with)
* Publishes color, depth, left IR and right IR images, each with a matching `CameraCalibration`
* Deprojects the depth image into a `PointCloud`, colored by left-IR intensity, by RGB or not at all
* Publishes the camera's TF tree (`camera_link` and the optical frames of all four cameras) from the factory extrinsics
* Serves everything over a Foxglove WebSocket server and, optionally, records an MCAP file at the same time

The Gemini 305 has no IMU, so no IMU data is published.

## Dependencies

You need [uv](https://docs.astral.sh/uv/) and Python 3.10 or newer. The Python dependencies are declared in `pyproject.toml` and pinned in `uv.lock`:

* [foxglove-sdk](https://pypi.org/project/foxglove-sdk/)
* [pyorbbecsdk2](https://pypi.org/project/pyorbbecsdk2/) (tested with 2.1.3, based on OrbbecSDK 2.10.6)
* [numpy](https://pypi.org/project/numpy/)

Install them from this directory:

```bash
uv sync
```

## Running

### macOS

Opening the camera requires root on macOS (without it the SDK fails with `uvc_open failed`). Run the interpreter from the project environment with `sudo`:

```bash
uv sync
sudo .venv/bin/python orbbec_foxglove.py
```

Avoid `sudo uv run ...`: it would leave root-owned files in `.venv`.

### Linux

Install [Orbbec's udev rules](https://github.com/orbbec/pyorbbecsdk/blob/v2-main/scripts/env_setup/99-obsensor-libusb.rules) once so the camera works without root, then unplug and replug the camera:

​```bash
sudo curl -fsSL -o /etc/udev/rules.d/99-obsensor-libusb.rules \
  https://raw.githubusercontent.com/orbbec/pyorbbecsdk/v2-main/scripts/env_setup/99-obsensor-libusb.rules
sudo udevadm control --reload-rules && sudo udevadm trigger
uv run orbbec_foxglove.py
​```


### Connecting from Foxglove

Open a [Foxglove WebSocket connection](https://docs.foxglove.dev/docs/connecting-to-data/frameworks/custom#foxglove-websocket) to `ws://localhost:8765`. To connect from another machine, start the script with `--host 0.0.0.0`.

> [!WARNING]
> At the default profiles the script produces on the order of 100 MB/s of image data. That is fine for a local connection, but remote viewing over Wi-Fi needs `--no-cloud` and/or `--no-ir`. The server keeps only a short backlog per client and drops old frames when a viewer cannot keep up.

Stop the script with Ctrl-C.

### Options

| Option | Default | Description |
|---|---|---|
| `--host`, `--port` | `127.0.0.1`, `8765` | WebSocket server address |
| `--record [PATH]` | off | Also record to MCAP (see below) |
| `--no-color` | | Do not stream the color camera |
| `--no-ir` | | Do not stream the left and right IR cameras |
| `--no-cloud` | | Do not publish `/camera/points` |
| `--cloud-color` | `ir` | `ir` (left-IR intensity), `rgb` (color from the color camera) or `none` |
| `--cloud-step N` | `4` | Keep every Nth pixel in each direction when building the cloud |

## Recording to MCAP

Add `--record` to write an [MCAP](https://mcap.dev/) file while the live server keeps running:

```bash
sudo .venv/bin/python orbbec_foxglove.py --record                # orbbec_gemini_305_<timestamp>.mcap
sudo .venv/bin/python orbbec_foxglove.py --record my_scan.mcap   # explicit file name
```

Recordings are large: expect roughly 3 GB per minute at the default profiles with all streams enabled (a 4 minute test recording was 13.5 GiB). The file is compressed with LZ4, which is cheap enough to keep up with the frame loop (the default zstd would stall it). Use `--no-ir` or `--no-cloud` to shrink it.

The file stores the camera name, serial number, firmware version and SDK versions as `device` metadata. When the script runs under `sudo`, the file is handed back to your user on exit.

Message timestamps (and MCAP log times) come from the camera's frame timestamps, shifted by a single offset so that they match your computer's wall clock. All streams therefore keep the camera's own synchronization. `/tf` is republished once per second, so every part of a recording has the transforms it needs.

Open the recording in Foxglove with **Open local file**, or drop it onto the app.

## Topics

| Topic | Schema | Frame ID | Notes |
|---|---|---|---|
| `/camera/color/image` | `foxglove.RawImage` | `camera_color_optical_frame` | `yuyv`, as delivered by the camera (an MJPG default would be published as `jpeg` without re-encoding) |
| `/camera/color/calibration` | `foxglove.CameraCalibration` | `camera_color_optical_frame` | `rational_polynomial` distortion (slight) |
| `/camera/depth/image` | `foxglove.RawImage` | `camera_depth_optical_frame` | `16UC1`, millimeters |
| `/camera/depth/calibration` | `foxglove.CameraCalibration` | `camera_depth_optical_frame` | No distortion (rectified) |
| `/camera/ir_left/image` | `foxglove.RawImage` | `camera_ir_left_optical_frame` | `mono8` |
| `/camera/ir_left/calibration` | `foxglove.CameraCalibration` | `camera_ir_left_optical_frame` | No distortion (rectified) |
| `/camera/ir_right/image` | `foxglove.RawImage` | `camera_ir_right_optical_frame` | `mono8` |
| `/camera/ir_right/calibration` | `foxglove.CameraCalibration` | `camera_ir_right_optical_frame` | No distortion (rectified) |
| `/camera/points` | `foxglove.PointCloud` | `camera_depth_optical_frame` (`camera_color_optical_frame` with `--cloud-color rgb`) | See below |
| `/tf` | `foxglove.FrameTransforms` | root `camera_link` | Published at startup and every second |

Calibration messages are published together with every image, using the intrinsics of the stream profile the camera was started with.

### Point cloud

* `--cloud-color ir` (default): points are in the depth optical frame with `x`, `y`, `z` (float32, meters) and `intensity` (uint8) taken from the left IR image, which is pixel-aligned with depth.
* `--cloud-color rgb`: depth is aligned to the color camera with the SDK's `AlignFilter`, deprojected with the pinhole color intrinsics, and published in the color optical frame with `x`, `y`, `z` (float32) and `red`, `green`, `blue`, `alpha` (uint8). The color lens distortion is ignored, which causes about 1 to 1.4% lateral error toward the image edges.
* `--cloud-color none`: only `x`, `y`, `z`.

Points with zero depth are dropped. If a mode needs a stream that is not available (for example `--cloud-color rgb --no-color`), the script logs a warning and publishes an uncolored cloud instead.

### Frames

```
camera_link                      x forward, y left, z up
└── camera_depth_optical_frame   z forward, x right, y down
    ├── camera_ir_left_optical_frame
    ├── camera_ir_right_optical_frame
    └── camera_color_optical_frame
```

`camera_link` is placed at the depth camera's origin. The offsets between the optical frames come from the camera's factory extrinsics. At startup the script logs where each camera's origin is in the depth optical frame, so you can check the values against your camera.

## Layout

Import `foxglove_layouts/orbbec_gemini_305.json` into Foxglove ([Layouts, Import from file](https://docs.foxglove.dev/docs/visualization/layouts#import-and-export)). It contains:

* A 3D panel following `camera_link`, with `/camera/points` colored by intensity. Transforms and the four image topics are hidden. When you turn on `/camera/depth/image`, it renders as a point cloud
* Image panels for color, depth (turbo colormap, 0.2 to 3 m), left IR and right IR

If you run with `--cloud-color rgb`, open the 3D panel settings, select the `/camera/points` topic and set **Color by** to **RGBA (separate fields)**.

## Troubleshooting

* **`uvc_open failed ... Return Code: -3` (macOS)**: the camera can only be opened as root. Run `sudo .venv/bin/python orbbec_foxglove.py`.
* **No device found or permission denied (Linux)**: install the udev rules as described above and replug the camera. Use a USB 3 port and cable.
* **`Failed to start the pipeline`**: the camera could not stream all sensors at once. Try `--no-ir` or `--no-color`.
* **A stream is missing in Foxglove**: check the script's startup log for the profiles that were opened, and make sure the Foxglove connection is to port 8765.
* **Choppy streaming or a sluggish point cloud**: the images dominate the bandwidth, so try `--no-ir`, connect over a wired network, or use `--no-cloud` / a larger `--cloud-step` (default 4) to reduce the point cloud's share.
* **Color image edges look slightly curved**: the color camera has a little lens distortion (about 1.4% at the edges). The Image panel's **Rectify distortion** option uses the published calibration to undistort it.
* **The 3D view looks empty**: very close surfaces produce no depth, so move the camera back from the scene. Make sure that `camera_link` is the display frame and that `/tf` is being received.
