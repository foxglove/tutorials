"""Stream an Orbbec Gemini 305 depth camera to Foxglove.

Publishes color, depth and left/right infrared images with their calibration, a
point cloud and the camera's TF tree. Data is served live over the Foxglove
WebSocket protocol and can optionally be recorded to an MCAP file at the same
time (--record). All streams use the SDK's default profiles.

Time base: every message is stamped with the device frame timestamp
(Frame.get_timestamp_us) shifted by one offset that aligns it with the host's
wall clock (taken when the first frame arrives). Streams therefore keep the
camera's own synchronization and carry real epoch times. Each message's MCAP
log_time equals its timestamp, and /tf uses the same clock.

Coordinate frames (ROS conventions, see frame_transforms()):

    camera_link                      x forward, y left, z up
    └── camera_depth_optical_frame   z forward, x right, y down
        ├── camera_ir_left_optical_frame
        ├── camera_ir_right_optical_frame
        └── camera_color_optical_frame
"""

from __future__ import annotations

import argparse
import logging
import os
import sys
import time
from collections.abc import Callable
from contextlib import ExitStack
from dataclasses import dataclass
from datetime import datetime
from importlib.metadata import version as package_version

import foxglove
import numpy as np
from foxglove.channels import (
    CameraCalibrationChannel,
    CompressedImageChannel,
    FrameTransformsChannel,
    PointCloudChannel,
    RawImageChannel,
)
from foxglove.mcap import MCAPCompression, MCAPWriteOptions
from foxglove.messages import (
    CameraCalibration,
    CompressedImage,
    FrameTransform,
    FrameTransforms,
    PackedElementField,
    PackedElementFieldNumericType,
    PointCloud,
    Pose,
    Quaternion,
    RawImage,
    Timestamp,
    Vector3,
)
from pyorbbecsdk import (
    AlignFilter,
    Config,
    Context,
    FormatConvertFilter,
    OBConvertFormat,
    OBError,
    OBFormat,
    OBFrameAggregateOutputMode,
    OBLogLevel,
    OBSensorType,
    OBStreamType,
    Pipeline,
    get_version,
)

log = logging.getLogger("orbbec_foxglove")

CAMERA_LINK = "camera_link"
DEPTH_FRAME = "camera_depth_optical_frame"
COLOR_FRAME = "camera_color_optical_frame"
IR_LEFT_FRAME = "camera_ir_left_optical_frame"
IR_RIGHT_FRAME = "camera_ir_right_optical_frame"

# Orientation of the optical frame (z forward, x right, y down) in the ROS body
# frame (x forward, y left, z up).
LINK_TO_OPTICAL = Quaternion(x=-0.5, y=0.5, z=-0.5, w=0.5)

TF_REPUBLISH_PERIOD_NS = 1_000_000_000
# Frames are large; a short per-client backlog drops old frames instead of buffering seconds of them.
MESSAGE_BACKLOG_SIZE = 64
LOGGED_FRAMESETS = 3

# Color formats this example handles (the Gemini 305 defaults to YUYV), and their RGB conversion.
COLOR_TO_RGB = {
    OBFormat.YUYV: OBConvertFormat.YUYV_TO_RGB888,
    OBFormat.MJPG: OBConvertFormat.MJPG_TO_RGB888,
}


def to_timestamp(time_ns: int) -> Timestamp:
    return Timestamp(sec=time_ns // 1_000_000_000, nsec=time_ns % 1_000_000_000)


def camera_calibration(stamp: Timestamp, frame_id: str, intrinsic, distortion) -> CameraCalibration:
    fx, fy, cx, cy = intrinsic.fx, intrinsic.fy, intrinsic.cx, intrinsic.cy
    d = distortion
    return CameraCalibration(
        timestamp=stamp,
        frame_id=frame_id,
        width=intrinsic.width,
        height=intrinsic.height,
        distortion_model="rational_polynomial",
        # Orbbec lists k1..k6 then p1, p2; Foxglove (OpenCV) wants [k1, k2, p1, p2, k3, k4, k5, k6].
        # Rectified streams (depth, IR) report zeros, which means "no distortion".
        D=[float(c) for c in (d.k1, d.k2, d.p1, d.p2, d.k3, d.k4, d.k5, d.k6)],
        K=[fx, 0.0, cx, 0.0, fy, cy, 0.0, 0.0, 1.0],
        R=[1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0],
        P=[fx, 0.0, cx, 0.0, 0.0, fy, cy, 0.0, 0.0, 0.0, 1.0, 0.0],
    )


def rotation_to_quaternion(rotation: np.ndarray) -> tuple[float, float, float, float]:
    """Convert a 3x3 rotation matrix to a unit (x, y, z, w) quaternion.

    Uses the eigenvector method, which also copes with the SDK's float32 matrices
    being only approximately orthonormal.
    """
    r = np.asarray(rotation, dtype=np.float64)
    k = (
        np.array(
            [
                [r[0, 0] - r[1, 1] - r[2, 2], r[1, 0] + r[0, 1], r[2, 0] + r[0, 2], r[2, 1] - r[1, 2]],
                [r[1, 0] + r[0, 1], r[1, 1] - r[0, 0] - r[2, 2], r[2, 1] + r[1, 2], r[0, 2] - r[2, 0]],
                [r[2, 0] + r[0, 2], r[2, 1] + r[1, 2], r[2, 2] - r[0, 0] - r[1, 1], r[1, 0] - r[0, 1]],
                [r[2, 1] - r[1, 2], r[0, 2] - r[2, 0], r[1, 0] - r[0, 1], r[0, 0] + r[1, 1] + r[2, 2]],
            ]
        )
        / 3.0
    )
    q = np.linalg.eigh(k)[1][:, -1]  # eigenvector of the largest eigenvalue
    if q[3] < 0.0:
        q = -q
    return tuple(float(v) for v in q)


def child_pose_from_extrinsic(extrinsic) -> tuple[np.ndarray, tuple[float, float, float, float]]:
    """Pose of the target frame B expressed in the source frame A.

    The SDK extrinsic A->B maps points from A's frame into B's frame:
    p_B = R p_A + t, with t in millimeters. A Foxglove FrameTransform with
    parent=A and child=B instead holds the pose of B in A, which maps points
    from B into A: p_A = R^T p_B - R^T t. That is the inverse, so
    rotation = R^T and translation = -R^T t (converted to meters).
    """
    rotation = np.asarray(extrinsic.rot, dtype=np.float64).reshape(3, 3)
    translation_m = np.asarray(extrinsic.transform, dtype=np.float64).reshape(3) / 1000.0
    return -rotation.T @ translation_m, rotation_to_quaternion(rotation.T)


def frame_transforms(time_ns: int, extrinsics_from_depth: dict[str, object]) -> FrameTransforms:
    """Build the TF tree; `extrinsics_from_depth` maps child frame id -> depth->child extrinsic."""
    stamp = to_timestamp(time_ns)
    transforms = [
        FrameTransform(
            timestamp=stamp,
            parent_frame_id=CAMERA_LINK,
            child_frame_id=DEPTH_FRAME,
            translation=Vector3(x=0.0, y=0.0, z=0.0),
            rotation=LINK_TO_OPTICAL,
        )
    ]
    for child_frame, extrinsic in extrinsics_from_depth.items():
        translation, (qx, qy, qz, qw) = child_pose_from_extrinsic(extrinsic)
        transforms.append(
            FrameTransform(
                timestamp=stamp,
                parent_frame_id=DEPTH_FRAME,
                child_frame_id=child_frame,
                translation=Vector3(x=float(translation[0]), y=float(translation[1]), z=float(translation[2])),
                rotation=Quaternion(x=qx, y=qy, z=qz, w=qw),
            )
        )
    return FrameTransforms(transforms=transforms)


def build_point_cloud(
    stamp: Timestamp,
    frame_id: str,
    depth_mm: np.ndarray,
    intrinsic,
    step: int,
    *,
    intensity: np.ndarray | None = None,
    rgb: np.ndarray | None = None,
) -> PointCloud:
    """Deproject a depth image (uint16, millimeters) into a Foxglove PointCloud.

    A pixel (u, v) with depth z maps to x = (u - cx) z / fx, y = (v - cy) z / fy,
    keeping every `step`-th pixel in each direction. Pixels with zero depth are
    dropped. Optional per-pixel `intensity` (uint8, HxW) or `rgb` (uint8, HxWx3)
    arrays add color information to every point.
    """
    if depth_mm.shape != (intrinsic.height, intrinsic.width):
        raise ValueError(
            f"depth image is {depth_mm.shape[::-1]}, intrinsics are for {intrinsic.width}x{intrinsic.height}"
        )
    u = np.arange(0, intrinsic.width, step, dtype=np.float32)
    v = np.arange(0, intrinsic.height, step, dtype=np.float32)
    x_slope, y_slope = (u - intrinsic.cx) / intrinsic.fx, (v - intrinsic.cy) / intrinsic.fy
    z_all = depth_mm[::step, ::step].astype(np.float32) / 1000.0
    valid = z_all > 0.0

    columns = [("x", "<f4"), ("y", "<f4"), ("z", "<f4")]
    if intensity is not None:
        columns.append(("intensity", "u1"))
    if rgb is not None:
        columns += [("red", "u1"), ("green", "u1"), ("blue", "u1"), ("alpha", "u1")]
    dtype = np.dtype(columns)

    points = np.empty(int(valid.sum()), dtype=dtype)
    points["x"] = (z_all * x_slope)[valid]
    points["y"] = (z_all * y_slope[:, None])[valid]
    points["z"] = z_all[valid]
    if intensity is not None:
        points["intensity"] = intensity[::step, ::step][valid]
    if rgb is not None:
        for channel, name in enumerate(("red", "green", "blue")):
            points[name] = rgb[::step, ::step, channel][valid]
        points["alpha"] = 255

    float32, uint8 = PackedElementFieldNumericType.Float32, PackedElementFieldNumericType.Uint8
    fields = [
        PackedElementField(name=n, offset=dtype.fields[n][1], type=float32 if dtype[n] == np.float32 else uint8)
        for n in dtype.names
    ]
    return PointCloud(
        timestamp=stamp,
        frame_id=frame_id,
        pose=Pose(position=Vector3(x=0.0, y=0.0, z=0.0), orientation=Quaternion(x=0.0, y=0.0, z=0.0, w=1.0)),
        point_stride=dtype.itemsize,
        fields=fields,
        data=points.tobytes(),
    )


class DeviceClock:
    """Converts device frame timestamps to host wall-clock nanoseconds with one global offset."""

    def __init__(self) -> None:
        self._offset_ns: int | None = None

    def to_ns(self, frame) -> int:
        device_ns = frame.get_timestamp_us() * 1000
        if self._offset_ns is None:
            self._offset_ns = time.time_ns() - device_ns
        return device_ns + self._offset_ns


class ImageStream:
    """Publishes a camera's image topic together with its calibration topic."""

    def __init__(self, name: str, frame_id: str, profile) -> None:
        self.frame_id = frame_id
        self.profile = profile
        compressed = profile.get_format() == OBFormat.MJPG  # MJPG frames are JPEG files, published as-is
        self.image_channel = (CompressedImageChannel if compressed else RawImageChannel)(f"/camera/{name}/image")
        self.calibration_channel = CameraCalibrationChannel(f"/camera/{name}/calibration")

    def publish_raw(self, time_ns: int, width: int, height: int, encoding: str, step: int, data: bytes) -> None:
        message = RawImage(
            timestamp=to_timestamp(time_ns),
            frame_id=self.frame_id,
            width=width,
            height=height,
            encoding=encoding,
            step=step,
            data=data,
        )
        self._publish(time_ns, message)

    def publish_jpeg(self, time_ns: int, data: bytes) -> None:
        message = CompressedImage(timestamp=to_timestamp(time_ns), frame_id=self.frame_id, data=data, format="jpeg")
        self._publish(time_ns, message)

    def _publish(self, time_ns: int, image_message) -> None:
        # Calibration is published with every image so late joiners and MCAP seeks always find one.
        self.image_channel.log(image_message, log_time=time_ns)
        calibration = camera_calibration(
            to_timestamp(time_ns), self.frame_id, self.profile.get_intrinsic(), self.profile.get_distortion()
        )
        self.calibration_channel.log(calibration, log_time=time_ns)


def depth_millimeters(frame) -> np.ndarray:
    """Depth frame as a (height, width) uint16 image in millimeters."""
    raw = frame.get_data().view(np.uint16).reshape(frame.get_height(), frame.get_width())
    scale = frame.get_depth_scale()
    if scale == 1.0:
        return raw
    return np.clip(np.rint(raw * scale), 0, np.iinfo(np.uint16).max).astype(np.uint16)


def ir_image(frame) -> np.ndarray:
    """Y8 IR frame as a (height, width) uint8 image."""
    return frame.get_data().reshape(frame.get_height(), frame.get_width())


def publish_depth(stream: ImageStream, frame, time_ns: int) -> None:
    depth = depth_millimeters(frame)
    stream.publish_raw(time_ns, depth.shape[1], depth.shape[0], "16UC1", depth.strides[0], depth.tobytes())


def publish_ir(stream: ImageStream, frame, time_ns: int) -> None:
    image = ir_image(frame)
    stream.publish_raw(time_ns, image.shape[1], image.shape[0], "mono8", image.shape[1], image.tobytes())


def publish_color(stream: ImageStream, frame, time_ns: int) -> None:
    data = frame.get_data()
    if frame.get_format() == OBFormat.MJPG:
        stream.publish_jpeg(time_ns, data[: frame.get_data_size()].tobytes())
        return
    width, height = frame.get_width(), frame.get_height()  # YUYV: 2 bytes per pixel
    stream.publish_raw(time_ns, width, height, "yuyv", width * 2, data[: width * height * 2].tobytes())


class PointCloudPublisher:
    """Publishes /camera/points; `mode` is the --cloud-color choice (ir, rgb or none)."""

    def __init__(self, mode: str, step: int, depth_profile, color_profile) -> None:
        self.mode, self.step = mode, step
        self.channel = PointCloudChannel("/camera/points")
        if mode == "rgb":
            # Depth aligned to color is deprojected with the pinhole color intrinsics. The color
            # lens distortion is ignored, which costs about 1-1.4% lateral error toward the edges.
            self.frame_id = COLOR_FRAME
            self.intrinsic = color_profile.get_intrinsic()
            self.align_depth_to_color = AlignFilter(align_to_stream=OBStreamType.COLOR_STREAM)
            self.to_rgb = FormatConvertFilter()
            self.to_rgb.set_format_convert_format(COLOR_TO_RGB[color_profile.get_format()])
        else:
            self.frame_id = DEPTH_FRAME
            self.intrinsic = depth_profile.get_intrinsic()

    def publish(self, frames, clock: DeviceClock) -> None:
        """Publish a cloud from a frameset; skipped if a stream the mode needs is missing."""
        depth_frame = frames.get_depth_frame()
        if depth_frame is None:
            return
        time_ns = clock.to_ns(depth_frame)
        colors = {}
        if self.mode == "ir":
            ir_frame = frames.get_left_ir_frame()
            if ir_frame is None:
                return
            colors["intensity"] = ir_image(ir_frame)  # left IR is pixel-aligned with depth
        elif self.mode == "rgb":
            color_frame = frames.get_color_frame()
            if color_frame is None:
                return
            # Depth-to-color alignment makes the depth image pixel-for-pixel match the color image.
            aligned = self.align_depth_to_color.process(frames)
            depth_frame = aligned.as_frame_set().get_depth_frame() if aligned is not None else None
            if depth_frame is None:
                return
            width, height = color_frame.get_width(), color_frame.get_height()
            rgb_frame = self.to_rgb.process(color_frame)
            if rgb_frame is None:
                return
            colors["rgb"] = rgb_frame.get_data()[: width * height * 3].reshape(height, width, 3)
        cloud = build_point_cloud(
            to_timestamp(time_ns), self.frame_id, depth_millimeters(depth_frame), self.intrinsic, self.step, **colors
        )
        self.channel.log(cloud, log_time=time_ns)


@dataclass(frozen=True)
class StreamSpec:
    name: str
    sensor: OBSensorType
    frame_id: str
    getter: str  # FrameSet method returning this stream's frame
    publish: Callable[[ImageStream, object, int], None]


STREAMS = [
    StreamSpec("color", OBSensorType.COLOR_SENSOR, COLOR_FRAME, "get_color_frame", publish_color),
    StreamSpec("depth", OBSensorType.DEPTH_SENSOR, DEPTH_FRAME, "get_depth_frame", publish_depth),
    StreamSpec("ir_left", OBSensorType.LEFT_IR_SENSOR, IR_LEFT_FRAME, "get_left_ir_frame", publish_ir),
    StreamSpec("ir_right", OBSensorType.RIGHT_IR_SENSOR, IR_RIGHT_FRAME, "get_right_ir_frame", publish_ir),
]


def enabled_streams(args: argparse.Namespace) -> list[StreamSpec]:
    skipped = set()
    if args.no_color:
        skipped.add("color")
    if args.no_ir:
        skipped |= {"ir_left", "ir_right"}
    return [spec for spec in STREAMS if spec.name not in skipped]


def start_pipeline(args: argparse.Namespace) -> tuple[Pipeline, dict]:
    # Keep errors on the console, but don't let the SDK write a Log/ directory (root-owned under sudo).
    Context.set_logger_to_file(OBLogLevel.NONE, "")
    Context.set_logger_to_console(OBLogLevel.ERROR)
    if Context().query_devices().get_count() == 0:
        sys.exit("No Orbbec device found. Check the USB cable, and see the README for macOS/Linux permissions.")
    try:
        pipeline = Pipeline()
    except RuntimeError as error:
        sys.exit(f"Could not open the camera: {error}. On macOS run with sudo; on Linux install the udev rules.")
    config = Config()
    profiles = {}
    for spec in enabled_streams(args):
        profiles[spec.name] = pipeline.get_stream_profile_list(spec.sensor).get_default_video_stream_profile()
        config.enable_stream(profiles[spec.name])
    if "color" in profiles and profiles["color"].get_format() not in COLOR_TO_RGB:
        sys.exit(
            f"Unsupported default color format {profiles['color'].get_format()}; this example handles YUYV and MJPG."
        )
    # Deliver partial framesets instead of stalling when one stream drops a frame.
    config.set_frame_aggregate_output_mode(OBFrameAggregateOutputMode.ANY_SITUATION)
    try:
        pipeline.enable_frame_sync()
    except (OBError, RuntimeError) as error:
        log.warning("Frame sync unavailable, continuing without it: %s", error)
    try:
        pipeline.start(config)
    except (OBError, RuntimeError) as error:
        hint = "" if args.no_ir else " Try --no-ir (and/or --no-color) to stream fewer sensors."
        sys.exit(f"Failed to start the pipeline with {', '.join(profiles)}: {error}.{hint}")
    return pipeline, profiles


def resolve_cloud_mode(args: argparse.Namespace, profiles: dict) -> str | None:
    """Pick the cloud's color mode once at startup so every cloud has the same fields."""
    if args.no_cloud:
        return None
    mode = args.cloud_color
    if mode == "ir":
        ir, depth = profiles.get("ir_left"), profiles["depth"]
        if ir is None or (ir.get_width(), ir.get_height()) != (depth.get_width(), depth.get_height()):
            log.warning("--cloud-color ir needs a left IR stream matching depth; publishing an uncolored cloud")
            return "none"
    if mode == "rgb" and "color" not in profiles:
        log.warning("--cloud-color rgb needs the color stream; publishing an uncolored cloud")
        return "none"
    return mode


def extrinsics_from_depth(profiles: dict) -> dict[str, object]:
    """Extrinsics from the depth profile to every other enabled camera, keyed by child frame id."""
    depth = profiles["depth"]
    extrinsics = {
        spec.frame_id: depth.get_extrinsic_to(profiles[spec.name])
        for spec in STREAMS
        if spec.name in profiles and spec.name != "depth"
    }
    for frame_id, extrinsic in extrinsics.items():
        x, y, z = child_pose_from_extrinsic(extrinsic)[0]
        log.info("%s origin in the depth optical frame: (%.4f, %.4f, %.4f) m", frame_id, x, y, z)
    return extrinsics


def write_device_metadata(writer: foxglove.MCAPWriter, pipeline: Pipeline) -> None:
    info = pipeline.get_device().get_device_info()
    writer.write_metadata(
        "device",
        {
            "name": info.get_name(),
            "serial_number": info.get_serial_number(),
            "firmware_version": info.get_firmware_version(),
            "orbbec_sdk_version": str(get_version()),
            "pyorbbecsdk2_version": package_version("pyorbbecsdk2"),
            "foxglove_sdk_version": package_version("foxglove-sdk"),
        },
    )


def close_recording(writer: foxglove.MCAPWriter, path: str) -> None:
    """Close the MCAP file and, if created under sudo, hand it back to the invoking user."""
    try:
        writer.close()
    finally:
        if os.geteuid() == 0 and "SUDO_UID" in os.environ and "SUDO_GID" in os.environ:
            os.chown(path, int(os.environ["SUDO_UID"]), int(os.environ["SUDO_GID"]))


def stream_frames(pipeline: Pipeline, streams: list, cloud: PointCloudPublisher | None, extrinsics: dict) -> None:
    clock = DeviceClock()
    tf_channel = FrameTransformsChannel("/tf")
    tf_time_ns = time.time_ns()
    tf_channel.log(frame_transforms(tf_time_ns, extrinsics), log_time=tf_time_ns)
    last_timestamp_us: dict[str, int] = {}
    last_warning = 0.0
    framesets_seen = 0

    while True:
        frames = pipeline.wait_for_frames(100)
        if frames is None:
            continue
        frame_for = {spec.name: getattr(frames, spec.getter)() for spec, _ in streams}
        if framesets_seen < LOGGED_FRAMESETS:  # lets a hardware run confirm the streams share one clock
            stamps = {name: f.get_timestamp_us() for name, f in frame_for.items() if f is not None}
            log.info("Frameset %d device timestamps (us): %s", framesets_seen, stamps)
            framesets_seen += 1

        fresh, latest_ns = set(), 0
        for spec, stream in streams:
            frame = frame_for[spec.name]
            # With ANY_SITUATION a frame can reappear in later framesets; publish each frame once.
            if frame is None or frame.get_timestamp_us() == last_timestamp_us.get(spec.name):
                continue
            last_timestamp_us[spec.name] = frame.get_timestamp_us()
            time_ns = clock.to_ns(frame)
            spec.publish(stream, frame, time_ns)
            fresh.add(spec.name)
            latest_ns = max(latest_ns, time_ns)

        if cloud is not None and "depth" in fresh:
            try:
                cloud.publish(frames, clock)
            except (OBError, RuntimeError) as error:
                if time.monotonic() - last_warning > 5.0:  # rate-limited
                    last_warning = time.monotonic()
                    log.warning("Skipping a point cloud frame: %s", error)
        if latest_ns - tf_time_ns >= TF_REPUBLISH_PERIOD_NS:
            tf_time_ns = latest_ns
            tf_channel.log(frame_transforms(tf_time_ns, extrinsics), log_time=tf_time_ns)


def run(args: argparse.Namespace) -> None:
    pipeline, profiles = start_pipeline(args)
    try:
        # Callbacks run in reverse order on exit, each even if an earlier one raised:
        # stop the server, close the recording, then stop the camera.
        with ExitStack() as cleanup:
            cleanup.callback(pipeline.stop)
            for name, p in profiles.items():
                log.info("%s: %dx%d %s @%d fps", name, p.get_width(), p.get_height(), p.get_format(), p.get_fps())
            cloud_mode = resolve_cloud_mode(args, profiles)
            extrinsics = extrinsics_from_depth(profiles)

            if args.record is not None:
                path = args.record or f"orbbec_gemini_305_{datetime.now():%Y-%m-%d_%H-%M-%S}.mcap"
                # LZ4 is much cheaper than the default zstd, which would stall the frame loop.
                options = MCAPWriteOptions(compression=MCAPCompression.Lz4)
                writer = foxglove.open_mcap(path, writer_options=options)
                cleanup.callback(close_recording, writer, path)
                write_device_metadata(writer, pipeline)
                log.info("Recording to %s", path)
            server = foxglove.start_server(
                name="Orbbec Gemini 305", host=args.host, port=args.port, message_backlog_size=MESSAGE_BACKLOG_SIZE
            )
            cleanup.callback(server.stop)

            streams = [
                (spec, ImageStream(spec.name, spec.frame_id, profiles[spec.name])) for spec in enabled_streams(args)
            ]
            cloud = None
            if cloud_mode:
                cloud = PointCloudPublisher(cloud_mode, args.cloud_step, profiles["depth"], profiles.get("color"))
            log.info("Streaming on ws://%s:%d - press Ctrl-C to stop", args.host, args.port)
            stream_frames(pipeline, streams, cloud, extrinsics)
    except KeyboardInterrupt:
        log.info("Stopped")


def parse_args(argv: list[str] | None = None) -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Stream an Orbbec Gemini 305 to Foxglove.")
    parser.add_argument("--host", default="127.0.0.1", help="WebSocket host (use 0.0.0.0 to allow remote clients)")
    parser.add_argument("--port", type=int, default=8765, help="WebSocket port")
    parser.add_argument(
        "--record",
        nargs="?",
        const="",
        metavar="PATH",
        help="also record to an MCAP file (default name: orbbec_gemini_305_<timestamp>.mcap)",
    )
    parser.add_argument("--no-color", action="store_true", help="do not stream the color camera")
    parser.add_argument("--no-ir", action="store_true", help="do not stream the left/right infrared cameras")
    parser.add_argument("--no-cloud", action="store_true", help="do not publish /camera/points")
    parser.add_argument(
        "--cloud-color",
        choices=["ir", "rgb", "none"],
        default="ir",
        help="point cloud coloring: left-IR intensity, RGB from the color camera (depth aligned to color), or none",
    )
    parser.add_argument("--cloud-step", type=int, default=4, metavar="N", help="keep every Nth pixel in each direction")
    args = parser.parse_args(argv)
    if args.cloud_step < 1:
        parser.error("--cloud-step must be at least 1")
    if args.record and os.path.exists(args.record):
        parser.error(f"{args.record} already exists; choose another --record path")
    return args


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO, format="%(asctime)s %(levelname)s %(message)s")
    run(parse_args())
