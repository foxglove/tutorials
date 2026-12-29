"""Runs the dataset scripts that need ROS 2, on small samples."""

import csv
import json
import sys

import cv2
import numpy as np
import pytest
import rosbag2_py
from conftest import example, run
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message

from common import copy_example, count_messages


def read_messages(path):
    """Reads an MCAP file back as ROS 2 messages."""
    reader = rosbag2_py.SequentialReader()
    reader.open(rosbag2_py.StorageOptions(uri=str(path), storage_id="mcap"), rosbag2_py.ConverterOptions("cdr", "cdr"))
    types = {topic.name: get_message(topic.type) for topic in reader.get_all_topics_and_types()}
    messages = {topic: [] for topic in types}
    while reader.has_next():
        topic, data, log_time = reader.read_next()
        messages[topic].append((log_time, deserialize_message(data, types[topic])))
    return messages


def images(count, height, width, channels=1):
    return np.random.default_rng(0).integers(0, 256, (count, height, width, channels), dtype=np.uint8)


@example("datasets/1x_eve")
def test_1x_eve():
    """Unpacks the start of the states in the repository, with a made-up video."""
    folder = copy_example("datasets/1x_eve")
    frames = 60
    states = np.fromfile(folder / "val/states_0.bin", dtype=np.float32, count=frames * 25)
    states.tofile(folder / "val/states_0.bin")
    np.fromfile(folder / "val/segment_idx_0.bin", dtype=np.int32, count=frames).tofile(folder / "val/segment_idx_0.bin")
    (folder / "val/metadata_0.json").write_text(json.dumps({"shard_num_frames": frames, "shard_ind": 0}))
    video = cv2.VideoWriter(str(folder / "val/video_0.mp4"), cv2.VideoWriter_fourcc(*"mp4v"), 30, (256, 256))
    for image in images(frames, 256, 256, 3):
        video.write(image)
    video.release()

    run(sys.executable, "unpack_data.py", cwd=folder)

    messages = read_messages(folder / "output/ros2/1x_eve")
    topics = ["/a_vel", "/camera", "/joints", "/l_hand_state", "/l_vel", "/r_hand_state"]
    assert {topic: len(m) for topic, m in messages.items()} == dict.fromkeys(topics, frames)
    joints = messages["/joints"][-1][1]
    assert np.allclose(joints.position, states.reshape(-1, 25)[-1][:21])
    jpeg = np.frombuffer(bytes(messages["/camera"][0][1].data), np.uint8)
    assert cv2.imdecode(jpeg, cv2.IMREAD_COLOR).shape == (256, 256, 3)


@example("datasets/1x_eve")
def test_1x_eve_robot(start):
    """The README's command that loads the robot"""
    publisher = start(
        "ros2",
        "run",
        "robot_state_publisher",
        "robot_state_publisher",
        "models/eve_r3.urdf",
        cwd=copy_example("datasets/1x_eve"),
    )
    run("timeout", "60", "ros2", "topic", "echo", "--once", "--qos-durability", "transient_local", "/robot_description")
    assert publisher.process.poll() is None, publisher.output


@pytest.fixture(scope="module")
def nasa():
    """Runs the first steps of the README: .mat to CSV with Octave, on the file in the repository."""
    folder = copy_example("datasets/NASA_mat_to_MCAP")
    run("octave", "--no-gui", "--eval", "source('mat_to_csv.m')", cwd=folder)
    for file in (folder / "csv").iterdir():
        # The full recording takes minutes, its start is enough.
        file.write_text("".join(file.read_text(encoding="utf-8").splitlines(keepends=True)[:200]), encoding="utf-8")
    return folder


def nasa_errors(folder):
    log = folder / "errors.log"  # the scripts write what went wrong to this file and carry on
    return log.read_text(encoding="utf-8") if log.exists() else ""


@example("datasets/NASA_mat_to_MCAP")
def test_nasa(nasa):
    run(sys.executable, "csv_to_mcap.py", cwd=nasa)
    assert nasa_errors(nasa) == ""
    files = sorted((nasa / "mcap").glob("*.mcap"))
    assert len(files) == 33
    for file in files:
        assert list(count_messages(file).values()) == [200], file.name


@example("datasets/NASA_mat_to_MCAP")
def test_nasa_ros2(nasa):
    run(sys.executable, "csv_to_ros2_mcap.py", cwd=nasa)
    assert nasa_errors(nasa) == ""
    run("bash", "-c", "ros2 bag convert $(bash rosbag.bash) -o merge_mcap.yaml", cwd=nasa)
    messages = read_messages(nasa / "NASAValkyrie")
    assert len(messages) == 33
    assert {len(m) for m in messages.values()} == {200}


@example("datasets/EuRoC_MAV")
def test_euroc(tmp_path):
    """Converts a made-up recording with the dataset's folders, columns and settings."""
    start_time, count = 1403636579763555584, 10
    pictures = images(count, 480, 752)[..., 0]
    for camera in ("cam0", "cam1"):
        (tmp_path / camera / "data").mkdir(parents=True)
        with open(tmp_path / camera / "data.csv", "w", newline="") as f:
            rows = csv.writer(f)
            rows.writerow(["#timestamp [ns]", "filename"])
            for i, picture in enumerate(pictures):
                stamp = start_time + i * 50_000_000
                rows.writerow([stamp, f"{stamp}.png"])
                cv2.imwrite(str(tmp_path / camera / "data" / f"{stamp}.png"), picture)
    (tmp_path / "imu0").mkdir()
    with open(tmp_path / "imu0/data.csv", "w", newline="") as f:
        rows = csv.writer(f)
        rows.writerow(["#timestamp [ns]", "wx", "wy", "wz", "ax", "ay", "az"])
        rows.writerows([start_time + i * 5_000_000, 0.1, 0.2, 0.3, 9.1, 0.2, -3.1] for i in range(count * 10))
    (tmp_path / "imu0/sensor.yaml").write_text(
        "sensor_type: imu\nrate_hz: 200\n"
        "gyroscope_noise_density: 1.6968e-04\ngyroscope_random_walk: 1.9393e-05\n"
        "accelerometer_noise_density: 2.0000e-3\naccelerometer_random_walk: 3.0000e-3\n"
    )

    folder = copy_example("datasets/EuRoC_MAV")
    result = tmp_path / "euroc.mcap"
    run(sys.executable, "convert-euroc-2-mcap.py", "--src", tmp_path, "--dst", result, cwd=folder)

    messages = read_messages(result)
    assert {topic: len(m) for topic, m in messages.items()} == {
        "/cam0/image_raw": count,
        "/cam1/image_raw": count,
        "/imu0": count * 10,
    }
    log_time, image = messages["/cam0/image_raw"][-1]
    assert log_time == start_time + (count - 1) * 50_000_000
    assert np.array_equal(np.array(image.data, np.uint8).reshape(480, 752), pictures[-1])
    imu = messages["/imu0"][0][1]
    assert imu.linear_acceleration.x == 9.1
    assert np.isclose(imu.angular_velocity_covariance[0], 1.6968e-04**2 * 200)
