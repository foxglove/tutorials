"""Builds every ROS 1 example in one workspace and runs it."""

import math
import shutil
import socket
import struct
import subprocess
import sys
import time
from pathlib import Path

import pytest
import rosgraph
import rospy
import tf2_ros
from conftest import Command, example, run, wait_until
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Image, JointState, PointCloud2
from std_msgs.msg import String

from common import ROOT, copy_example

ROS1 = ROOT / "integrations/ros1"


@pytest.fixture(scope="session")
def workspace(tmp_path_factory):
    path = tmp_path_factory.mktemp("ros1_ws")
    for name in ("params", "launch", "transforms", "gazebo"):
        shutil.copytree(str(ROS1 / name), str(path / "src" / name))

    # The actions example only has the lines to add to a package, so add them to a new one.
    actions = path / "src/my_ros1_package"
    shutil.copytree(str(ROS1 / "actions"), str(actions))
    cmake = (actions / "CMakeLists.txt").read_text(encoding="utf-8")
    assert "# catkin_package()" in cmake
    (actions / "CMakeLists.txt").write_text(
        "cmake_minimum_required(VERSION 3.0.2)\nproject(my_ros1_package)\n"
        + cmake.replace("# catkin_package()", "catkin_package()")
    )
    depends = (actions / "package.xml").read_text(encoding="utf-8")
    (actions / "package.xml").write_text(
        '<package format="2"><name>my_ros1_package</name><version>0.0.0</version><description>Example</description>'
        '<maintainer email="test@example.com">Test</maintainer><license>MIT</license>'
        f"<buildtool_depend>catkin</buildtool_depend>{depends}</package>"
    )

    path.joinpath("build.log").write_text("")
    for package in ("params_pkg", "launch_pkg", "transforms", "fg_gazebo_example", "my_ros1_package"):
        # One workspace, built package by package, so that one broken example doesn't hide the others.
        build = f"catkin_make --only-pkg-with-deps {package} >> build.log 2>&1 && touch {package}.built"
        subprocess.run(["bash", "-c", build], cwd=str(path))
    return path


@pytest.fixture
def ros1(workspace, start):
    """Runs a ROS 1 command with the workspace sourced."""

    def ros1_command(*command, package, **options):
        if not (workspace / f"{package}.built").exists():
            log = (workspace / "build.log").read_text(encoding="utf-8", errors="replace")
            errors = [line for line in log.splitlines() if "rror" in line]
            pytest.fail(f"The package {package} doesn't build\n" + "\n".join(errors[:20]), False)
        script = f'source {workspace}/devel/setup.bash && exec "$0" "$@"'
        return start("bash", "-c", script, *command, **options)

    return ros1_command


@pytest.fixture(scope="session", autouse=True)
def master():
    roscore = Command(["roscore"])
    wait_until(rosgraph.is_master_online, "roscore")
    rospy.init_node("example_check", disable_signals=True)
    yield
    rospy.signal_shutdown("done")
    roscore.stop()


def wait_for_message(topic, message_type, timeout=60):
    try:
        return rospy.wait_for_message(topic, message_type, timeout)
    except rospy.ROSException as error:
        pytest.fail(str(error), False)


@example("integrations/ros1/params")
def test_params(ros1):
    for file, robot, speed in (("warehouseA.launch", "RobotA", "1.4"), ("warehouseB.launch", "RobotB", "5.6")):
        launch = ros1("roslaunch", "params_pkg", file, package="params_pkg")
        launch.wait_for(f"Hi! I'm '{robot}'", f"My max speed is {speed}", r"3\) ")
        rospy.set_param("/robot_node/max_speed", 2.5)
        launch.wait_for("My NEW max speed is 2.5")
        launch.stop()


@example("integrations/ros1/launch")
def test_launch(ros1):
    launch = ros1("roslaunch", "launch_pkg", "launch_example.launch", package="launch_pkg")
    launch.wait_for("Read value", "Received value -?[0-9]+, sending", "Moving motors", "Hi! I'm 'RobotA'")


@example("integrations/ros1/transforms")
def test_transforms(ros1):
    launch = ros1("roslaunch", "transforms", "tf_launch.launch", package="transforms")
    # Objects at (1, 1) and (2, 3) from the sensor, seen from the end of the arm, 2 m to the sensor's left
    launch.wait_for(r"x,y,z = 1\.0,-1\.0,0\.0", r"x,y,z = 2\.0,1\.0,0\.0")
    buffer = tf2_ros.Buffer()
    tf2_ros.TransformListener(buffer)
    publisher = rospy.Publisher("/cmd_vel", Twist, queue_size=10)
    arm = Twist()
    arm.linear.x, arm.linear.y = 1.0, 2.0

    def arm_moved():
        publisher.publish(arm)
        try:
            position = buffer.lookup_transform("base_link", "arm_end_link", rospy.Time()).transform.translation
        except tf2_ros.TransformException:
            return False
        return (position.x, position.y) == (2.0, 3.0)  # the arm's base is at (1, 1)

    wait_until(arm_moved, "arm_end_link to follow /cmd_vel")
    assert "process has died" not in launch.output, launch.output


@example("integrations/ros1/actions")
def test_actions(ros1):
    server = ros1("rosrun", "my_ros1_package", "countdown_server.py", package="my_ros1_package")
    client = ros1("rosrun", "my_ros1_package", "countdown_client.py", package="my_ros1_package")
    client.wait_for("Goal accepted", *(f"Received feedback: {i}\n" for i in range(10)), "Result: True")
    assert "Traceback" not in server.output + client.output, server.output + client.output


@example("integrations/ros1/rgba-point-cloud")
def test_rgba_point_cloud(tmp_path):
    """The colors have to be 0xAARRGGBB, or red and blue show swapped."""
    from mcap.reader import make_reader
    from mcap_ros1.decoder import DecoderFactory

    folder = copy_example("integrations/ros1/rgba-point-cloud")
    run(sys.executable, "example.py", str(tmp_path / "cloud.mcap"), cwd=str(folder))
    with open(str(tmp_path / "cloud.mcap"), "rb") as f:
        reader = make_reader(f, decoder_factories=[DecoderFactory()])
        clouds = [m.decoded_message for m in reader.iter_decoded_messages()]
    assert len(clouds) == 600
    for i in (0, 150, 599):
        blue = int((0.5 + 0.5 * math.sin(clouds[i].header.stamp.to_sec())) * 255)
        for x, y, _, rgba in struct.iter_unpack("<fffI", clouds[i].data):
            assert rgba & 0xFF == blue
            assert abs((rgba >> 16 & 0xFF) - (0.5 + x / 40) * 255) <= 1
            assert rgba >> 8 & 0xFF == int(y / 20 * 255)


@example("integrations/ros1/rosbridge")
def test_rosbridge(start):
    server = start("roslaunch", "rosbridge_server", "rosbridge_websocket.launch")

    def port_is_open():
        with socket.socket() as connection:
            return connection.connect_ex(("127.0.0.1", 9090)) == 0

    wait_until(port_is_open, "rosbridge on port 9090")
    page = start("node", Path(__file__).parent / "rosbridge_page.js", ROS1 / "rosbridge/index.html")
    page.wait_for("status: successful")
    publisher = rospy.Publisher("/my_topic", String, queue_size=10)

    def received():
        publisher.publish("Hello!")
        return "messages: Hello!" in page.output

    wait_until(received, "the message on the page")
    server.stop()
    page.wait_for("status: closed")


def arm_position():
    state = wait_for_message("/joint_states", JointState)
    joints = ["shoulder_pan", "shoulder_lift", "elbow", "wrist_1", "wrist_2", "wrist_3"]
    order = [state.name.index(f"{joint}_joint") for joint in joints]
    return [state.position[i] for i in order]


def is_close(position, other, tolerance):
    return max(abs(a - b) for a, b in zip(position, other)) < tolerance


def arm_holds_still():
    before = arm_position()
    time.sleep(2)
    return is_close(before, arm_position(), 0.01)


@example("integrations/ros1/gazebo")
def test_gazebo(ros1, start):
    """Starts the simulation on a virtual display, reads both cameras and moves the arm."""
    start("Xvfb", ":99", "-screen", "0", "1280x1024x24")
    display = {"DISPLAY": ":99", "LIBGL_ALWAYS_SOFTWARE": "1"}
    package = "fg_gazebo_example"
    last_pose = [1.458, -0.720, 0.531, -1.635, -1.559, -0.043]  # in move_viewpoints.py

    # Sometimes the arm falls over while the simulation starts, and MoveIt can't plan from the ground. Start again then.
    for _ in range(3):
        launch = ros1("roslaunch", package, "simulation.launch", package=package, env=display)
        launch.wait_for("You can start planning now", timeout=240)
        wait_for_message("/static_camera/image_raw", Image, 120)
        assert wait_for_message("/camera/depth/points", PointCloud2, 120).width == 640
        wait_until(arm_holds_still, "the arm to hold still", 120)

        move = ros1("rosrun", package, "move_viewpoints.py", package=package)
        wait_until(lambda: move.process.poll() is not None, "move_viewpoints.py to finish", 240)
        assert "Traceback" not in move.output, move.output
        position = arm_position()
        if is_close(position, last_pose, 0.05):
            return
        print(f"The arm stopped at {position}, starting again\n{move.output}")
        launch.stop()
    pytest.fail(f"The arm doesn't reach the last pose of move_viewpoints.py, it stopped at {position}", False)
