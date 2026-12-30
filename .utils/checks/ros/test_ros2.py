"""Builds every ROS 2 example in one workspace and runs it."""

import itertools
import os
import re
import shutil
import socket
import time
import warnings
from pathlib import Path

import pytest
import rclpy
from builtin_interfaces.msg import Time as TimeMessage
from conftest import example, run_until_it_works, wait_until
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import PoseStamped, Twist
from lifecycle_msgs.srv import ChangeState
from rclpy.qos import DurabilityPolicy, QoSProfile
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import Int16, String
from tf2_ros import Buffer, TransformException, TransformListener

from common import ROOT, copy_example

ROS2 = ROOT / "integrations/ros2"
CONFIGURE, ACTIVATE, DEACTIVATE, SHUTDOWN = 1, 3, 4, 6  # lifecycle_msgs/msg/Transition


@pytest.fixture(scope="session")
def workspace(tmp_path_factory):
    """Builds all packages, so a new one is covered as soon as it's added."""
    path = tmp_path_factory.mktemp("ros2_ws")
    packages = [p.parent for p in ROS2.rglob("package.xml") if "<package" in p.read_text(encoding="utf-8")]
    packages = [p for p in packages if p.name != "string_length_node"]  # Rust, see rust.sh
    packages.append(ROOT / "datasets/EuRoC_MAV/ros2_ws/src/euroc_slam")
    for package in packages:
        shutil.copytree(package, path / "src" / package.relative_to(ROOT), dirs_exist_ok=True)

    # The actions example only has the lines to add to a package, so add them to a new one.
    actions = path / "src/my_ros2_package"
    shutil.copytree(ROS2 / "actions", actions)
    cmake = (actions / "CMakeLists.txt").read_text(encoding="utf-8")
    (actions / "CMakeLists.txt").write_text(
        "cmake_minimum_required(VERSION 3.8)\nproject(my_ros2_package)\nfind_package(ament_cmake REQUIRED)\n"
        f"{cmake}\nament_package()\n"
    )
    depends = (actions / "package.xml").read_text(encoding="utf-8")
    (actions / "package.xml").write_text(
        '<package format="3"><name>my_ros2_package</name><version>0.0.0</version><description>Example</description>'
        '<maintainer email="test@example.com">Test</maintainer><license>MIT</license>'
        f"<buildtool_depend>ament_cmake</buildtool_depend>{depends}"
        "<export><build_type>ament_cmake</build_type></export></package>"
    )

    command = "colcon build --continue-on-error --event-handlers console_direct+ --cmake-args -DBUILD_TESTING=OFF"
    os.system(f"cd {path} && {command} > build.log 2>&1")
    return path


@pytest.fixture
def ros2(workspace, start):
    """Runs `ros2` with the workspace sourced."""

    def ros2_command(*arguments, package, command="ros2", **options):
        if not (workspace / "install" / package).exists() or f"Failed   <<< {package}" in build_log(workspace):
            errors = [line for line in build_log(workspace).splitlines() if re.search(r"rror", line)]
            pytest.fail(f"The package {package} doesn't build\n" + "\n".join(errors[:20]), False)
        script = f'source {workspace}/install/setup.bash && exec "$0" "$@"'
        return start("bash", "-c", script, command, *arguments, **options)

    return ros2_command


def build_log(workspace):
    return (workspace / "build.log").read_text(encoding="utf-8", errors="replace")


@pytest.fixture(scope="session", autouse=True)
def ros():
    rclpy.init()
    yield
    rclpy.try_shutdown()


@pytest.fixture
def node():
    node = rclpy.create_node("example_check")
    yield node
    node.destroy_node()


def spin_until(node, condition, what, timeout=60):
    def check():
        rclpy.spin_once(node, timeout_sec=0.1)
        return condition()

    return wait_until(check, what, timeout)


def change_state(node, name, transition, timeout=60):
    client = node.create_client(ChangeState, f"/{name}/change_state")
    assert client.wait_for_service(timeout), f"/{name}/change_state never showed up"
    request = ChangeState.Request()
    request.transition.id = transition
    future = client.call_async(request)
    spin_until(node, future.done, f"an answer from /{name}/change_state", timeout)
    return future.result().success


def port_is_open(port):
    with socket.socket() as connection:
        return connection.connect_ex(("127.0.0.1", port)) == 0


@pytest.fixture
def foxglove_app(tmp_path, monkeypatch):
    """Stands in for the desktop app, which the launch files also start."""
    app = tmp_path / "foxglove-studio"
    app.write_text("#!/bin/sh\nexec sleep 1000\n")
    app.chmod(0o755)
    monkeypatch.setenv("PATH", f"{tmp_path}:{os.environ['PATH']}")


@example("integrations/ros2")
def test_every_package_builds(workspace):
    failed = re.findall(r"^Failed\s+<<< (\S+)", build_log(workspace), re.M)
    if failed:
        pytest.fail(f"These packages don't build: {', '.join(failed)}\n{build_log(workspace)[-6000:]}", False)


@example("integrations/ros2/params")
def test_params(workspace, ros2):
    for file, robot, speed in (("warehouseA.yaml", "RobotA", "1.4"), ("warehouseB.yaml", "RobotB", "5.6")):
        params = ROS2 / "params/params" / file
        robot_node = ros2(
            "run", "params_pkg", "robot_node", "--ros-args", "--params-file", params, package="params_pkg"
        )
        robot_node.wait_for(f"Hi! I'm '{robot}'", f"My max speed is {speed}", r"3\) ")
        run_until_it_works("ros2", "param", "set", "/robot_node", "max_speed", "2.5")
        robot_node.wait_for("My NEW max speed is 2.5")
        robot_node.stop()


@example("integrations/ros2/launch")
def test_launch(ros2, node, foxglove_app):
    launch = ros2("launch", "launch_pkg", "launch_example.launch.py", package="launch_pkg")
    # Launch sends the output of these nodes to its log files, so ask the running nodes instead.
    expected = {"/sense_think_act/compute_node", "/sense_think_act/sensor_node", "/sense_think_act/motor_node"}
    expected |= {"/core/robot_node", "/foxglove_bridge"}
    wait_until(
        lambda: expected <= set(run_until_it_works("ros2", "node", "list").split()), f"the nodes {sorted(expected)}"
    )
    assert "RobotA" in run_until_it_works("ros2", "param", "get", "/core/robot_node", "robot_name")
    speeds = []
    node.create_subscription(Twist, "/sense_think_act/cmd_vel", speeds.append, 10)
    spin_until(node, lambda: speeds, "a speed from compute_node")
    wait_until(lambda: port_is_open(8765), "Foxglove Bridge on port 8765")
    assert "process has died" not in launch.output, launch.output


@example("integrations/ros2/transforms")
def test_transforms(ros2, node, foxglove_app):
    launch = ros2("launch", "transforms", "tf_launch.launch.py", package="transforms")
    buffer = Buffer()
    TransformListener(buffer, node)
    publisher = node.create_publisher(Twist, "/cmd_vel", 10)
    arm = Twist()
    arm.linear.x, arm.linear.y = 1.0, 2.0

    def arm_moved():
        publisher.publish(arm)
        try:
            position = buffer.lookup_transform("base_link", "arm_end_link", rclpy.time.Time()).transform.translation
        except TransformException:
            return False
        return (position.x, position.y) == (2.0, 3.0)  # the arm's base is at (1, 1)

    spin_until(node, arm_moved, "arm_end_link to follow /cmd_vel")
    poses = []
    node.create_subscription(PoseStamped, "/detected_object", poses.append, 10)
    spin_until(node, lambda: poses, "a pose on /detected_object")
    assert "process has died" not in launch.output, launch.output


@example("integrations/ros2/transforms")
def test_transforms_listener(ros2):
    """The listener's log doesn't show in the launch output, so run it on its own."""
    for frame, y in (("arm_base_link", "1"), ("sensor_link", "-1")):
        link = ["--x", "1", "--y", y, "--frame-id", "base_link", "--child-frame-id", frame]
        ros2("run", "tf2_ros", "static_transform_publisher", *link, package="transforms")
    ros2("run", "transforms", "tf_broadcaster", package="transforms")
    ros2("run", "transforms", "sensor_node", package="transforms")
    listener = ros2("run", "transforms", "tf_listener", package="transforms")
    # Objects at (1, 1) and (2, 3) from the sensor, seen from the end of the arm, 2 m to the sensor's left
    listener.wait_for(r"x,y,z = 1\.0,-1\.0,0\.0", r"x,y,z = 2\.0,1\.0,0\.0")


@pytest.mark.parametrize(
    "package",
    [
        pytest.param("lifecycle", marks=example("integrations/ros2/lifecycle")),
        pytest.param("lifecycle_py", marks=example("integrations/ros2/lifecycle_py")),
    ],
)
def test_lifecycle(ros2, node, package):
    lifecycle_node = ros2("run", package, "lifecycle_node", package=package)
    steps = (CONFIGURE, "configure"), (ACTIVATE, "activate"), (DEACTIVATE, "deactivate"), (SHUTDOWN, "shutdown")
    for transition, name in steps:
        assert change_state(node, "lifecycle_node", transition), f"The node refused to {name}"
        lifecycle_node.wait_for(f"Transitioning to '{name}'")


@pytest.mark.parametrize(
    "package, executable, topic",
    [
        pytest.param(package, executable, topic, marks=example(f"integrations/ros2/{folder}"), id=folder)
        for folder, package, executable, topic in (
            ("diagnostics/diagnostics", "diagnostics", "diagnostics_publisher", "/topic"),
            (
                "diagnostics/diagnostics_publisher_cpp",
                "diagnostics_publisher_cpp",
                "diagnostics_publisher",
                "/supervised_topic",
            ),
            (
                "diagnostics/diagnostics_publisher_py",
                "diagnostics_publisher_py",
                "diagnostics_publisher_py",
                "/supervised_topic",
            ),
            ("diagnostics_py", "diagnostics_py", "diagnostics_publisher_py", "/topic"),
        )
    ],
)
def test_diagnostics(ros2, node, package, executable, topic):
    ros2("run", package, executable, package=package)
    levels, self_levels = [], []

    def read(message):
        status = {s.name: s.level[0] for s in message.status}
        levels.append(status.get("Int16 Topic Status"))
        self_levels.append(status.get("Self Status"))

    node.create_subscription(DiagnosticArray, "/diagnostics", read, 10)
    publisher = node.create_publisher(Int16, topic, 10)
    ok, warn, error, stale = range(4)

    spin_until(node, lambda: levels and levels[-1] == stale, "STALE before the first message")
    for value, level in ((500, ok), (1200, warn), (2000, error)):

        def reported():
            publisher.publish(Int16(data=value))
            return levels[-1] == level

        spin_until(node, reported, f"level {level} for the value {value}")
    spin_until(node, lambda: levels[-1] == stale, "STALE after the last message")
    spin_until(node, lambda: {ok, warn, error} <= set(self_levels), "all three levels of the counter")


@example("integrations/ros2/actions")
def test_actions(ros2):
    server = ros2(ROS2 / "actions/countdown_server.py", package="my_ros2_package", command="python3")
    client = ros2(ROS2 / "actions/countdown_client.py", package="my_ros2_package", command="python3")
    client.wait_for(r"Goal accepted", *(f"Received feedback: {i}\n" for i in range(10)), r"Result: True")
    assert "Traceback" not in server.output + client.output, server.output + client.output


@example("integrations/ros2/nav2/pose_republisher")
def test_pose_republisher(ros2, node):
    ros2("run", "pose_republisher", "pose_sim_republish", package="pose_republisher")
    goals = []
    node.create_subscription(PoseStamped, "/goal_pose", goals.append, 10)
    publisher = node.create_publisher(PoseStamped, "/input_pose", 10)
    pose = PoseStamped()
    pose.header.frame_id, pose.pose.position.x = "map", 1.5

    def republished():
        publisher.publish(pose)
        return goals

    goal = spin_until(node, republished, "a pose on /goal_pose")[0]
    assert (goal.header.frame_id, goal.pose.position.x) == ("map", 1.5)
    assert goal.header.stamp != TimeMessage(), "The republished pose has no time"


NAV2_PARAMS = "nav2_params.yaml" if os.environ["ROS_DISTRO"] == "humble" else "nav2_params_jazzy.yaml"
NAV2_SERVERS = [
    ("nav2_amcl", "amcl"),
    ("nav2_behaviors", "behavior_server"),
    ("nav2_bt_navigator", "bt_navigator"),
    ("nav2_controller", "controller_server"),
    ("nav2_planner", "planner_server"),
    ("nav2_smoother", "smoother_server"),
    ("nav2_velocity_smoother", "velocity_smoother"),
    ("nav2_waypoint_follower", "waypoint_follower"),
]
if NAV2_PARAMS == "nav2_params_jazzy.yaml":
    NAV2_SERVERS += [("nav2_collision_monitor", "collision_monitor"), ("opennav_docking", "docking_server")]


@example("integrations/ros2/nav2")
@pytest.mark.parametrize("package, server", NAV2_SERVERS)
def test_nav2_params(start, node, package, server):
    """Nav2 loads its plugins from the example's settings when a server is configured."""
    executable = "opennav_docking" if server == "docking_server" else server
    command = start("ros2", "run", package, executable, "--ros-args", "--params-file", ROS2 / "nav2" / NAV2_PARAMS)
    if not change_state(node, server, CONFIGURE):
        time.sleep(1)
        pytest.fail(f"{server} doesn't accept {NAV2_PARAMS}\n{command.output[-6000:]}", False)


@example("integrations/ros2/rosbridge")
def test_rosbridge(start, node):
    server = start("ros2", "launch", "rosbridge_server", "rosbridge_websocket_launch.xml")
    wait_until(lambda: port_is_open(9090), "rosbridge on port 9090")
    page = start("node", Path(__file__).parent / "rosbridge_page.js", ROS2 / "rosbridge/index.html")
    page.wait_for("status: successful")
    publisher = node.create_publisher(String, "/my_topic", 10)

    def received():
        publisher.publish(String(data="Hello!"))
        return "messages: Hello!" in page.output

    spin_until(node, received, "the message on the page")
    server.stop()
    page.wait_for("status: closed")


@example("datasets/EuRoC_MAV/ros2_ws")
def test_euroc_slam(ros2, node):
    launch = ros2(
        "launch", "euroc_slam", "firefly.launch.py", package="euroc_slam", env={"QT_QPA_PLATFORM": "offscreen"}
    )
    buffer, joints = Buffer(), []
    TransformListener(buffer, node)
    node.create_subscription(JointState, "/joint_states", joints.append, 10)

    # The nodes follow the clock of the recording, which `ros2 bag play --clock` publishes in the README
    clock = node.create_publisher(Clock, "/clock", 10)
    recorded_time = itertools.count(1_403_636_579_000_000_000, 50_000_000)

    def drone_is_there():
        now = rclpy.time.Time(nanoseconds=next(recorded_time))
        clock.publish(Clock(clock=now.to_msg()))
        return joints and buffer.can_transform("base_link", "firefly_rotor_0", rclpy.time.Time())

    spin_until(node, drone_is_there, "the drone's spinning rotors on /joint_states and /tf")
    time.sleep(5)
    for died in re.findall(r"\[([^\[\]]+)-\d+\]: process has died", launch.output):
        # On Lyrical, static_transform_publisher no longer takes the arguments that rtabmap_examples gives it
        if died == "static_transform_publisher" and os.environ["ROS_DISTRO"] == "lyrical":
            warnings.warn(f"{died} has died, which the launch file of rtabmap_examples starts", stacklevel=1)
        else:
            pytest.fail(f"{died} has died\n{launch.output}", False)


@example("datasets/1x_eve")
def test_1x_eve_robot(start, node):
    """Loads the robot with the command from the README."""
    folder = copy_example("datasets/1x_eve")
    readme = (folder / "README.md").read_text(encoding="utf-8")
    command = re.search(r"`(ros2 run robot_state_publisher .*)`", readme).group(1)
    publisher = start("bash", "-c", f"exec {command}", cwd=folder)
    robots = []
    latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
    node.create_subscription(String, "/robot_description", robots.append, latched)
    spin_until(node, lambda: robots, "the robot on /robot_description")
    assert publisher.process.poll() is None, publisher.output
