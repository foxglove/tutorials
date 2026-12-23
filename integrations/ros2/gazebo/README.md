---
title: "ROS 2 Gazebo Simulation Demo"
short_description: "Code reference for a ROS 2 + Gazebo Sim simulation, runnable headless in Docker with Foxglove as the UI"
---

# ROS 2 Gazebo simulation demo

A simulated robot arm in [Gazebo Sim](https://gazebosim.org/), with a depth camera on its wrist and a fixed RGB
camera watching the scene, visualized and driven from [Foxglove](https://foxglove.dev/). The arm sits on a table
inside a warehouse and looks at a Foxglove-branded box.

This example runs Gazebo in **headless** mode to make it more portable and work seamlessly in Docker. We are running
`foxglove_bridge` to visualize the simulation world in Foxglove.

The fastest way to try it is [with Docker](#running-in-docker), which needs no ROS or Gazebo on your machine.

## What's in this folder

- `fg_gazebo_example/`: the ROS 2 package
  - `launch/`: `simulation.launch.py` starts everything, `view_robot.launch.py` previews the arm in RViz
  - `urdf/`, `worlds/`, `meshes/`, `models/`: the arm, the cameras, the box and the warehouse
  - `config/`: the Gazebo to ROS 2 topic bridge and the [Foxglove layout](fg_gazebo_example/config/Gazebo_Tutorial.json)
  - `fg_gazebo_example/`: the `teleop_arm_bridge` and `move_viewpoints` nodes
- `docker/`, `docker-compose.yml`, `.env.example`: the container setup

Each joint of the arm is driven by Gazebo's `JointPositionController` plugin, commanded over a topic. The cameras are
native Gazebo sensors, and [`ros_gz_bridge`](https://github.com/gazebosim/ros_gz) passes their data to ROS 2 topics.

## Running in Docker

Gazebo runs server-only (`-s`) with `--headless-rendering`, using Mesa's software (`llvmpipe`) OpenGL renderer
instead of a GPU. The image also builds natively on `arm64`, so Apple Silicon Macs need no emulation.

1. Clone this repository and start the container from this folder:

   ```sh
   git clone https://github.com/foxglove/tutorials.git
   cd tutorials/integrations/ros2/gazebo
   docker compose up --build
   ```

2. Open the [Foxglove desktop app](https://foxglove.dev/download), choose **Open connection** -> **Foxglove WebSocket**,
   and connect to `ws://localhost:8765`.
3. Load the included layout ([`Gazebo_Tutorial.json`](fg_gazebo_example/config/Gazebo_Tutorial.json)): go to the
   **Layouts** sidebar -> **Import from file** and select that file. It sets up a 3D panel (TF, the robot, box and room
   models, and the `/wrist_camera/points` point cloud), an Image panel for each camera, a Raw Messages panel for
   `/joint_states`, and two Teleop panels for jogging the arm.
4. Move the arm with the Teleop panels. [Moving the arm](#moving-the-arm) covers the other ways. For those, open a
   second shell in the running container and source the workspace:

   ```sh
   docker compose exec gazebo bash
   source /ros2_ws/install/setup.bash
   ```

Software rendering is noticeably slower than a GPU, so expect the camera topics to publish at a low framerate.

## Running without Docker

You'll need a [ROS 2 Jazzy](https://docs.ros.org/en/jazzy/Installation.html) installation with
[Gazebo Harmonic / `ros_gz`](https://gazebosim.org/docs/harmonic/ros_installation).

1. Create a [colcon workspace](https://docs.ros.org/en/jazzy/Tutorials/Beginner-Client-Libraries/Colcon-Tutorial.html)
   and copy only the `fg_gazebo_example` package into its `src` folder, rather than this whole repository:

   ```sh
   git clone https://github.com/foxglove/tutorials.git
   mkdir -p ~/gazebo_ws/src
   cp -r tutorials/integrations/ros2/gazebo/fg_gazebo_example ~/gazebo_ws/src/
   ```

2. Install the dependencies, build, and source the workspace:

   ```sh
   cd ~/gazebo_ws
   rosdep install --from-paths src --ignore-src -r -y
   colcon build --packages-select fg_gazebo_example
   source install/setup.bash
   ```

3. Start the simulation, then connect Foxglove as in the Docker steps above:

   ```sh
   ros2 launch fg_gazebo_example simulation.launch.py
   ```

To preview just the arm's URDF in RViz without Gazebo (requires a display):

```sh
ros2 launch fg_gazebo_example view_robot.launch.py
```

## Moving the arm

There are three ways, from easiest (inside Foxglove, no terminal) to most direct:

**1. Jog it with a Teleop panel.** The included layout has two Teleop panels wired up: "Shoulder" (up/down = shoulder
tilt, left/right = shoulder pan) and "Wrist" (up/down = wrist tilt). Holding a button publishes `geometry_msgs/Twist` to
`/foxglove_arm/teleop/shoulder` or `/foxglove_arm/teleop/wrist`. The `teleop_arm_bridge` node, launched automatically by
`simulation.launch.py`, converts that into a joint-angle target on the matching `cmd_pos` topic, clamped to the joint's
limits, and stops when you release the button. The node is needed because the Teleop panel publishes Twist messages,
while each joint expects an absolute `std_msgs/Float64` angle.

At the rest pose the box sits just below the wrist camera's view. Hold up on the "Wrist" panel for about half a second
to bring it into frame.

**2. Sweep through a few preset viewpoints** that keep the box in the wrist camera's view:

```sh
ros2 run fg_gazebo_example move_viewpoints
```

**3. Command a single joint directly** to an exact angle. Each joint has its own `cmd_pos` topic
(`std_msgs/msg/Float64`, radians):

```sh
ros2 topic pub --once /foxglove_arm/shoulder_pan_joint/cmd_pos std_msgs/msg/Float64 "{data: 0.8}"    # yaw, limit ±3.14
ros2 topic pub --once /foxglove_arm/shoulder_tilt_joint/cmd_pos std_msgs/msg/Float64 "{data: -0.5}"  # pitch, limit ±1.57
ros2 topic pub --once /foxglove_arm/wrist_tilt_joint/cmd_pos std_msgs/msg/Float64 "{data: 0.3}"      # pitch, limit ±1.9
```

You can also do this from a Foxglove **Publish** panel with type `std_msgs/msg/Float64`. It isn't in the included
layout, but is easy to add.

Use one of these at a time per joint. They all write to the same `cmd_pos` topics and will fight each other if run
together. `teleop_arm_bridge` keeps its own joint targets, so the first jog after using another method moves the arm
back towards the last position you jogged it to.

## Remote access

Instead of connecting to `ws://localhost:8765`, you can use
[Foxglove Remote Access](https://docs.foxglove.dev/docs/fleet/remote-access) to open the simulation from the **Devices**
page at [app.foxglove.dev](https://app.foxglove.dev/~/devices). There is no port forwarding, and it works even if the
container is on a network you can't reach directly. Remote Access is available on the
[Pro and Enterprise plans](https://foxglove.dev/pricing).

1. On the [Devices page](https://app.foxglove.dev/~/devices), create a device and a
   [device token](https://docs.foxglove.dev/docs/fleet/device-tokens) for it.
2. Copy [`.env.example`](.env.example) to `.env` and fill in the token (`.env` is gitignored), or export it in the shell
   you run `docker compose` from:

   ```sh
   export FOXGLOVE_DEVICE_TOKEN=fox_dt-...
   docker compose up --build
   ```

   `simulation.launch.py` turns remote access on when `FOXGLOVE_DEVICE_TOKEN` is set, so there's no separate flag to pass.
3. The device should appear as online on the Devices page shortly after the container starts. Open it from there.

The local `ws://localhost:8765` connection keeps working whether or not remote access is enabled.

## Troubleshooting

- **No image on the camera topics / black frames:** confirm the `Sensors` system plugin loaded with
  `render_engine: ogre2` (see `fg_gazebo_example/worlds/foxglove_demo.sdf`) and that `LIBGL_ALWAYS_SOFTWARE=1` is set (it's baked
  into the image and set again in `docker-compose.yml`).
- **`/joint_states` is empty, or `/foxglove_arm/<joint>/cmd_pos` doesn't move the arm:** Gazebo Sim's model/world
  topic-scoping determines the exact gz-transport topic names for the `JointPositionController` and
  `JointStatePublisher` plugins in `fg_gazebo_example/urdf/robot.xacro`. Run `gz topic -l` inside the container while the sim is
  running (`docker compose exec gazebo /entrypoint.sh gz topic -l`) and update `fg_gazebo_example/config/gazebo_bridge.yaml` if the names differ
  from what's there.
- **`/wrist_camera/points` looks rotated relative to the wrist images:** Gazebo publishes the point cloud in the camera's
  body frame (+X forward), so `gazebo_bridge.yaml` stamps it with `wrist_camera_link`. The wrist images and camera info
  stay on `wrist_camera_optical_frame`. Check that the `frame_id` override is still there.
- **Slow first `docker compose up`:** the image installs Gazebo Harmonic and builds the workspace on first build;
  subsequent builds/starts are much faster.

## Credits

The warehouse building is the `workcell` model from
[`warehouse_simulation_toolkit`](https://github.com/wh200720041/warehouse_simulation_toolkit), BSD-3 licensed. See
[`LICENSE`](fg_gazebo_example/models/workcell/LICENSE).
