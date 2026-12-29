from launch import LaunchDescription
from launch.actions import ExecuteProcess
from launch_ros.actions import Node

def generate_launch_description():
  arm_frame_publisher = Node(
    package="tf2_ros",
    executable="static_transform_publisher",
    arguments=["--x", "1", "--y", "1", "--frame-id", "base_link", "--child-frame-id", "arm_base_link"]
  )
  
  sensor_frame_publisher = Node(
    package="tf2_ros",
    executable="static_transform_publisher",
    arguments=["--x", "1", "--y", "-1", "--frame-id", "base_link", "--child-frame-id", "sensor_link"]
  )
  
  tf_broadcaster = Node(
    package="transforms",
    executable="tf_broadcaster"
  )
  
  tf_listener = Node(
    package="transforms",
    executable="tf_listener"
  )
  
  sensor_node = Node(
    package="transforms",
    executable="sensor_node"
  )

  foxglove_bridge_node = Node(
    package="foxglove_bridge",
    executable="foxglove_bridge"
  )

  # Launch Foxglove Studio to monitor data
  foxglove_studio = ExecuteProcess(cmd=["foxglove-studio"])

  # Add the nodes and the process to the LaunchDescription list
  ld = [arm_frame_publisher,
        sensor_frame_publisher,
        tf_broadcaster,
        tf_listener,
        sensor_node,
        foxglove_studio,
        foxglove_bridge_node]

  return LaunchDescription(ld)
