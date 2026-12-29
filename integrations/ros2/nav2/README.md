---
title: "ROS 2 Nav2 Tutorial"
short_description: "Tutorial files for Navigation 2 with Foxglove"
blog_post_url: "https://foxglove.dev/blog/autonomous-robot-navigation-and-nav2-the-first-steps"
---

# Nav2 Tutorial

This folder contains the files used in the Navigation 2 tutorial. Check it out on [our blog](https://foxglove.dev/blog/autonomous-robot-navigation-and-nav2-the-first-steps)

Nav2's settings changed after ROS 2 Humble, so pick the file for your release:

| ROS 2 release | Settings |
| --- | --- |
| Humble | `nav2_params.yaml` |
| Jazzy, Kilted and Lyrical | `nav2_params_jazzy.yaml` |

With the Humble file, Nav2 stops with "Failed to create behavior spin" on Jazzy and newer.

## ROS 2 Lyrical

On Lyrical, `navigation_launch.py` no longer activates the Nav2 nodes that it starts. Use `bringup_launch.py` in place of the post's `slam_toolbox` and `navigation_launch.py` commands. It starts both:

```bash
ros2 launch nav2_bringup bringup_launch.py slam:=True use_keepout_zones:=False use_speed_zones:=False params_file:=/path/to/nav2_params_jazzy.yaml use_sim_time:=true
```

Nav2 on Lyrical also has no `/received_global_plan` topic, so the layout's 3D panel doesn't draw the planned path in green. Turn on `/plan` there instead, and set its type to "Line".
