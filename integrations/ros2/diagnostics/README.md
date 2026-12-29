---
title: "ROS 2 Diagnostics Tutorial"
short_description: "Basic example of publishing and visualizing DiagnosticArray messages"
blog_post_url: https://foxglove.dev/blog/a-practical-guide-to-using-ros-diagnostics
---

# Diagnostics basic use

This folder contains three packages that publish a minimal example of `DiagnosticArray`, as seen in the example tutorial in [Foxglove's blog](https://foxglove.dev/blog/a-practical-guide-to-using-ros-diagnostics).

These packages only serve as a basic example to understand the fundamentals of diagnostic messages. For more advanced diagnostics, refer to the package [`diagnostic_updater`](http://wiki.ros.org/diagnostic_updater).

All three packages have the same functionality:

A `diagnostics_publisher` node that publishes a `DiagnosticArray` message with two `DiagnosticStatus` elements:
1. Element 1 contains diagnostic information about a supervised topic of type Int16
2. Element 2 contains diagnostic information about a counter inside the node

| Package | Run it with | Supervised topic |
| --- | --- | --- |
| `diagnostics` (C++, the code in the blog post) | `ros2 run diagnostics diagnostics_publisher` | `/topic` |
| `diagnostics_publisher_cpp` | `ros2 run diagnostics_publisher_cpp diagnostics_publisher` | `/supervised_topic` |
| `diagnostics_publisher_py` | `ros2 run diagnostics_publisher_py diagnostics_publisher_py` | `/supervised_topic` |
