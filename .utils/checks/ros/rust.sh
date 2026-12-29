#!/bin/bash
# Builds the Rust example's Docker image and sends a text to its node.
set -euo pipefail
cd "$(dirname "$0")/../../../integrations/ros2/rust"

docker build -t rust-example .
docker run -i --rm rust-example bash -s <<'IN_CONTAINER'
set -eo pipefail
ros2 run string_length_node string_length_node &
timeout 60 ros2 topic pub --rate 2 /string_topic std_msgs/msg/String "{data: Foxglove}" > /dev/null &
answer=$(timeout 60 ros2 topic echo --once /string_length std_msgs/msg/UInt8)
echo "$answer"
[ "$(head -1 <<< "$answer")" = "data: 8" ]
IN_CONTAINER
