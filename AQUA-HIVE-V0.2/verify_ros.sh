#!/usr/bin/env bash
source /opt/ros/jazzy/setup.bash
set -e -o pipefail
cd "$(dirname "$0")"
export ROS_DOMAIN_ID=84
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
python3 -B ros_controller.py > /tmp/aqua-ros-controller.log 2>&1 &
node=$!
trap 'kill "$node" 2>/dev/null || true; wait "$node" 2>/dev/null || true' EXIT
python3 -B - <<'PY'
import json
import time
import rclpy
from std_msgs.msg import String

rclpy.init()
node=rclpy.create_node("aqua_loopback_check")
samples=[]
node.create_subscription(String,"/aqua_hive/commands", lambda msg: samples.append(json.loads(msg.data)),8)
out=node.create_publisher(String,"/aqua_hive/tick",8)
start=time.monotonic()
packet={"time_s":0,"vessels":[{"id":0,"position_m":[14,17,0],"velocity_m_s":[0,0,0],
                            "yaw_rad":0,"yaw_rate_rad_s":0}],
        "observations":[{"id":5,"time_s":0,"position_m":[20,17,0],"sigma_m":.18}],
        "captures":[],"current_estimate_m_s":[.1,0,0]}
while not out.get_subscription_count() and time.monotonic()-start<12:
    rclpy.spin_once(node,timeout_sec=.2)
out.publish(String(data=json.dumps(packet)))
while not samples and time.monotonic()-start<15:
    rclpy.spin_once(node,timeout_sec=.2)
assert samples and samples[0]["commands"][0]["role"]=="isolate", samples
print("ROS 2 controller round trip passed.")
node.destroy_node()
rclpy.shutdown()
PY
