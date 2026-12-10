#!/usr/bin/env bash
set -Eeo pipefail
source /opt/ros/lyrical/setup.bash
source /app/install/setup.bash
mosquitto -c /etc/mosquitto/mosquitto.conf -v &
BROKER_PID=$!
PIDS=()
cleanup() {
  echo '[entrypoint] shutting down ROS nodes and MQTT broker'
  for pid in "${PIDS[@]:-}"; do kill -INT "$pid" 2>/dev/null || true; done
  kill -TERM "$BROKER_PID" 2>/dev/null || true
  for pid in "${PIDS[@]:-}" "$BROKER_PID"; do wait "$pid" 2>/dev/null || true; done
}
trap cleanup EXIT INT TERM
for _ in $(seq 1 30); do
  if (echo > /dev/tcp/127.0.0.1/1883) >/dev/null 2>&1; then break; fi
  sleep 0.2
done
ros2 run robot_state_publisher robot_state_publisher --ros-args -p robot_description:="$(cat /app/config/ur5e_minimal.urdf)" -r /joint_states:=/ur5e/joint_states & PIDS+=("$!")
ros2 run robotics_app gripper_iodd_node & PIDS+=("$!")
ros2 run robotics_app vision_publisher_node & PIDS+=("$!")
sleep 1
ros2 run robotics_app pick_place_node --ros-args -p miss_first_grasp:="${MISS_FIRST_GRASP:-false}" &
PICK_PLACE_PID=$!
PIDS+=("$PICK_PLACE_PID")

wait "$PICK_PLACE_PID"
