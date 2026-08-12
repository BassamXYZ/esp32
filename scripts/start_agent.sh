#!/usr/bin/env bash
# =============================================================
#  start_agent.sh  —  Run on your LAPTOP (not the ESP32)
#
#  Bridges micro-ROS (ESP32 WiFi UDP) ↔ ROS2 Jazzy
#
#  Prerequisites (once):
#    sudo apt install ros-jazzy-micro-ros-agent
#
#  Usage:
#    chmod +x scripts/start_agent.sh
#    ./scripts/start_agent.sh
# =============================================================

source /opt/ros/jazzy/setup.bash

AGENT_PORT=8888

echo "========================================"
echo "  micro-ROS Agent — UDP port $AGENT_PORT"
echo "  Waiting for ESP32 to connect…"
echo "========================================"

ros2 run micro_ros_agent micro_ros_agent udp4 --port $AGENT_PORT -v4
