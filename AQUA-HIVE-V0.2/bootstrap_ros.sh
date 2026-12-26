#!/usr/bin/env bash
set -e -o pipefail
export DEBIAN_FRONTEND=noninteractive
version=$(curl -fsSL --max-time 40 https://api.github.com/repos/ros-infrastructure/ros-apt-source/releases/latest |
    python3 -c 'import sys,json; print(json.load(sys.stdin)["tag_name"].lstrip("v"))')
temporary=$(mktemp --suffix=.deb)
curl -fsSL --max-time 60 \
    "https://github.com/ros-infrastructure/ros-apt-source/releases/download/$version/ros2-apt-source_$version.noble_all.deb" \
    -o "$temporary"
dpkg -i "$temporary"
apt-get -o Acquire::Retries=2 update
apt-get -o Acquire::Retries=2 install -y --no-install-recommends ros-jazzy-ros-base ros-jazzy-ros-gz paraview
dpkg-query -W ros-jazzy-ros-base ros-jazzy-ros-gz paraview
