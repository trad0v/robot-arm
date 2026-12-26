#!/bin/bash
# Get Pico-ROS with its bundled zenoh-pico and Micro-CDR at the tested versions, and apply changes.patch.
# It never deletes anything: if a download was interrupted, remove third_party/pico-ros yourself and run it again.
set -e
cd "$(dirname "$0")"
if [ -e pico-ros/.patched ]; then echo "third_party/pico-ros is ready"; exit 0; fi
if [ -e pico-ros ]; then echo "third_party/pico-ros exists but is incomplete: remove it, then run this again"; exit 1; fi
git clone -q https://github.com/Pico-ROS/Pico-ROS-software pico-ros
cd pico-ros
git checkout -q 3519af8cae16d1289c3ff6e796dbb03f80d9531c
git submodule -q update --init thirdparty/zenoh-pico thirdparty/Micro-CDR
patch -s -p1 < ../changes.patch
touch .patched
echo "third_party/pico-ros is ready"
