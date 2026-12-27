#!/bin/bash
# Get Pico-ROS with its bundled zenoh-pico and Micro-CDR at the tested versions, and apply changes.patch.
# It never deletes anything: if a download was interrupted, remove third_party/pico-ros yourself and run it again.
# With --check it only says whether the right library is there. make asks that on every build.
set -e
cd "$(dirname "$0")"
commit=3519af8cae16d1289c3ff6e796dbb03f80d9531c
want="$commit $(sha256sum < changes.patch)"                     # kept in pico-ros/.patched, to notice when either changes
if [ "$(cat pico-ros/.patched 2>/dev/null)" = "$want" ]; then [ "$1" = --check ] || echo "third_party/pico-ros is ready"; exit 0; fi
if [ -e pico-ros ]; then echo "third_party/pico-ros is incomplete or not the version that belongs to this commit: remove it, then run make fetch"; exit 1; fi
if [ "$1" = --check ]; then echo "third_party/pico-ros is missing: run make fetch"; exit 1; fi
git clone -q https://github.com/Pico-ROS/Pico-ROS-software pico-ros
cd pico-ros
git checkout -q "$commit"
git submodule -q update --init thirdparty/zenoh-pico thirdparty/Micro-CDR
patch -s -p1 < ../changes.patch
echo "$want" > .patched
echo "third_party/pico-ros is ready"
