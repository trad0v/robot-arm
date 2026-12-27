#!/usr/bin/env bash
set -eo pipefail
cd -- "$(dirname -- "$0")"
ftlc=0
export AUTOPLAY=1
opts=()
for arg in "$@"; do
    case "$arg" in
        --ftlc) ftlc=1 ;;
        --no-replay) export AUTOPLAY=0 ;;
        --software) opts+=(--software) ;;
        *) echo 'Usage: bash setup.sh [--ftlc] [--software] [--no-replay]'; exit 2 ;;
    esac
done
bash install.sh --check
if [[ "$EUID" == 0 ]]; then echo 'Use a regular Ubuntu account with sudo access.'; exit 2; fi
if [[ -z "${DISPLAY:-}${WAYLAND_DISPLAY:-}" ]]; then
    echo 'No graphical display detected. Use an Ubuntu desktop terminal or WSL 2 with WSLg.'
    exit 2
fi
for pkg in ros-jazzy-desktop ros-jazzy-rqt-image-view ros-jazzy-ros-gz ros-jazzy-rmw-zenoh-cpp ros-dev-tools gdb git build-essential python3-colcon-common-extensions curl; do
    if [[ "$(dpkg-query -W -f='${Status}' "$pkg" 2>/dev/null || true)" != 'install ok installed' ]]; then
        bash install.sh
        break
    fi
done
export ARM_TRACE=pick.txt
if (( ftlc )); then
    bash fast.sh
    export ARM_TRACE=local-pick.txt
fi
exec bash start.sh "${opts[@]}"
