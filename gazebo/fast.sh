#!/usr/bin/env bash
# Standalone host builds only. Leave ROS packages and Cortex-M toolchains alone.
set -eo pipefail
cd -- "$(dirname -- "$0")"
compiler=ftlc
debug=0
compare=0
root="$(cd .. && pwd)"
while (( $# )); do
    case "$1" in
        --gcc) compiler=gcc ;;
        --debug) debug=1 ;;
        --compare) compare=1 ;;
        --source) shift; root="$(cd -- "${1:?Give the path to your robot-arm checkout}" && pwd)" ;;
        *) echo 'Usage: bash fast.sh [--gcc | --compare] [--source ~/robot-arm] [--debug]' >&2; exit 2 ;;
    esac
    shift
done
base="${XDG_CACHE_HOME:-$HOME/.cache}/arm-bench"
mkdir -p "$base"
if [[ "$compiler" == ftlc || "$compare" == 1 ]]; then
    case "$(uname -sm)" in
        'Linux x86_64') arch=x64; sha=e25c9f0607bf5edcc5347b7ca9f64c051edff881c563bbd8755e0c52fa835160 ;;
        'Linux aarch64') arch=a64; sha=9f1d27e10098e6102e7d95e558757ff539cafafaebcb38f3e1cb0483f84a1eec ;;
        *) echo 'Use bash fast.sh --gcc on this system.' >&2; exit 2 ;;
    esac
    ftlc="$base/ftlc-0.4.25-$arch"
    if [[ ! -f "$ftlc" ]]; then
        echo "Downloading FTLC 0.4.25 for $arch Linux into $base"
        file=$(mktemp "$base/download.XXXXXX")
        trap 'rm -f -- "$file"' EXIT
        curl --proto '=https' --proto-redir '=https' -fLSs --retry 2 \
            "https://github.com/rysana-os/ftlc/releases/download/0.4.25/ftlc-$arch-linux" -o "$file"
        echo "$sha  $file" | sha256sum --check -
        chmod 755 "$file"
        mv -- "$file" "$ftlc"
        trap - EXIT
    fi
    echo "$sha  $ftlc" | sha256sum --check --status - || { echo 'FTLC checksum failed. Stopping.' >&2; exit 1; }
    "$ftlc" --version
fi
if [[ "$compiler" == ftlc ]]; then compiler="$ftlc"; fi
run=$(mktemp -d "$base/build.XXXXXX")
trap 'rm -rf -- "$run"' EXIT
if [[ "$compare" == 1 ]]; then
    python3 compare.py "$root" "$ftlc" "$run"
fi
libs=()
if [[ "$compiler" == gcc ]]; then libs=(-lm); fi
"$compiler" -std=c11 -O0 -g -I"$root/arm" -I"$root/core" "$root/simulation/sample.c" \
    "$root/test/sim.c" "$root/arm/arm.c" "${libs[@]}" -o "$run/sample"
"$run/sample" > "$run/pick.txt"
python3 replay.py --check --trace "$run/pick.txt"
cp "$run/pick.txt" local-pick.txt
echo 'Generated local-pick.txt. To send the new targets to a running bench, use bash replay.sh --trace local-pick.txt'
if [[ "$debug" == 1 ]]; then
    gdb -q -ex 'break pick_task' -ex run "$run/sample"
fi
