#!/bin/sh
set -eu
cd "$(dirname "$0")"
mkdir -p build
# A rebuild invalidates only generated sensor packets.
rm -f build/frames/[0-9][0-9][0-9].bin
cc -std=c11 -O2 -Wall -Wextra -Werror -I../arm -I../core sample.c ../arm/arm.c ../test/sim.c -lm -o build/sample
./build/sample >build/run.txt
c++ -std=c++17 -O2 model.cpp -o build/model
./build/model <build/run.txt >build/arm.bin
