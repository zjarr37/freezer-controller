#!/bin/sh
# Build the host simulator from the same core files the firmware uses.
cd "$(dirname "$0")"
C=../firmware/FreezerController/src/core
g++ -O2 -std=c++17 -Wall -I$C host_sim.cpp $C/control.cpp $C/model.cpp -o host_sim
