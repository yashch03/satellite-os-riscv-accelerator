#!/bin/bash
# build.sh — compiles the satellite OS
# Usage: sh build.sh
set -e
cd Part1_Software
mkdir -p bin build
gcc -Wall -Wextra -std=c11 -O2 -Iinclude \
    src/main.c src/physics.c src/scenario.c \
    src/runtime.c src/tasks.c src/os_core.c \
    src/ml_activations.c \
    -o bin/sat_os -lm
echo "Build OK: Part1_Software/bin/sat_os"
