#!/bin/sh
# Extracts the detection engine from the firmware and runs the simulation tests.
set -e
cd "$(dirname "$0")"
INO=../MPU6050_ESP32S3/MPU6050_ESP32S3.ino
{
  sed -n '/^\/\/ =* USER CONFIGURATION =*$/,/^\/\/ =* END OF USER CONFIGURATION =*$/p' "$INO"
  sed -n '/^\/\/ =* DETECTION ENGINE (hardware independent) =*$/,/^\/\/ =* END OF DETECTION ENGINE =*$/p' "$INO"
} > engine.inc
g++ -std=c++11 -O2 -Wall -Wextra -o test_engine test_engine.cpp
./test_engine
