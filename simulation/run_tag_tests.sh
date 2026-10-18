#!/bin/sh
# Extracts the detection engines from the tag firmware, checks that its IMU
# blocks are identical to the validated MPU6050 module, and runs the tag tests.
set -e
cd "$(dirname "$0")"
TAG=../VictimTag_ESP32S3/VictimTag_ESP32S3.ino
MPU=../MPU6050_ESP32S3/MPU6050_ESP32S3.ino
sed -n '/^\/\/ -* IMU CONFIGURATION (identical/,/^\/\/ -* END OF IMU CONFIGURATION -*$/p' "$TAG" | sed '1d;$d' > tag_imu_cfg.tmp
sed -n '/^\/\/ =* USER CONFIGURATION =*$/,/^\/\/ =* END OF USER CONFIGURATION =*$/p' "$MPU" | sed '1d;$d' > mpu_imu_cfg.tmp
sed -n '/^\/\/ -* IMU ENGINE (identical/,/^\/\/ -* END OF IMU ENGINE -*$/p' "$TAG" | sed '1d;$d' > tag_imu_eng.tmp
sed -n '/^\/\/ =* DETECTION ENGINE (hardware independent) =*$/,/^\/\/ =* END OF DETECTION ENGINE =*$/p' "$MPU" | sed '1d;$d' > mpu_imu_eng.tmp
if cmp -s tag_imu_cfg.tmp mpu_imu_cfg.tmp && cmp -s tag_imu_eng.tmp mpu_imu_eng.tmp; then
  echo "IMU configuration and engine in the tag are identical to MPU6050_ESP32S3 v2.1 (validated by run_tests.sh)"
else
  echo "ERROR: the tag's IMU blocks differ from MPU6050_ESP32S3"; exit 1
fi
rm -f tag_imu_cfg.tmp mpu_imu_cfg.tmp tag_imu_eng.tmp mpu_imu_eng.tmp
{
  sed -n '/^\/\/ =* USER CONFIGURATION =*$/,/^\/\/ =* END OF USER CONFIGURATION =*$/p' "$TAG"
  sed -n '/^\/\/ =* DETECTION ENGINE (hardware independent) =*$/,/^\/\/ =* END OF DETECTION ENGINE =*$/p' "$TAG"
} > tag_engine.inc
g++ -std=c++11 -O2 -Wall -Wextra -o test_tag test_tag.cpp
./test_tag
