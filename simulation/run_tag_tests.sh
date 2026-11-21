#!/bin/sh
# Extracts the detection engines from the tag firmware, checks that its IMU
# blocks are identical to the validated MPU6050 module, its radio packet to the
# anchor sketch's and its localization engine to LocTest_ESP32S3's, and runs
# the tag and localization tests.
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
# The radio packet must be the same in the tag and in the anchor sketch.
ANC=../FTM_Anchor_ESP32C3/FTM_Anchor_ESP32C3.ino
sed -n '/^\/\/ ---- RADIO PACKET/,/^\/\/ ---- END RADIO PACKET ----$/p' "$TAG" | sed '1d' > tag_pkt.tmp
sed -n '/^\/\/ ---- RADIO PACKET/,/^\/\/ ---- END RADIO PACKET ----$/p' "$ANC" | sed '1d' > anc_pkt.tmp
if [ -s tag_pkt.tmp ] && cmp -s tag_pkt.tmp anc_pkt.tmp; then
  echo "Radio packet block identical in the tag and FTM_Anchor_ESP32C3"
else
  echo "ERROR: the radio packet differs between the tag and FTM_Anchor_ESP32C3"; rm -f tag_pkt.tmp anc_pkt.tmp; exit 1
fi
rm -f tag_pkt.tmp anc_pkt.tmp
# The localization test sketch must use the tag's localization settings and engine unchanged.
LT=../LocTest_ESP32S3/LocTest_ESP32S3.ino
sed -n '/^\/\/ -* Localization: Wi-Fi FTM to the ESP32-C3 anchors/,/^static const uint32_t RADIO_PERIOD_MS/p;/^\/\/ Milliseconds from t to now/,/^};/p;/^\/\/ =* LOCALIZATION ENGINE =*$/,/^static_assert(sizeof(TagRadioPacket) <= 250/p' "$TAG" > tag_loc.tmp
sed -n '/^\/\/ -* Localization: Wi-Fi FTM to the ESP32-C3 anchors/,/^static const uint32_t RADIO_PERIOD_MS/p;/^\/\/ Milliseconds from t to now/,/^};/p;/^\/\/ =* LOCALIZATION ENGINE =*$/,/^static_assert(sizeof(TagRadioPacket) <= 250/p' "$LT" > lt_loc.tmp
if [ "$(wc -l < tag_loc.tmp)" -gt 400 ] && cmp -s tag_loc.tmp lt_loc.tmp; then
  echo "LocTest_ESP32S3: localization settings and engine identical to the tag ($(wc -l < tag_loc.tmp) lines)"
else
  echo "ERROR: LocTest_ESP32S3's localization settings or engine differ from the tag's"; rm -f tag_loc.tmp lt_loc.tmp; exit 1
fi
rm -f tag_loc.tmp lt_loc.tmp
g++ -std=c++11 -O2 -Wall -Wextra -o test_tag test_tag.cpp
g++ -std=c++11 -O2 -Wall -Wextra -o test_loc test_loc.cpp
./test_tag
./test_loc
