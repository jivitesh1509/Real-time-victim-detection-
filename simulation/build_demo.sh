#!/bin/sh
# Runs the demonstration scenarios through the tag's real detection code
# (extracted verbatim from the firmware) and builds the offline LPI simulator
# page VictimTag_ESP32S3/LPI_Simulator.html. Exits non-zero if any scenario
# does not behave as expected.
set -e
cd "$(dirname "$0")"
TAG=../VictimTag_ESP32S3/VictimTag_ESP32S3.ino
PAGE=../VictimTag_ESP32S3/LPI_Simulator.html
{
  sed -n '/^\/\/ =* USER CONFIGURATION =*$/,/^\/\/ =* END OF USER CONFIGURATION =*$/p' "$TAG"
  sed -n '/^\/\/ =* DETECTION ENGINE (hardware independent) =*$/,/^\/\/ =* END OF DETECTION ENGINE =*$/p' "$TAG"
} > tag_engine.inc
g++ -std=c++11 -O2 -Wall -Wextra -o demo_scenarios demo_scenarios.cpp
./demo_scenarios demo_data.json
# The page body (published as an Artifact as is) and the stand-alone file for offline use.
{
  sed -n '1,/__DEMO_DATA__/p' lpi_simulator_template.html | sed '$d'
  cat demo_data.json
  sed -n '/__DEMO_DATA__/,$p' lpi_simulator_template.html | sed '1d'
} > demo_page_body.html
{
  echo '<!doctype html>'
  echo '<html lang="en"><head><meta charset="utf-8">'
  echo '<meta name="viewport" content="width=device-width, initial-scale=1, viewport-fit=cover"></head><body>'
  cat demo_page_body.html
  echo '</body></html>'
} > "$PAGE"
echo "wrote $PAGE"
