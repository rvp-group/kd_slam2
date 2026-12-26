#!/bin/bash
# squeeze_bags.sh -- squeeze each rosbag2 sequence in the current folder
# into <seq>.boss + <seq>.boss.d/ with kd_translator, and check the result.
#
# Usage: squeeze_bags.sh [-n]
#   -n   dry run: only print what would be done
#
# Env:
#   CONF  -- translator config (default: kd_devices/configs/kd_squeezer.conf)
#   TOPIC -- the cloud topic (default: /ouster/points)
#
# Processes the directories named *_train<N> / *_test<N> that hold a bag
# (metadata.yaml), skips the ones already squeezed (<seq>.boss exists).
# Per sequence the output of the translator goes to <seq>.squeeze.log.
# Checks: the calibration happened, no squeeze warnings, the .osc file is
# a whole number of records, and the records are the clouds of the bag
# minus the skipped ones. Deletes nothing.

DRY=0
[ "$1" = "-n" ] && DRY=1
CONF=${CONF:-${KD_SLAM_ROS_WORKSPACE:-$HOME/ws}/src/kd_slam2/kd_devices/configs/kd_squeezer.conf}
TOPIC=${TOPIC:-/ouster/points}

# message count of TOPIC in a bag's metadata.yaml
cloud_count() {
  python3 - "$1" "$TOPIC" <<'EOF'
import sys, yaml
meta = yaml.safe_load(open(sys.argv[1]))["rosbag2_bagfile_information"]
for t in meta["topics_with_message_count"]:
    if t["topic_metadata"]["name"] == sys.argv[2]:
        print(t["message_count"])
        break
else:
    print(0)
EOF
}

for seq in $(ls -d *_train[0-9]* *_test[0-9]* 2>/dev/null); do
  [ -d "$seq" ] || continue
  case $seq in *_tree|*_filtered|*.boss|*.boss.d) continue ;; esac
  [ -f "$seq/metadata.yaml" ] || { echo "SKIP $seq: no metadata.yaml"; continue; }
  [ -e "$seq.boss" ] && { echo "SKIP $seq: $seq.boss exists"; continue; }
  echo "=== $seq ($(du -sh "$seq" | cut -f1))"
  if [ $DRY = 1 ]; then
    echo "  would run: kd_translator -c $CONF -r squeezer -w boss_writer -i $seq -o $seq.boss"
    continue
  fi
  log=$seq.squeeze.log
  kd_translator -c "$CONF" -r squeezer -w boss_writer -i "$seq" -o "$seq.boss" > "$log" 2>&1
  echo "  translator exit: $?"

  # calibration: columns and beams give the record size
  calib=$(grep -m1 "calibrated columns" "$log")
  if [ -z "$calib" ]; then
    echo "  FAIL: no calibration, see $log"
    continue
  fi
  echo "  $calib" | sed 's/.*calibrated/  calibrated/'
  columns=$(echo "$calib" | sed 's/.*columns: \([0-9]*\).*/\1/')
  beams=$(echo "$calib" | sed 's/.*beams: \([0-9]*\).*/\1/')
  record=$((8 + 56 + 24*beams + 8*columns + 4*columns*beams))

  warnings=$(grep -c "out of model\|squeeze failed\|cannot load\|not an organized" "$log")
  skipped=$(grep -c "waiting for a good cloud" "$log")
  [ "$warnings" -gt 0 ] && echo "  WARN: $warnings warning lines in $log"

  osc=$(ls "$seq.boss.d"/*.idx.osc 2>/dev/null | head -1)
  if [ -z "$osc" ]; then
    echo "  FAIL: no .osc in $seq.boss.d"
    continue
  fi
  size=$(stat -c %s "$osc")
  records=$((size / record))
  clouds=$(cloud_count "$seq/metadata.yaml")
  if [ $((size % record)) -ne 0 ]; then
    echo "  FAIL: $osc is not a whole number of records ($size B, record $record B)"
  elif [ $records -ne $((clouds - skipped)) ]; then
    echo "  FAIL: $records records, bag has $clouds clouds, $skipped skipped"
  else
    echo "  ok: $records records ($clouds clouds, $skipped skipped), $(du -sh "$seq.boss.d" | cut -f1)"
  fi
done
