#!/bin/bash
# bags_to_mcap.sh -- replace each sqlite rosbag2 sequence in the current
# folder with an mcap (zstd) holding only the topics KD needs.
#
# Usage: bags_to_mcap.sh [-n]
#   -n   dry run: only print what would be done
#
# Env:
#   TOPICS -- topics to keep (default: /ouster/points /ouster/imu /imu/data)
#
# Processes the directories named *_train<N> / *_test<N> that hold a
# sqlite bag. Per sequence: convert to <seq>.mcap_tmp, check that every
# kept topic has the same message count as the original, copy the other
# files (e.g. vbr_calib.yaml), then delete the original and rename.
# Stops at the first failure, leaving that original untouched.
# Needs a sourced ROS2 environment (ros2 bag convert).

set -e

DRY=0
[ "$1" = "-n" ] && DRY=1
TOPICS=${TOPICS:-"/ouster/points /ouster/imu /imu/data"}

# prints "topic count" for the topics in TOPICS, from a bag's metadata.yaml
topic_counts() {
  python3 - "$1" $TOPICS <<'EOF'
import sys, yaml
meta = yaml.safe_load(open(sys.argv[1]))["rosbag2_bagfile_information"]
counts = {t["topic_metadata"]["name"]: t["message_count"] for t in meta["topics_with_message_count"]}
for topic in sys.argv[2:]:
    print(topic, counts.get(topic, 0))
EOF
}

for seq in $(ls -d *_train[0-9]* *_test[0-9]* 2>/dev/null); do
  [ -d "$seq" ] || continue
  case $seq in *_tree|*_filtered|*.mcap_tmp) continue ;; esac
  [ -f "$seq/metadata.yaml" ] || { echo "SKIP $seq: no metadata.yaml"; continue; }
  if ! grep -q "storage_identifier: sqlite3" "$seq/metadata.yaml"; then
    echo "SKIP $seq: not a sqlite bag"
    continue
  fi
  tmp=$seq.mcap_tmp
  echo "=== $seq ($(du -sh "$seq" | cut -f1))"
  if [ $DRY = 1 ]; then
    echo "  would convert to $tmp keeping: $TOPICS"
    echo "  would replace $seq"
    continue
  fi
  rm -rf "$tmp"
  conf=$(mktemp --suffix=.yaml)
  {
    echo "output_bags:"
    echo "- uri: $tmp"
    echo "  storage_id: mcap"
    echo "  topics: [$(echo $TOPICS | sed 's/ /, /g')]"
    echo "  compression_mode: message"
    echo "  compression_format: zstd"
  } > "$conf"
  ros2 bag convert -i "$seq" -o "$conf"
  rm -f "$conf"

  # the kept topics must be complete
  in_counts=$(topic_counts "$seq/metadata.yaml")
  out_counts=$(topic_counts "$tmp/metadata.yaml")
  if [ "$in_counts" != "$out_counts" ]; then
    echo "MISMATCH in $seq, original kept. counts in/out:"
    paste <(echo "$in_counts") <(echo "$out_counts")
    exit 1
  fi
  echo "$in_counts" | sed 's/^/  ok /'

  # keep the extra files (calibration etc.)
  for f in "$seq"/*; do
    case $f in *.db3|*/metadata.yaml) continue ;; esac
    cp -a "$f" "$tmp/"
  done

  rm -rf "$seq"
  mv "$tmp" "$seq"
  echo "  done: $(du -sh "$seq" | cut -f1)"
done
