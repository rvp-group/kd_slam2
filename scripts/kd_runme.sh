#!/bin/bash
# kd_runme.sh -- run the KD-SLAM pipeline on a dataset
#
# Usage: kd_runme.sh <variant> [run|eval|heat|kittify]
#
# Variants: slam_icp  slam_cticp
#           slam_icp_ba  slam_cticp_ba
#           slam_icp_ba_ctba  slam_cticp_ba_ctba
#
# Dataset control (env vars):
#   DATASET   -- root of dataset (default: ~/kd_slam/vbr)
#   BAGS      -- bag directory   (default: $DATASET/bags)
#   GT        -- GT TUM files    (default: $DATASET/gt_files)
#   RESULTS   -- output root     (default: ~/kd_slam/results)
#   SEQUENCES -- space-separated sequence list
#
# Config control:
#   SLAM_CONF   -- slam config, required by run (no default)
#   BUNDLE_CONF -- bundle config, required by the ba variants (no default)
#   TUMTOOL_CONF, MESHER_CONF -- required by heat (no default)
#   READER_CONF -- optional reader config passed with -r (e.g. r_bag.conf for mcap)
#   see run_all.sh for one block per dataset

set -e

if [ "$1" = "-h" ] || [ "$1" = "--help" ]; then
  sed -n '2,23p' "$0" | sed 's/^# \{0,1\}//'
  exit 0
fi

VARIANT=${1:-slam_icp}
PHASE=${2:-run}

_WS=${KD_SLAM_ROS_WORKSPACE_INSTALL:-~/ws/install}
INSTALL=${INSTALL:-$_WS/kd_slam2}
_KD=${KD_SLAM_TEST:-~/kd_slam}
DATASET=${DATASET:-$_KD/vbr}
BAGS=${BAGS:-$DATASET/bags}
GT=${GT:-$DATASET/gt_files}
RESULTS=${RESULTS:-$_KD/results}

RUNNER=$INSTALL/bin/kd_slam
LOADER=$INSTALL/bin/kd_bundler
REPLAYER=$INSTALL/bin/kd_map_replay
TUMTOOL=$INSTALL/bin/kd_tumtool
MESHER=$INSTALL/bin/kd_mesher
TRAJ_COMPARE=${TRAJ_COMPARE:-$_WS/kd_eval_tools/lib/kd_eval_tools/traj_compare}
TUM2POSES=${TUM2POSES:-$_WS/kd_eval_tools/lib/kd_eval_tools/kitti_tum2poses}

SEQUENCES=${SEQUENCES:-"diag_train0 diag_test0 colosseo_train0 colosseo_test0 pincio_train0 pincio_test0 spagna_train0 spagna_test0 ciampino_train0 ciampino_train1 ciampino_test0 ciampino_test1 campus_train0 campus_train1 campus_test0 campus_test1"}

# ---------- parse variant ----------
case $VARIANT in
  slam_icp)            SLAM_MODE=icp;   STAGE=slam ;;
  slam_cticp)          SLAM_MODE=cticp; STAGE=slam ;;
  slam_icp_ba)         SLAM_MODE=icp;   STAGE=ba   ;;
  slam_cticp_ba)       SLAM_MODE=cticp; STAGE=ba   ;;
  slam_icp_ba_ctba)    SLAM_MODE=icp;   STAGE=ctba ;;
  slam_cticp_ba_ctba)  SLAM_MODE=cticp; STAGE=ctba ;;
  *)
    echo "Unknown variant: $VARIANT"
    echo "Variants: slam_icp slam_cticp slam_icp_ba slam_cticp_ba slam_icp_ba_ctba slam_cticp_ba_ctba"
    echo "Phases:   run (default) | eval | heat | kittify"
    exit 1 ;;
esac

# ---------- map naming ----------
slam_map()  { echo "${RESULTS}/$1/$1_${SLAM_MODE}_map.boss"; }
ba_map()    { echo "${RESULTS}/$1/$1_${SLAM_MODE}_ba_map.boss"; }
ctba_map()  { echo "${RESULTS}/$1/$1_${SLAM_MODE}_ba_ctba_map.boss"; }
kf_file()   { echo "${RESULTS}/$1/$1_${SLAM_MODE}.kf"; }
tum_file()  { echo "${RESULTS}/$1/$1_${VARIANT}.tum"; }

delete_map() {
  rm -f "${1}"
  rm -rf "${1}.d"
}

# [claudio] VBR gt is referenced to mid-scan: shift the estimate by half a sensor period
# (hh 10 Hz -> -0.05, drive 20 Hz -> -0.025); 0 elsewhere. TS_SHIFT overrides.
ts_shift() {
  if [ -n "$TS_SHIFT" ]; then echo $TS_SHIFT; return; fi
  case $1 in
    diag_*|colosseo_*|pincio_*|spagna_*) echo -0.05 ;;
    ciampino_*|campus_*) echo -0.025 ;;
    *) echo 0 ;;
  esac
}

run_slam() {
  local seq=$1
  local tree=$BAGS/${seq}_tree
  local bag=$BAGS/$seq
  local conf=${SLAM_CONF:?SLAM_CONF not set} input
  if [ -d "$tree" ]; then
    input=$tree
  elif [ -d "$bag" ]; then
    input=$bag
  elif [ -f "$bag.boss" ]; then
    input=$bag.boss
  else
    echo "SKIP $seq: no tree, bag or boss found"; return
  fi
  local out=$RESULTS/$seq
  mkdir -p $out
  delete_map $(slam_map $seq)
  echo "=== seq $seq: slam $SLAM_MODE ==="
  /usr/bin/time -f "real %e user %U sys %S" \
    $RUNNER -c $conf -i $input ${READER_CONF:+-r $READER_CONF} \
      -om $(slam_map $seq) \
      -os $(kf_file $seq) \
      -ot $(tum_file $seq) \
    2>&1 | tee $out/${seq}_${VARIANT}.log
}

run_ba() {
  local seq=$1
  local in=$(slam_map $seq)
  local out=$(ba_map $seq)
  local bconf=${BUNDLE_CONF:?BUNDLE_CONF not set}
  if [ ! -f "${in}" ]; then
    echo "SKIP $seq: ${in} not found"; return
  fi
  delete_map $out
  echo "=== seq $seq: ICP bundle ==="
  $LOADER -nr 3 -c $bconf -im $in -om $out -b \
    2>&1 | tee ${RESULTS}/$seq/${seq}_${VARIANT}_ba.log
}

run_ctba() {
  local seq=$1
  local in=$(ba_map $seq)
  local out=$(ctba_map $seq)
  local bconf=${BUNDLE_CONF:?BUNDLE_CONF not set}
  if [ ! -f "${in}" ]; then
    echo "SKIP $seq: ${in} not found"; return
  fi
  delete_map $out
  echo "=== seq $seq: CT bundle ==="
  $LOADER -c $bconf -im $in -om $out -cb \
    2>&1 | tee ${RESULTS}/$seq/${seq}_${VARIANT}_ctba.log
}

run_replay() {
  local seq=$1
  local kf=$(kf_file $seq)
  local final_map
  case $STAGE in
    ba)   final_map=$(ba_map $seq) ;;
    ctba) final_map=$(ctba_map $seq) ;;
  esac
  if [ ! -f "$kf" ]; then
    echo "SKIP $seq: $kf not found"; return
  fi
  if [ ! -f "${final_map}" ]; then
    echo "SKIP $seq: ${final_map} not found"; return
  fi
  echo "=== seq $seq: replay -> $(tum_file $seq) ==="
  $REPLAYER -is $kf -im $final_map -ot $(tum_file $seq) \
    2>&1 | tee ${RESULTS}/$seq/${seq}_${VARIANT}_replay.log
}

process() {
  local seq=$1
  case $STAGE in
    slam)    run_slam $seq ;;
    ba)      run_ba $seq; run_replay $seq ;;
    ctba)    run_ctba $seq; run_replay $seq ;;
  esac
}

# ---------- eval ----------
do_eval() {
  local eval_dir=$RESULTS/eval/$VARIANT
  mkdir -p "$eval_dir"
  local n=0
  for seq in $SEQUENCES; do
    local tum=$(tum_file $seq)
    local gt=$GT/${seq}_gt.tum
    if [ ! -f "$tum" ]; then
      echo "SKIP $seq: estimate not found"; continue
    fi
    if [ ! -f "$gt" ]; then
      echo "SKIP $seq: GT not found at $gt"; continue
    fi
    echo "=== $seq: eval ==="
    $TRAJ_COMPARE "$gt" "$tum" "$eval_dir" "$(ts_shift $seq)" \
      2>&1 | tee "$eval_dir/${seq}_eval.log"
    ((n++)) || true
  done
  echo "Evaluated $n sequences -> $eval_dir"
  echo "=== Eval done ==="
}

# ---------- heat (where there is a gt) ----------
# [claudio/gg] la calura cor mesh, pe' noi e pe' la GT: stessa bag, stesso metro
heat_one() {
  local input=$1 tum=$2 shift=$3 out=$4
  rm -f "${out}.rel" "${out}.rel_heat.ply" "${out}_mesh.ply"
  $TUMTOOL -c $TUMTOOL_CONF -i $input ${READER_CONF:+-r $READER_CONF} \
      -it "$tum" -to $shift -m 1 -or "${out}.rel" \
    2>&1 | tee "${out}.log"
  if [ ! -f "${out}.rel_heat.ply" ]; then
    echo "SKIP mesh: ${out}.rel_heat.ply not found"; return
  fi
  $MESHER -c $MESHER_CONF -i "${out}.rel_heat.ply" -o "${out}_mesh.ply" \
    2>&1 | tee -a "${out}.log"
}

do_heat() {
  : ${TUMTOOL_CONF:?TUMTOOL_CONF not set} ${MESHER_CONF:?MESHER_CONF not set}
  local heat_dir=$RESULTS/heat/$VARIANT
  mkdir -p "$heat_dir"
  local n=0
  for seq in $SEQUENCES; do
    local tum=$(tum_file $seq)
    local gt=$GT/${seq}_gt.tum
    local input=$BAGS/$seq           # raw scans, the trees have no points
    [ -d "$input" ] || input=$input.boss
    if [ ! -e "$input" ]; then
      echo "SKIP $seq: no bag or boss found"; continue
    fi
    if [ ! -f "$gt" ]; then
      echo "SKIP $seq: GT not found at $gt"; continue
    fi
    if [ ! -f "$tum" ]; then
      echo "SKIP $seq: estimate not found"; continue
    fi
    echo "=== $seq: heat ==="
    heat_one $input "$tum" 0 "$heat_dir/${seq}_kd"
    # ts_shift moves the estimate onto the gt, here the gt goes onto the scans: sign flipped
    heat_one $input "$gt" $(ts_shift $seq | awk '{print $1 ? -$1 : 0}') "$heat_dir/${seq}_gt"
    ((n++)) || true
  done
  echo "Heat of $n sequences -> $heat_dir"
  echo "=== Heat done ==="
}

# ---------- kittify (KITTI submission only) ----------
do_kittify() {
  local sub_dir=$RESULTS/submission/$VARIANT
  mkdir -p "$sub_dir"
  local n=0
  for seq in $SEQUENCES; do
    local tum=$(tum_file $seq)
    local calib=$DATASET/sequences/$seq/calib.txt
    local out=$sub_dir/${seq}.txt
    if [ ! -f "$tum" ]; then
      echo "SKIP $seq: estimate not found"; continue
    fi
    if [ ! -f "$calib" ]; then
      echo "SKIP $seq: calib not found (not a KITTI sequence?)"; continue
    fi
    echo "=== $seq: kittify ==="
    $TUM2POSES "$tum" "$out" "$calib"
    ((n++)) || true
  done
  echo "Kittified $n sequences -> $sub_dir"
  echo "=== Kittify done ==="
}

# ---------- main ----------
case $PHASE in
  eval)    do_eval;    exit 0 ;;
  heat)    do_heat;    exit 0 ;;
  kittify) do_kittify; exit 0 ;;
esac

for seq in $SEQUENCES; do
  process $seq
done

echo "=== ALL DONE ($VARIANT) ==="
