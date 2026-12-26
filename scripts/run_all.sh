#!/bin/bash
# run_all.sh -- slam + bundle + eval on NC, KITTI, VBR handheld, VBR drive.
# One block per dataset, configs explicit. Comment out what you don't want.
#
# Switches (env vars):
#   MOP=_mop   use the mop configs (default: empty, no mop)
#   CPU=_cpu   use the CPU configs from make_cpu_confs.sh (default: empty, CUDA)
#   TRAIN=1 / TEST=1   which sequence sets to run (default: both)
#   HEAT=1     also heat map and mesh, ours and of the gt (default: empty, off)
#   R          results root (default: $KD_SLAM_TEST/results${MOP}${CPU})

MOP=${MOP-}
CPU=${CPU-}
TRAIN=${TRAIN-1}
TEST=${TEST-1}
HEAT=${HEAT-}

SCRIPTS=$(cd "$(dirname "$0")" && pwd)
C=${KD_SLAM_CONFIGS:-$SCRIPTS/../kd_slam2/configs}
K=${KD_SLAM_TEST:-$HOME/kd_slam}
R=${R:-$K/results${MOP}${CPU}}

unset SLAM_CONF BUNDLE_CONF TUMTOOL_CONF MESHER_CONF BAGS GT READER_CONF TS_SHIFT

run4() {
    local seqs=""
    [ -n "$TRAIN" ] && seqs="$seqs $SEQUENCES_TRAIN"
    [ -n "$TEST" ]  && seqs="$seqs $SEQUENCES_TEST"
    [ -z "${seqs// }" ] && { echo "run4: no sequences, skip $RESULTS"; return 1; }
    export SEQUENCES="$seqs"
    mkdir -p "$RESULTS/config"
    cp "$SLAM_CONF" "$BUNDLE_CONF" ${READER_CONF:+"$READER_CONF"} "$RESULTS/config/"
    $SCRIPTS/kd_runme.sh slam_cticp run &&
        $SCRIPTS/kd_runme.sh slam_cticp eval &&
        $SCRIPTS/kd_runme.sh slam_cticp_ba run &&
        $SCRIPTS/kd_runme.sh slam_cticp_ba eval || return 1
    [ -z "$HEAT" ] && return 0
    cp "$TUMTOOL_CONF" "$MESHER_CONF" "$RESULTS/config/"
    $SCRIPTS/kd_runme.sh slam_cticp_ba heat
}

(
    export TS_SHIFT=0
    export DATASET=$K/nc
    export RESULTS=$R/nc
    export SEQUENCES_TRAIN="cloister quad_hard mine_hard math_hard stairs park"
    export SEQUENCES_TEST=""
    export SLAM_CONF=$C/kd_slam_os0-1024${MOP}_nc${CPU}.conf
    export TUMTOOL_CONF=$C/kd_tumtool_os0-1024_nc${CPU}.conf
    export MESHER_CONF=$C/kd_mesher_mc.conf
    export BUNDLE_CONF=$C/kd_bundle_handheld${CPU}.conf
    run4
)

(
    export TS_SHIFT=0
    export DATASET=$K/kitti
    export RESULTS=$R/kitti
    export SEQUENCES_TRAIN="00 01 02 03 04 05 06 07 08 09 10"
    export SEQUENCES_TEST="11 12 13 14 15 16 17 18 19 20 21"
    export SLAM_CONF=$C/kd_slam_hdl-64${MOP}_rect${CPU}.conf
    export TUMTOOL_CONF=$C/kd_tumtool_hdl-64${CPU}.conf
    export MESHER_CONF=$C/kd_mesher_mc_drive.conf
    export BUNDLE_CONF=$C/kd_bundle_drive${CPU}.conf
    export READER_CONF=$C/r_bag.conf
    run4
)

(
    export TS_SHIFT=-0.05    # VBR gt at mid-scan, handheld 10 Hz
    export DATASET=$K/vbr
    export RESULTS=$R/vbr_handheld
    export SEQUENCES_TRAIN="diag_train0 colosseo_train0 pincio_train0 spagna_train0"
    export SEQUENCES_TEST="diag_test0 colosseo_test0 pincio_test0 spagna_test0"
    export SLAM_CONF=$C/kd_slam_os0-1024${MOP}${CPU}.conf
    export TUMTOOL_CONF=$C/kd_tumtool_os0-2048${CPU}.conf
    export MESHER_CONF=$C/kd_mesher_mc.conf
    export BUNDLE_CONF=$C/kd_bundle_handheld${CPU}.conf
    run4
)

(
    export TS_SHIFT=-0.025   # VBR gt at mid-scan, drive 20 Hz
    export DATASET=$K/vbr
    export RESULTS=$R/vbr_drive
    export SEQUENCES_TRAIN="ciampino_train0 ciampino_train1 campus_train0 campus_train1"
    export SEQUENCES_TEST="ciampino_test0 ciampino_test1 campus_test0 campus_test1"
    export SLAM_CONF=$C/kd_slam_os1-64${MOP}_vbr${CPU}.conf
    export TUMTOOL_CONF=$C/kd_tumtool_os1-64${CPU}.conf
    export MESHER_CONF=$C/kd_mesher_mc_drive.conf
    export BUNDLE_CONF=$C/kd_bundle_drive${CPU}.conf
    run4
)

echo "=== run_all done -> $R ==="
