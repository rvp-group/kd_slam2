#!/bin/bash
# Generate CPU variants of all CUDA configs by replacing CUDA type names.
# [claudio] also adds num_threads to the CPU (CT)ICP 3D blocks and sets
# tree_parallel_level in the tree generators. Override with the env vars.
set -euo pipefail

CONFIGS=$(dirname "$0")
NUM_THREADS=${NUM_THREADS:-2}                  # [claudio] ICPCPU3D / CTICPCPU3D threads
TREE_PARALLEL_LEVEL=${TREE_PARALLEL_LEVEL:-1}  # [claudio] tree generator parallelism

for src in "$CONFIGS"/*.conf; do
  [[ "$src" == *_cpu.conf ]] && continue
  [[ "$src" == */dl.conf ]]  && continue
  grep -q 'CUDA' "$src" || continue

  dst="${src%.conf}_cpu.conf"
  sed -E \
    -e 's/ICPCUDA3D/ICPCPU3D/g' \
    -e 's/ICPCUDA2D/ICPCPU2D/g' \
    -e 's/CTICPCUDA3D/CTICPCPU3D/g' \
    -e 's/CTICPCUDA2D/CTICPCPU2D/g' \
    -e "s/(\"tree_parallel_level\" *: *)[0-9]+/\1${TREE_PARALLEL_LEVEL}/" \
    -e "/\"(CT)?ICPCPU3D\" : \{/{n;s/\$/\n  \"num_threads\" : ${NUM_THREADS},/}" \
    "$src" > "$dst"
  echo "$(basename "$dst")"
done
