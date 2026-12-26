#!/bin/bash
# Run acceptance seeds sequentially in a NON-HEADLESS Gazebo GUI session on
# jiit-gpu01, forwarding the user's X display over SSH -Y. Never submit the
# seeds concurrently; this wrapper runs them one after another inside one
# run_acceptance.py process (or one seed per invocation via SEEDS=11 etc).
#
# Usage (from the login X session, DISPLAY must be set, e.g. :16.0):
#   SEEDS="11 22 33" RUN_TAG=accept-gui-final scripts/cluster/run_acceptance_gui.sh
# Optional env: TIME_LIMIT (1800), TIMEOUT_S (40000), GPU (selected on node),
# EXTRA_ARGS (passed to run_acceptance.py verbatim), PROJECT.
set -euo pipefail
PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SEEDS="${SEEDS:-11 22 33}"
TAG="${RUN_TAG:-accept-gui-$(date -u +%Y%m%dT%H%M%SZ)}"
TIME_LIMIT="${TIME_LIMIT:-1800}"
TIMEOUT_S="${TIMEOUT_S:-40000}"
DOMAIN="${NAVSIMU_ROS_DOMAIN_ID:-91}"
PARTITION="${NAVSIMU_GZ_PARTITION:-navsimu_gui_${TAG}}"
EXTRA_ARGS="${EXTRA_ARGS:-}"
if [ -z "${DISPLAY:-}" ]; then
  echo "DISPLAY is empty; run this from the login X session that should show the Gazebo GUI" >&2
  exit 2
fi
GPU_SEL="${CUDA_VISIBLE_DEVICES:-}"
if [ -z "$GPU_SEL" ]; then
  GPU_SEL=$(ssh -o BatchMode=yes jiit-gpu01 "nvidia-smi --query-gpu=index,memory.used,utilization.gpu --format=csv,noheader,nounits | awk -F', ' '\$2 < 30000 {print \$1, \$2, \$3}' | sort -k3,3n -k2,2n | head -1 | awk '{print \$1}'")
  if [ -z "$GPU_SEL" ]; then
    GPU_SEL=$(ssh -o BatchMode=yes jiit-gpu01 "nvidia-smi --query-gpu=index,memory.used,utilization.gpu --format=csv,noheader,nounits | sort -t, -k2,2n -k3,3n | head -1 | cut -d, -f1")
  fi
fi
if [ -z "$GPU_SEL" ]; then
  echo "No usable GPU found on jiit-gpu01" >&2
  exit 3
fi
echo "GUI acceptance: TAG=$TAG SEEDS=$SEEDS GPU=$GPU_SEL DOMAIN=$DOMAIN DISPLAY=$DISPLAY"
exec ssh -o BatchMode=yes -o ServerAliveInterval=30 -o ServerAliveCountMax=20 -Y jiit-gpu01 \
  "cp ~/.Xauthority /tmp/navsimu_gui_xauth && chmod 600 /tmp/navsimu_gui_xauth; \
   cd '$PROJECT' && env DISPLAY=\"\$DISPLAY\" XAUTHORITY=/tmp/navsimu_gui_xauth \
   CUDA_VISIBLE_DEVICES=$GPU_SEL LIBGL_ALWAYS_SOFTWARE=1 \
   NAVSIMU_ROS_DOMAIN_ID=$DOMAIN NAVSIMU_GZ_PARTITION=$PARTITION \
   scripts/cluster/bwrap_exec.sh python scripts/run_acceptance.py \
   --seeds $SEEDS --out-root runs/acceptance-$TAG/runs \
   --time-limit-s $TIME_LIMIT --timeout-s $TIMEOUT_S --launch-timeout-s 300 $EXTRA_ARGS"
