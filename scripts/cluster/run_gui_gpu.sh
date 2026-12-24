#!/bin/bash
# Launch the full NaviSimu stack non-headless on jiit-gpu01, with Gazebo GUI
# forwarded over SSH X11 to the login display ($DISPLAY, e.g. xrdp/VNC :16.0).
# Run from the login node from an X session; keeps the SSH forwarding alive.
# Usage: scripts/cluster/run_gui_gpu.sh [seed] [ros_domain_id] [time_limit_s] [run_dir]
set -euo pipefail
PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SEED="${1:-11}"
DOMAIN="${2:-88}"
TIME_LIMIT="${3:-900.0}"
RUN_DIR="${4:-$PROJECT/runs/gui-demo}"
GPU="${CUDA_VISIBLE_DEVICES:-2}"
rm -rf "$RUN_DIR"
if [ -z "${DISPLAY:-}" ]; then
  echo "DISPLAY is empty; run from the X/VNC session that should show the Gazebo window" >&2
  exit 2
fi
exec ssh -o BatchMode=yes -Y jiit-gpu01 \
  "cp ~/.Xauthority /tmp/navsimu_gui_xauth && chmod 600 /tmp/navsimu_gui_xauth; \
   cd '$PROJECT' && env DISPLAY=\"\$DISPLAY\" XAUTHORITY=/tmp/navsimu_gui_xauth \
   CUDA_VISIBLE_DEVICES=$GPU LIBGL_ALWAYS_SOFTWARE=1 \
   NAVSIMU_ROS_DOMAIN_ID=$DOMAIN NAVSIMU_GZ_PARTITION=navsimu_gui_demo \
   scripts/cluster/bwrap_exec.sh ros2 launch navsimu_bringup full_mission.launch.py \
   headless:=false world:=warehouse seed:=$SEED run_dir:='$RUN_DIR' \
   setup_path:='$RUN_DIR'/clearpath_setup time_limit_s:=$TIME_LIMIT record_eval:=false"
