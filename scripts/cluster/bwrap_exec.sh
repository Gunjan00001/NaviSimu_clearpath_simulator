#!/bin/bash
# Run a command inside the Ubuntu 24.04 runtime rootfs on the GPU node.
# Artifacts (Ubuntu base rootfs, cuVSLAM wheel site, CUDA 12 wheels) live under
# runs/ and are created by scripts/cluster/setup_runtime.sh.
# Usage: bwrap_exec.sh <command...>   (normally inside a PBS GPU job)
set -u
PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
RUNTIME="${NAVSIMU_RUNTIME_DIR:-$PROJECT/runs}"
ROOT="${NAVSIMU_UBUNTU_ROOT:-$RUNTIME/ubuntu2404}"
SITE="${NAVSIMU_WHEEL_SITE:-$RUNTIME/wheels/cuvslam_site}"
CUDA="${NAVSIMU_CUDA_SITE:-$RUNTIME/wheels/cuda_site/nvidia}"
ENVLIB="$PROJECT/.pixi/envs/default/lib"
CODECONFIG="${NAVSIMU_CYCLONEDDS_XML:-$PROJECT/scripts/cluster/cyclonedds.xml}"
NAVSIMU_NVLIB="${NAVSIMU_NVLIB:-/tmp/navsimu-nvidia-libs-${PBS_JOBID:-$$}}"
mkdir -p "$NAVSIMU_NVLIB"
if [ ! -e "$NAVSIMU_NVLIB/libcuda.so.1" ]; then
  for f in /lib64/libcuda.so.1 /lib64/libnvidia-ptxjitcompiler.so.1 /lib64/libnvidia-nvvm.so.4; do
    [ -e "$f" ] && cp -L "$f" "$NAVSIMU_NVLIB/" 2>/dev/null
  done
fi
LDP="$SITE/cuvslam.libs:$CUDA/cublas/lib:$CUDA/cusolver/lib:$CUDA/cusparse/lib:$CUDA/nvjitlink/lib:/opt/nvidia/lib:$ENVLIB:/usr/lib/x86_64-linux-gnu"
exec bwrap \
  --bind "$ROOT" / \
  --dev-bind /dev /dev \
  --tmpfs /dev/dri \
  --proc /proc \
  --ro-bind /sys /sys \
  --bind /tmp /tmp \
  --bind "$PROJECT" "$PROJECT" \
  --ro-bind "$NAVSIMU_NVLIB" /opt/nvidia/lib \
  --setenv PATH "$PROJECT/.pixi/envs/default/bin:/usr/bin:/bin" \
  --setenv HOME /tmp \
  --setenv LD_LIBRARY_PATH "$LDP" \
  --setenv PYTHONPATH "$PROJECT/env_shims:$SITE" \
  --setenv PYTHONNOUSERSITE 1 \
  --setenv ROS_DOMAIN_ID "${NAVSIMU_ROS_DOMAIN_ID:-83}" \
  --setenv RMW_IMPLEMENTATION rmw_cyclonedds_cpp \
  --setenv CYCLONEDDS_URI "file://$CODECONFIG" \
  --setenv ROS_AUTOMATIC_DISCOVERY_RANGE LOCALHOST \
  --setenv GZ_PARTITION "${NAVSIMU_GZ_PARTITION:-navsimu_gpu}" \
  --setenv GZ_FUEL_CACHE_PATH "$RUNTIME/gz_fuel_cache" \
  --setenv LIBGL_ALWAYS_SOFTWARE 1 \
  --chdir "$PROJECT" \
  /bin/bash -c "source '$PROJECT/install/setup.bash' && $*"
