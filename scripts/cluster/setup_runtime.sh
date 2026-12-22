#!/bin/bash
# Prepare the git-ignored GPU-node runtime artifacts under runs/:
#   runs/ubuntu2404/             Ubuntu 24.04 base rootfs + Mesa GL libraries
#   runs/wheels/cuvslam_site/    PyCuVSLAM 17.0.1 cu12 wheel (unpacked)
#   runs/wheels/cuda_site/       CUDA 12 cublas/cusolver/cusparse/nvJitLink
# Run from the repository root on the login node (needs network + unzip/tar).
set -euo pipefail
PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$PROJECT"
PIXI="${PIXI_EXE:-$HOME/.pixi/bin/pixi}"
mkdir -p runs/wheels/cuda_wheels
WHEEL="cuvslam-17.0.1+cu12-cp312-abi3-manylinux_2_39_x86_64.whl"
if [ ! -f "runs/wheels/$WHEEL" ]; then
  curl -sSL -o "runs/wheels/$WHEEL" \
    "https://github.com/nvidia-isaac/cuVSLAM/releases/download/v17.0.1/cuvslam-17.0.1%2Bcu12-cp312-abi3-manylinux_2_39_x86_64.whl"
fi
mkdir -p runs/wheels/cuvslam_site
unzip -q -o "runs/wheels/$WHEEL" -d runs/wheels/cuvslam_site
if [ ! -d runs/wheels/cuda_site/nvidia/cublas ]; then
  "$PIXI" run pip download --only-binary=:all: --no-deps \
    nvidia-cusolver-cu12 nvidia-cublas-cu12 nvidia-cusparse-cu12 nvidia-nvjitlink-cu12 \
    -d runs/wheels/cuda_wheels
  mkdir -p runs/wheels/cuda_site
  for w in runs/wheels/cuda_wheels/*.whl; do unzip -q -o "$w" -d runs/wheels/cuda_site; done
fi
if [ ! -x runs/ubuntu2404/bin/bash ]; then
  UB="ubuntu-base-24.04.5-base-amd64.tar.gz"
  [ -f "runs/$UB" ] || curl -sSL -o "runs/$UB" \
    "https://cdimage.ubuntu.com/ubuntu-base/releases/24.04/release/$UB"
  mkdir -p runs/ubuntu2404
  tar -xzf "runs/$UB" -C runs/ubuntu2404
  mkdir -p runs/ubuntu2404/home runs/ubuntu2404/proc runs/ubuntu2404/sys runs/ubuntu2404/dev runs/ubuntu2404/tmp
  printf '127.0.0.1 localhost\n::1 localhost\n' >> runs/ubuntu2404/etc/hosts
  python3 scripts/cluster/install_ubuntu_pkgs.py
fi
echo "Runtime artifacts ready under runs/."
