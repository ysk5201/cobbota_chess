#!/usr/bin/env bash
# Gazeboで1手を指し、結果を判定する。引数はlaunchに渡す(例: gui:=true)。
set -euo pipefail
cd "$(dirname "$0")"
./setup.sh

ros=()
if [ "${ROS_DISTRO:-}" != jazzy ] || ! command -v ros2 >/dev/null; then
  export MAMBA_ROOT_PREFIX="$PWD/.ros_env"
  mamba="$MAMBA_ROOT_PREFIX/bin/micromamba"
  if [ ! -x "$mamba" ]; then
    mkdir -p "$MAMBA_ROOT_PREFIX"
    curl -fsSL https://conda.anaconda.org/conda-forge/linux-64/micromamba-2.10.0-1.tar.bz2 | tar xj -C "$MAMBA_ROOT_PREFIX" bin/micromamba
  fi
  if ! cmp -s simulation/environment.yaml "$MAMBA_ROOT_PREFIX/installed.yaml"; then
    echo "ROS 2 Jazzy と Gazebo を .ros_env/ に入れます(約6 GB)"
    "$mamba" create -y -q -n sim --override-channels -f simulation/environment.yaml
    cp simulation/environment.yaml "$MAMBA_ROOT_PREFIX/installed.yaml"
  fi
  ros=("$mamba" run -n sim)
  # condaのlibEGLはシステムの描画ドライバの場所を知らない
  [ -d /usr/share/glvnd/egl_vendor.d ] && export __EGL_VENDOR_LIBRARY_DIRS=/usr/share/glvnd/egl_vendor.d
fi
[ -e /dev/dri ] || export LIBGL_ALWAYS_SOFTWARE=1
# 同じネットワークの他のROSやGazeboと混ざらないようにする
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST GZ_IP=127.0.0.1 ROS_LOG_DIR="$PWD/simulation/build/log"

rm -rf simulation/build
.venv/bin/python simulation/prepare.py
"${ros[@]}" ros2 launch simulation/launch.py "$@" || true
if ls simulation/build/frame_*.ppm >/dev/null 2>&1; then .venv/bin/python simulation/video.py results/simulation.gif; fi
[ -f simulation/build/result.json ] || { echo "シミュレーションが最後まで動かなかった。simulation/build/log を参照"; exit 1; }
cp simulation/build/result.json results/simulation.json
.venv/bin/python -c 'import json,sys; sys.exit(0 if json.load(open("results/simulation.json"))["ok"] else 1)'
