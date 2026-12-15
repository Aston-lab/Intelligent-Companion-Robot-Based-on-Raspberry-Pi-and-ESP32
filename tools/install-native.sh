#!/usr/bin/env bash
# Raspberry Pi OS / Debian packages for the two native C++ applications.
set -euo pipefail

packages=(build-essential cmake pkg-config libopencv-dev libcurl4-openssl-dev)
case "${1:-all}" in
  vision|all)
    packages+=(git ninja-build libsqlite3-dev libgstreamer1.0-dev
               libgstreamer-plugins-base1.0-dev libcamera-dev)
    ;;
  fall) ;;
  *) echo "Usage: bash tools/install-native.sh [vision|fall|all]" >&2; exit 2 ;;
esac

sudo apt-get update
sudo apt-get install -y "${packages[@]}"
if [[ ${1:-all} != fall ]]; then
  echo "For NCNN inference, also install NCNN. See README.md for Raspberry Pi 4."
fi
