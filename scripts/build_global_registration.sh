#!/usr/bin/env bash
set -euo pipefail
ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
mkdir -p "$ROOT/build/global_registration"
g++ -O2 -std=c++17 -fopenmp -I/usr/include/pcl-1.12 -I/usr/include/eigen3 \
  "$ROOT/tools/global_registration.cpp" -o "$ROOT/build/global_registration/fpfh_candidates" \
  -lpcl_registration -lpcl_features -lpcl_filters -lpcl_search -lpcl_kdtree -lpcl_common
echo "全局配准候选程序已构建：$ROOT/build/global_registration/fpfh_candidates"
