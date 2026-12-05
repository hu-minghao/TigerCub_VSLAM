#!/usr/bin/env bash
# TigerCub VSLAM 一键编译脚本：安装依赖、编译 FBoW、配置并构建桌面版/无界面版。
set -euo pipefail

ROOT=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)

usage() {
  cat <<'EOF'
用法: bash scripts/build_all.sh [选项]

默认同时编译桌面版(build/)和无界面版(build-headless/)。

选项:
  --all                同时编译桌面版和无界面版（默认）
  --gui                只编译桌面版(Qt 可视化)到 build/
  --headless           只编译无界面版到 build-headless/
  -j, --jobs N         并行编译任务数（默认: CPU 核数）
  --build-type TYPE    CMAKE_BUILD_TYPE（默认: Release）
  --tests              打开 BUILD_TESTING（默认: off）
  --clean              配置前删除所选构建目录
  --install-deps       用 apt 安装系统依赖（非 root 时自动加 sudo）
  --skip-fbow          不安装 FBoW，使用系统已有的 CMake 包
  --fbow-prefix DIR    FBoW 安装前缀（默认: <仓库>/_deps/fbow）
  --ros                打开 ROS1 适配器（需先 source ROS 环境）
  -h, --help           显示本帮助

示例:
  bash scripts/build_all.sh                    # 一键编译桌面版+无界面版
  bash scripts/build_all.sh --gui -j8          # 只编译桌面版
  bash scripts/build_all.sh --install-deps     # 同时安装系统依赖
  bash scripts/build_all.sh --headless --clean # 干净重建无界面版
EOF
}

mode=all
jobs=$(nproc 2>/dev/null || echo 2)
build_type=Release
testing=OFF
clean=0
install_deps=0
skip_fbow=0
fbow_prefix="$ROOT/_deps/fbow"
ros=OFF

while [[ $# -gt 0 ]]; do
  case "$1" in
    --all) mode=all ;;
    --gui) mode=gui ;;
    --headless) mode=headless ;;
    -j[0-9]*) jobs=${1#-j} ;;
    --jobs=*) jobs=${1#*=} ;;
    -j|--jobs)
      [[ $# -ge 2 ]] || { echo "缺少 -j 的参数" >&2; exit 2; }
      jobs=$2; shift ;;
    --build-type=*) build_type=${1#*=} ;;
    --build-type)
      [[ $# -ge 2 ]] || { echo "缺少 --build-type 的参数" >&2; exit 2; }
      build_type=$2; shift ;;
    --tests) testing=ON ;;
    --no-tests) testing=OFF ;;
    --clean) clean=1 ;;
    --install-deps) install_deps=1 ;;
    --skip-fbow) skip_fbow=1 ;;
    --fbow-prefix=*) fbow_prefix=${1#*=} ;;
    --fbow-prefix)
      [[ $# -ge 2 ]] || { echo "缺少 --fbow-prefix 的参数" >&2; exit 2; }
      fbow_prefix=$2; shift ;;
    --ros) ros=ON ;;
    -h|--help) usage; exit 0 ;;
    *) echo "未知选项: $1" >&2; usage >&2; exit 2 ;;
  esac
  shift
done

if ! [[ $jobs =~ ^[0-9]+$ ]] || [[ $jobs -lt 1 ]]; then
  echo "-j/--jobs 必须是正整数" >&2
  exit 2
fi

require_tool() {
  command -v "$1" >/dev/null 2>&1 || {
    echo "缺少命令: $1。可尝试: bash scripts/build_all.sh --install-deps" >&2
    exit 1
  }
}

install_dependencies() {
  local packages=(
    build-essential cmake git pkg-config ca-certificates
    libeigen3-dev libopencv-dev libopencv-contrib-dev
    libfreetype-dev libharfbuzz-dev libceres-dev libyaml-cpp-dev
    qtbase5-dev
    libgl1 libglx-mesa0 libxkbcommon-x11-0
    libxcb-icccm4 libxcb-image0 libxcb-keysyms1 libxcb-render-util0
    libxcb-xinerama0 libxcb-xkb1 libsm6 libice6
  )
  local sudo_cmd=()
  if [[ $EUID -ne 0 ]]; then
    require_tool sudo
    sudo_cmd=(sudo)
  fi
  echo "==> 安装系统依赖（apt）"
  "${sudo_cmd[@]}" apt-get update
  "${sudo_cmd[@]}" apt-get install -y --no-install-recommends "${packages[@]}"
}

fbow_ready() {
  [[ -f "$fbow_prefix/share/cmake/fbow/fbowConfig.cmake" ||
     -f "$fbow_prefix/lib/cmake/fbow/fbowConfig.cmake" ]]
}

ensure_fbow() {
  if [[ $skip_fbow -eq 1 ]]; then
    echo "==> 跳过 FBoW 安装，使用系统 CMake 包"
    return
  fi
  if fbow_ready; then
    echo "==> 已找到 FBoW: $fbow_prefix"
    return
  fi
  echo "==> 编译并安装 FBoW 到 $fbow_prefix"
  CMAKE_BUILD_PARALLEL_LEVEL="$jobs" bash "$ROOT/scripts/install_fbow.sh" "$fbow_prefix"
}

configure_and_build() {
  local name=$1 source_dir=$2
  shift 2
  local cmake_args=("$@")
  local build_dir="$ROOT/$source_dir"
  if [[ $clean -eq 1 ]]; then
    echo "==> 清理 $build_dir"
    rm -rf -- "$build_dir"
  fi
  echo "==> 配置 $name ($source_dir)"
  cmake -S "$ROOT" -B "$build_dir" \
    -DCMAKE_BUILD_TYPE="$build_type" \
    -DBUILD_TESTING="$testing" \
    -DVSLAM_ENABLE_ROS="$ros" \
    "${cmake_args[@]}"
  echo "==> 编译 $name (-j$jobs)"
  cmake --build "$build_dir" --target tiger_vslam -j"$jobs"
  echo "==> 完成: $build_dir/extras/tiger_vslam"
}

if [[ $install_deps -eq 1 ]]; then
  install_dependencies
fi

require_tool cmake
if ! command -v c++ >/dev/null 2>&1 && ! command -v g++ >/dev/null 2>&1 &&
   ! command -v clang++ >/dev/null 2>&1; then
  echo "缺少 C++ 编译器 (c++/g++/clang++)。可尝试: bash scripts/build_all.sh --install-deps" >&2
  exit 1
fi
cmake_version=$(cmake --version | head -n1 | awk '{print $3}')
if [[ $(printf '%s\n' "3.16" "$cmake_version" | sort -V | head -n1) != "3.16" ]]; then
  echo "需要 CMake >= 3.16，当前为 $cmake_version" >&2
  exit 1
fi

ensure_fbow

prefix_arg=()
if [[ $skip_fbow -eq 0 ]]; then
  prefix_path="$fbow_prefix"
  if [[ -n ${CMAKE_PREFIX_PATH:-} ]]; then
    prefix_path="$prefix_path;$CMAKE_PREFIX_PATH"
  fi
  prefix_arg=("-DCMAKE_PREFIX_PATH=$prefix_path")
fi

if [[ $ros == ON && -z ${ROS_DISTRO:-} ]]; then
  echo "警告: 未检测到 ROS_DISTRO，请先 source ROS 环境再编译 --ros" >&2
fi

if [[ $mode == all || $mode == gui ]]; then
  configure_and_build "桌面版" build \
    -DVSLAM_ENABLE_QT_GUI=ON \
    -DVSLAM_ENABLE_LEGACY=OFF \
    "${prefix_arg[@]}"
fi

if [[ $mode == all || $mode == headless ]]; then
  configure_and_build "无界面版" build-headless \
    -DVSLAM_ENABLE_QT_GUI=OFF \
    -DVSLAM_ENABLE_LEGACY=OFF \
    "${prefix_arg[@]}"
fi

echo
echo "全部完成。可执行文件："
if [[ $mode == all || $mode == gui ]]; then
  echo "  桌面版:   $ROOT/build/extras/tiger_vslam"
fi
if [[ $mode == all || $mode == headless ]]; then
  echo "  无界面版: $ROOT/build-headless/extras/tiger_vslam"
fi
exit 0
