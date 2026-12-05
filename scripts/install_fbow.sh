#!/usr/bin/env bash
set -euo pipefail

if [[ $# == 1 && ( $1 == --help || $1 == -h ) ]]; then
  echo "Usage: bash scripts/install_fbow.sh INSTALL_PREFIX"
  exit 0
fi
if [[ $# != 1 || -z $1 ]]; then
  echo "Usage: bash scripts/install_fbow.sh INSTALL_PREFIX" >&2
  exit 2
fi

mkdir -p -- "$1"
install_prefix=$(cd -- "$1" && pwd -P)
source_dir=$(mktemp -d)
trap 'rm -rf -- "$source_dir"' EXIT

# This fork exports the fbow::fbow target used by TigerVSLAM.
fbow_repo=https://github.com/OpenVSLAM-Community/FBoW.git
fbow_commit=c6e3c29e3332a0b0834021797e2aa4e8eb66a3c1
git -C "$source_dir" init -q
git -C "$source_dir" -c http.version=HTTP/1.1 fetch -q --depth 1 "$fbow_repo" "$fbow_commit"
git -C "$source_dir" checkout -q --detach FETCH_HEAD

cmake -S "$source_dir" -B "$source_dir/build" \
  -DCMAKE_BUILD_TYPE=Release \
  -DCMAKE_INSTALL_PREFIX="$install_prefix" \
  -DBUILD_UTILS=OFF \
  -DBUILD_SHARED_LIBS=ON
cmake --build "$source_dir/build"
cmake --install "$source_dir/build"
