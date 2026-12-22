#!/bin/bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="${SCRIPT_DIR}"
WORKSPACE_NAME="$(basename "${WORKSPACE_ROOT}")"
EGO_ROOT="${WORKSPACE_ROOT}/third_party/EgoPlanner"
BUILD_DIR="${EGO_ROOT}/build"
LIB_DIR="${EGO_ROOT}/lib"
TOOLCHAIN_FILE="${TOOLCHAIN_FILE:-/usr/local/mdc_sdk_llvm/dp_gea/toolchain.cmake}"
SYSROOT="${SYSROOT:-/usr/local/mdc_sdk_llvm/dp_gea/mdc_cross_compiler/sysroot}"
EIGEN3_DIR="${EIGEN3_DIR:-${SYSROOT}/usr/share/eigen3}"
CACHE_FILE="${BUILD_DIR}/CMakeCache.txt"

print_usage() {
    cat <<EOF
用法:
  ./rebuild_third_party.sh
  ./rebuild_third_party.sh --clean

说明:
  重新编译 ${WORKSPACE_NAME}/third_party/EgoPlanner
  --clean 会先删除现有 build 目录再重配
EOF
}

read_cache_home_directory() {
    local cache_file="$1"
    if [[ -f "${cache_file}" ]]; then
        sed -n 's#^CMAKE_HOME_DIRECTORY:INTERNAL=##p' "${cache_file}" | head -n 1
    fi
}

if [[ "${1:-}" == "-h" || "${1:-}" == "--help" ]]; then
    print_usage
    exit 0
fi

CLEAN=0
if [[ "${1:-}" == "--clean" ]]; then
    CLEAN=1
    shift
fi

if [[ $# -gt 0 ]]; then
    print_usage
    exit 1
fi

echo "=================================================="
echo "重编 third_party/EgoPlanner"
echo "=================================================="
echo "EGO_ROOT: ${EGO_ROOT}"

if [[ ! -d "${EGO_ROOT}" ]]; then
    echo "错误: EgoPlanner 目录不存在: ${EGO_ROOT}"
    exit 1
fi

if [[ ! -f "${TOOLCHAIN_FILE}" ]]; then
    echo "错误: toolchain 文件不存在: ${TOOLCHAIN_FILE}"
    exit 1
fi

if [[ ! -d "${SYSROOT}" ]]; then
    echo "错误: sysroot 不存在: ${SYSROOT}"
    exit 1
fi

if [[ ! -d "${EIGEN3_DIR}" ]]; then
    echo "错误: Eigen3_DIR 不存在: ${EIGEN3_DIR}"
    exit 1
fi

if [[ ${CLEAN} -eq 1 && -d "${BUILD_DIR}" ]]; then
    echo "清理旧 build 目录..."
    rm -rf "${BUILD_DIR}"
fi

if [[ ${CLEAN} -eq 0 && -f "${CACHE_FILE}" ]]; then
    CACHE_HOME_DIRECTORY="$(read_cache_home_directory "${CACHE_FILE}")"
    if [[ -n "${CACHE_HOME_DIRECTORY}" && "${CACHE_HOME_DIRECTORY}" != "${EGO_ROOT}" ]]; then
        echo "检测到旧工程缓存: ${CACHE_HOME_DIRECTORY}"
        echo "当前工程路径: ${EGO_ROOT}"
        echo "自动清理旧 build 目录后重新配置..."
        rm -rf "${BUILD_DIR}"
    fi
fi

mkdir -p "${BUILD_DIR}"

echo "配置 CMake..."
cmake -S "${EGO_ROOT}" -B "${BUILD_DIR}" \
    -DCMAKE_BUILD_TYPE=Release \
    -DCMAKE_TOOLCHAIN_FILE="${TOOLCHAIN_FILE}" \
    -DCMAKE_CXX_FLAGS="-O3 -fPIC" \
    -DEigen3_DIR="${EIGEN3_DIR}"

echo "开始编译..."
cmake --build "${BUILD_DIR}" -j"$(nproc)"

echo ""
echo "生成库文件:"
ls -lh "${LIB_DIR}"
