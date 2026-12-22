#!/bin/bash

set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="${SCRIPT_DIR}"
WORKSPACE_NAME="$(basename "${WORKSPACE_ROOT}")"
BUILD_ROOT="${WORKSPACE_ROOT}/build/build-dp_gea"
TOOLCHAIN_FILE="${TOOLCHAIN_FILE:-/usr/local/mdc_sdk_llvm/dp_gea/toolchain.cmake}"
SDK_ROOT="${SDK_ROOT:-/usr/local/mdc_sdk_llvm}"
SCFI_SETUP="${SCFI_SETUP:-${MDC_SCFI_ROOT:-/opt/mdc_scfi}/setup.sh}"
SCFI_CMAKE_PREFIX="${SCFI_CMAKE_PREFIX:-${MDC_SCFI_ROOT:-/opt/mdc_scfi}/cmake}"
SYSROOT="${SYSROOT:-/usr/local/mdc_sdk_llvm/dp_gea/mdc_cross_compiler/sysroot}"
CACHE_FILE="${BUILD_ROOT}/CMakeCache.txt"

print_usage() {
    cat <<EOF
用法:
  ./build_mds.sh [目标1 目标2 ...]
  ./build_mds.sh --reconfigure [目标1 目标2 ...]

说明:
  不带目标时编译整个 ${WORKSPACE_NAME} 工作区
  带目标时只编译指定目标，例如:
    ./build_mds.sh lidar_det_base
    ./build_mds.sh LidarDetectionExecutable1
    ./build_mds.sh --reconfigure planning_base_copy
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

RECONFIGURE=0
if [[ "${1:-}" == "--reconfigure" ]]; then
    RECONFIGURE=1
    shift
fi

echo "=================================================="
echo "${WORKSPACE_NAME} 工作区编译脚本"
echo "=================================================="
echo "WORKSPACE_ROOT: ${WORKSPACE_ROOT}"
echo "BUILD_ROOT: ${BUILD_ROOT}"

if [[ ! -d "${WORKSPACE_ROOT}" ]]; then
    echo "错误: 工作区不存在: ${WORKSPACE_ROOT}"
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

if [[ ! -d "${SCFI_CMAKE_PREFIX}" ]]; then
    echo "错误: SCFI CMake 目录不存在: ${SCFI_CMAKE_PREFIX}"
    exit 1
fi

if [[ -f "${SCFI_SETUP}" ]]; then
    # shellcheck disable=SC1090
    source "${SCFI_SETUP}"
fi

mkdir -p "${BUILD_ROOT}"

if [[ -f "${CACHE_FILE}" ]]; then
    CACHE_HOME_DIRECTORY="$(read_cache_home_directory "${CACHE_FILE}")"
    if [[ -n "${CACHE_HOME_DIRECTORY}" && "${CACHE_HOME_DIRECTORY}" != "${WORKSPACE_ROOT}" ]]; then
        echo "检测到旧工程缓存: ${CACHE_HOME_DIRECTORY}"
        echo "清理 ${BUILD_ROOT} 下的 CMake 缓存后重新配置..."
        rm -rf "${BUILD_ROOT}/CMakeCache.txt" "${BUILD_ROOT}/CMakeFiles"
        RECONFIGURE=1
    fi
fi

if [[ ${RECONFIGURE} -eq 1 || ! -f "${BUILD_ROOT}/Makefile" ]]; then
    echo "配置 CMake..."
    cmake -S "${WORKSPACE_ROOT}" -B "${BUILD_ROOT}" \
        -DCMAKE_TOOLCHAIN_FILE="${TOOLCHAIN_FILE}" \
        -DCMAKE_PREFIX_PATH="${SCFI_CMAKE_PREFIX}" \
        -DSCFI_REPO_PATH="${SDK_ROOT}/dp_gea" \
        -DSYSROOT="${SYSROOT}"
fi

echo "开始编译..."
if [[ $# -eq 0 ]]; then
    cmake --build "${BUILD_ROOT}" -j"$(nproc)"
else
    cmake --build "${BUILD_ROOT}" -j"$(nproc)" --target "$@"
fi

echo ""
echo "编译完成"
echo "常用产物:"
echo "  - ${BUILD_ROOT}/components/lidar_det_base/liblidar_det_base.so"
echo "  - ${BUILD_ROOT}/components/LidarDetectionExecutable1/LidarDetectionExecutable1"
echo "  - ${BUILD_ROOT}/components/planning_base_copyExecutable4/planning_base_copyExecutable4"
