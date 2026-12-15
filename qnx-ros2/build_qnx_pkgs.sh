#!/usr/bin/env bash
set -euo pipefail

if [ -z "${QNX_TARGET:-}" ] || [ ! -d "${QNX_TARGET}" ] || [ -z "${QNX_HOST:-}" ] || [ ! -d "${QNX_HOST}" ]; then
    echo "QNX_TARGET or QNX_HOST is not set or missing. Source qnxsdp-env.sh first."
    exit 1
fi

WS_DIR="/home/kmuz/project_ws/QDrive-Bot/qnx-ros2"
JAZZY_PORT_DIR="/home/kmuz/qnx_workspace/build-files/ports/ros2/ros2-jazzy"
CPUVARDIR="aarch64le"
CPUVAR="aarch64le"

ROS2_JAZZY_INSTALL="${ROS2_JAZZY_INSTALL:-${JAZZY_PORT_DIR}/install/${CPUVARDIR}}"
TOOLCHAIN_FILE="${TOOLCHAIN_FILE:-${JAZZY_PORT_DIR}/platform/qnx.nto.toolchain.cmake}"
PLATFORM_MODULES_DIR="${PLATFORM_MODULES_DIR:-${JAZZY_PORT_DIR}/platform/modules}"

if [ ! -d "${ROS2_JAZZY_INSTALL}" ]; then
    echo "ROS 2 Jazzy install not found at: ${ROS2_JAZZY_INSTALL}"
    exit 1
fi

if [ ! -f "${TOOLCHAIN_FILE}" ]; then
    echo "Toolchain file not found at: ${TOOLCHAIN_FILE}"
    exit 1
fi

export CPUVARDIR CPUVAR
export ARCH="aarch64"
export AMENT_PREFIX_PATH="${ROS2_JAZZY_INSTALL}"
export COLCON_PREFIX_PATH="${ROS2_JAZZY_INSTALL}"
export CMAKE_PREFIX_PATH="${ROS2_JAZZY_INSTALL}"

EXTRA_CMAKE_ARGS=()
if [ -d "${PLATFORM_MODULES_DIR}" ]; then
    EXTRA_CMAKE_ARGS+=("-DCMAKE_MODULE_PATH=${PLATFORM_MODULES_DIR}")
fi

cd "${WS_DIR}"
mkdir -p logs

colcon build \
    --base-paths "${WS_DIR}/src" \
    --merge-install \
    --cmake-force-configure \
    --build-base "${WS_DIR}/build/${CPUVARDIR}" \
    --install-base "${WS_DIR}/install/${CPUVARDIR}" \
    --event-handlers console_direct+ \
    --cmake-args \
        -DCMAKE_VERBOSE_MAKEFILE=ON \
        -DCMAKE_TOOLCHAIN_FILE="${TOOLCHAIN_FILE}" \
        -DBUILD_TESTING=OFF \
        -DCMAKE_BUILD_TYPE=Release \
        -DROS2_HOST_INSTALLATION_PATH="${ROS2_JAZZY_INSTALL}" \
        "${EXTRA_CMAKE_ARGS[@]}" \
        -Wno-dev --no-warn-unused-cli

echo "Built QDrive-Bot packages into ${WS_DIR}/install/${CPUVARDIR}"