TARGET_IP=192.168.1.107
INSTALL_DIR=./install/aarch64le

scp -O -r "${INSTALL_DIR}/lib" qnxuser@"${TARGET_IP}":/ros2/qdrive_ws/
[ -d "${INSTALL_DIR}/share" ] && scp -O -r "${INSTALL_DIR}/share" qnxuser@"${TARGET_IP}":/ros2/qdrive_ws/