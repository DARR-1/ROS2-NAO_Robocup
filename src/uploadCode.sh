#!/usr/bin/env bash
set -euo pipefail

NAO_USER="nao"
NAO_PASS="nao"
NAO_IP="${1:-10.42.0.16}"

LAUNCH_PACKAGE="nao_actions"
LAUNCH_FILE="actions.launch.py"
EXCLUDED_PACKAGES="nao_webots"
REMOTE_WS="/home/nao/ros2_ws"

LOCAL_WS="$(pwd)"
ROS_DISTRO="${ROS_DISTRO:?Haz source de ROS 2 antes de correr este script}"

export SSHPASS="${NAO_PASS}"
SSH_OPTS="-o StrictHostKeyChecking=no -o UserKnownHostsFile=/dev/null"

echo "==> Compilando todo excepto ${EXCLUDED_PACKAGES}"
colcon build \
  --packages-skip ${EXCLUDED_PACKAGES} \
  --cmake-args -DCMAKE_BUILD_TYPE=Release

echo "==> Limpiando install/ en el robot"
sshpass -e ssh ${SSH_OPTS} "${NAO_USER}@${NAO_IP}" "
  echo '${NAO_PASS}' | sudo -S rm -rf ${REMOTE_WS}/install 2>/dev/null || rm -rf ${REMOTE_WS}/install
  mkdir -p ${REMOTE_WS}/install
"

echo "==> Subiendo install/ a ${NAO_USER}@${NAO_IP}"
rsync -rLpz --omit-dir-times --no-owner --no-group --info=progress2 \
  --exclude='__pycache__/' \
  --exclude='nao_webots/' \
  -e "sshpass -e ssh ${SSH_OPTS}" \
  "${LOCAL_WS}/install/" \
  "${NAO_USER}@${NAO_IP}:${REMOTE_WS}/install/"

echo "==> Ejecutando en el robot con sudo"
sshpass -e ssh -t ${SSH_OPTS} "${NAO_USER}@${NAO_IP}" "
  grep -rlI '${LOCAL_WS}/install' ${REMOTE_WS}/install \
    | xargs -r sed -i 's|${LOCAL_WS}/install|${REMOTE_WS}/install|g'

  echo '${NAO_PASS}' | sudo -S -p '' -v

  sudo -E bash -c '
    source /opt/ros/${ROS_DISTRO}/setup.bash
    source ${REMOTE_WS}/install/setup.bash
    ros2 launch ${LAUNCH_PACKAGE} ${LAUNCH_FILE}
  '
"