set -euo pipefail

NAO_USER="nao"
NAO_IP="${1:-10.42.0.16}"          # pásala como argumento o edita el valor por defecto
REMOTE_DIR="/home/nao/ros2_ws/src/"

# Ejecuta el script desde la raíz de tu proyecto
rsync -avz --progress \
  --exclude='.git/' \
  --exclude='build/' \
  --exclude='install/' \
  --exclude='log/' \
  --exclude='__pycache__/' \
  ./ "${NAO_USER}@${NAO_IP}:${REMOTE_DIR}/"

echo "Subido a ${NAO_USER}@${NAO_IP}:${REMOTE_DIR}"