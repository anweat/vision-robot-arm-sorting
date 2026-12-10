#!/bin/sh
# Run on the computer: copy this app/ to the board's /root/arm-hw and (re)start the hardware service there.
#   sh app/scripts/hardware_deploy.sh                 BOARD_HOST / BOARD_PORT pick another route to the board
# /root/arm-hw is separate from /root/arm-app: the old console's code and its hand-tuned config are not touched.
# src, config, scripts and contracts are replaced whole; data/ (records) stays; models and the Python are shared.
set -eu
HOST="${BOARD_HOST:-root@192.168.137.100}"
PORT="${BOARD_PORT:-22}"
APP="$(cd "$(dirname "$0")/.." && pwd)"
VERSION="$(git -C "$APP" rev-parse --short HEAD)"
[ -z "$(git -C "$APP" status --porcelain -- .)" ] || VERSION="$VERSION+dirty"

COPYFILE_DISABLE=1 tar --no-xattrs --no-mac-metadata --exclude __pycache__ --exclude .DS_Store \
  -C "$APP" -cf - src config scripts contracts |
  ssh -p "$PORT" "$HOST" "set -e
    D=/root/arm-hw
    mkdir -p \$D/data \$D/new && rm -rf \$D/new/* && tar -C \$D/new -xf -
    if [ -f \$D/scripts/hardware_up.sh ]; then sh \$D/scripts/hardware_up.sh stop; fi
    for d in src config scripts contracts; do rm -rf \$D/\$d; mv \$D/new/\$d \$D/\$d; done
    rmdir \$D/new; echo $VERSION > \$D/VERSION
    ln -sfn /root/arm-app/models \$D/models; ln -sfn /root/arm-app/data/models \$D/data/models
    sh \$D/scripts/hardware_up.sh"
echo "deployed $VERSION to $HOST:/root/arm-hw"
