#!/bin/sh
# Run on the computer: copy this app/ to the board's /root/arm-hw and (re)start the hardware service there.
#   sh app/scripts/hardware_deploy.sh                 BOARD_HOST / BOARD_PORT pick another route to the board
# /root/arm-hw is separate from /root/arm-app: the old console's code and its hand-tuned config are not touched.
# src, config, scripts and contracts are replaced whole; data/ (records) stays; models and the Python are shared.
# config/site/ holds this arm's parameters (doc 55 参3): the board's copy is put back after the swap, and its
# hash is printed before and after.
set -eu
HOST="${BOARD_HOST:-root@192.168.137.100}"
PORT="${BOARD_PORT:-22}"
APP="$(cd "$(dirname "$0")/.." && pwd)"
SITE=config/site/lab.json
VERSION="$(git -C "$APP" rev-parse --short HEAD)"
[ -z "$(git -C "$APP" status --porcelain -- .)" ] || VERSION="$VERSION+dirty"

site_hash() {
  ssh -p "$PORT" "$HOST" "sha256sum /root/arm-hw/$SITE 2>/dev/null | cut -d' ' -f1" || true
}

BEFORE="$(site_hash)"

COPYFILE_DISABLE=1 tar --no-xattrs --no-mac-metadata --exclude __pycache__ --exclude .DS_Store \
  -C "$APP" -cf - src config scripts contracts |
  ssh -p "$PORT" "$HOST" "set -e
    D=/root/arm-hw
    mkdir -p \$D/data \$D/new && rm -rf \$D/new/* && tar -C \$D/new -xf -
    if [ -f \$D/scripts/hardware_up.sh ]; then sh \$D/scripts/hardware_up.sh stop; fi
    rm -rf \$D/site.keep
    if [ -d \$D/config/site ]; then cp -a \$D/config/site \$D/site.keep; fi
    for d in src config scripts contracts; do rm -rf \$D/\$d; mv \$D/new/\$d \$D/\$d; done
    if [ -d \$D/site.keep ]; then rm -rf \$D/config/site; mv \$D/site.keep \$D/config/site; fi
    rmdir \$D/new; echo $VERSION > \$D/VERSION
    ln -sfn /root/arm-app/models \$D/models; ln -sfn /root/arm-app/data/models \$D/data/models
    sh \$D/scripts/hardware_up.sh"
echo "deployed $VERSION to $HOST:/root/arm-hw"

AFTER="$(site_hash)"
if [ -z "$BEFORE" ]; then
  echo "board had no $SITE yet: the repository's copy is now there (sha256 $AFTER)"
elif [ "$BEFORE" = "$AFTER" ]; then
  echo "board's site parameters kept: $SITE sha256 $AFTER"
else
  echo "WARNING: board $SITE changed by this deploy: $BEFORE -> $AFTER (check it before running)"
fi
