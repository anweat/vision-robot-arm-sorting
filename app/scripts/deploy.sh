#!/bin/sh
# Copy the app (src/, config/, scripts/, contracts/, samples/) to /root/arm-app on the board. app/ has the same
# layout as /root/arm-app, so nothing is renamed on the way; data/, venv-vision/ and the gateway token on
# the board are left alone. Plain ssh: it asks for the board password unless a key is set up.
#
#   app/scripts/deploy.sh                       # cable: root@192.168.137.100
#   BOARD_HOST=root@100.85.35.98 BOARD_PORT=2222 app/scripts/deploy.sh      # through the phone relay (doc 31 §2.1)
#   app/scripts/deploy.sh --restart             # then stop and bring up camera, console and gateway (board_up.sh)
#
# config/site/ holds this arm's and this table's parameters (doc 55 参3): the board's copy is kept, and the
# script prints its hash before and after, so a redeploy that lost it is visible at once. A board that has no
# config/site/ gets the repository's copy.
#
# Files deleted from the repository stay on the board; they are not imported by anything that remains.
# --restart does not move the arm (the console only reads the servos until a client sends a motion command),
# but check the arm's surroundings before driving it (docs/current/05-板卡连接与硬件实测.md).
set -eu

HOST="${BOARD_HOST:-root@192.168.137.100}"
PORT="${BOARD_PORT:-22}"
APP="$(cd "$(dirname "$0")/.." && pwd)"
SITE=config/site/lab.json

site_hash() {
  ssh -p "$PORT" "$HOST" "sha256sum /root/arm-app/$SITE 2>/dev/null | cut -d' ' -f1" || true
}

BEFORE="$(site_hash)"

COPYFILE_DISABLE=1 tar --no-xattrs --no-mac-metadata --exclude "__pycache__" --exclude ".DS_Store" \
  -C "$APP" -cf - src config scripts contracts samples |
  ssh -p "$PORT" "$HOST" 'set -e
    D=/root/arm-app
    rm -rf $D/site.keep
    if [ -d $D/config/site ]; then cp -a $D/config/site $D/site.keep; fi
    mkdir -p $D && tar -C $D -xf -
    if [ -d $D/site.keep ]; then rm -rf $D/config/site; mv $D/site.keep $D/config/site; fi'
echo "copied to $HOST:/root/arm-app"

AFTER="$(site_hash)"
if [ -z "$BEFORE" ]; then
  echo "board had no $SITE yet: the repository's copy is now there (sha256 $AFTER)"
elif [ "$BEFORE" = "$AFTER" ]; then
  echo "board's site parameters kept: $SITE sha256 $AFTER"
else
  echo "WARNING: board $SITE changed by this deploy: $BEFORE -> $AFTER (check it before running)"
fi

if [ "${1:-}" = --restart ]; then
  ssh -p "$PORT" "$HOST" 'sh /root/arm-app/scripts/board_up.sh stop; sh /root/arm-app/scripts/board_up.sh'
fi
