#!/bin/sh
# Run ON the board: the hardware service alone (src/hardware/server.py, docs/current/54 §3), 127.0.0.1:8766.
#   sh scripts/hardware_up.sh            start (moves nothing: it only reads the servos until a move is submitted)
#   sh scripts/hardware_up.sh stop
#   sh scripts/hardware_up.sh status
# It owns the servos, the camera and the microphone, so the old camera server / console must not be running.
set -u
cd "$(dirname "$0")/.." || exit 1
PY="${ARM_PYTHON:-/root/arm-app/venv-vision/bin/python}"
PID=data/hardware/server.pid
LOG=data/hardware/server.log
mkdir -p data/hardware
alive() { [ -f "$PID" ] && kill -0 "$(cat "$PID")" 2>/dev/null; }

case "${1:-start}" in
  stop)
    if alive; then
      kill "$(cat "$PID")"
      for i in 1 2 3 4 5 6 7 8 9 10; do alive || break; sleep 0.5; done
      alive && { echo "still running: $(cat "$PID")"; exit 1; }
      echo stopped
    fi
    rm -f "$PID"; exit 0 ;;
  status)
    curl -s -m 5 http://127.0.0.1:8766/api/v1/info || echo "not running"; echo; exit 0 ;;
esac

alive && { echo "already running: $(cat "$PID")"; exit 0; }
for port in 8080 8765; do
  if curl -s -m 1 -o /dev/null "http://127.0.0.1:$port/"; then
    echo "port $port answers: the old camera server / console is running; stop it first (/root/arm-app/scripts/board_up.sh stop)"; exit 1
  fi
done
set +u
. /usr/local/Ascend/ascend-toolkit/set_env.sh >/dev/null 2>&1
set -u
setsid nohup "$PY" src/hardware/server.py --hardware > "$LOG" 2>&1 < /dev/null &
echo $! > "$PID"
for i in $(seq 1 40); do
  curl -sf -m 2 -o /dev/null http://127.0.0.1:8766/api/v1/info && { echo "up on 127.0.0.1:8766"; exit 0; }
  alive || break
  sleep 0.5
done
echo "did not start:"; tail -20 "$LOG"; exit 1
