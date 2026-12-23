#!/bin/sh
# Run ON the board (docs 31 §2.1c): bring up camera server, console and gateway; safe to re-run.
#   ssh -p 2222 root@<phone Tailscale IP> 'sh /root/arm-app/scripts/board_up.sh'
#   ... 'sh /root/arm-app/scripts/board_up.sh flow'      hardware service and gateway, for 「开始」 (see below)
#   ... 'sh /root/arm-app/scripts/board_up.sh stop'      stop whichever of the two is up (beacon keeps running)
#   ... 'python3 /root/arm-app/scripts/board_check.py'   only check, start nothing (doc 36)
#
# Starting the console does not move the arm: it only reads the servos until a client sends a motion command
# (doc 32 §1.2: the first motion command takes control). Check the arm's surroundings before driving it.
set -u
cd /root/arm-app || exit 1
CAMPY=/root/miniconda3/envs/ros-arm-env/bin/python
VPY=/root/arm-app/venv-vision/bin/python
TOKEN_FILE=data/gateway_token
mkdir -p data/web
# The table sheet (AGENTS.md: the two-bin A4 table is map_a4_v4); the gateway hands it to the flow it starts.
export ARM_MAP="${ARM_MAP:-map_a4_v4}"
# 「开始」只跑分步流程（doc 55 归3），执行侧是硬件服务。硬件服务（8766）和旧控制台（8765）+ 相机（8080）
# 抢同一组舵机和相机，不能同时运行，所以分两种启动方式，切换时先停另一边：
#   不带参数   相机 + 旧控制台 + 网关：页面有姿态、地图和摇杆，「开始」不可用；
#   flow      硬件服务 + 网关（--hardware）：「开始」、脚本和停止可用，页面暂时没有实时姿态和摇杆。
MODE="${1:-console}"
case "$MODE" in
  console|flow|stop) ;;
  *) echo "usage: board_up.sh [flow|stop]"; exit 2 ;;
esac
HARDWARE=http://127.0.0.1:8766
# NPU runtime for every child: the console's official model and the flow's .om block detector
set +u   # set_env.sh reads variables that may be unset (LD_LIBRARY_PATH, …)
. /usr/local/Ascend/ascend-toolkit/set_env.sh >/dev/null 2>&1
set -u

alive() { [ -f "$1.pid" ] && kill -0 "$(cat "$1.pid")" 2>/dev/null; }

answers() { [ "$(curl -s -m 2 -o /dev/null -w '%{http_code}' "$1")" != 000 ]; }

# Waits for the process to go: the other side opens the same servos and camera right after.
stop_one() {
  if alive "$1"; then
    kill "$(cat "$1.pid")"
    for i in 1 2 3 4 5 6 7 8 9 10; do alive "$1" || break; sleep 0.5; done
    if alive "$1"; then echo "$1 still running: $(cat "$1.pid")"; return 1; fi
    echo "stopped $1"
  fi
  rm -f "$1.pid"
}

if [ "$MODE" = stop ]; then
  bad=0
  stop_one gateway || bad=1; stop_one teleop || bad=1; stop_one camera_server || bad=1
  sh scripts/hardware_up.sh stop || bad=1
  exit $bad
fi

# The gateway is started for one side or the other; a switch restarts it.
MODE_FILE=data/web/board_mode
WAS=console; [ -s "$MODE_FILE" ] && WAS=$(cat "$MODE_FILE")
if [ "$WAS" != "$MODE" ]; then stop_one gateway || exit 1; fi

if [ "$MODE" = flow ]; then
# 1+2. the hardware service: servos, camera, models, microphone (one started elsewhere, /root/arm-hw, is used as it is)
stop_one teleop || exit 1
stop_one camera_server || exit 1
if ! answers "$HARDWARE/api/v1/info"; then sh scripts/hardware_up.sh || exit 1; fi
printf 'hardware: '; curl -s -m 5 -o /dev/null -w '%{http_code}\n' "$HARDWARE/api/v1/info"
EXECUTION="--hardware $HARDWARE"
else
sh scripts/hardware_up.sh stop || exit 1
if answers "$HARDWARE/api/v1/info"; then
  echo "a hardware service this script did not start answers on :8766 (/root/arm-hw?); stop it first: sh /root/arm-hw/scripts/hardware_up.sh stop"
  exit 1
fi
EXECUTION="--console http://127.0.0.1:8765"
# 1. camera server :8080 (sole owner of /dev/video0)
if ! curl -sf -m 2 http://127.0.0.1:8080/health >/dev/null; then
  setsid nohup $CAMPY src/adapters/board_camera_server.py --port 8080 > camera_server.log 2>&1 < /dev/null &
  echo $! > camera_server.pid
  for i in 1 2 3 4 5 6 7 8 9 10; do sleep 1; curl -sf -m 1 http://127.0.0.1:8080/health >/dev/null && break; done
fi
printf 'camera:  '; curl -s -m 2 http://127.0.0.1:8080/health; echo

# 2. console 127.0.0.1:8765 (hardware)
if ! alive teleop; then
  setsid nohup $VPY src/teleop/server.py --hardware --execute \
    --camera-url http://127.0.0.1:8080/snapshot.jpg > /tmp/teleop.log 2>&1 < /dev/null &
  echo $! > teleop.pid
  for i in 1 2 3 4 5 6 7 8 9 10 11 12; do sleep 1; curl -sf -m 1 -o /dev/null http://127.0.0.1:8765/api/status && break; done
fi
printf 'console: '; curl -s -m 2 -o /dev/null -w '%{http_code}\n' http://127.0.0.1:8765/api/status
fi

# 3. gateway :8090 on all interfaces (phone relay, eth1); --lan forces the token
[ -s "$TOKEN_FILE" ] || $VPY -c 'import secrets; print(secrets.token_urlsafe(12))' > "$TOKEN_FILE"
# Something already answering on :8090 (a gateway started by hand, say) is left alone instead of being doubled.
GW_CODE=$(curl -s -m 1 -o /dev/null -w '%{http_code}' http://127.0.0.1:8090/api/health)
if ! alive gateway && [ "$GW_CODE" != 000 ]; then
  echo "gateway: :8090 already answers ($GW_CODE) but not from gateway.pid; left as it is"
elif ! alive gateway; then
  setsid nohup $VPY src/web/serve.py $EXECUTION --lan --port 8090 \
    --token "$(cat "$TOKEN_FILE")" --log data/web/log.jsonl --flow-python "$VPY" \
    > /tmp/gateway.log 2>&1 < /dev/null &
  echo $! > gateway.pid
  echo "$MODE" > "$MODE_FILE"
  for i in 1 2 3 4 5 6; do sleep 1; curl -sf -m 1 -o /dev/null -H "X-Token: $(cat "$TOKEN_FILE")" http://127.0.0.1:8090/api/health && break; done
fi
printf 'gateway: '; curl -s -m 2 -H "X-Token: $(cat "$TOKEN_FILE")" http://127.0.0.1:8090/api/health; echo
echo "map ARM_MAP=$ARM_MAP; token in /root/arm-app/$TOKEN_FILE"
if [ "$MODE" = flow ]; then echo "mode flow: 「开始」 runs the step flow; the page has no live pose or sticks in this mode"
else echo "mode console: 「开始」 is not available; for it run: sh scripts/board_up.sh flow"; fi
# Gateways started by hand on other ports, a missing phone link, the beacon: one summary (read-only)
/usr/bin/python3 scripts/board_check.py || true
