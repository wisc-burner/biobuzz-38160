#!/bin/bash
# One trip onto the Control Hub's Wi-Fi from the Mac (its USB cannot see the hub):
# copy the shot log, robot logs, shot camera frames and drive logs off (deleting the frames and
# drive logs on the hub once copied),
# optionally install the app, then rejoin the normal network.
#
#   tools/robot-wifi.sh <file holding the 38160-RC password> [--install]
#
# Build first for --install:  ./gradlew :TeamCode:assembleDebug
# Then make videos:           python3 tools/shotcam_video.py
set -u
PW_FILE="$1"
INSTALL="${2:-}"
REPO="$(cd "$(dirname "$0")/.." && pwd)"
RC_SSID="38160-RC"
ADB=~/Library/Android/sdk/platform-tools/adb
APK="$REPO/TeamCode/build/outputs/apk/debug/TeamCode-debug.apk"
HUB=192.168.43.1:5555
STAMP="$(date +%Y-%m-%d-%H%M)"

go_home() {
  echo "== Rejoining home Wi-Fi"
  "$ADB" disconnect "$HUB" >/dev/null 2>&1
  # Joining by name failed before; power-cycling Wi-Fi reconnects to the saved network.
  networksetup -setairportpower en0 off; sleep 2; networksetup -setairportpower en0 on
  for i in $(seq 1 40); do curl -s -m 3 -o /dev/null https://www.apple.com && { echo "Back online"; return; }; sleep 2; done
  echo "WARNING: not back online yet"
}
trap go_home EXIT

if [ "$INSTALL" = "--install" ]; then
  # Never install a stale build: a failed ./gradlew leaves the previous APK behind.
  if [ ! -f "$APK" ] || [ -n "$(find "$REPO/TeamCode/src/main" -newer "$APK" -type f | head -1)" ]; then
    echo "The APK is missing or older than the code. Build first (and make sure it succeeds):"
    echo "  ./gradlew :TeamCode:testDebugUnitTest :TeamCode:assembleDebug"
    trap - EXIT
    exit 1
  fi
fi

echo "== Joining $RC_SSID"
networksetup -setairportnetwork en0 "$RC_SSID" "$(cat "$PW_FILE")" || { echo "Could not join"; exit 1; }
for i in $(seq 1 20); do ping -c 1 -t 2 192.168.43.1 >/dev/null 2>&1 && break; sleep 2; done
ping -c 1 -t 2 192.168.43.1 >/dev/null 2>&1 || { echo "Hub not reachable"; exit 1; }
ok=
for i in $(seq 1 6); do  # The first connect after joining often fails.
  "$ADB" connect "$HUB" >/dev/null 2>&1; sleep 2
  [ "$("$ADB" -s "$HUB" get-state 2>/dev/null)" = "device" ] && { ok=1; break; }
  "$ADB" disconnect "$HUB" >/dev/null 2>&1; sleep 3
done
[ -n "$ok" ] || { echo "adb could not connect: reboot the hub and retry"; exit 1; }
echo "adb connected"

echo "== Shot log"
mkdir -p "$REPO/shot-logs"
"$ADB" -s "$HUB" pull /sdcard/FIRST/shots.csv "$REPO/shot-logs/shots-$STAMP-hub.csv" 2>&1 | tail -1

echo "== Robot logs"
mkdir -p "$REPO/hub-logs-$STAMP"
"$ADB" -s "$HUB" pull /sdcard/robotControllerLog.txt "$REPO/hub-logs-$STAMP/" 2>&1 | tail -1
"$ADB" -s "$HUB" pull /sdcard/FIRST/matchlogs "$REPO/hub-logs-$STAMP/" 2>&1 | tail -1

# Shot camera frames and drive logs: copy each folder off, then delete on the hub only what arrived.
for kind in shotcam drivelog; do
  echo "== $kind"
  remote=$("$ADB" -s "$HUB" shell "find /sdcard/FIRST/$kind -type f 2>/dev/null | wc -l" | tr -d '[:space:]')
  if [ "${remote:-0}" -gt 0 ]; then
    mkdir -p "$REPO/$kind"
    "$ADB" -s "$HUB" pull "/sdcard/FIRST/$kind/." "$REPO/$kind/" 2>&1 | tail -1
    copied=0
    while IFS= read -r path; do
      rel="${path#/sdcard/FIRST/$kind/}"
      if [ -s "$REPO/$kind/$rel" ]; then
        "$ADB" -s "$HUB" shell rm "'$path'" </dev/null && copied=$((copied + 1))
      fi
    done < <("$ADB" -s "$HUB" shell "find /sdcard/FIRST/$kind -type f" | tr -d '\r')
    # rmdir only removes folders that are now empty. (The hub's find has no -empty.)
    "$ADB" -s "$HUB" shell "find /sdcard/FIRST/$kind -mindepth 1 -depth -type d -exec rmdir {} \\; 2>/dev/null" </dev/null
    echo "$copied of $remote files copied to $kind/ and deleted from the hub"
  else
    echo "nothing on the hub"
  fi
done

if [ "$INSTALL" = "--install" ]; then
  echo "== Installing"
  if "$ADB" -s "$HUB" install -r "$APK" 2>&1; then
    "$ADB" -s "$HUB" shell monkey -p com.qualcomm.ftcrobotcontroller -c android.intent.category.LAUNCHER 1 >/dev/null 2>&1
    echo "== Install succeeded, Robot Controller app restarted"
  else
    echo "== Install failed; hub log:"
    "$ADB" -s "$HUB" logcat -d -t 300 2>/dev/null | grep -iE "PackageManager|INSTALL_|installd" | tail -15
    exit 1
  fi
fi
