#!/usr/bin/env bash
#
# Smoke test Milestone 1: verifikasi ROV bisa MENYELAM.
#
# Langkah:
#   1. Jalankan simulasi headless (gz server + bridge + allocator).
#   2. Tunggu topic /hydroships/odom hidup, catat posisi Z awal.
#   3. Publish perintah heave turun (linear.z negatif) beberapa detik.
#   4. Catat Z akhir; PASS bila Z turun signifikan (ROV menyelam).
#
# Prasyarat: sudah `colcon build` + `source install/setup.bash`.
# Butuh ROS 2 Humble + Gazebo Fortress terpasang. TIDAK jalan tanpa itu.
#
# Pakai:  ./scripts/smoke_test.sh
set -u

DIVE_SECONDS="${DIVE_SECONDS:-8}"
SETTLE_SECONDS="${SETTLE_SECONDS:-6}"
Z_THRESHOLD="${Z_THRESHOLD:--0.15}"   # Z harus turun minimal sekian meter

if ! command -v ros2 >/dev/null 2>&1; then
  echo "[SKIP] 'ros2' tidak ditemukan. Source ROS 2 Humble dulu."
  exit 2
fi

get_z() {
  # Ambil field pose.pose.position.z dari satu pesan Odometry.
  ros2 topic echo --once "/hydroships/odom" nav_msgs/msg/Odometry 2>/dev/null \
    | grep -A5 "position:" | grep -m1 "z:" | awk '{print $2}'
}

echo "[1/4] Menjalankan simulasi headless..."
ros2 launch hydroships_bringup hydroships_sim.launch.py headless:=true \
  > /tmp/hydroships_sim.log 2>&1 &
SIM_PID=$!
trap 'kill "$SIM_PID" 2>/dev/null; kill "$PUB_PID" 2>/dev/null' EXIT

echo "[2/4] Menunggu odometry (maks 40 s) + settle awal..."
Z_START=""
for _ in $(seq 1 40); do
  Z_START="$(get_z)"
  [ -n "$Z_START" ] && break
  sleep 1
done

if [ -z "$Z_START" ]; then
  echo "[FAIL] /hydroships/odom tidak muncul. Lihat /tmp/hydroships_sim.log"
  exit 1
fi
sleep "$SETTLE_SECONDS"
Z_START="$(get_z)"
echo "        Z awal = ${Z_START} m"

echo "[3/4] Publish perintah menyelam (${DIVE_SECONDS}s)..."
ros2 topic pub -r 10 "/hydroships/cmd_vel" geometry_msgs/msg/Twist \
  '{linear: {x: 0.0, y: 0.0, z: -30.0}, angular: {x: 0.0, y: 0.0, z: 0.0}}' \
  > /dev/null 2>&1 &
PUB_PID=$!
sleep "$DIVE_SECONDS"
kill "$PUB_PID" 2>/dev/null
Z_END="$(get_z)"
echo "        Z akhir = ${Z_END} m"

echo "[4/4] Evaluasi..."
DELTA="$(awk -v a="$Z_START" -v b="$Z_END" 'BEGIN{printf "%.4f", b-a}')"
echo "        delta Z = ${DELTA} m (ambang ${Z_THRESHOLD} m)"

PASS="$(awk -v d="$DELTA" -v t="$Z_THRESHOLD" 'BEGIN{print (d<t)?1:0}')"
if [ "$PASS" = "1" ]; then
  echo "[PASS] ROV menyelam (Z turun ${DELTA} m)."
  exit 0
else
  echo "[FAIL] ROV tidak menyelam cukup jauh."
  exit 1
fi
