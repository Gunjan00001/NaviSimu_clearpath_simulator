#!/bin/bash
# Run the Task 1 sensor contract check in a live chroot simulation
# (invoke inside a GPU PBS job via: bwrap_exec.sh bash scripts/cluster/contract_inside.sh).
set -u
PROJECT="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$PROJECT" || exit 1
OUT="$PROJECT/runs/cluster/contract-gpu"
mkdir -p "$OUT"
rm -f "$OUT/launch.log"
ros2 launch navsimu_bringup sim.launch.py headless:=true seed:=11 > "$OUT/launch.log" 2>&1 &
LP=$!
READY=0
for i in $(seq 1 80); do
  sleep 3
  if grep -q "Configured and activated platform_velocity_controller" "$OUT/launch.log"; then
    READY=1
    echo "READY after $((i*3))s"
    break
  fi
  if ! kill -0 "$LP" 2>/dev/null; then echo "LAUNCH_EXITED"; break; fi
done
RC=1
if [ "$READY" = "1" ]; then
  python navsimu_ws/src/navsimu_bringup/scripts/check_contract.py 2>&1 | tee "$OUT/contract.txt"
  RC=${PIPESTATUS[0]}
  echo "CONTRACT_RC=$RC"
fi
kill -INT "$LP" 2>/dev/null
sleep 4
kill -TERM "$LP" 2>/dev/null
sleep 2
kill -KILL "$LP" 2>/dev/null
wait "$LP" 2>/dev/null
echo "CONTRACT_INSIDE_DONE rc=$RC"
exit "$RC"
