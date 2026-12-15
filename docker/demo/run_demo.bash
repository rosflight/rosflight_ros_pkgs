#!/usr/bin/env bash
# Start the headless ROSflight multirotor SIL simulation, run the flight test, stop everything.
ROS_DISTRO="${ROS_DISTRO:-jazzy}"
DEMO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
DEMO_TIMEOUT="${DEMO_TIMEOUT:-180}"
LOG_DIR="${DEMO_OUTPUT_DIR:-$(mktemp -d -t rosflight_demo_XXXXXX)}"
export DEMO_OUTPUT_DIR="${LOG_DIR}"
mkdir -p "${LOG_DIR}"

# shellcheck disable=SC1090
source "/opt/ros/${ROS_DISTRO}/setup.bash"
# shellcheck disable=SC1091
source /rosflight_ws/install/setup.bash

# the SIL board stores its parameter memory in ./rosflight_memory
cd "${LOG_DIR}" || exit 1
echo "[demo] ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-0}; sim log: ${LOG_DIR}/sim.log"
ros2 launch "${DEMO_DIR}/sil_multirotor_headless.launch.py" > "${LOG_DIR}/sim.log" 2>&1 &
LAUNCH_PID=$!

timeout "${DEMO_TIMEOUT}" python3 "${DEMO_DIR}/flight_test.py"
STATUS=$?
if [ "${STATUS}" -eq 124 ]; then
  echo "[demo] flight test timed out after ${DEMO_TIMEOUT} s"
  echo "[demo] RESULT: FAIL"
fi

kill -INT "${LAUNCH_PID}" 2>/dev/null
for _ in $(seq 1 20); do
  kill -0 "${LAUNCH_PID}" 2>/dev/null || break
  sleep 0.5
done
kill -KILL "${LAUNCH_PID}" 2>/dev/null
wait "${LAUNCH_PID}" 2>/dev/null

echo "[demo] --- last lines of the simulation log ---"
tail -n 15 "${LOG_DIR}/sim.log"
exit "${STATUS}"
