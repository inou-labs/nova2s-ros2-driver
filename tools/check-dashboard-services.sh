#!/usr/bin/env bash
# End-to-end check of the dashboard (hardware + controller + services) against the FAKE
# controller, with a ros2_control_node. Runs only where there is no network but loopback, so
# it cannot reach a real arm (EnableRobot()/DisableRobot()/DOInstant() are sent).
#
#   (in a built workspace)  tools/check-dashboard-services.sh <workspace> [--without-alarm-ids]
#
# --without-alarm-ids: with a description that does not declare the alarm number interfaces
# (as one written before them): it must start and work the same.
set -euo pipefail

WS="${1:?usage: $0 <colcon workspace with nova2s_driver built with BUILD_TESTING=ON>}"
HERE="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

# Every address it uses is 127.0.0.1 (dashboard_check_description.py), where no arm can be.
# Beyond that, it runs only where there is no network but loopback, CI included (CI runs it
# through tools/ci-dashboard-e2e.sh, in a container taken off its network). Fails closed:
# unreadable is refused.
if ! interfaces="$(ls /sys/class/net)"; then
  echo "refusing: cannot list the network interfaces" >&2
  exit 2
fi
if [[ "${interfaces}" != "lo" ]]; then
  echo "refusing: this machine has a network besides loopback (${interfaces//$'\n'/ }); run it in docker --network none" >&2
  exit 2
fi

# ROS discovery stays on this machine too, so a service it calls cannot reach another host's
# node of the same name (Humble: ROS_LOCALHOST_ONLY; Jazzy: the discovery range), and a
# domain of its own keeps it apart from anything else running here.
export ROS_LOCALHOST_ONLY=1
export ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST
unset ROS_STATIC_PEERS
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID_FOR_CHECK:-77}"

set +u
# shellcheck disable=SC1091
source "${WS}/install/setup.bash"
set -u

WORK="$(mktemp -d)"
# Each started in a session of its own (setsid) and ended as a group: `ros2 run` leaves the
# node it starts running when only it is killed, and a second check in the same container
# would then talk to the first one's controller manager.
cleanup() {
  for pid in ${PIDS:-}; do kill -- "-${pid}" 2>/dev/null || kill "${pid}" 2>/dev/null || true; done
  # The nodes end a moment after their signal: waited for (at most 5 s), so a check run next
  # starts with none of them left.
  for _ in $(seq 1 50); do
    alive=0
    for pid in ${PIDS:-}; do kill -0 -- "-${pid}" 2>/dev/null && alive=1; done
    [[ ${alive} -eq 0 ]] && break
    sleep 0.1
  done
  wait 2>/dev/null || true
  rm -rf "${WORK}"
}
trap cleanup EXIT
PIDS=""

# Ports the kernel picks (0), so none is one already taken by something else. The fake says
# which it bound; nothing is started until it has, and the ports used are those it said. A
# port it bound is its own (no SO_REUSEPORT), so every connection to it reaches the fake.
# The alarm the check raises (SIGUSR1): its numbers in a given order, one twice, over two lists.
NOVA2S_FAKE_ERROR_ID_REPLY='[[22,7],[],[22],[],[],[],[]]' \
  setsid "${WS}/build/nova2s_driver/fake_nova2s_server" 0 0 > "${WORK}/fake.log" 2>&1 &
FAKE=$!
PIDS="$PIDS ${FAKE}"
DP=""
FP=""
for _ in $(seq 1 100); do
  line="$(grep -m1 '^FAKE Nova 2s (not a robot) on 127.0.0.1: commands ' "${WORK}/fake.log" || true)"
  if [[ -n "${line}" ]]; then
    DP="$(sed -E 's/.*commands ([0-9]+), feedback ([0-9]+)$/\1/' <<< "${line}")"
    FP="$(sed -E 's/.*commands ([0-9]+), feedback ([0-9]+)$/\2/' <<< "${line}")"
    break
  fi
  if ! kill -0 "${FAKE}" 2>/dev/null; then break; fi
  sleep 0.1
done
if [[ ! "${DP}" =~ ^[1-9][0-9]*$ || ! "${FP}" =~ ^[1-9][0-9]*$ ]] || ! kill -0 "${FAKE}" 2>/dev/null; then
  echo "refusing: the fake controller did not start (nothing else is started):" >&2
  cat "${WORK}/fake.log" >&2
  exit 2
fi
echo "fake controller on 127.0.0.1: commands ${DP}, feedback ${FP}"

python3 "${HERE}/dashboard_check_description.py" "${DP}" "${FP}" "${@:2}" > "${WORK}/robot.urdf"
cat > "${WORK}/controllers.yaml" <<YAML
controller_manager:
  ros__parameters:
    update_rate: 125
    hardware_components_initial_state:
      inactive: [nova2s]
    nova2s_dashboard_controller:
      type: nova2s_controllers/DashboardController
nova2s_dashboard_controller:
  ros__parameters:
    dashboard: nova2s_dashboard
    answer_timeout_s: 8.0
    safety_state_rate_hz: 10.0
YAML

# The controller manager takes the description from the robot_description topic.
setsid ros2 run robot_state_publisher robot_state_publisher --ros-args \
  -p robot_description:="$(cat "${WORK}/robot.urdf")" > "${WORK}/rsp.log" 2>&1 &
PIDS="$PIDS $!"
# Humble listens on ~/robot_description, Jazzy on robot_description: both made /robot_description.
setsid ros2 run controller_manager ros2_control_node --ros-args \
  -r /controller_manager/robot_description:=/robot_description \
  --params-file "${WORK}/controllers.yaml" > "${WORK}/cm.log" 2>&1 &
PIDS="$PIDS $!"
sleep 2
if ! timeout 60 ros2 run controller_manager spawner nova2s_dashboard_controller \
  --controller-manager /controller_manager > "${WORK}/spawner.log" 2>&1; then
  echo "spawner failed:"; cat "${WORK}/spawner.log"; tail -40 "${WORK}/cm.log"; exit 1
fi

status=0
NOVA2S_FAKE_PID="${FAKE}" timeout 120 python3 "${HERE}/check_dashboard_services.py" || status=$?
echo "--- fake controller saw:"
grep -v "ServoJ" "${WORK}/fake.log" || true
if [[ ${status} -ne 0 ]]; then
  echo "--- controller manager log (tail):"
  tail -40 "${WORK}/cm.log"
fi
exit "${status}"
