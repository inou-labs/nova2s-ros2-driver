#!/usr/bin/env bash
# CI の端から端までの確かめ（ランナーのホストで実行する。Docker が要る）。
#
#   tools/ci-dashboard-e2e.sh humble|jazzy        イメージは ros:<distro>（IMAGE で替えられる）
#
# 1. ネットワークのあるコンテナで、依存を入れてビルドする（何も起動しない）。
# 2. そのコンテナからネットワークを外し（ループバックだけになる）、tools/check-dashboard-services.sh。
#    偽のコントローラにサービスを呼ぶのは、ほかのどのマシンにも、このホストの ROS ノードにも届かない
#    ところだけ（Codex、#2・#3 まとめの5巡目）。特権も /dev も渡さない。
set -euo pipefail

DISTRO="${1:?usage: $0 humble|jazzy}"
IMAGE="${IMAGE:-ros:${DISTRO}}"
REPO_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
CONTAINER="nova2s-e2e-${DISTRO}-${GITHUB_RUN_ID:-local}-${GITHUB_RUN_ATTEMPT:-$$}"

# Only the container this run started is removed, by its id (a name may be another's).
ID=""
cleanup() { if [[ -n "${ID}" ]]; then docker container rm --force "${ID}" >/dev/null 2>&1 || true; fi; }
trap cleanup EXIT

ID="$(docker run --detach --init --name "${CONTAINER}" --ipc private --network bridge \
  --volume "${REPO_DIR}:/src:ro" --entrypoint sleep "${IMAGE}" infinity)"
CONTAINER="${ID}"

echo "### build (${DISTRO})"
docker exec --env DISTRO="${DISTRO}" --env SKIP_DEPS="${SKIP_DEPS:-}" "${CONTAINER}" bash -c '
set -euo pipefail
export PATH=/usr/bin:/bin:$PATH
mkdir -p /tmp/ws/src && cp -r /src /tmp/ws/src/nova2s-ros2-driver && cd /tmp/ws
set +u
source /opt/ros/${DISTRO}/setup.bash
set -u
if [[ -z "${SKIP_DEPS}" ]]; then
  apt-get update
  # 依存の一覧は GitHub から取る。時々つながらず、それだけで CI が落ちていたので、3回まで試す
  for try in 1 2 3; do
    rosdep update --rosdistro "${DISTRO}" && break
    [[ "${try}" != 3 ]] || exit 1
    sleep 10
  done
  rosdep install --from-paths src --ignore-src --rosdistro "${DISTRO}" -y
fi
colcon build --event-handlers console_direct- --cmake-args -DBUILD_TESTING=ON
'

echo "### dashboard end to end (${DISTRO}), network disconnected"
docker network disconnect bridge "${CONTAINER}"
docker exec "${CONTAINER}" bash -c 'export PATH=/usr/bin:/bin:$PATH; /tmp/ws/src/nova2s-ros2-driver/tools/check-dashboard-services.sh /tmp/ws'
echo "### dashboard end to end (${DISTRO}), a description without the alarm number interfaces"
docker exec "${CONTAINER}" bash -c 'export PATH=/usr/bin:/bin:$PATH; /tmp/ws/src/nova2s-ros2-driver/tools/check-dashboard-services.sh /tmp/ws --without-alarm-ids'
