#!/usr/bin/env bash
# One technical check for this checkout. It never starts a second Gazebo and
# never stops a container from another Compose project.
set -euo pipefail
cd "$(dirname "$0")/.."

project=rc10_amp
sim="${project}-rc10-1"

running=$(docker ps --filter label=com.docker.compose.service=rc10 --format '{{.Names}}')
while IFS= read -r name; do
  [[ -z "$name" || "$name" == "$sim" ]] || {
    echo "Another RC10 simulator is running: $name" >&2
    exit 1
  }
done <<< "$running"

export RC10_MODE=sim RC10_GUI=false
export RC10_BUILD_SHA=$(git rev-parse HEAD)
mkdir -p .runtime/deployment
if docker ps --format '{{.Names}}' | grep -Fxq "$sim"; then
  mode=$(docker exec "$sim" printenv RC10_MODE)
  [[ "$mode" == sim ]] || { echo "Existing ${project} simulator is in mode ${mode}" >&2; exit 1; }
  # Reload the bind-mounted bridge and agent. Leave the running Gazebo in place.
  docker compose -p "$project" up -d --build --no-deps --force-recreate amp-bridge amp-agent
  docker compose -p "$project" up -d --build --no-deps amp-dashboard
else
  docker compose -p "$project" up -d --build rc10 amp-bridge amp-agent amp-dashboard
fi

python3 scripts/record-deployment.py "$project"
ready=0
for _ in $(seq 1 90); do
  if docker compose -p "$project" exec -T amp-agent python -c \
      'from rc10_amp.readiness import runtime_identity; from rc10_amp.__main__ import BRIDGE; runtime_identity(BRIDGE)' >/dev/null 2>&1; then
    ready=1
    break
  fi
  sleep 2
done
[[ "$ready" == 1 ]] || { echo "Bridge runtime identity did not become ready" >&2; exit 1; }

PYTHONPATH=. python3 tests/amp_contract/preflight.py
echo 'Technical preflight complete; simulator and dashboard remain running.'
