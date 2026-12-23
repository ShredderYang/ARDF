#!/usr/bin/env bash
# Robot and edge server as two containers; the link is shaped in both directions.
#   docker/run_two_hosts.sh [RATE] [RATE2]     (default 50mbit, then 1gbit)
# RATE holds during profiling and the first placement; SWITCH_AFTER seconds (default 90) after
# the first placement the link changes to RATE2, and ARDF should adapt. About 9 minutes.
# Known outcome: FAIL in our two last runs; a 3-15 MB probe got no answer, possibly because of our network setup.
# Only the short-lived tc side containers get NET_ADMIN (inside the containers' network).
set -euo pipefail
RATE=${1:-50mbit}
RATE2=${2:-1gbit}
IMAGE=${IMAGE:-osrr/shredderyang__ardf:demo}
ID=osrr_ardf_$$
COMMON=(--init --network "$ID" -e NVIDIA_VISIBLE_DEVICES=void
        -e "ROS_DOMAIN_ID=${ROS_DOMAIN_ID:-90}" -e "ARDF_PAYLOAD=${ARDF_PAYLOAD:-1000000}"
        -e "ARDF_PERIOD=${ARDF_PERIOD:-1.0}" -e "ARDF_ADAPT_SECONDS=${ARDF_ADAPT_SECONDS:-300}"
        --cpus=3 --memory=10g --memory-swap=10g)

cleanup() {
  docker rm -f "${ID}_edge" "${ID}_local" >/dev/null 2>&1 || true
  docker network rm "$ID" >/dev/null 2>&1 || true
}
trap cleanup EXIT

shape() {
  docker run --rm --cpus=1 --memory=1g --memory-swap=1g -e NVIDIA_VISIBLE_DEVICES=void \
    --network "container:$1" --cap-add NET_ADMIN -u root --entrypoint tc "$IMAGE" \
    qdisc "$2" dev eth0 root netem rate "$3" limit 100000
}

docker network create "$ID" >/dev/null
docker run -d --name "${ID}_edge" "${COMMON[@]}" "$IMAGE" edge >/dev/null
docker run -d --name "${ID}_local" "${COMMON[@]}" -e ARDF_EXPECT_GAIN=1 "$IMAGE" local >/dev/null
shape "${ID}_edge" add "$RATE"
shape "${ID}_local" add "$RATE"
echo "[demo] link limited to $RATE in each direction"
(
  until docker logs "${ID}_local" 2>&1 | grep -q 'Initialization Deployment Completed'; do
    docker inspect "${ID}_local" >/dev/null 2>&1 || exit 0
    sleep 2
  done
  sleep "${SWITCH_AFTER:-90}"
  shape "${ID}_edge" change "$RATE2"
  shape "${ID}_local" change "$RATE2"
  echo "[demo] link changed to $RATE2 at $(date +%s)"
) &
docker logs -f "${ID}_local"
echo "[demo] link probes answered by the edge: $(docker logs "${ID}_edge" 2>&1 | grep -c 'LRdata service get')"
exit "$(docker wait "${ID}_local")"
