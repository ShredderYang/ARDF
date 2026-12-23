# ARDF (IROS 2025): headless demo of the two ROS 2 masters with a synthetic six-node application.
#   docker build -t ardf:demo .
#   docker run --rm --init ardf:demo
# CPU only; about 6 minutes. Two containers and a limited link: docker/run_two_hosts.sh
# docker/patches/*.patch are applied to the copy inside the image only. To try fewer of them:
#   docker build --build-arg PATCHES="1_start 2_placement" -t ardf:p12 .
FROM ros:foxy-ros-base-focal@sha256:34fbe32f5b1cd3eb25f6becaaa1d293bad754d64c31d96e638e4b30ed82f9f8e
RUN apt-get update \
 && apt-get install -y --no-install-recommends iproute2 patch python3-numpy python3-pip python3-psutil \
 && pip3 install --no-cache-dir pulp==2.7.0 \
 && rm -rf /var/lib/apt/lists/* \
 && useradd -m demo && mkdir /ws && chown demo:demo /ws
USER demo
WORKDIR /ws
COPY --chown=demo:demo src src
COPY --chown=demo:demo docker/ardf_demo_tasks src/ardf_demo_tasks
COPY --chown=demo:demo docker/run_demo.py docker/udp_only.xml docker/
COPY --chown=demo:demo docker/patches docker/patches
ARG PATCHES="1_start 2_placement 3_rounds 4_demo_only"
RUN set -e; for p in $PATCHES; do patch -p1 < "docker/patches/$p.patch"; done; \
    . /opt/ros/foxy/setup.sh; colcon build --parallel-workers 2
ENV FASTRTPS_DEFAULT_PROFILES_FILE=/ws/docker/udp_only.xml
COPY --chown=demo:demo docker/yaml/ src/controller/yaml/
ENTRYPOINT ["/bin/bash", "-c", ". install/setup.bash && exec python3 docker/run_demo.py \"$@\"", "demo"]
CMD ["both"]
