# trav_map ROS 2 node (Rust). The binary is built in the image; only config/ is mounted.
ARG ROS_DISTRO=humble
FROM ros:${ROS_DISTRO}-ros-base AS build
RUN apt-get update && apt-get install -y --no-install-recommends curl clang libclang-dev \
    ros-${ROS_DISTRO}-rmw-cyclonedds-cpp && rm -rf /var/lib/apt/lists/*
RUN curl -sSf https://sh.rustup.rs | sh -s -- -y --profile minimal
COPY . /src
WORKDIR /src
SHELL ["/bin/bash", "-c"]
RUN source /root/.cargo/env && source msgs.env && source /opt/ros/${ROS_DISTRO}/setup.bash \
    && cargo test --release && cd node && cargo build --release --locked -j4

FROM ros:${ROS_DISTRO}-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends ros-${ROS_DISTRO}-rmw-cyclonedds-cpp \
    && rm -rf /var/lib/apt/lists/*
COPY --from=build /src/node/target/release/trav_map_node /usr/local/bin/trav_map_node
CMD ["trav_map_node", "--ros-args", "--params-file", "/config/trav_map.yaml"]
