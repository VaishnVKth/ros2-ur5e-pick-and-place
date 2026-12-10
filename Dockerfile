FROM ros:lyrical-ros-base
ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-colcon-common-extensions python3-paho-mqtt mosquitto \
    ros-lyrical-tf2-ros ros-lyrical-robot-state-publisher \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /app
COPY . /app
RUN source /opt/ros/lyrical/setup.bash && colcon build --symlink-install
RUN chmod +x /app/entrypoint.sh
EXPOSE 1883
ENTRYPOINT ["/app/entrypoint.sh"]
