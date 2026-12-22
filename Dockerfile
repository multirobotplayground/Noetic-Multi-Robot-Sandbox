# Noetic Multi-Robot Sandbox (da Silva et al., "Communication-Constrained Multi-Robot Exploration
# with Intermittent Rendezvous", IROS 2024): ROS 1 Noetic + Gazebo 11, headless.
#
# Build (from the repository root):
#   docker build -t mrsandbox:demo .
#
# Demo: 3 Pioneer 3AT robots explore gazebo_resources/worlds/sandbox.world with the paper's policy
# (method:=silva_2024) and the committed rendezvous plan. Each trial is one mission
# (3-7 min in this world, 30 min at most); ends with "[demo] RESULT: PASS|FAIL".
#   docker run --rm --gpus all -e NVIDIA_DRIVER_CAPABILITIES=all \
#       -v $PWD/out:/out -e OUT_DIR=/out mrsandbox:demo
# (first: mkdir -p out && chmod a+w out, the container runs as uid 1000). Without an NVIDIA GPU
# leave out --gpus and the variable: the lidar and depth cameras are then rendered in software
# (0.92 x real time on 3 CPUs in a 40 s test).
#
# Environment: TRIALS (default 2), MAP (sandbox|large_map), METHOD (silva_2024), RENDER (auto|gpu|cpu),
#   MAX_RTF (cap on the simulation speed, default 1; 0 = uncapped as in the world file),
#   MAX_SIM (stop a trial after this many simulated seconds of mission, default 2400),
#   MAX_WALL (same in wall-clock seconds, default 7200), OUT_DIR (default: a temporary directory).
FROM ros:noetic-ros-base-focal

ENV DEBIAN_FRONTEND=noninteractive
SHELL ["/bin/bash", "-c"]

# snapshots.ros.org (the image's ROS source) answers 403: use packages.ros.org with the current key.
RUN rm -f /etc/apt/sources.list.d/ros1-snapshots.list \
    && apt-get update && apt-get install -y --no-install-recommends curl ca-certificates \
    && curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
       -o /usr/share/keyrings/ros-archive-keyring.gpg \
    && echo "deb [signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros/ubuntu focal main" \
       > /etc/apt/sources.list.d/ros1-latest.list \
    && apt-get update && apt-get install -y --no-install-recommends \
        python3-catkin-tools python3-numpy python3-matplotlib python3-pip coinor-cbc \
        ros-noetic-gazebo-ros ros-noetic-gazebo-plugins ros-noetic-gmapping \
        ros-noetic-teb-local-planner ros-noetic-costmap-converter \
        ros-noetic-pointcloud-to-laserscan ros-noetic-octomap-server \
        ros-noetic-joint-state-publisher ros-noetic-robot-state-publisher ros-noetic-xacro \
        ros-noetic-tf ros-noetic-tf2-ros ros-noetic-tf2-geometry-msgs ros-noetic-tf2-sensor-msgs \
        ros-noetic-laser-geometry ros-noetic-map-msgs ros-noetic-move-base-msgs \
        ros-noetic-diagnostic-updater ros-noetic-angles ros-noetic-cmake-modules \
        ros-noetic-visualization-msgs ros-noetic-dynamic-reconfigure ros-noetic-rosbag \
        libsdl-image1.2-dev libsdl1.2-dev libbullet-dev libyaml-cpp-dev \
        xvfb libegl1 libglu1-mesa libxtst6 libxv1 mesa-utils \
    && rm -rf /var/lib/apt/lists/*

# VirtualGL renders gzserver's GLX calls on the GPU through EGL (no X server on the GPU needed).
RUN curl -fsSL -o /tmp/vgl.deb \
      https://github.com/VirtualGL/virtualgl/releases/download/3.1.1/virtualgl_3.1.1_amd64.deb \
    && dpkg -i /tmp/vgl.deb && rm /tmp/vgl.deb

# rendezvous_plan_generator/RendezvousMILP.py uses python-mip (with its bundled CBC solver).
RUN pip3 install --no-cache-dir mip==1.15.0

# sandbox.world uses two models of the public Gazebo model database that are not in the repository.
ARG MODELS_SHA=8163eb4b5e7e21985c6591d1c0bfb56468c0093f
RUN apt-get update && apt-get install -y --no-install-recommends git && rm -rf /var/lib/apt/lists/* \
    && git init -q /tmp/gm && cd /tmp/gm \
    && git remote add origin https://github.com/osrf/gazebo_models.git \
    && git config core.sparseCheckout true && git config core.repositoryformatversion 1 \
    && git config extensions.partialClone origin \
    && printf '%s\n' '/construction_barrel/' '/starting_pen/' > .git/info/sparse-checkout \
    && git fetch -q --depth 1 --filter=blob:none origin "$MODELS_SHA" && git checkout -q FETCH_HEAD \
    && mkdir -p /opt/gazebo_models && mv construction_barrel starting_pen /opt/gazebo_models/ \
    && cd / && rm -rf /tmp/gm

COPY src /sandbox/src
ARG JOBS=3
RUN source /opt/ros/noetic/setup.bash && cd /sandbox \
    && catkin config --cmake-args -DCMAKE_BUILD_TYPE=Release \
    && catkin build --no-status --summarize -j${JOBS} -p${JOBS}
COPY . /sandbox
RUN chmod +x /sandbox/docker/*.sh /sandbox/docker/*.py

RUN useradd -m -u 1000 sandbox
ENV GAZEBO_MODEL_DATABASE_URI="" \
    ROSCONSOLE_STDOUT_LINE_BUFFERED=1 PYTHONUNBUFFERED=1
USER sandbox
WORKDIR /home/sandbox
CMD ["/sandbox/docker/run_demo.sh"]
