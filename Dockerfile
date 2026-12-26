# Multi Robotcar player (ROS 1 Noetic) with a headless two-agent test on real data.
#
# 1. Get the data (official public sample of the Oxford Radar RobotCar dataset,
#    no account; only the files that the player reads):
#      python3 docker/fetch_data.py <data>
# 2. Build and run (a few minutes + 12 minutes, no GPU, no display):
#      docker build -t multi_robotcar:demo .
#      docker run --rm -v <data>:/data:ro multi_robotcar:demo
#    Options: -e RATE=1.0   playback speed (default 0.2; 1.0 is real time, needs a fast computer)
#             -e OUT=/out -v <folder>:/out   keep the recorded message table
#             -e STRICT=1            the exit code asks for all criteria
#    Expected: C1, C2, C4, C5, C6 ok; C3 FAIL only for the pose, because the player keeps
#    the world origin in float32, which shifts ins/pose by a constant 0.14 m. The exit code
#    is 0 when everything else is ok.
# 3. Optional: the same with the small changes of docker/patches (applied to a copy inside
#    the image, in no case to your files):
#      docker build --build-arg PATCHES=all -t multi_robotcar:patched .
#    PATCHES also takes a list of names, e.g. "pose_origin_double stereo_folders".
FROM ros:noetic-ros-base-focal

SHELL ["/bin/bash", "-o", "pipefail", "-c"]

RUN apt-get update \
 && apt-get install -y --no-install-recommends \
      build-essential ca-certificates curl python3-numpy python3-opencv zlib1g-dev \
      ros-noetic-cv-bridge ros-noetic-image-transport ros-noetic-nav-msgs \
      ros-noetic-pcl-conversions ros-noetic-pcl-ros \
      ros-noetic-robot-state-publisher ros-noetic-rosgraph-msgs \
      ros-noetic-tf ros-noetic-tf2-msgs patch \
 && rm -rf /var/lib/apt/lists/*

# Camera models of the base RobotCar SDK (commit pinned by CURB-OSG). Only the
# text files are read by the player; the full repository is large.
RUN mkdir -p /opt/robotcar_dataset_sdk/models && cd /opt/robotcar_dataset_sdk/models \
 && for f in mono_left mono_right mono_rear stereo_wide_left stereo_wide_right stereo_narrow_left stereo_narrow_right; do \
      curl -fsSL --retry 5 -O "https://raw.githubusercontent.com/ori-mrg/robotcar-dataset-sdk/16ce3329223ca418fe5106277b91aea8d9b672b2/models/$f.txt" || exit 1; \
    done

COPY . /ws/src/radar_robotcar_player
COPY docker/demo /ws/src/player_demo
ARG PATCHES=""
RUN cd /ws/src/radar_robotcar_player && names="$PATCHES" \
 && if [ "$names" = all ]; then names="$(cd docker/patches && ls *.patch | sed 's/\.patch$//')"; fi \
 && for name in $names; do echo "patch: $name"; patch -p1 < "docker/patches/$name.patch" || exit 1; done
# The upstream CMakeLists.txt does not declare that the node needs the generated
# message header, so the message target is built first.
RUN touch /ws/src/radar_robotcar_player/docker/CATKIN_IGNORE \
 && source /opt/ros/noetic/setup.bash \
 && cd /ws \
 && catkin_make -DCMAKE_BUILD_TYPE=Release -j2 radar_robotcar_player_generate_messages_cpp \
 && catkin_make -DCMAKE_BUILD_TYPE=Release -j2

RUN useradd -m demo
USER demo
ENV ROSCONSOLE_STDOUT_LINE_BUFFERED=1
CMD ["/ws/src/player_demo/run_demo.sh"]
