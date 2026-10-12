# check_urdf (urdfdom) + ROS xacro, for cross-checking exports against the reference tools.
# podman build -t urdf-studio-rostools -f tests/containers/rostools.Containerfile .
FROM docker.io/library/ros:jazzy-ros-base
RUN apt-get update && apt-get install -y --no-install-recommends liburdfdom-tools ros-jazzy-xacro && rm -rf /var/lib/apt/lists/*
