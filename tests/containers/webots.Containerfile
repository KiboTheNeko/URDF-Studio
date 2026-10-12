# Headless Webots for loading exported PROTOs.
# podman build -t urdf-studio-webots -f tests/containers/webots.Containerfile tests/containers
FROM docker.io/cyberbotics/webots:R2025a-ubuntu22.04
RUN apt-get update && apt-get install -y --no-install-recommends xvfb xauth && rm -rf /var/lib/apt/lists/*
