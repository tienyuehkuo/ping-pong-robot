# The controller, and a shell for building and testing it. Pillow packs the console's pictures.
FROM ros:lyrical-ros-base AS ros
RUN apt-get update && apt-get install -y --no-install-recommends python3-pil \
    && rm -rf /var/lib/apt/lists/*
# Pass pictures between processes through shared memory. Without this, pictures are cut into
# many small messages: 10 ms slower, and a listener that must not be waited for loses half.
ENV FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA
WORKDIR /ros2

# The same with Gazebo and the Universal Robots arms. Kept apart, because it is 2.6 GB larger.
FROM ros AS arm
RUN apt-get update && apt-get install -y --no-install-recommends ros-lyrical-ur-simulation-gz \
    && rm -rf /var/lib/apt/lists/*
# There is no graphics card in Docker, so the processor draws the pictures.
ENV LIBGL_ALWAYS_SOFTWARE=1 PYTHONUNBUFFERED=1
