# Optional Gazebo Jetty image; the demo below stays the default build.
FROM ubuntu:26.04 AS gazebo
ADD https://packages.osrfoundation.org/gazebo.gpg /usr/share/keyrings/gazebo.gpg
RUN chmod 644 /usr/share/keyrings/gazebo.gpg \
    && apt-get update && apt-get install -y --no-install-recommends ca-certificates \
    && echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/gazebo.gpg] https://packages.osrfoundation.org/gazebo/ubuntu-stable resolute main" > /etc/apt/sources.list.d/gazebo.list \
    && apt-get update && apt-get install -y --no-install-recommends \
       gz-sim10-server gz-sim10-cli python3-gz-transport15 python3-gz-msgs12 \
       libgl1-mesa-dri libegl-mesa0 \
    && rm -rf /var/lib/apt/lists/*
# Python add-ons inside Gazebo: the air force and the moving racket.
RUN apt-get update && apt-get install -y --no-install-recommends \
       python3-gz-sim10 python3-numpy python3-scipy \
    && rm -rf /var/lib/apt/lists/*
WORKDIR /app
COPY src ./src
ENV PYTHONPATH=/app/src PYTHONUNBUFFERED=1 LIBGL_ALWAYS_SOFTWARE=1
RUN useradd --create-home --uid 10001 gazebo
USER gazebo

# The shell for building and running the ROS 2 controller. Pillow packs the console's pictures.
FROM ros:lyrical-ros-base AS ros
RUN apt-get update && apt-get install -y --no-install-recommends python3-pil \
    && rm -rf /var/lib/apt/lists/*
# Pass pictures between processes through shared memory. Without this, pictures are cut into
# many small messages: 10 ms slower, and a listener that must not be waited for loses half.
ENV FASTDDS_BUILTIN_TRANSPORTS=LARGE_DATA
WORKDIR /ros2

# The same shell with Gazebo and the Universal Robots arms. Kept apart, because it is 2.6 GB larger.
FROM ros AS arm
RUN apt-get update && apt-get install -y --no-install-recommends ros-lyrical-ur-simulation-gz \
    && rm -rf /var/lib/apt/lists/*
ENV LIBGL_ALWAYS_SOFTWARE=1

FROM python:3.13-slim AS demo
RUN apt-get update && apt-get install -y --no-install-recommends libosmesa6 libgl1 && rm -rf /var/lib/apt/lists/*
WORKDIR /app
COPY pyproject.toml ./
COPY src ./src
RUN pip wheel --no-deps --wheel-dir /wheels . && pip install --no-cache-dir /wheels/*.whl 'pytest>=8,<9'
COPY tests/integration/demos/test_demo_app.py tests/integration/demos/test_lab_app.py tests/integration/demos/test_world_profile.py /app/tests/
ENV MUJOCO_GL=osmesa LIBGL_ALWAYS_SOFTWARE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONUNBUFFERED=1
RUN cd /tmp && TEST_NATIVE_RENDER=1 python -m pytest -q --override-ini=pythonpath= /app/tests
RUN useradd --create-home --uid 10001 demo
USER demo
WORKDIR /home/demo
EXPOSE 8080
HEALTHCHECK --interval=30s --timeout=5s --start-period=120s --retries=3 CMD python -c "from urllib.request import urlopen; assert urlopen('http://127.0.0.1:8080/health',timeout=3).read()==b'ok'"
ENTRYPOINT ["ping-pong-app"]
CMD ["--host", "0.0.0.0", "--port", "8080"]
