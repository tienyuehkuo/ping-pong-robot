FROM python:3.12-slim
WORKDIR /app
RUN apt-get update && apt-get install -y --no-install-recommends libgl1 libglfw3 libosmesa6 && rm -rf /var/lib/apt/lists/*
COPY pyproject.toml ./
COPY pingpong_core ./pingpong_core
RUN pip install --no-cache-dir .
ENV MUJOCO_GL=osmesa
EXPOSE 8000
CMD ["pingpong-demo"]
