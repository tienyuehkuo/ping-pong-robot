FROM python:3.13-slim
RUN apt-get update && apt-get install -y --no-install-recommends libosmesa6 libgl1 && rm -rf /var/lib/apt/lists/*
WORKDIR /app
COPY pyproject.toml ./
COPY src ./src
RUN pip wheel --no-deps --wheel-dir /wheels . && pip install --no-cache-dir /wheels/*.whl 'pytest>=8,<9'
COPY tests/integration/demos/test_blank_app.py tests/integration/demos/test_lab_app.py tests/integration/demos/test_world_profile.py /app/tests/
ENV MUJOCO_GL=osmesa LIBGL_ALWAYS_SOFTWARE=1 OPENBLAS_NUM_THREADS=1 OMP_NUM_THREADS=1 MKL_NUM_THREADS=1 PYTHONUNBUFFERED=1
RUN cd /tmp && TEST_NATIVE_RENDER=1 python -m pytest -q --override-ini=pythonpath= /app/tests
RUN useradd --create-home --uid 10001 demo
USER demo
WORKDIR /home/demo
EXPOSE 8080
HEALTHCHECK --interval=30s --timeout=5s --start-period=120s --retries=3 CMD python -c "from urllib.request import urlopen; assert urlopen('http://127.0.0.1:8080/health',timeout=3).read()==b'ok'"
ENTRYPOINT ["ping-pong-blank"]
CMD ["--host", "0.0.0.0", "--port", "8080"]
