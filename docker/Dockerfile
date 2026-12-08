FROM python:3.13-slim
RUN apt-get update && apt-get install -y --no-install-recommends libosmesa6 libgl1 && rm -rf /var/lib/apt/lists/*
WORKDIR /app
COPY pyproject.toml ./
COPY src ./src
COPY tests ./tests
RUN pip install --no-cache-dir ".[test]"
ENV MUJOCO_GL=osmesa
ENV LIBGL_ALWAYS_SOFTWARE=1
RUN python -m pytest -q tests/test_playground.py tests/test_surface_contact.py tests/test_contact_demo.py tests/test_contact_comparison.py tests/test_contact_scene.py tests/test_literature_models.py tests/test_contact_models.py tests/test_empirical_calibration.py tests/test_demo_server.py tests/test_inverse_shot.py tests/test_inverse_replay.py tests/test_buffered_replay.py tests/test_buffered_replay_integration.py tests/test_demo_gauges.py tests/test_inverse_shot_audit.py tests/test_inverse_shot_edge_regressions.py tests/test_inverse_shot_world_audit.py
# Fail the image build if the interaction or its headless native renderer breaks.
RUN TEST_NATIVE_RENDER=1 python -m pytest -q tests/test_inverse_contact_dynamics.py tests/test_inverse_contact_demo.py
EXPOSE 8080
ENTRYPOINT ["ping-pong-demo"]
CMD ["--host", "0.0.0.0", "--port", "8080"]
