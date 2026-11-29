FROM python:3.13-slim
RUN apt-get update && apt-get install -y --no-install-recommends libosmesa6 libgl1 && rm -rf /var/lib/apt/lists/*
WORKDIR /app
COPY pyproject.toml playground.py ball_physics.py physics_audit.py literature_models.py empirical_calibration.py contact_models.py demo_server.py test_playground.py test_ball_physics.py test_literature_models.py test_contact_models.py test_empirical_calibration.py test_demo_server.py ./
COPY pingpong_data ./pingpong_data
RUN pip install --no-cache-dir ".[test]"
ENV MUJOCO_GL=osmesa
ENV LIBGL_ALWAYS_SOFTWARE=1
RUN python -m pytest -q test_playground.py test_literature_models.py test_contact_models.py test_empirical_calibration.py test_demo_server.py
EXPOSE 8080
ENTRYPOINT ["python", "demo_server.py"]
CMD ["--host", "0.0.0.0", "--port", "8080"]
