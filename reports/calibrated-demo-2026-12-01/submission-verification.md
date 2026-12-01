# Submission verification

Full regression invoked with native GLFW rendering enabled: 413 passed, 8 skipped, 1 xfailed, 1 failed. The failure was the subprocess import-boundary test: this source checkout was not installed in the local virtual environment and the invocation omitted PYTHONPATH=src, so its fresh Python subprocess could not import ping_pong_sim. This was an invocation/setup failure, not a failed contact-model assertion. The protocol documents PYTHONPATH=src; the Docker image installs the package. A focused rerun with the documented environment covers that subprocess boundary test and calibrated model/demo tests.

Docker/Podman is unavailable on this host. Actual image build/run remains unverified; mandatory image-build tests include native OSMesa rendering.

Focused rerun with PYTHONPATH=src, GLFW native rendering and TEST_NATIVE_RENDER=1: 37 passed in 18.54s (tests/test_direct_contact.py, tests/test_calibrated_contact.py, tests/test_calibrated_comparison.py).
