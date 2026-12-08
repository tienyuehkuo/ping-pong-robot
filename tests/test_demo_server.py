import json
import os
import threading
import urllib.request
from http.server import ThreadingHTTPServer

import pytest

from ping_pong_sim.demos.demo_server import DemoStreamState, RandomBallLauncherDemo, make_handler


def test_random_launches_vary_and_bounce_on_table():
    demo = RandomBallLauncherDemo(seed=7, launch_side="left")
    speeds = set()
    bounced = 0
    for _ in range(10):
        speeds.add(round(demo.last_launch["speed_m_s"], 4))
        assert demo.last_launch["side"] == "left"
        assert demo.last_launch["position"][0] < -0.9
        for _ in range(80):
            if demo.advance(0.025):
                break
            if demo.table_bounces >= 1:
                bounced += 1
                demo.launch_random_ball()
                break
    assert len(speeds) >= 8
    assert bounced >= 8


def test_alternate_launch_side():
    demo = RandomBallLauncherDemo(seed=1, launch_side="alternate")
    assert demo.last_launch["side"] == "left"
    demo.launch_random_ball()
    assert demo.last_launch["side"] == "right"


@pytest.mark.skipif(os.environ.get("TEST_RENDER") != "1", reason="Opt-in OSMesa HTTP viewer test")
def test_http_demo_server_renders_frame_and_handles_controls():
    demo = RandomBallLauncherDemo(seed=0, launch_side="left")
    state = DemoStreamState(demo, width=320, height=180, fps=10.0, camera="overview")
    state.start()
    server = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(state))
    port = server.server_address[1]
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    try:
        base = f"http://127.0.0.1:{port}"
        with urllib.request.urlopen(f"{base}/") as r:
            assert r.status == 200
            assert b"/stream.mjpg" in r.read()

        with urllib.request.urlopen(f"{base}/frame.jpg") as r:
            assert r.status == 200
            jpg = r.read()
            assert jpg[:2] == b"\xff\xd8"
            assert len(jpg) > 1000

        req = urllib.request.Request(
            f"{base}/control",
            data=json.dumps({"action": "camera", "value": "side_view"}).encode("utf-8"),
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with urllib.request.urlopen(req) as r:
            status = json.loads(r.read().decode("utf-8"))
            assert status["camera"] == "side_view"

        with urllib.request.urlopen(f"{base}/status") as r:
            status = json.loads(r.read().decode("utf-8"))
            assert status["ball_count"] >= 1
    finally:
        server.shutdown()
        server.server_close()
        state.stop()
