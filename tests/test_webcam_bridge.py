"""The webcam bridge: a fake browser hand-tracker talks to WebcamSource.

Mirrors test_pico_bridge.py on purpose — the entire point of WebcamSource is
that pinch messages from the webcam page behave exactly like grip messages
from the headset (same wire protocol, same clutch, same watchdog). Plus the
one thing the webcam bridge adds: serving the web/ playground files over
HTTPS (page, js modules, CSS — and nothing outside web/).
"""

import http.client
import json
import ssl
import time

import numpy as np
import pytest

from teleop.mapping import Pose
from teleop.sources import TargetFrame, make_source
from teleop.sources.webcam import WebcamSource

PORT = 8767
IDENTITY_XYZW = [0.0, 0.0, 0.0, 1.0]


def hand(pos, pinch=True):
    """One wrist sample, as web/04-webcam-teleop.html sends it."""
    return {"pos": list(pos), "quat_xyzw": IDENTITY_XYZW, "grip": pinch, "trigger": 0.8}


def initial_targets() -> TargetFrame:
    return TargetFrame(
        left=Pose(np.array([0.3, 0.2, 1.0]), np.array([1.0, 0.0, 0.0, 0.0])),
        right=Pose(np.array([0.3, -0.2, 1.0]), np.array([1.0, 0.0, 0.0, 0.0])),
    )


@pytest.fixture()
def source():
    src = WebcamSource(initial_targets(), scale=1.0, port=PORT)
    src.start()
    yield src
    src.stop()


def test_make_source_knows_webcam():
    src = make_source("webcam", initial_targets(), scale=2.0, port=PORT)
    assert isinstance(src, WebcamSource)
    assert src.clutches["left"].scale == 2.0


def test_pinch_drives_the_clutch_like_a_grip_button():
    """Messages go straight into ingest() (as the WebSocket handler would).

    Pinch at the camera origin, move the hand 10 cm toward the camera
    (XR +z shrinks ⇒ "push forward") — the robot target must move +10 cm in
    x, exactly as for a VR controller: shared conversion, shared clutch."""
    src = WebcamSource(initial_targets(), scale=1.0, port=PORT)
    src.ingest({"t": 0.0, "left": hand([0, 0, 0.6]), "right": None})
    frame = src.get_targets(0.0)  # clutch engages here; nothing moved yet
    assert np.allclose(frame.left.pos, [0.3, 0.2, 1.0], atol=1e-9)

    src.ingest({"t": 0.1, "left": hand([0, 0, 0.5]), "right": None})
    assert np.allclose(src.get_targets(0.1).left.pos, [0.4, 0.2, 1.0], atol=1e-9)

    # Open the fingers and wave around: deadman ⇒ the target stays frozen.
    src.ingest({"t": 0.2, "left": hand([9, 9, 9], pinch=False), "right": None})
    assert np.allclose(src.get_targets(0.2).left.pos, [0.4, 0.2, 1.0], atol=1e-9)
    # The untouched right hand never moved at all.
    assert np.allclose(src.get_targets(0.2).right.pos, [0.3, -0.2, 1.0], atol=1e-9)


def test_watchdog_without_messages(source: WebcamSource):
    assert source.get_targets(0.0) is None  # nothing received ⇒ hold position


def test_bridge_serves_the_playground_files(source: WebcamSource):
    """GET / returns the webcam page; its imports resolve; nothing else leaks."""
    tls = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
    tls.check_hostname = False
    tls.verify_mode = ssl.CERT_NONE  # self-signed server, test only

    def get(path):
        conn = http.client.HTTPSConnection("127.0.0.1", PORT, context=tls, timeout=5)
        try:
            conn.request("GET", path)
            resp = conn.getresponse()
            return resp.status, resp.getheader("Content-Type"), resp.read()
        finally:
            conn.close()

    status, ctype, body = get("/")
    assert status == 200 and ctype.startswith("text/html")
    assert b"drive the MuJoCo simulator" in body  # the webcam page, not the WebXR one

    status, ctype, _ = get("/js/mapping.js")
    assert status == 200 and ctype.startswith("text/javascript")
    status, ctype, _ = get("/style.css")
    assert status == 200 and ctype.startswith("text/css")

    # Outside web/ (traversal) and unknown types must 404, never leak.
    for path in ("/../pyproject.toml", "/%2e%2e/pyproject.toml", "/nope.html", "/vendor/THREE-LICENSE"):
        status, _, _ = get(path)
        assert status == 404, path


def test_fake_browser_over_a_real_websocket(source: WebcamSource):
    """End to end on localhost: wss in, moved targets out (like the page does)."""
    import asyncio

    async def scenario():
        tls = ssl.SSLContext(ssl.PROTOCOL_TLS_CLIENT)
        tls.check_hostname = False
        tls.verify_mode = ssl.CERT_NONE

        from websockets.asyncio.client import connect

        async def wait_for(predicate, what):
            deadline = time.monotonic() + 5.0
            while time.monotonic() < deadline:  # the server thread needs a moment
                if predicate():
                    return
                await asyncio.sleep(0.02)
            raise TimeoutError(what)

        async with connect(f"wss://127.0.0.1:{PORT}/ws", ssl=tls, open_timeout=5) as ws:
            # First message: pinch at rest. Poll get_targets so the clutch
            # actually engages on THIS sample (the bridge keeps only the
            # newest message — same pattern as test_pico_bridge).
            await ws.send(json.dumps({"t": 0.0, "left": None, "right": hand([0, 0, 0.6])}))
            await wait_for(lambda: source.get_targets(0.0) is not None, "no message arrived")

            # Move the pinched hand 10 cm along XR −x ("your left"): the
            # robot-frame target must move +10 cm in y (the robot's left).
            await ws.send(json.dumps({"t": 0.1, "left": None, "right": hand([-0.1, 0, 0.6])}))
            await wait_for(
                lambda: abs(source.get_targets(0.1).right.pos[1] - (-0.1)) < 1e-9,
                "target never moved")

    asyncio.run(scenario())
